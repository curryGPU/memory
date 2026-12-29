//! Standalone end-to-end verification suite for `curryGPU/memory`.
//!
//! Covers:
//! - E2E-1: Address decoding, bank/row XOR swizzling, and L2 slice hash balance across
//!          all 10 JEDEC `DramStandard` presets plus 48/64/96-slice topologies;
//! - E2E-2: Four-fidelity (`Ideal < Bandwidth < BankLevel <= CommandLevel`) latency
//!          monotonicity and architectural workload ranking (`Streaming < Random < BankConflict`)
//!          across HBM (`Hbm3e`, `Hbm4`), GDDR (`Gddr7`), DDR (`Ddr5`), and LPDDR (`Lpddr5x`);
//! - E2E-3: `CommandLevel` below-watermark write drain, explicit `drain_writes()`,
//!          `RefreshMode` (`PerBank`, `SameBank`, `AllBank`), and `tRRD_L > tRRD_S` timing;
//! - E2E-4: 10,000 concurrent mixed Read/Write/Atomic requests driven via single-pass
//!          event progression plus remote fabric ingress contention;
//! - E2E-5: Host link byte-rate serialization, `Flush` barrier ordering, and monotonic
//!          bandwidth/latency scaling across all 5 `HostLinkProtocol` presets.

use mem_addr::{l2_slice_of, AddressMapConfig, DramStandard, DEFAULT_LINE_BYTES};
use mem_model::{
    MemCompletion, MemOp, MemRequest, MemoryFidelity, MemorySystem, MemorySystemConfig,
    RefreshMode, RemoteIngressConfig, SubmitError,
};
use mem_pcie::{
    cycles_to_ps, ps_to_cycles_ceil, HostLinkProtocol, PcieLink, PcieLinkConfig, PcieOp,
    PcieRequest, DEFAULT_GPU_CLOCK_MHZ,
};

struct XorShift64 {
    state: u64,
}

impl XorShift64 {
    fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }
}

fn e2e_1_address_decode_and_hash_balance() {
    // 1. Verify all 10 JEDEC standards: parsing, config validation, and 4 MB full-bank coverage.
    for std in DramStandard::ALL {
        assert_eq!(DramStandard::parse(std.slug()), Some(std));
        assert_eq!(DramStandard::parse(std.name()), Some(std));
        assert_eq!(
            DramStandard::parse(&std.slug().to_ascii_uppercase()),
            Some(std)
        );

        let cfg = AddressMapConfig::for_standard(std);
        cfg.validate()
            .unwrap_or_else(|e| panic!("{std} AddressMapConfig must be valid: {e}"));
        MemorySystemConfig::for_standard(std, MemoryFidelity::CommandLevel)
            .validate()
            .unwrap_or_else(|e| panic!("{std} MemorySystemConfig must be valid: {e}"));

        let total_ch = cfg.total_channels() as usize;
        let banks_per_ch = cfg.banks_per_channel() as usize;
        let mut bank_hits = vec![vec![0u32; banks_per_ch]; total_ch];

        // Sweep 8 MB at 128 B line stride so high-channel topologies (e.g. 64 sub-ch GDDR7,
        // 32 PC x 64 banks HBM4, 8 KB page DDR5) cover every (channel, bank).
        let span_bytes = if cfg.page_bytes >= 8192 || total_ch * banks_per_ch >= 1024 {
            32 * 1024 * 1024u64
        } else {
            4 * 1024 * 1024u64
        };
        let lines = span_bytes / cfg.line_bytes;
        for line in 0..lines {
            let pa = 0x2000_0000u64 + line * cfg.line_bytes;
            let dram = cfg.decode(pa);
            assert!((dram.slice as u32) < cfg.l2_slices);
            assert!((dram.channel as u32) < cfg.total_channels());
            assert_eq!(
                dram.channel / (cfg.channels_per_slice as u16),
                dram.slice,
                "{std}: global channel must belong to decoded L2 slice"
            );
            assert_eq!(
                dram.local_channel(cfg.channels_per_slice as u16),
                dram.channel % (cfg.channels_per_slice as u16)
            );
            assert!((dram.bank as u32) < cfg.banks_per_channel());
            assert_eq!(dram.bank_group, dram.bank / (cfg.banks_per_group as u8));
            assert!((dram.col as u32) < (cfg.page_bytes / cfg.sector_bytes));
            bank_hits[dram.channel as usize][dram.bank as usize] += 1;
        }

        for (ch, banks) in bank_hits.iter().enumerate() {
            for (bank, &cnt) in banks.iter().enumerate() {
                assert!(
                    cnt > 0,
                    "{std}: channel {ch} bank {bank} received zero accesses in sweep"
                );
            }
        }
    }

    // 2. Verify DDR5 split BG/bank XOR distributes 8 sequential rows across all 8 BGs
    //    and 32 sequential rows across all 32 banks.
    let ddr5 = AddressMapConfig::ddr5_default();
    let row_lo = ddr5.offset_bits() + ddr5.col_bits() + ddr5.bank_bits_per_sid();
    let mut ddr5_bg_mask = 0u32;
    let mut ddr5_bank_mask = 0u32;
    for r in 0..32u64 {
        let d = ddr5.decode_channel_address(0, 0, r << row_lo);
        if r < 8 {
            ddr5_bg_mask |= 1u32 << d.bank_group;
        }
        ddr5_bank_mask |= 1u32 << d.bank;
    }
    assert_eq!(
        ddr5_bg_mask, 0xFF,
        "DDR5 8 sequential rows must visit all 8 bank groups"
    );
    assert_eq!(
        ddr5_bank_mask,
        u32::MAX,
        "DDR5 32 sequential rows must visit all 32 banks"
    );

    // 3. Exact 2 MB page balance (16,384 x 128 B lines) across 8/16/32/64 slice & channel presets.
    let base_pa = 0x1000_0000u64;
    let lines_per_2mb = (2 * 1024 * 1024) / DEFAULT_LINE_BYTES;
    for std in [DramStandard::Hbm3e, DramStandard::Hbm4, DramStandard::Gddr7] {
        let cfg = AddressMapConfig::for_standard(std);
        let mut slice_counts = vec![0u32; cfg.l2_slices as usize];
        let mut chan_counts = vec![0u32; cfg.total_channels() as usize];
        for line in 0..lines_per_2mb {
            let d = cfg.decode(base_pa + line * DEFAULT_LINE_BYTES);
            slice_counts[d.slice as usize] += 1;
            chan_counts[d.channel as usize] += 1;
        }
        let expected_slice = (lines_per_2mb as u32) / cfg.l2_slices;
        let expected_chan = (lines_per_2mb as u32) / cfg.total_channels();
        for (s, &cnt) in slice_counts.iter().enumerate() {
            assert_eq!(
                cnt, expected_slice,
                "{std} slice {s} got {cnt} lines in 2 MB, expected {expected_slice}"
            );
        }
        for (c, &cnt) in chan_counts.iter().enumerate() {
            assert_eq!(
                cnt, expected_chan,
                "{std} channel {c} got {cnt} lines in 2 MB, expected {expected_chan}"
            );
        }
    }

    // 4. Verify 48-slice, 64-slice, and 96-slice L2 hash balance on a 2 MB page.
    let mut blocks_48 = [0u32; 48];
    for block in 0..8192u64 {
        let slice = l2_slice_of(block << 8, 48, DEFAULT_LINE_BYTES) as usize;
        blocks_48[slice] += 1;
    }
    for (s, &cnt) in blocks_48.iter().enumerate() {
        assert!(
            (168..=172).contains(&cnt),
            "48-slice hash imbalance at slice {s}: got {cnt}, expected 168..=172"
        );
    }

    let mut lines_64 = [0u32; 64];
    let mut lines_96 = [0u32; 96];
    for line in 0..lines_per_2mb {
        let addr = line * DEFAULT_LINE_BYTES;
        lines_64[l2_slice_of(addr, 64, DEFAULT_LINE_BYTES) as usize] += 1;
        lines_96[l2_slice_of(addr, 96, DEFAULT_LINE_BYTES) as usize] += 1;
    }
    for (s, &cnt) in lines_64.iter().enumerate() {
        assert_eq!(cnt, 256, "64-slice hash imbalance at slice {s}: got {cnt}");
    }
    for (s, &cnt) in lines_96.iter().enumerate() {
        assert!(
            (168..=172).contains(&cnt),
            "96-slice hash imbalance at slice {s}: got {cnt}, expected 168..=172"
        );
    }

    println!(
        "[E2E-1 addr-hash] PASS (standards={} exact_2MB_slices=8/16/64 balanced_npot_slices=48/96)",
        DramStandard::ALL.len()
    );
}

fn run_read_workload(
    standard: DramStandard,
    fidelity: MemoryFidelity,
    addrs: &[u64],
    req_bytes: u32,
) -> (f64, f64, f64) {
    let mut sys = MemorySystem::for_standard(standard, fidelity);
    let mut pending_idx = 0usize;
    let mut completed = 0usize;
    let mut last_complete_ps = 0u64;
    let mut total_e2e_latency_ps = 0u128;

    // All requests in the burst arrive at t = 0; any backpressure stall before channel
    // admission is included in end-to-end completion latency (`complete_ps - 0`).
    while pending_idx < addrs.len() {
        let req = MemRequest {
            tag: pending_idx as u64,
            addr: addrs[pending_idx],
            bytes: req_bytes,
            op: MemOp::Read,
            submit_ps: sys.now_ps(),
        };
        match sys.submit(req) {
            Ok(()) => pending_idx += 1,
            Err(SubmitError::QueueFull) => {
                let next_ps = sys
                    .next_command_ps()
                    .expect("queue full must have pending events");
                sys.step_to(next_ps);
                for c in sys.drain_completions() {
                    assert!(c.complete_ps >= last_complete_ps);
                    last_complete_ps = c.complete_ps;
                    total_e2e_latency_ps += c.complete_ps as u128;
                    completed += 1;
                }
            }
            Err(e) => panic!("unexpected submit error on {standard}: {e}"),
        }
    }

    while let Some(next_ps) = sys.next_command_ps() {
        sys.step_to(next_ps);
        for c in sys.drain_completions() {
            assert!(c.complete_ps >= last_complete_ps);
            last_complete_ps = c.complete_ps;
            total_e2e_latency_ps += c.complete_ps as u128;
            completed += 1;
        }
    }

    assert_eq!(completed, addrs.len());
    let stats = sys.stats();
    assert_eq!(stats.completed_reads, addrs.len() as u64);
    assert_eq!(
        stats.served_read_bytes,
        (addrs.len() as u64) * (req_bytes as u64)
    );
    let avg_e2e_ps = total_e2e_latency_ps as f64 / addrs.len() as f64;
    (avg_e2e_ps, stats.row_hit_rate(), stats.row_conflict_rate())
}

fn build_workloads_for_standard(standard: DramStandard) -> (Vec<u64>, Vec<u64>, Vec<u64>, u32) {
    let cfg = AddressMapConfig::for_standard(standard);
    let sector = cfg.sector_bytes;
    let step = sector as u64;

    // (A) Streaming read: interleave round-robin across up to 8 distinct bank groups on channel 0,
    //     hitting consecutive columns in the same open row within each bank group (128 sectors total).
    let target_bgs = cfg.bank_groups_per_channel().min(8) as usize;
    let sectors_per_bg = 128 / target_bgs;
    let mut bg_rows: Vec<(u8, u8, u32, Vec<u64>)> = Vec::new();
    let mut pa = 0x0010_0000u64;
    while bg_rows.len() < target_bgs || bg_rows.iter().any(|e| e.3.len() < sectors_per_bg) {
        let d = cfg.decode(pa);
        if d.channel == 0 {
            if let Some(slot) = bg_rows.iter_mut().find(|e| e.0 == d.bank_group) {
                if slot.1 == d.bank && slot.2 == d.row && slot.3.len() < sectors_per_bg {
                    slot.3.push(pa);
                }
            } else if bg_rows.len() < target_bgs {
                bg_rows.push((d.bank_group, d.bank, d.row, vec![pa]));
            }
        }
        pa += step;
    }
    let mut streaming_addrs = Vec::with_capacity(128);
    for s_idx in 0..sectors_per_bg {
        for slot in &bg_rows {
            streaming_addrs.push(slot.3[s_idx]);
        }
    }

    // (B) Random / multi-bank row-thrashing read: 16 distinct banks on channel 0 x 8 distinct rows.
    let target_banks = cfg.banks_per_channel().min(16) as usize;
    let rounds = 128 / target_banks;
    let mut bank_rows: Vec<Vec<(u32, u64)>> = vec![Vec::new(); target_banks];
    let mut pa_rand = 0x0100_0000u64;
    let page_step = (cfg.page_bytes as u64).max(cfg.line_bytes);
    while bank_rows.iter().any(|v| v.len() < rounds) {
        let d = cfg.decode(pa_rand);
        if d.channel == 0 && (d.bank as usize) < target_banks {
            let slot = &mut bank_rows[d.bank as usize];
            if slot.len() < rounds && !slot.iter().any(|&(r, _)| r == d.row) {
                slot.push((d.row, pa_rand));
            }
        }
        pa_rand += page_step;
    }
    let mut random_addrs = Vec::with_capacity(128);
    for round in 0..rounds {
        for slot in &bank_rows {
            random_addrs.push(slot[round].1);
        }
    }

    // (C) Bank conflict: 128 strictly distinct rows all landing on (channel=0, bank=0).
    let mut conflict_addrs = Vec::with_capacity(128);
    let mut seen_rows = Vec::with_capacity(128);
    let mut pa_conf = 0x0400_0000u64;
    while conflict_addrs.len() < 128 {
        let d = cfg.decode(pa_conf);
        if d.channel == 0 && d.bank == 0 && !seen_rows.contains(&d.row) {
            seen_rows.push(d.row);
            conflict_addrs.push(pa_conf);
        }
        pa_conf += page_step;
    }

    (streaming_addrs, random_addrs, conflict_addrs, sector)
}

fn e2e_2_fidelity_monotonicity_and_ranking() {
    let fidelities = [
        MemoryFidelity::Ideal,
        MemoryFidelity::Bandwidth,
        MemoryFidelity::BankLevel,
        MemoryFidelity::CommandLevel,
    ];

    let mut hbm3e_summary = String::new();

    for std in DramStandard::ALL {
        let (streaming_addrs, random_addrs, conflict_addrs, sector_bytes) =
            build_workloads_for_standard(std);
        let mut stream_lat = [0.0f64; 4];
        let mut rand_lat = [0.0f64; 4];
        let mut conf_lat = [0.0f64; 4];

        for (i, &fid) in fidelities.iter().enumerate() {
            let (sl, s_hit, _) = run_read_workload(std, fid, &streaming_addrs, sector_bytes);
            let (rl, _, _) = run_read_workload(std, fid, &random_addrs, sector_bytes);
            let (cl, _, c_conf) = run_read_workload(std, fid, &conflict_addrs, sector_bytes);
            stream_lat[i] = sl;
            rand_lat[i] = rl;
            conf_lat[i] = cl;

            if matches!(fid, MemoryFidelity::BankLevel | MemoryFidelity::CommandLevel) {
                assert!(
                    s_hit > 0.85,
                    "{std} {fid:?} streaming row hit rate too low: {s_hit:.3}"
                );
                assert!(
                    c_conf > 0.95,
                    "{std} {fid:?} bank conflict rate too low: {c_conf:.3}"
                );
            }
        }

        // 1. Latency monotonicity across fidelities: Ideal < Bandwidth < BankLevel <= CommandLevel.
        for (wname, arr) in [
            ("streaming", stream_lat),
            ("random", rand_lat),
            ("bank_conflict", conf_lat),
        ] {
            assert!(
                arr[0] < arr[1],
                "{std} {wname}: Ideal ({:.1}) must be < Bandwidth ({:.1})",
                arr[0],
                arr[1]
            );
            assert!(
                arr[1] < arr[2],
                "{std} {wname}: Bandwidth ({:.1}) must be < BankLevel ({:.1})",
                arr[1],
                arr[2]
            );
            assert!(
                arr[2] <= arr[3],
                "{std} {wname}: BankLevel ({:.1}) must be <= CommandLevel ({:.1})",
                arr[2],
                arr[3]
            );
        }

        // 2. Architectural ranking consistency: Streaming < Random < BankConflict.
        assert!(
            stream_lat[2] < rand_lat[2] && rand_lat[2] < conf_lat[2],
            "{std} BankLevel ranking violated: stream={:.1} rand={:.1} conf={:.1}",
            stream_lat[2],
            rand_lat[2],
            conf_lat[2]
        );
        assert!(
            stream_lat[3] < rand_lat[3] && rand_lat[3] < conf_lat[3],
            "{std} CommandLevel ranking violated: stream={:.1} rand={:.1} conf={:.1}",
            stream_lat[3],
            rand_lat[3],
            conf_lat[3]
        );

        if std == DramStandard::Hbm3e {
            hbm3e_summary = format!(
                "HBM3E stream={:.0}/{:.0}/{:.0}/{:.0}ps rand={:.0}ps conflict={:.0}ps",
                stream_lat[0],
                stream_lat[1],
                stream_lat[2],
                stream_lat[3],
                rand_lat[3],
                conf_lat[3]
            );
        }
    }

    println!(
        "[E2E-2 four-fidelity] PASS (standards={} {hbm3e_summary})",
        DramStandard::ALL.len()
    );
}

fn e2e_3_write_drain_refresh_modes_and_trrd() {
    // Part A: Submit 10 writes (below high watermark 96) with empty read queue.
    let mut sys = MemorySystem::hbm3e_default(MemoryFidelity::CommandLevel);
    assert_eq!(sys.config().channel.write_high_watermark(), 96);

    for i in 0..10u64 {
        sys.submit(MemRequest {
            tag: 1000 + i,
            addr: 0x0800_0000 + i * 32,
            bytes: 32,
            op: MemOp::Write,
            submit_ps: i * 1_000,
        })
        .expect("below-watermark write submit must succeed");
    }

    let mut drained: Vec<MemCompletion> = Vec::new();
    while let Some(next_ps) = sys.next_command_ps() {
        sys.step_to(next_ps);
        drained.extend(sys.drain_completions());
    }
    assert_eq!(drained.len(), 10);
    let stats_a = sys.stats();
    assert_eq!(stats_a.completed_writes, 10);
    assert_eq!(stats_a.served_write_bytes, 320);
    assert_eq!(stats_a.wr_commands, 10);
    assert_eq!(sys.in_flight_count(), 0);

    // Part B: Mixed reads + below-watermark writes with explicit `drain_writes()`.
    let t0 = sys.now_ps() + 2_000;
    for i in 0..4u64 {
        sys.submit(MemRequest {
            tag: 2000 + i,
            addr: 0x0900_0000 + i * 128,
            bytes: 32,
            op: MemOp::Read,
            submit_ps: t0,
        })
        .expect("read submit must succeed");
    }
    for i in 0..6u64 {
        sys.submit(MemRequest {
            tag: 3000 + i,
            addr: 0x0901_0000 + i * 32,
            bytes: 32,
            op: MemOp::Write,
            submit_ps: t0,
        })
        .expect("write submit must succeed");
    }
    sys.drain_writes();
    sys.run_to_idle();
    assert_eq!(sys.drain_completions().len(), 10);
    let stats_b = sys.stats();
    assert_eq!(stats_b.completed_reads, 4);
    assert_eq!(stats_b.completed_writes, 16);

    // Part C: Verify all 3 RefreshModes (PerBank, SameBank, AllBank) under active + idle stepping.
    sys.step_to(25_000_000);
    let pb_stats = sys.stats();
    assert!(
        pb_stats.refpb_commands > 0 && pb_stats.refab_commands == 0,
        "PerBank mode must issue REFpb without REFab"
    );

    let mut sb_sys = MemorySystem::for_standard(DramStandard::Ddr5, MemoryFidelity::CommandLevel);
    assert_eq!(sb_sys.config().timing.refresh_mode, RefreshMode::SameBank);
    for i in 0..16u64 {
        sb_sys
            .submit(MemRequest {
                tag: i,
                addr: 0x1000_0000 + i * 128,
                bytes: 64,
                op: MemOp::Read,
                submit_ps: i * 300_000,
            })
            .expect("DDR5 SameBank submit ok");
    }
    sb_sys.run_to_idle();
    sb_sys.step_to(25_000_000);
    let sb_stats = sb_sys.stats();
    assert!(
        sb_stats.refpb_commands > 0 && sb_stats.refab_commands == 0,
        "SameBank mode must record REFsb in refpb_commands without REFab"
    );

    let mut ab_cfg =
        MemorySystemConfig::for_standard(DramStandard::Ddr5, MemoryFidelity::CommandLevel);
    ab_cfg.timing.refresh_mode = RefreshMode::AllBank;
    let mut ab_sys = MemorySystem::new(ab_cfg).expect("AllBank DDR5 config valid");
    for i in 0..16u64 {
        ab_sys
            .submit(MemRequest {
                tag: i,
                addr: 0x1000_0000 + i * 128,
                bytes: 64,
                op: MemOp::Read,
                submit_ps: i * 300_000,
            })
            .expect("AllBank submit ok");
    }
    ab_sys.run_to_idle();
    ab_sys.step_to(25_000_000);
    let ab_stats = ab_sys.stats();
    assert!(
        ab_stats.refab_commands > 0 && ab_stats.refpb_commands == 0,
        "AllBank mode must issue REFab without REFpb"
    );
    assert!(
        ab_stats.refresh_pre_commands > 0,
        "AllBank refresh must precharge open banks via PREab before REFab"
    );
    assert!(
        ab_stats.total_commands()
            >= ab_stats.refab_commands + ab_stats.act_commands + ab_stats.rd_commands
    );

    // Part D: Verify tRRD_L > tRRD_S (same-bank-group ACT spacing > cross-bank-group ACT spacing).
    // Equalize tCCD_L = tCCD_S so completion delta isolates 3 * (nrrd_l_ck - nrrd_ck) * tck_ps.
    let mut trrd_cfg =
        MemorySystemConfig::for_standard(DramStandard::Ddr5, MemoryFidelity::CommandLevel);
    trrd_cfg.timing.nccd_l_ck = trrd_cfg.timing.nccd_s_ck;
    assert!(trrd_cfg.timing.nrrd_l_ck > trrd_cfg.timing.nrrd_ck);

    let mut cross_bg_addrs = Vec::new();
    let mut cross_bg_mask = 0u32;
    let mut same_bg_addrs = Vec::new();
    let mut same_bg_bank_mask = 0u32;
    let mut probe_pa = 0x3000_0000u64;
    while cross_bg_addrs.len() < 4 || same_bg_addrs.len() < 4 {
        let d = trrd_cfg.addr_map.decode(probe_pa);
        if d.channel == 0 {
            if cross_bg_addrs.len() < 4 && (cross_bg_mask & (1u32 << d.bank_group)) == 0 {
                cross_bg_mask |= 1u32 << d.bank_group;
                cross_bg_addrs.push(probe_pa);
            }
            if same_bg_addrs.len() < 4
                && d.bank_group == 0
                && (same_bg_bank_mask & (1u32 << d.bank)) == 0
            {
                same_bg_bank_mask |= 1u32 << d.bank;
                same_bg_addrs.push(probe_pa);
            }
        }
        probe_pa += 8192;
    }

    let mut sys_cross = MemorySystem::new(trrd_cfg).unwrap();
    let mut sys_same = MemorySystem::new(trrd_cfg).unwrap();
    for i in 0..4 {
        sys_cross
            .submit(MemRequest {
                tag: i as u64,
                addr: cross_bg_addrs[i],
                bytes: 64,
                op: MemOp::Read,
                submit_ps: 0,
            })
            .unwrap();
        sys_same
            .submit(MemRequest {
                tag: i as u64,
                addr: same_bg_addrs[i],
                bytes: 64,
                op: MemOp::Read,
                submit_ps: 0,
            })
            .unwrap();
    }
    sys_cross.run_to_idle();
    sys_same.run_to_idle();
    let cross_max_ps = sys_cross
        .drain_completions()
        .iter()
        .map(|c| c.complete_ps)
        .max()
        .unwrap();
    let same_max_ps = sys_same
        .drain_completions()
        .iter()
        .map(|c| c.complete_ps)
        .max()
        .unwrap();
    let expected_delta_ps =
        3 * ((trrd_cfg.timing.nrrd_l_ck - trrd_cfg.timing.nrrd_ck) as u64) * trrd_cfg.timing.tck_ps;
    assert_eq!(
        same_max_ps - cross_max_ps,
        expected_delta_ps,
        "same-BG 4-ACT burst must trail cross-BG burst by 3*(tRRD_L - tRRD_S)"
    );

    println!(
        "[E2E-3 drain+refresh+tRRD] PASS (refpb={} refsb={} refab={} tRRD_L_delta={}ps)",
        pb_stats.refpb_commands,
        sb_stats.refpb_commands,
        ab_stats.refab_commands,
        same_max_ps - cross_max_ps
    );
}

fn e2e_4_ten_thousand_mixed_and_remote_ingress() {
    const TOTAL_REQS: usize = 10_000;
    let mut sys = MemorySystem::hbm3e_default(MemoryFidelity::CommandLevel);
    let mut rng = XorShift64::new(0xC0FF_EE00_CAFE_BABEu64);

    let mut submitted_at = vec![0u64; TOTAL_REQS];
    let mut completed = vec![false; TOTAL_REQS];
    let mut completed_count = 0usize;
    let mut last_complete_ps = 0u64;
    let mut expected_read_bytes = 0u64;
    let mut expected_write_bytes = 0u64;

    let mut next_submit_ps = 0u64;
    for tag in 0..TOTAL_REQS {
        let r = rng.next();
        let op = match r % 20 {
            0..=12 => MemOp::Read,
            13..=18 => MemOp::Write,
            _ => MemOp::Atomic,
        };
        let bytes = match (r >> 8) % 3 {
            0 => 32u32,
            1 => 64u32,
            _ => 128u32,
        };
        let addr = ((r >> 16) & 0x001F_FFFF) * 32;

        loop {
            let submit_ps = next_submit_ps.max(sys.now_ps());
            let req = MemRequest {
                tag: tag as u64,
                addr,
                bytes,
                op,
                submit_ps,
            };
            match sys.submit(req) {
                Ok(()) => {
                    submitted_at[tag] = submit_ps;
                    match op {
                        MemOp::Read | MemOp::Atomic => expected_read_bytes += bytes as u64,
                        MemOp::Write => expected_write_bytes += bytes as u64,
                    }
                    next_submit_ps = submit_ps + 120;
                    break;
                }
                Err(SubmitError::QueueFull) => {
                    let step_ps = sys
                        .next_command_ps()
                        .expect("QueueFull requires an active pending event");
                    sys.step_to(step_ps);
                    for c in sys.drain_completions() {
                        assert!(c.complete_ps >= last_complete_ps);
                        last_complete_ps = c.complete_ps;
                        let idx = c.tag as usize;
                        assert!(!completed[idx], "duplicate tag {idx}");
                        assert!(c.complete_ps >= submitted_at[idx], "causal violation");
                        completed[idx] = true;
                        completed_count += 1;
                    }
                }
                Err(e) => panic!("unexpected submit error at tag {tag}: {e}"),
            }
        }

        if (tag & 63) == 63 {
            for c in sys.drain_completions() {
                assert!(c.complete_ps >= last_complete_ps);
                last_complete_ps = c.complete_ps;
                let idx = c.tag as usize;
                assert!(!completed[idx], "duplicate tag {idx}");
                assert!(c.complete_ps >= submitted_at[idx], "causal violation");
                completed[idx] = true;
                completed_count += 1;
            }
        }
    }

    while let Some(next_ps) = sys.next_command_ps() {
        sys.step_to(next_ps);
        for c in sys.drain_completions() {
            assert!(c.complete_ps >= last_complete_ps);
            last_complete_ps = c.complete_ps;
            let idx = c.tag as usize;
            assert!(!completed[idx], "duplicate tag {idx}");
            assert!(c.complete_ps >= submitted_at[idx], "causal violation");
            completed[idx] = true;
            completed_count += 1;
        }
    }
    for c in sys.drain_completions() {
        assert!(c.complete_ps >= last_complete_ps);
        last_complete_ps = c.complete_ps;
        let idx = c.tag as usize;
        assert!(!completed[idx], "duplicate tag {idx}");
        assert!(c.complete_ps >= submitted_at[idx], "causal violation");
        completed[idx] = true;
        completed_count += 1;
    }

    assert_eq!(completed_count, TOTAL_REQS, "must complete 100% of tags");
    assert_eq!(sys.in_flight_count(), 0);

    let stats = sys.stats();
    assert_eq!(
        stats.completed_reads + stats.completed_writes + stats.completed_atomics,
        TOTAL_REQS as u64
    );
    assert_eq!(stats.served_read_bytes, expected_read_bytes);
    assert_eq!(stats.served_write_bytes, expected_write_bytes);
    assert!(stats.act_commands > 0 && stats.rd_commands > 0 && stats.wr_commands > 0);
    assert!(
        stats.refpb_commands > 0,
        "refresh commands must fire during 10k run"
    );

    // A bypassed ingress inherits channel backpressure. Rejecting a request
    // must not count its data; retry it after the first completion.
    let mut bypass = MemorySystemConfig::hbm3e_default(MemoryFidelity::CommandLevel);
    bypass.channel.read_queue_depth = 1;
    bypass.remote_ingress.enabled = false;
    bypass.remote_ingress.base_latency_ps = 0;
    let mut sys = MemorySystem::new(bypass).unwrap();
    let read = MemRequest {
        tag: 0,
        addr: 0x30000,
        bytes: 32,
        op: MemOp::Read,
        submit_ps: 0,
    };
    sys.submit_remote(read).unwrap();
    for tag in 1..8 {
        assert_eq!(
            sys.submit_remote(MemRequest { tag, ..read }),
            Err(SubmitError::QueueFull)
        );
    }
    sys.run_to_idle();
    assert_eq!(sys.drain_completions().len(), 1);
    let ingress = sys.stats().remote_ingress;
    assert_eq!(
        (
            ingress.accepted_requests,
            ingress.refused_requests,
            ingress.total_bytes
        ),
        (1, 7, 32)
    );
    sys.submit_remote(MemRequest {
        tag: 1,
        submit_ps: sys.now_ps(),
        ..read
    })
    .unwrap();
    sys.run_to_idle();
    assert_eq!(sys.drain_completions()[0].tag, 1);
    assert_eq!(sys.stats().remote_ingress.total_bytes, 64);

    // Even without bandwidth serialization, a delayed request occupies a queue slot.
    bypass.remote_ingress.base_latency_ps = 50_000;
    bypass.remote_ingress.queue_depth = 1;
    let mut delayed = MemorySystem::new(bypass).unwrap();
    delayed.submit_remote(read).unwrap();
    assert_eq!(
        delayed.submit_remote(read),
        Err(SubmitError::RemoteIngressFull)
    );
    delayed.run_to_idle();
    assert_eq!(delayed.drain_completions().len(), 1);

    // Remote fabric ingress contention check.
    let mut cfg_local = MemorySystemConfig::hbm3e_default(MemoryFidelity::CommandLevel);
    cfg_local.remote_ingress = RemoteIngressConfig {
        enabled: false,
        bytes_per_second: 100_000_000_000,
        base_latency_ps: 0,
        queue_depth: 256,
    };
    let mut cfg_remote = cfg_local;
    cfg_remote.remote_ingress.enabled = true;
    cfg_remote.remote_ingress.base_latency_ps = 50_000;

    let mut local_sys = MemorySystem::new(cfg_local).expect("local cfg valid");
    let mut remote_sys = MemorySystem::new(cfg_remote).expect("remote cfg valid");
    for i in 0..64u64 {
        let req = MemRequest {
            tag: i,
            addr: 0x0500_0000 + i * 128,
            bytes: 128,
            op: MemOp::Read,
            submit_ps: 0,
        };
        local_sys.submit(req).expect("local submit ok");
        remote_sys.submit_remote(req).expect("remote submit ok");
    }
    local_sys.run_to_idle();
    remote_sys.run_to_idle();
    assert_eq!(local_sys.drain_completions().len(), 64);
    assert_eq!(remote_sys.drain_completions().len(), 64);

    let ls = local_sys.stats();
    let rs = remote_sys.stats();
    assert_eq!(rs.remote_ingress.accepted_requests, 64);
    assert_eq!(rs.remote_ingress.total_bytes, 64 * 128);
    assert!(rs.remote_ingress.total_queue_wait_ps > 0);
    assert!(
        rs.avg_read_latency_ps() > ls.avg_read_latency_ps(),
        "remote ingress must add latency over local access"
    );

    println!(
        "[E2E-4 10k-mixed+remote] PASS (completed=10000 rd_bytes={} wr_bytes={} cmds={} refpb={} remote_wait_avg={:.0}ps)",
        stats.served_read_bytes,
        stats.served_write_bytes,
        stats.total_commands(),
        stats.refpb_commands,
        rs.remote_ingress.avg_queue_wait_ps()
    );
}

fn e2e_5_host_links_bandwidth_and_flush() {
    let ps_1700 = cycles_to_ps(1700, DEFAULT_GPU_CLOCK_MHZ);
    assert_eq!(
        ps_1700, 1_000_000,
        "1700 cycles at 1700 MHz must equal 1 us"
    );
    assert_eq!(ps_to_cycles_ceil(ps_1700, DEFAULT_GPU_CLOCK_MHZ), 1700);

    let mut write_spans = Vec::with_capacity(HostLinkProtocol::ALL.len());
    let mut flush_dones = Vec::with_capacity(HostLinkProtocol::ALL.len());
    let mut read_spans = Vec::with_capacity(HostLinkProtocol::ALL.len());

    for proto in HostLinkProtocol::ALL {
        assert_eq!(HostLinkProtocol::parse(proto.slug()), Some(proto));
        assert_eq!(HostLinkProtocol::parse(proto.name()), Some(proto));

        let cfg = PcieLinkConfig::for_protocol(proto);
        assert_eq!(cfg.clock_mhz, DEFAULT_GPU_CLOCK_MHZ);
        assert!(cfg.effective_bytes_per_second() > 0);

        // 1. 64 x 256 B posted writes + system-scope Flush ordering barrier.
        let mut link = PcieLink::for_protocol(proto);
        let start_cycle = 1000u64;
        let mut prev_write_done = start_cycle;
        for _ in 0..64 {
            let done = link.submit_write_cycle(start_cycle, 256);
            assert!(
                done > prev_write_done,
                "{proto}: concurrent posted writes must serialize monotonically"
            );
            prev_write_done = done;
        }
        let flush_done = link.submit_flush_cycle(start_cycle);
        assert!(
            flush_done >= prev_write_done + cfg.flush_latency_cycles as u64,
            "{proto}: flush ({flush_done}) must wait behind all prior posted writes ({prev_write_done})"
        );
        write_spans.push(prev_write_done - start_cycle);
        flush_dones.push(flush_done - start_cycle);

        // 2. 32 x 4 KB inbound host reads.
        let mut rd_link = PcieLink::for_protocol(proto);
        let mut prev_rd_done = 0u64;
        for i in 0..32u64 {
            let done = rd_link.submit_read_cycle(start_cycle, 4096);
            if i == 0 {
                assert!(done >= start_cycle + cfg.read_latency_cycles as u64);
            } else {
                assert!(
                    done > prev_rd_done,
                    "{proto}: concurrent 4 KB reads must serialize on inbound link"
                );
            }
            prev_rd_done = done;
        }
        read_spans.push(prev_rd_done - start_cycle);

        // 3. Asynchronous event-driven completion ordering.
        let mut async_link = PcieLink::for_protocol(proto);
        let t0_ps = cycles_to_ps(500, cfg.clock_mhz);
        for i in 0..16u64 {
            async_link.submit(PcieRequest {
                tag: i,
                op: PcieOp::Write,
                bytes: 512,
                submit_ps: t0_ps,
            });
        }
        async_link.submit(PcieRequest {
            tag: 100,
            op: PcieOp::Flush,
            bytes: 0,
            submit_ps: t0_ps,
        });
        for i in 0..8u64 {
            async_link.submit(PcieRequest {
                tag: 200 + i,
                op: PcieOp::Read,
                bytes: 1024,
                submit_ps: t0_ps,
            });
        }

        let mut last_ps = 0u64;
        let mut max_write_ps = 0u64;
        let mut flush_ps = 0u64;
        let mut count = 0usize;
        while let Some(next_ps) = async_link.next_event_ps() {
            async_link.step_to(next_ps);
            for c in async_link.drain_completions() {
                assert!(c.complete_ps >= last_ps);
                last_ps = c.complete_ps;
                if c.tag < 16 {
                    max_write_ps = max_write_ps.max(c.complete_ps);
                } else if c.tag == 100 {
                    flush_ps = c.complete_ps;
                }
                count += 1;
            }
        }
        assert_eq!(count, 25);
        assert!(
            flush_ps > max_write_ps,
            "{proto}: async flush ({flush_ps}ps) must complete after all prior writes ({max_write_ps}ps)"
        );
    }

    // Verify strict monotonic bandwidth & latency scaling across:
    // PCIe 4.0 > PCIe 5.0 > PCIe 6.0 Flit > CXL 3.0 .mem > Coherent C2C.
    for i in 0..(HostLinkProtocol::ALL.len() - 1) {
        let slower = HostLinkProtocol::ALL[i];
        let faster = HostLinkProtocol::ALL[i + 1];
        assert!(
            write_spans[i] > write_spans[i + 1],
            "write serialization span must shrink from {slower} ({}) to {faster} ({})",
            write_spans[i],
            write_spans[i + 1]
        );
        assert!(
            flush_dones[i] > flush_dones[i + 1],
            "write+flush completion must shrink from {slower} ({}) to {faster} ({})",
            flush_dones[i],
            flush_dones[i + 1]
        );
        assert!(
            read_spans[i] > read_spans[i + 1],
            "32x4KB read span must shrink from {slower} ({}) to {faster} ({})",
            read_spans[i],
            read_spans[i + 1]
        );
    }

    println!(
        "[E2E-5 host-links] PASS (protocols=5 wr+flush_cyc={:?} rd_32x4K_cyc={:?})",
        flush_dones, read_spans
    );
}

fn main() {
    e2e_1_address_decode_and_hash_balance();
    e2e_2_fidelity_monotonicity_and_ranking();
    e2e_3_write_drain_refresh_modes_and_trrd();
    e2e_4_ten_thousand_mixed_and_remote_ingress();
    e2e_5_host_links_bandwidth_and_flush();
    println!("mem-e2e: ALL 5 E2E SUITES PASSED");
}
