//! Command-line tool for `curryGPU/memory`:
//! - `mem-cli protocols`
//! - `mem-cli compare`
//! - `mem-cli decode <addr> [--standard <slug>] [--slices <n>]`
//! - `mem-cli trace <file.csv> [--standard <slug>] [--fidelity <ideal|bandwidth|bank|command>]`

use std::env;
use std::fs;
use std::process;

use mem_addr::{AddressMapConfig, DramStandard};
use mem_model::{
    DramTimingConfig, MemOp, MemRequest, MemoryFidelity, MemorySystem, SubmitError,
};
use mem_pcie::{cycles_to_ps, HostLinkProtocol, PcieLink, PcieLinkConfig};

fn print_usage() {
    println!(
        "\
curryGPU/memory CLI (v{})

USAGE:
    mem-cli protocols
    mem-cli compare
    mem-cli decode <addr> [--standard <slug>] [--slices <n>]
    mem-cli trace <file.csv> [--standard <slug>] [--fidelity <ideal|bandwidth|bank|command>]

STANDARDS:
    hbm2, hbm2e, hbm3, hbm3e, hbm4, gddr6, gddr7, ddr5, lpddr5, lpddr5x

FIDELITIES:
    ideal, bandwidth, bank, command",
        env!("CARGO_PKG_VERSION")
    );
}

fn die(msg: &str) -> ! {
    eprintln!("error: {msg}");
    process::exit(1);
}

fn parse_u64(raw: &str) -> Result<u64, String> {
    let cleaned: String = raw.trim().chars().filter(|&c| c != '_').collect();
    if let Some(hex) = cleaned
        .strip_prefix("0x")
        .or_else(|| cleaned.strip_prefix("0X"))
    {
        u64::from_str_radix(hex, 16).map_err(|e| format!("invalid hex integer '{raw}': {e}"))
    } else {
        cleaned
            .parse::<u64>()
            .map_err(|e| format!("invalid integer '{raw}': {e}"))
    }
}

fn parse_standard_or_die(s: &str) -> DramStandard {
    DramStandard::parse(s).unwrap_or_else(|| {
        die(&format!(
            "unknown memory standard '{s}' (expected one of: hbm2, hbm2e, hbm3, hbm3e, hbm4, gddr6, gddr7, ddr5, lpddr5, lpddr5x)"
        ))
    })
}

fn parse_fidelity_or_die(s: &str) -> MemoryFidelity {
    let t = s.trim();
    if t.eq_ignore_ascii_case("ideal") {
        MemoryFidelity::Ideal
    } else if t.eq_ignore_ascii_case("bandwidth") || t.eq_ignore_ascii_case("bw") {
        MemoryFidelity::Bandwidth
    } else if t.eq_ignore_ascii_case("bank")
        || t.eq_ignore_ascii_case("banklevel")
        || t.eq_ignore_ascii_case("bank_level")
        || t.eq_ignore_ascii_case("bank-level")
    {
        MemoryFidelity::BankLevel
    } else if t.eq_ignore_ascii_case("command")
        || t.eq_ignore_ascii_case("cmd")
        || t.eq_ignore_ascii_case("commandlevel")
        || t.eq_ignore_ascii_case("command_level")
        || t.eq_ignore_ascii_case("command-level")
    {
        MemoryFidelity::CommandLevel
    } else {
        die(&format!(
            "unknown fidelity '{s}' (expected: ideal, bandwidth, bank, command)"
        ));
    }
}

fn fidelity_label(fid: MemoryFidelity) -> &'static str {
    match fid {
        MemoryFidelity::Ideal => "Ideal",
        MemoryFidelity::Bandwidth => "Bandwidth",
        MemoryFidelity::BankLevel => "BankLevel",
        MemoryFidelity::CommandLevel => "CommandLevel",
    }
}

fn cmd_protocols() {
    println!("=== JEDEC DRAM / HBM / GDDR / LPDDR Memory Standards (10 Presets) ===");
    println!(
        "+---------+--------------+-----------+---------+----+-----------+----------+---------+--------+----------+---------+-----------+"
    );
    println!(
        "| {:<7} | {:<12} | {:<9} | {:>7} | {:>2} | {:<9} | {:>8} | {:>7} | {:>6} | {:<8} | {:<7} | {:>9} |",
        "Slug",
        "Standard",
        "JEDEC",
        "tCK(ps)",
        "Ch",
        "BGxBkxSID",
        "Banks/Ch",
        "Page(B)",
        "Sec(B)",
        "CA Bus",
        "Refresh",
        "Peak GB/s"
    );
    println!(
        "+---------+--------------+-----------+---------+----+-----------+----------+---------+--------+----------+---------+-----------+"
    );
    for std in DramStandard::ALL {
        let addr = AddressMapConfig::for_standard(std);
        let tim = DramTimingConfig::for_standard(std);
        let burst_ps = (tim.burst_ck as f64) * (tim.tck_ps as f64);
        let peak_gbps =
            (addr.total_channels() as f64) * (addr.sector_bytes as f64) * 1000.0 / burst_ps;
        let geom = format!(
            "{}x{}x{}",
            addr.bank_groups, addr.banks_per_group, addr.stack_ids
        );
        let ca_bus = if std.has_separate_row_col_ca() {
            "Row+Col"
        } else {
            "Shared"
        };
        println!(
            "| {:<7} | {:<12} | {:<9} | {:>7} | {:>2} | {:<9} | {:>8} | {:>7} | {:>6} | {:<8} | {:<7} | {:>9.1} |",
            std.slug(),
            std.name(),
            std.jedec_spec(),
            tim.tck_ps,
            addr.total_channels(),
            geom,
            addr.banks_per_channel(),
            addr.page_bytes,
            addr.sector_bytes,
            ca_bus,
            tim.refresh_mode.name(),
            peak_gbps
        );
    }
    println!(
        "+---------+--------------+-----------+---------+----+-----------+----------+---------+--------+----------+---------+-----------+"
    );
    println!();

    println!("=== Host & Memory-Expansion Interconnect Protocols (5 Presets @ 1700 MHz) ===");
    println!(
        "+--------------+--------------------+---------+-----------+----------+--------------+--------------+--------------+"
    );
    println!(
        "| {:<12} | {:<18} | {:>7} | {:>9} | {:>8} | {:>12} | {:>12} | {:>12} |",
        "Slug",
        "Protocol",
        "B/cycle",
        "Peak GB/s",
        "Frame(B)",
        "Read Lat",
        "Write Lat",
        "Flush Lat"
    );
    println!(
        "+--------------+--------------------+---------+-----------+----------+--------------+--------------+--------------+"
    );
    for proto in HostLinkProtocol::ALL {
        let cfg = PcieLinkConfig::for_protocol(proto);
        let gbps = cfg.effective_bytes_per_second() as f64 / 1e9;
        let rd_ns = cycles_to_ps(cfg.read_latency_cycles as u64, cfg.clock_mhz) as f64 / 1e3;
        let wr_ns = cycles_to_ps(cfg.write_latency_cycles as u64, cfg.clock_mhz) as f64 / 1e3;
        let fl_ns = cycles_to_ps(cfg.flush_latency_cycles as u64, cfg.clock_mhz) as f64 / 1e3;
        let rd_str = format!("{}c/{:.0}ns", cfg.read_latency_cycles, rd_ns);
        let wr_str = format!("{}c/{:.0}ns", cfg.write_latency_cycles, wr_ns);
        let fl_str = format!("{}c/{:.0}ns", cfg.flush_latency_cycles, fl_ns);
        println!(
            "| {:<12} | {:<18} | {:>7} | {:>9.2} | {:>8} | {:>12} | {:>12} | {:>12} |",
            proto.slug(),
            proto.name(),
            cfg.bytes_per_cycle,
            gbps,
            cfg.tlp_framing_bytes,
            rd_str,
            wr_str,
            fl_str
        );
    }
    println!(
        "+--------------+--------------------+---------+-----------+----------+--------------+--------------+--------------+"
    );
}

fn build_channel0_workloads(standard: DramStandard) -> (Vec<u64>, Vec<u64>, Vec<u64>, u32) {
    let cfg = AddressMapConfig::for_standard(standard);
    let sector = cfg.sector_bytes;
    let step = sector as u64;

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
    let mut streaming = Vec::with_capacity(128);
    for s_idx in 0..sectors_per_bg {
        for slot in &bg_rows {
            streaming.push(slot.3[s_idx]);
        }
    }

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
    let mut random = Vec::with_capacity(128);
    for round in 0..rounds {
        for slot in &bank_rows {
            random.push(slot[round].1);
        }
    }

    let mut conflict = Vec::with_capacity(128);
    let mut seen_rows = Vec::with_capacity(128);
    let mut pa_conf = 0x0400_0000u64;
    while conflict.len() < 128 {
        let d = cfg.decode(pa_conf);
        if d.channel == 0 && d.bank == 0 && !seen_rows.contains(&d.row) {
            seen_rows.push(d.row);
            conflict.push(pa_conf);
        }
        pa_conf += page_step;
    }

    (streaming, random, conflict, sector)
}

fn eval_read_burst(
    standard: DramStandard,
    fidelity: MemoryFidelity,
    addrs: &[u64],
    bytes: u32,
) -> (f64, f64, f64) {
    let mut sys = MemorySystem::for_standard(standard, fidelity);
    let mut idx = 0usize;
    let mut total_e2e_ps = 0u128;
    while idx < addrs.len() {
        let req = MemRequest {
            tag: idx as u64,
            addr: addrs[idx],
            bytes,
            op: MemOp::Read,
            submit_ps: sys.now_ps(),
        };
        match sys.submit(req) {
            Ok(()) => idx += 1,
            Err(SubmitError::QueueFull) => {
                let next_ps = sys.next_command_ps().expect("pending event on full queue");
                sys.step_to(next_ps);
                for c in sys.drain_completions() {
                    total_e2e_ps += c.complete_ps as u128;
                }
            }
            Err(e) => die(&format!("benchmark submit error: {e}")),
        }
    }
    sys.run_to_idle();
    for c in sys.drain_completions() {
        total_e2e_ps += c.complete_ps as u128;
    }
    let st = sys.stats();
    let avg_e2e_ns = (total_e2e_ps as f64 / addrs.len() as f64) / 1_000.0;
    (
        avg_e2e_ns,
        st.row_hit_rate() * 100.0,
        st.row_conflict_rate() * 100.0,
    )
}

fn cmd_compare() {
    println!("=== Multi-Fidelity Memory Comparison (128-Sector Single-Channel Burst, Avg Read Latency in ns) ===");
    println!(
        "+--------------+-----------+-----------+-----------+-----------+----------+-----------+-----------+----------+"
    );
    println!(
        "| {:<12} | {:>9} | {:>9} | {:>9} | {:>9} | {:>8} | {:>9} | {:>9} | {:>8} |",
        "Standard",
        "Ideal",
        "Bandwidth",
        "Bank(Str)",
        "Cmd(Str)",
        "Str Hit%",
        "Cmd(Rand)",
        "Cmd(Conf)",
        "Conf %"
    );
    println!(
        "+--------------+-----------+-----------+-----------+-----------+----------+-----------+-----------+----------+"
    );

    for std in DramStandard::ALL {
        let (stream, rand, conf, sector) = build_channel0_workloads(std);
        let (ideal_ns, _, _) = eval_read_burst(std, MemoryFidelity::Ideal, &stream, sector);
        let (bw_ns, _, _) = eval_read_burst(std, MemoryFidelity::Bandwidth, &stream, sector);
        let (bank_s_ns, _, _) = eval_read_burst(std, MemoryFidelity::BankLevel, &stream, sector);
        let (cmd_s_ns, s_hit_pct, _) =
            eval_read_burst(std, MemoryFidelity::CommandLevel, &stream, sector);
        let (cmd_r_ns, _, _) = eval_read_burst(std, MemoryFidelity::CommandLevel, &rand, sector);
        let (cmd_c_ns, _, c_conf_pct) =
            eval_read_burst(std, MemoryFidelity::CommandLevel, &conf, sector);

        println!(
            "| {:<12} | {:>9.1} | {:>9.1} | {:>9.1} | {:>9.1} | {:>7.1}% | {:>9.1} | {:>9.1} | {:>7.1}% |",
            std.name(),
            ideal_ns,
            bw_ns,
            bank_s_ns,
            cmd_s_ns,
            s_hit_pct,
            cmd_r_ns,
            cmd_c_ns,
            c_conf_pct
        );
    }
    println!(
        "+--------------+-----------+-----------+-----------+-----------+----------+-----------+-----------+----------+"
    );
    println!();

    println!(
        "=== Host Link Protocol Comparison (64x256B Posted Writes + Flush Barrier, 32x4KB Reads) ==="
    );
    println!(
        "+--------------------+-----------+--------------+--------------+--------------+--------------+"
    );
    println!(
        "| {:<18} | {:>9} | {:>12} | {:>12} | {:>12} | {:>12} |",
        "Protocol",
        "Peak GB/s",
        "64x256B Wr",
        "Wr + Flush",
        "32x4KB Read",
        "Eff Rd GB/s"
    );
    println!(
        "+--------------------+-----------+--------------+--------------+--------------+--------------+"
    );

    for proto in HostLinkProtocol::ALL {
        let cfg = PcieLinkConfig::for_protocol(proto);
        let peak_gbps = cfg.effective_bytes_per_second() as f64 / 1e9;

        let mut wr_link = PcieLink::for_protocol(proto);
        let mut wr_done = 0u64;
        for _ in 0..64 {
            wr_done = wr_link.submit_write_cycle(0, 256);
        }
        let flush_done = wr_link.submit_flush_cycle(0);

        let mut rd_link = PcieLink::for_protocol(proto);
        let mut rd_done = 0u64;
        for _ in 0..32 {
            rd_done = rd_link.submit_read_cycle(0, 4096);
        }

        let wr_ns = cycles_to_ps(wr_done, cfg.clock_mhz) as f64 / 1e3;
        let fl_ns = cycles_to_ps(flush_done, cfg.clock_mhz) as f64 / 1e3;
        let rd_ps = cycles_to_ps(rd_done, cfg.clock_mhz);
        let rd_ns = rd_ps as f64 / 1e3;
        let eff_rd_gbps = ((32 * 4096) as f64 * 1000.0) / (rd_ps as f64);

        println!(
            "| {:<18} | {:>9.2} | {:>10.1}ns | {:>10.1}ns | {:>10.1}ns | {:>12.2} |",
            proto.name(),
            peak_gbps,
            wr_ns,
            fl_ns,
            rd_ns,
            eff_rd_gbps
        );
    }
    println!(
        "+--------------------+-----------+--------------+--------------+--------------+--------------+"
    );
}

fn cmd_decode(args: &[String]) {
    if args.is_empty() {
        die("usage: mem-cli decode <addr> [--standard <slug>] [--slices <n>]");
    }
    let addr = parse_u64(&args[0]).unwrap_or_else(|e| die(&e));
    let mut standard = DramStandard::Hbm3e;
    let mut slices_override: Option<u32> = None;

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--standard" | "-s" => {
                i += 1;
                if i >= args.len() {
                    die("missing value after --standard");
                }
                standard = parse_standard_or_die(&args[i]);
            }
            "--slices" => {
                i += 1;
                if i >= args.len() {
                    die("missing value after --slices");
                }
                let n = parse_u64(&args[i]).unwrap_or_else(|e| die(&e));
                slices_override = Some(u32::try_from(n).unwrap_or_else(|_| die("slices out of range")));
            }
            other => die(&format!("unknown option '{other}' for decode")),
        }
        i += 1;
    }

    let mut cfg = AddressMapConfig::for_standard(standard);
    if let Some(s) = slices_override {
        cfg.l2_slices = s;
    }
    cfg.validate()
        .unwrap_or_else(|e| die(&format!("invalid address map configuration: {e}")));

    let dram = cfg.decode(addr);
    let local_ch = dram.local_channel(cfg.channels_per_slice as u16);
    let ch_addr = cfg.channel_address(addr);
    let banks_per_sid = cfg.bank_groups * cfg.banks_per_group;
    let sid = (dram.bank as u32) / banks_per_sid;
    let col_byte_offset = (dram.col as u32) * cfg.sector_bytes + ((addr as u32) % cfg.sector_bytes);

    println!("Physical Address : 0x{addr:016x} ({addr})");
    println!(
        "Memory Standard  : {} ({}, slug={})",
        standard.name(),
        standard.jedec_spec(),
        standard.slug()
    );
    println!(
        "Topology         : {} L2 slices x {} ch/slice = {} channels, {} banks/ch ({} BG x {} banks x {} SID)",
        cfg.l2_slices,
        cfg.channels_per_slice,
        cfg.total_channels(),
        cfg.banks_per_channel(),
        cfg.bank_groups,
        cfg.banks_per_group,
        cfg.stack_ids
    );
    println!(
        "Page / Sector    : {} B page, {} B sector, {} B L2 line",
        cfg.page_bytes, cfg.sector_bytes, cfg.line_bytes
    );
    println!("Decoded Coordinates:");
    println!("  l2_slice       : {}", dram.slice);
    println!("  global_channel : {}", dram.channel);
    println!("  local_channel  : {}", local_ch);
    println!("  channel_addr   : 0x{ch_addr:012x}");
    println!("  stack_id (SID) : {}", sid);
    println!("  bank_group     : {}", dram.bank_group);
    println!("  bank           : {}", dram.bank);
    println!("  row            : {} (0x{:x})", dram.row, dram.row);
    println!(
        "  column         : {} (byte_offset_in_page={})",
        dram.col, col_byte_offset
    );
}

#[derive(Clone, Copy)]
struct TraceRow {
    submit_ps: u64,
    op: MemOp,
    addr: u64,
    bytes: u32,
}

fn parse_trace_op(raw: &str) -> Result<MemOp, String> {
    let t = raw.trim();
    if t.eq_ignore_ascii_case("R") || t.eq_ignore_ascii_case("READ") {
        Ok(MemOp::Read)
    } else if t.eq_ignore_ascii_case("W") || t.eq_ignore_ascii_case("WRITE") {
        Ok(MemOp::Write)
    } else if t.eq_ignore_ascii_case("A") || t.eq_ignore_ascii_case("ATOMIC") {
        Ok(MemOp::Atomic)
    } else {
        Err(format!(
            "invalid operation '{raw}' (expected R/READ, W/WRITE, or A/ATOMIC)"
        ))
    }
}

fn load_trace_csv(path: &str) -> Vec<TraceRow> {
    let content = fs::read_to_string(path)
        .unwrap_or_else(|e| die(&format!("failed to read trace file '{path}': {e}")));
    let mut rows = Vec::new();
    let mut saw_data_or_header = false;

    for (line_idx, raw_line) in content.lines().enumerate() {
        let line_no = line_idx + 1;
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if !saw_data_or_header {
            saw_data_or_header = true;
            let first_char = line.chars().next().unwrap_or(' ');
            if !first_char.is_ascii_digit() {
                // Header row (e.g. `submit_ps,op,addr,bytes`).
                continue;
            }
        }
        let parts: Vec<&str> = line.split(',').collect();
        if parts.len() != 4 {
            die(&format!(
                "{path}:{line_no}: expected 4 CSV columns (submit_ps,op,addr,bytes), got {}",
                parts.len()
            ));
        }
        let submit_ps =
            parse_u64(parts[0]).unwrap_or_else(|e| die(&format!("{path}:{line_no}: {e}")));
        let op =
            parse_trace_op(parts[1]).unwrap_or_else(|e| die(&format!("{path}:{line_no}: {e}")));
        let addr = parse_u64(parts[2]).unwrap_or_else(|e| die(&format!("{path}:{line_no}: {e}")));
        let bytes_u64 =
            parse_u64(parts[3]).unwrap_or_else(|e| die(&format!("{path}:{line_no}: {e}")));
        let bytes = u32::try_from(bytes_u64)
            .unwrap_or_else(|_| die(&format!("{path}:{line_no}: request byte size overflow")));
        rows.push(TraceRow {
            submit_ps,
            op,
            addr,
            bytes,
        });
    }
    rows
}

fn cmd_trace(args: &[String]) {
    if args.is_empty() {
        die("usage: mem-cli trace <file.csv> [--standard <slug>] [--fidelity <ideal|bandwidth|bank|command>]");
    }
    let path = &args[0];
    let mut standard = DramStandard::Hbm3e;
    let mut fidelity = MemoryFidelity::CommandLevel;

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--standard" | "-s" => {
                i += 1;
                if i >= args.len() {
                    die("missing value after --standard");
                }
                standard = parse_standard_or_die(&args[i]);
            }
            "--fidelity" | "-f" => {
                i += 1;
                if i >= args.len() {
                    die("missing value after --fidelity");
                }
                fidelity = parse_fidelity_or_die(&args[i]);
            }
            other => die(&format!("unknown option '{other}' for trace")),
        }
        i += 1;
    }

    let mut rows = load_trace_csv(path);
    if rows.is_empty() {
        die(&format!("trace file '{path}' contains zero requests"));
    }
    rows.sort_by_key(|r| r.submit_ps);

    let first_submit_ps = rows.first().map(|r| r.submit_ps).unwrap_or(0);
    let mut sys = MemorySystem::for_standard(standard, fidelity);
    let mut max_complete_ps = first_submit_ps;

    for (tag, row) in rows.iter().enumerate() {
        loop {
            let submit_ps = row.submit_ps.max(sys.now_ps());
            let req = MemRequest {
                tag: tag as u64,
                addr: row.addr,
                bytes: row.bytes,
                op: row.op,
                submit_ps,
            };
            match sys.submit(req) {
                Ok(()) => break,
                Err(SubmitError::QueueFull) => {
                    let next_ps = sys
                        .next_command_ps()
                        .expect("full queue must have a pending channel event");
                    sys.step_to(next_ps);
                    for c in sys.drain_completions() {
                        if c.complete_ps > max_complete_ps {
                            max_complete_ps = c.complete_ps;
                        }
                    }
                }
                Err(e) => die(&format!("trace request #{tag} failed validation: {e}")),
            }
        }
    }

    while let Some(next_ps) = sys.next_command_ps() {
        sys.step_to(next_ps);
        for c in sys.drain_completions() {
            if c.complete_ps > max_complete_ps {
                max_complete_ps = c.complete_ps;
            }
        }
    }
    for c in sys.drain_completions() {
        if c.complete_ps > max_complete_ps {
            max_complete_ps = c.complete_ps;
        }
    }

    let st = sys.stats();
    let total_reqs = st.completed_reads + st.completed_writes + st.completed_atomics;
    let total_bytes = st.served_read_bytes + st.served_write_bytes;
    let span_ps = max_complete_ps.saturating_sub(first_submit_ps);
    let eff_gbps = if span_ps == 0 {
        0.0
    } else {
        (total_bytes as f64 * 1000.0) / (span_ps as f64)
    };

    println!("=== Trace Replay Summary ===");
    println!("Trace File       : {path}");
    println!(
        "Standard         : {} ({}, {} channels, {} banks/ch)",
        standard.name(),
        standard.jedec_spec(),
        sys.addr_map().total_channels(),
        sys.addr_map().banks_per_channel()
    );
    println!("Fidelity         : {}", fidelity_label(fidelity));
    println!(
        "Requests         : {} total (reads={}, writes={}, atomics={})",
        total_reqs, st.completed_reads, st.completed_writes, st.completed_atomics
    );
    println!(
        "Served Bytes     : {} B total (read={} B, write={} B)",
        total_bytes, st.served_read_bytes, st.served_write_bytes
    );
    println!(
        "Simulated Span   : {:.2} ns ({} ps) | Effective Throughput: {:.2} GB/s",
        span_ps as f64 / 1_000.0,
        span_ps,
        eff_gbps
    );
    println!(
        "Read Latency     : avg {:.2} ns | max {:.2} ns",
        st.avg_read_latency_ps() / 1_000.0,
        st.max_read_latency_ps as f64 / 1_000.0
    );
    println!(
        "Write Latency    : avg {:.2} ns | max {:.2} ns",
        st.avg_write_latency_ps() / 1_000.0,
        st.max_write_latency_ps as f64 / 1_000.0
    );
    println!(
        "Row Buffer Rates : hit {:5.2}% ({}) | miss {:5.2}% ({}) | conflict {:5.2}% ({})",
        st.row_hit_rate() * 100.0,
        st.row_hits,
        st.row_miss_rate() * 100.0,
        st.row_misses,
        st.row_conflict_rate() * 100.0,
        st.row_conflicts
    );
    println!(
        "DRAM Commands    : total={} (ACT={} PRE={} TimeoutPRE={} RefreshPRE={} RD={} WR={} REFpb/sb={} REFab={})",
        st.total_commands(),
        st.act_commands,
        st.pre_commands,
        st.timeout_pre_commands,
        st.refresh_pre_commands,
        st.rd_commands,
        st.wr_commands,
        st.refpb_commands,
        st.refab_commands
    );
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        print_usage();
        return;
    }
    match args[0].as_str() {
        "-h" | "--help" | "help" => print_usage(),
        "protocols" => cmd_protocols(),
        "compare" => cmd_compare(),
        "decode" => cmd_decode(&args[1..]),
        "trace" => cmd_trace(&args[1..]),
        other => die(&format!(
            "unknown subcommand '{other}' (run 'mem-cli --help' for usage)"
        )),
    }
}
