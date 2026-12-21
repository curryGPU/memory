//! Event-driven multi-fidelity DRAM / HBM / GDDR / LPDDR memory controller model.
//!
//! Advances every channel command once along monotonic simulation time via
//! `submit()` -> `next_command_ps()` -> `step_to()` -> `drain_completions()`,
//! with zero state cloning or speculative rollback.

mod channel;
mod timing;

use std::collections::VecDeque;

use mem_addr::{AddressMapConfig, DramAddress, DramStandard};

use crate::channel::{McChannel, SectorCompletion, SectorRequest};

pub use crate::timing::{
    ChannelConfig, ConfigError, DramTimingConfig, MemCompletion, MemOp, MemRequest, MemStats,
    MemoryFidelity, MemorySystemConfig, RefreshMode, RemoteIngressConfig, RemoteIngressStats,
    SubmitError,
};

#[derive(Debug, Clone, Copy)]
struct PendingReq {
    tag: u64,
    orig_submit_ps: u64,
    submit_seq: u64,
    op: MemOp,
    remaining_sectors: u32,
    max_complete_ps: u64,
}

#[derive(Debug, Clone, Copy)]
struct RemotePending {
    arrive_mc_ps: u64,
    orig_submit_ps: u64,
    req: MemRequest,
}

/// Multi-channel asynchronous event-driven memory subsystem.
///
/// Routes requests through [`AddressMapConfig`] across all L2 slices and DRAM/HBM/GDDR/LPDDR
/// channels, supports four simulation fidelities (`Ideal`, `Bandwidth`, `BankLevel`,
/// `CommandLevel`), models optional remote-fabric ingress queueing, and produces strictly
/// causal, monotonically ordered [`MemCompletion`] events.
pub struct MemorySystem {
    config: MemorySystemConfig,
    channels: Vec<McChannel>,
    now_ps: u64,

    pending_reqs: Vec<Option<PendingReq>>,
    free_slots: Vec<u32>,
    pending_count: usize,
    next_submit_seq: u64,

    ready_completions: Vec<MemCompletion>,
    sector_scratch: Vec<SectorCompletion>,
    new_ready_scratch: Vec<(u64, u64, MemCompletion)>,

    remote_free_ps: u64,
    pending_remote: VecDeque<RemotePending>,
    remote_stats: RemoteIngressStats,

    accepted_reads: u64,
    accepted_writes: u64,
    accepted_atomics: u64,
    completed_reads: u64,
    completed_writes: u64,
    completed_atomics: u64,
    total_read_latency_ps: u64,
    total_write_latency_ps: u64,
    max_read_latency_ps: u64,
    max_write_latency_ps: u64,
}

impl MemorySystem {
    /// Construct and validate a multi-channel memory system from `config`.
    pub fn new(config: MemorySystemConfig) -> Result<Self, ConfigError> {
        config.validate()?;
        let total_channels = config.addr_map.total_channels() as usize;
        let bank_count = config.addr_map.banks_per_channel() as usize;
        let bg_count = config.addr_map.bank_groups_per_channel() as usize;
        let banks_per_group = config.addr_map.banks_per_group as usize;

        let mut channels = Vec::with_capacity(total_channels);
        for _ in 0..total_channels {
            channels.push(McChannel::new(
                config.fidelity,
                config.timing,
                config.channel,
                bank_count,
                bg_count,
                banks_per_group,
            ));
        }

        Ok(Self {
            config,
            channels,
            now_ps: 0,
            pending_reqs: Vec::with_capacity(256),
            free_slots: Vec::with_capacity(256),
            pending_count: 0,
            next_submit_seq: 0,
            ready_completions: Vec::new(),
            sector_scratch: Vec::with_capacity(64),
            new_ready_scratch: Vec::with_capacity(64),
            remote_free_ps: 0,
            pending_remote: VecDeque::new(),
            remote_stats: RemoteIngressStats::default(),
            accepted_reads: 0,
            accepted_writes: 0,
            accepted_atomics: 0,
            completed_reads: 0,
            completed_writes: 0,
            completed_atomics: 0,
            total_read_latency_ps: 0,
            total_write_latency_ps: 0,
            max_read_latency_ps: 0,
            max_write_latency_ps: 0,
        })
    }

    /// Construct the default 16-pseudo-channel HBM3E-9600 memory system at `fidelity`.
    pub fn hbm3e_default(fidelity: MemoryFidelity) -> Self {
        Self::new(MemorySystemConfig::hbm3e_default(fidelity))
            .expect("default HBM3E memory system config must be valid")
    }

    /// Construct a reference memory system for any [`DramStandard`] and [`MemoryFidelity`].
    pub fn for_standard(standard: DramStandard, fidelity: MemoryFidelity) -> Self {
        Self::new(MemorySystemConfig::for_standard(standard, fidelity))
            .expect("built-in JEDEC standard memory system config must be valid")
    }

    /// System configuration.
    #[inline]
    pub fn config(&self) -> &MemorySystemConfig {
        &self.config
    }

    /// Address mapping configuration.
    #[inline]
    pub fn addr_map(&self) -> &AddressMapConfig {
        &self.config.addr_map
    }

    /// Active simulation fidelity.
    #[inline]
    pub fn fidelity(&self) -> MemoryFidelity {
        self.config.fidelity
    }

    /// Total memory-controller channels / pseudo-channels (`l2_slices * channels_per_slice`).
    #[inline]
    pub fn channel_count(&self) -> usize {
        self.channels.len()
    }

    /// Current committed simulation timestamp in picoseconds.
    #[inline]
    pub fn now_ps(&self) -> u64 {
        self.now_ps
    }

    /// Number of requests currently in flight (local channels + remote ingress queue).
    #[inline]
    pub fn in_flight_count(&self) -> usize {
        self.pending_count + self.pending_remote.len()
    }

    /// Decode a physical address using this system's address mapper.
    #[inline]
    pub fn decode_addr(&self, phys_addr: u64) -> DramAddress {
        self.config.addr_map.decode(phys_addr)
    }

    /// Submit a local memory request at `req.submit_ps`.
    ///
    /// Advances the system horizon to `req.submit_ps` before checking queue room.
    /// Returns [`SubmitError::QueueFull`] on backpressure with zero partial enqueue.
    pub fn submit(&mut self, req: MemRequest) -> Result<(), SubmitError> {
        self.validate_request(&req)?;
        self.step_to(req.submit_ps);
        self.admit_local(req, req.submit_ps)
    }

    /// Submit a remote-fabric memory request through the configured [`RemoteIngressConfig`].
    ///
    /// When remote ingress modeling is enabled, requests serialize at `bytes_per_second`
    /// and incur `base_latency_ps` before entering the local memory channels.
    pub fn submit_remote(&mut self, req: MemRequest) -> Result<(), SubmitError> {
        self.validate_request(&req)?;
        self.step_to(req.submit_ps);

        let ingress = self.config.remote_ingress;
        if !ingress.enabled || ingress.bytes_per_second == 0 {
            let arrive_ps = req.submit_ps.saturating_add(ingress.base_latency_ps);
            self.remote_stats.accepted_requests += 1;
            self.remote_stats.total_bytes += req.bytes as u64;
            if arrive_ps == req.submit_ps {
                return self.admit_local(req, req.submit_ps);
            }
            self.pending_remote.push_back(RemotePending {
                arrive_mc_ps: arrive_ps,
                orig_submit_ps: req.submit_ps,
                req,
            });
            let depth = self.pending_remote.len() as u32;
            if depth > self.remote_stats.max_queue_depth {
                self.remote_stats.max_queue_depth = depth;
            }
            return Ok(());
        }

        if ingress.queue_depth > 0 && self.pending_remote.len() >= ingress.queue_depth as usize {
            self.remote_stats.refused_requests += 1;
            return Err(SubmitError::RemoteIngressFull);
        }

        let bps = ingress.bytes_per_second as u128;
        let ser_ps = (((req.bytes as u128) * 1_000_000_000_000u128) + bps - 1) / bps;
        let start_ps = req.submit_ps.max(self.remote_free_ps);
        let wait_ps = start_ps.saturating_sub(req.submit_ps);
        self.remote_free_ps = start_ps.saturating_add(ser_ps as u64);
        let arrive_mc_ps = self.remote_free_ps.saturating_add(ingress.base_latency_ps);

        self.remote_stats.accepted_requests += 1;
        self.remote_stats.total_bytes += req.bytes as u64;
        self.remote_stats.total_queue_wait_ps += wait_ps;

        self.pending_remote.push_back(RemotePending {
            arrive_mc_ps,
            orig_submit_ps: req.submit_ps,
            req,
        });
        let depth = self.pending_remote.len() as u32;
        if depth > self.remote_stats.max_queue_depth {
            self.remote_stats.max_queue_depth = depth;
        }
        Ok(())
    }

    /// Force all channels to drain queued writes to DRAM (even while reads are queued).
    pub fn drain_writes(&mut self) {
        for ch in &mut self.channels {
            ch.drain_writes();
        }
    }

    /// Earliest timestamp (`ps`) at which the next command, ingress transfer, or
    /// completion event will occur across all channels, or `None` when completely idle.
    pub fn next_command_ps(&self) -> Option<u64> {
        let mut best = self.earliest_channel_event_ps();
        if let Some(front) = self.pending_remote.front() {
            if front.arrive_mc_ps > self.now_ps {
                best = match best {
                    Some(b) => Some(b.min(front.arrive_mc_ps)),
                    None => Some(front.arrive_mc_ps),
                };
            }
        }
        best
    }

    /// Advance the entire memory system up to `now_ps` (monotonic).
    pub fn step_to(&mut self, now_ps: u64) {
        let target_ps = now_ps.max(self.now_ps);

        loop {
            let Some(front) = self.pending_remote.front().copied() else {
                break;
            };
            if front.arrive_mc_ps > target_ps {
                break;
            }
            let step_ps = front.arrive_mc_ps.max(self.now_ps);
            self.advance_channels_to(step_ps);

            let mut local_req = front.req;
            local_req.submit_ps = step_ps;
            match self.admit_local(local_req, front.orig_submit_ps) {
                Ok(()) => {
                    self.pending_remote.pop_front();
                }
                Err(SubmitError::QueueFull) => match self.earliest_channel_event_ps() {
                    Some(ch_ps) if ch_ps <= target_ps && ch_ps > step_ps => {
                        self.advance_channels_to(ch_ps);
                    }
                    _ => break,
                },
                Err(_) => {
                    self.pending_remote.pop_front();
                }
            }
        }

        self.advance_channels_to(target_ps);
    }

    /// Drain all [`MemCompletion`]s ready at or before the current clock, in monotonic
    /// `(complete_ps, submit_seq)` order.
    pub fn drain_completions(&mut self) -> Vec<MemCompletion> {
        std::mem::take(&mut self.ready_completions)
    }

    /// Step all pending events until every submitted read, write, atomic, and remote
    /// request has completed.
    pub fn run_to_idle(&mut self) {
        while let Some(next_ps) = self.next_command_ps() {
            self.step_to(next_ps);
        }
    }

    /// Aggregate statistics across all channels and the remote ingress port.
    pub fn stats(&self) -> MemStats {
        let mut s = MemStats {
            accepted_reads: self.accepted_reads,
            accepted_writes: self.accepted_writes,
            accepted_atomics: self.accepted_atomics,
            completed_reads: self.completed_reads,
            completed_writes: self.completed_writes,
            completed_atomics: self.completed_atomics,
            total_read_latency_ps: self.total_read_latency_ps,
            total_write_latency_ps: self.total_write_latency_ps,
            max_read_latency_ps: self.max_read_latency_ps,
            max_write_latency_ps: self.max_write_latency_ps,
            remote_ingress: self.remote_stats,
            ..MemStats::default()
        };
        for ch in &self.channels {
            let c = ch.counters();
            s.refused_reads += c.refused_reads;
            s.refused_writes += c.refused_writes;
            s.served_read_bytes += c.served_read_bytes;
            s.served_write_bytes += c.served_write_bytes;
            s.row_hits += c.row_hits;
            s.row_misses += c.row_misses;
            s.row_conflicts += c.row_conflicts;
            s.act_commands += c.act_commands;
            s.pre_commands += c.pre_commands;
            s.timeout_pre_commands += c.timeout_pre_commands;
            s.refresh_pre_commands += c.refresh_pre_commands;
            s.refpb_commands += c.refpb_commands;
            s.refab_commands += c.refab_commands;
            s.rd_commands += c.rd_commands;
            s.wr_commands += c.wr_commands;
            s.rd_to_wr_turnarounds += c.rd_to_wr_turnarounds;
            s.wr_to_rd_turnarounds += c.wr_to_rd_turnarounds;
            s.drain_batches += c.drain_batches;
        }
        s
    }

    fn validate_request(&self, req: &MemRequest) -> Result<(), SubmitError> {
        if req.bytes == 0 {
            return Err(SubmitError::ZeroSize);
        }
        let sector = self.config.addr_map.sector_bytes as u64;
        if req.addr % sector != 0 {
            return Err(SubmitError::MisalignedAddress);
        }
        if req.submit_ps < self.now_ps {
            return Err(SubmitError::NonMonotonicTimestamp);
        }
        Ok(())
    }

    fn alloc_slot(&mut self, req: PendingReq) -> u32 {
        self.pending_count += 1;
        if let Some(idx) = self.free_slots.pop() {
            self.pending_reqs[idx as usize] = Some(req);
            idx
        } else {
            let idx = self.pending_reqs.len() as u32;
            self.pending_reqs.push(Some(req));
            idx
        }
    }

    fn admit_local(&mut self, req: MemRequest, orig_submit_ps: u64) -> Result<(), SubmitError> {
        let sector_bytes = self.config.addr_map.sector_bytes;
        let is_write = matches!(req.op, MemOp::Write);
        let sectors = req.bytes.div_ceil(sector_bytes);

        if sectors == 1 {
            let dram = self.config.addr_map.decode(req.addr);
            let ch_idx = dram.channel as usize;
            if !self.channels[ch_idx].has_room(is_write, 1) {
                self.channels[ch_idx].record_refused(is_write);
                return Err(SubmitError::QueueFull);
            }
            let submit_seq = self.next_submit_seq;
            self.next_submit_seq += 1;
            let slot_id = self.alloc_slot(PendingReq {
                tag: req.tag,
                orig_submit_ps,
                submit_seq,
                op: req.op,
                remaining_sectors: 1,
                max_complete_ps: 0,
            });
            self.channels[ch_idx].offer(SectorRequest {
                internal_id: slot_id as u64,
                submit_ps: req.submit_ps,
                op: req.op,
                bank: dram.bank,
                bank_group: dram.bank_group,
                row: dram.row,
                bytes: req.bytes,
            });
        } else {
            let mut decoded = Vec::with_capacity(sectors as usize);
            let mut per_channel_counts: Vec<(usize, usize)> = Vec::new();
            let mut rem_bytes = req.bytes;
            for i in 0..sectors {
                let addr = req.addr + (i as u64) * (sector_bytes as u64);
                let dram = self.config.addr_map.decode(addr);
                let ch_idx = dram.channel as usize;
                let chunk = rem_bytes.min(sector_bytes);
                rem_bytes -= chunk;
                decoded.push((dram, chunk));
                if let Some(entry) = per_channel_counts.iter_mut().find(|e| e.0 == ch_idx) {
                    entry.1 += 1;
                } else {
                    per_channel_counts.push((ch_idx, 1));
                }
            }

            // Atomic room pre-check across all target channels before mutating state.
            for &(ch_idx, count) in &per_channel_counts {
                if !self.channels[ch_idx].has_room(is_write, count) {
                    self.channels[ch_idx].record_refused(is_write);
                    return Err(SubmitError::QueueFull);
                }
            }

            let submit_seq = self.next_submit_seq;
            self.next_submit_seq += 1;
            let slot_id = self.alloc_slot(PendingReq {
                tag: req.tag,
                orig_submit_ps,
                submit_seq,
                op: req.op,
                remaining_sectors: sectors,
                max_complete_ps: 0,
            });
            for (dram, chunk) in decoded {
                let ch_idx = dram.channel as usize;
                self.channels[ch_idx].offer(SectorRequest {
                    internal_id: slot_id as u64,
                    submit_ps: req.submit_ps,
                    op: req.op,
                    bank: dram.bank,
                    bank_group: dram.bank_group,
                    row: dram.row,
                    bytes: chunk,
                });
            }
        }

        match req.op {
            MemOp::Read => self.accepted_reads += 1,
            MemOp::Write => self.accepted_writes += 1,
            MemOp::Atomic => self.accepted_atomics += 1,
        }
        Ok(())
    }

    fn earliest_channel_event_ps(&self) -> Option<u64> {
        let mut best: Option<u64> = None;
        for ch in &self.channels {
            if let Some(ps) = ch.next_event_ps() {
                best = match best {
                    Some(b) => Some(b.min(ps)),
                    None => Some(ps),
                };
            }
        }
        best
    }

    fn advance_channels_to(&mut self, target_ps: u64) {
        if target_ps > self.now_ps {
            self.now_ps = target_ps;
        }
        let now = self.now_ps;
        self.sector_scratch.clear();
        for ch in &mut self.channels {
            ch.step_to(now);
            ch.drain_completions(&mut self.sector_scratch);
        }

        if self.sector_scratch.is_empty() {
            return;
        }

        self.new_ready_scratch.clear();
        for i in 0..self.sector_scratch.len() {
            let sc = self.sector_scratch[i];
            let slot_idx = sc.internal_id as usize;
            let done_req = {
                let slot = self.pending_reqs[slot_idx]
                    .as_mut()
                    .expect("in-flight completion must reference an active request slot");
                if sc.complete_ps > slot.max_complete_ps {
                    slot.max_complete_ps = sc.complete_ps;
                }
                slot.remaining_sectors -= 1;
                slot.remaining_sectors == 0
            };

            if done_req {
                let slot = self.pending_reqs[slot_idx].take().unwrap();
                self.free_slots.push(slot_idx as u32);
                self.pending_count -= 1;

                let lat = slot.max_complete_ps.saturating_sub(slot.orig_submit_ps);
                match slot.op {
                    MemOp::Read => {
                        self.completed_reads += 1;
                        self.total_read_latency_ps += lat;
                        if lat > self.max_read_latency_ps {
                            self.max_read_latency_ps = lat;
                        }
                    }
                    MemOp::Write => {
                        self.completed_writes += 1;
                        self.total_write_latency_ps += lat;
                        if lat > self.max_write_latency_ps {
                            self.max_write_latency_ps = lat;
                        }
                    }
                    MemOp::Atomic => {
                        self.completed_atomics += 1;
                        self.total_read_latency_ps += lat;
                        if lat > self.max_read_latency_ps {
                            self.max_read_latency_ps = lat;
                        }
                    }
                }

                self.new_ready_scratch.push((
                    slot.max_complete_ps,
                    slot.submit_seq,
                    MemCompletion {
                        tag: slot.tag,
                        complete_ps: slot.max_complete_ps,
                    },
                ));
            }
        }

        if self.new_ready_scratch.len() > 1 {
            self.new_ready_scratch
                .sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        }
        for &(_, _, comp) in &self.new_ready_scratch {
            self.ready_completions.push(comp);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_ten_standards_construct_and_validate() {
        for std in DramStandard::ALL {
            for fid in [
                MemoryFidelity::Ideal,
                MemoryFidelity::Bandwidth,
                MemoryFidelity::BankLevel,
                MemoryFidelity::CommandLevel,
            ] {
                let cfg = MemorySystemConfig::for_standard(std, fid);
                assert!(cfg.validate().is_ok());
                let sys = MemorySystem::for_standard(std, fid);
                assert_eq!(sys.fidelity(), fid);
                assert_eq!(sys.channel_count(), cfg.addr_map.total_channels() as usize);
            }
        }
        let hbm3e_640 = DramTimingConfig::hbm3e(640);
        assert!(hbm3e_640.validate(48).is_ok());
        assert_eq!(hbm3e_640.nrrd_ck, 7);
        assert!(hbm3e_640.nrrd_l_ck >= hbm3e_640.nrrd_ck);
    }

    #[test]
    fn dq_bus_non_overlap_when_burst_exceeds_nccd_s() {
        let mut cfg =
            MemorySystemConfig::for_standard(DramStandard::Hbm3e, MemoryFidelity::CommandLevel);
        cfg.timing.burst_ck = 8;
        cfg.timing.nccd_s_ck = 2;
        cfg.channel.return_ps = 0;

        // Pick two addresses on channel 0 in distinct bank groups.
        let mut addrs = Vec::new();
        let mut seen_bg = 0u32;
        let mut pa = 0x1000_0000u64;
        while addrs.len() < 2 {
            let d = cfg.addr_map.decode(pa);
            if d.channel == 0 && (seen_bg & (1u32 << d.bank_group)) == 0 {
                seen_bg |= 1u32 << d.bank_group;
                addrs.push(pa);
            }
            pa += 1024;
        }

        let mut sys = MemorySystem::new(cfg).unwrap();
        // Pre-open both banks, then issue back-to-back row-hit reads to distinct BGs.
        for (i, &a) in addrs.iter().enumerate() {
            sys.submit(MemRequest {
                tag: i as u64,
                addr: a,
                bytes: 32,
                op: MemOp::Read,
                submit_ps: 0,
            })
            .unwrap();
        }
        sys.run_to_idle();
        let _ = sys.drain_completions();

        let t1 = sys.now_ps();
        for (i, &a) in addrs.iter().enumerate() {
            sys.submit(MemRequest {
                tag: (10 + i) as u64,
                addr: a,
                bytes: 32,
                op: MemOp::Read,
                submit_ps: t1,
            })
            .unwrap();
        }
        sys.run_to_idle();
        let comps = sys.drain_completions();
        assert_eq!(comps.len(), 2);
        let min_burst_ps = cfg.timing.ck(cfg.timing.burst_ck);
        assert!(
            comps[1].complete_ps - comps[0].complete_ps >= min_burst_ps,
            "DQ bursts overlapped: {} vs {}, expected spacing >= {min_burst_ps}",
            comps[0].complete_ps,
            comps[1].complete_ps
        );
    }
}
