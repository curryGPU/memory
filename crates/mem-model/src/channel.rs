//! Single-channel event-driven DRAM/HBM/GDDR/LPDDR memory controller supporting four fidelities.
//!
//! Architectural behaviors modeled at `BankLevel` and `CommandLevel`:
//! - **FR-FCFS with Starvation Cap**: Prioritizes row-buffer hits (`RequestCas`) ahead of
//!   closed-bank activations and conflicting precharges, bounded by `starvation_cap_ck` aging
//!   so older conflicting requests cannot be starved indefinitely.
//! - **Write-Watermark Turnaround & Read-Empty Write Drain**: Switches from read mode to write
//!   mode at `write_high_watermark()` (`3/4` queue depth) down to `write_low_watermark()` (`1/4`),
//!   automatically drains remaining writes whenever the read queue empties, and honors explicit
//!   [`McChannel::drain_writes`] flushes.
//! - **Bank-Group & Bus Timing (`CommandLevel`)**: Enforces separate vs shared row/column CA
//!   command buses, `tRRD_S` (cross-BG) vs `tRRD_L` (same-BG) and `tFAW` activation windows,
//!   `tCCD_S` vs `tCCD_L` CAS spacing, DQ data-burst non-overlap (`burst_ck`), and `RD<->WR`
//!   bus turnaround delays.
//! - **Three JEDEC Refresh Modes & O(1) Idle Fast-Forward**: Supports `PerBank` (`REFpb`, with
//!   opportunistic least-busy-bank selection on HBM3/HBM3E/HBM4), `SameBank` (`REFsb` across all
//!   bank groups simultaneously), and `AllBank` (`REFab`), skipping idle refresh rounds in `O(1)`.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};

use mem_addr::DramStandard;

use crate::timing::{ChannelConfig, DramTimingConfig, MemOp, MemoryFidelity, RefreshMode};

/// Sector-level request routed to a single memory channel / pseudo-channel.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SectorRequest {
    pub internal_id: u64,
    pub submit_ps: u64,
    pub op: MemOp,
    pub bank: u8,
    pub bank_group: u8,
    pub row: u32,
    pub bytes: u32,
}

/// Sector-level completion emitted by a channel once `complete_ps <= now_ps`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SectorCompletion {
    pub internal_id: u64,
    pub complete_ps: u64,
}

/// Per-channel raw counters aggregated by [`crate::MemorySystem::stats`].
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct ChannelCounters {
    pub refused_reads: u64,
    pub refused_writes: u64,
    pub served_read_bytes: u64,
    pub served_write_bytes: u64,
    pub row_hits: u64,
    pub row_misses: u64,
    pub row_conflicts: u64,
    pub act_commands: u64,
    pub pre_commands: u64,
    pub timeout_pre_commands: u64,
    pub refresh_pre_commands: u64,
    pub refpb_commands: u64,
    pub refab_commands: u64,
    pub rd_commands: u64,
    pub wr_commands: u64,
    pub rd_to_wr_turnarounds: u64,
    pub wr_to_rd_turnarounds: u64,
    pub drain_batches: u64,
}

#[derive(Debug, Clone, Copy, Default)]
struct BankState {
    active: bool,
    row: u32,
    act_ps: u64,
    ready_act_ps: u64,
    last_cas_ps: u64,
    cas_since_act: bool,
    last_rd_cas_ps: u64,
    has_rd_cas: bool,
    last_wr_end_ps: u64,
    has_wr_cas: bool,
    bank_free_ps: u64,
    queued: u32,
}

#[derive(Debug, Clone, Copy)]
struct QueueEntry {
    internal_id: u64,
    visible_ps: u64,
    seq: u64,
    bank: u8,
    bank_group: u8,
    row: u32,
    bytes: u32,
    classified: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct InFlightItem {
    complete_ps: u64,
    seq: u64,
    internal_id: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CmdKind {
    RefreshPreMask,
    RefPbOrSb,
    RefAb,
    TimeoutPre,
    RequestPre,
    RequestAct,
    RequestCas,
}

#[derive(Debug, Clone, Copy)]
struct CmdAction {
    kind: CmdKind,
    ps: u64,
    bank: usize,
    bank_mask: u64,
    entry_index: usize,
}

#[derive(Debug, Clone, Copy)]
enum BankOutcome {
    Hit,
    Miss(u64),
    Conflict(u64),
}

#[derive(Debug, Clone, Copy)]
struct BankLevelAction {
    cas_ps: u64,
    entry_index: usize,
    outcome: BankOutcome,
    seq: u64,
}

/// Single DRAM / HBM / GDDR / LPDDR channel controller.
pub(crate) struct McChannel {
    fidelity: MemoryFidelity,
    timing: DramTimingConfig,
    config: ChannelConfig,
    bank_count: usize,
    banks_per_group: usize,
    refresh_interval_ps: u64,

    banks: Vec<BankState>,
    reads: Vec<QueueEntry>,
    writes: Vec<QueueEntry>,
    next_seq: u64,
    horizon_ps: u64,

    // Bandwidth-mode serialization cursor
    bw_bus_free_ps: u64,

    // BankLevel & CommandLevel bus state
    ca_free_ps: u64,
    row_ca_free_ps: u64,
    last_pre_ps: u64,
    has_pre: bool,
    act_history: VecDeque<u64>,
    last_act_ps: u64,
    has_act: bool,
    bg_last_act_ps: Vec<u64>,
    bg_has_act: Vec<bool>,
    bg_last_cas_ps: Vec<u64>,
    bg_has_cas: Vec<bool>,
    chan_last_cas_ps: u64,
    chan_last_cas_bg: usize,
    chan_last_cas_write: bool,
    chan_has_cas: bool,
    chan_bus_free_ps: u64,

    // Refresh state (CommandLevel)
    refresh_next_index: u64,
    refreshed_mask: u64,
    last_refpb_ps: u64,
    has_refpb: bool,

    // Write drain state
    write_mode: bool,
    forced_drain: bool,

    // Causal completion delivery
    in_flight: BinaryHeap<Reverse<InFlightItem>>,
    ready_completions: Vec<SectorCompletion>,

    counters: ChannelCounters,
}

impl McChannel {
    pub(crate) fn new(
        fidelity: MemoryFidelity,
        timing: DramTimingConfig,
        config: ChannelConfig,
        bank_count: usize,
        bank_group_count: usize,
        banks_per_group: usize,
    ) -> Self {
        let refresh_interval_ps =
            timing.refresh_interval_ps(bank_count as u32, banks_per_group as u32);
        Self {
            fidelity,
            timing,
            config,
            bank_count,
            banks_per_group: banks_per_group.max(1),
            refresh_interval_ps,
            banks: vec![BankState::default(); bank_count],
            reads: Vec::with_capacity(config.read_queue_depth as usize),
            writes: Vec::with_capacity(config.write_queue_depth as usize),
            next_seq: 0,
            horizon_ps: 0,
            bw_bus_free_ps: 0,
            ca_free_ps: 0,
            row_ca_free_ps: 0,
            last_pre_ps: 0,
            has_pre: false,
            act_history: VecDeque::with_capacity(4),
            last_act_ps: 0,
            has_act: false,
            bg_last_act_ps: vec![0; bank_group_count],
            bg_has_act: vec![false; bank_group_count],
            bg_last_cas_ps: vec![0; bank_group_count],
            bg_has_cas: vec![false; bank_group_count],
            chan_last_cas_ps: 0,
            chan_last_cas_bg: 0,
            chan_last_cas_write: false,
            chan_has_cas: false,
            chan_bus_free_ps: 0,
            refresh_next_index: 1,
            refreshed_mask: 0,
            last_refpb_ps: 0,
            has_refpb: false,
            write_mode: false,
            forced_drain: false,
            in_flight: BinaryHeap::new(),
            ready_completions: Vec::new(),
            counters: ChannelCounters::default(),
        }
    }

    #[inline]
    fn ck(&self, cycles: u32) -> u64 {
        self.timing.ck(cycles)
    }

    #[inline]
    fn all_banks_mask(&self) -> u64 {
        if self.bank_count >= 64 {
            u64::MAX
        } else {
            (1u64 << self.bank_count) - 1
        }
    }

    #[inline]
    fn row_bus_free_ps(&self) -> u64 {
        if self.timing.standard.has_separate_row_col_ca() {
            self.row_ca_free_ps
        } else {
            self.ca_free_ps
        }
    }

    #[inline]
    fn occupy_row_bus(&mut self, until_ps: u64) {
        if self.timing.standard.has_separate_row_col_ca() {
            self.row_ca_free_ps = until_ps;
        } else {
            self.ca_free_ps = until_ps;
        }
    }

    #[inline]
    pub(crate) fn counters(&self) -> &ChannelCounters {
        &self.counters
    }

    #[inline]
    pub(crate) fn has_room(&self, is_write: bool, sectors: usize) -> bool {
        match self.fidelity {
            MemoryFidelity::Ideal | MemoryFidelity::Bandwidth => true,
            MemoryFidelity::BankLevel | MemoryFidelity::CommandLevel => {
                if is_write {
                    self.writes.len() + sectors <= self.config.write_queue_depth as usize
                } else {
                    self.reads.len() + sectors <= self.config.read_queue_depth as usize
                }
            }
        }
    }

    #[inline]
    pub(crate) fn record_refused(&mut self, is_write: bool) {
        if is_write {
            self.counters.refused_writes += 1;
        } else {
            self.counters.refused_reads += 1;
        }
    }

    /// Force the channel to drain all queued writes even if reads are present.
    pub(crate) fn drain_writes(&mut self) {
        if !self.writes.is_empty() {
            self.forced_drain = true;
            if !self.write_mode {
                self.write_mode = true;
                self.counters.drain_batches += 1;
            }
        }
    }

    /// Update read/write turnaround mode using watermark hysteresis, draining remaining
    /// writes whenever the read queue empties or an explicit `drain_writes()` is active.
    fn update_write_mode(&mut self) {
        if self.forced_drain {
            if !self.writes.is_empty() {
                if !self.write_mode {
                    self.write_mode = true;
                    self.counters.drain_batches += 1;
                }
            } else {
                self.forced_drain = false;
                self.write_mode = false;
            }
            return;
        }

        if self.write_mode {
            if self.writes.is_empty() {
                self.write_mode = false;
            } else if !self.reads.is_empty()
                && self.writes.len() <= self.config.write_low_watermark() as usize
            {
                self.write_mode = false;
            }
        } else if self.writes.len() >= self.config.write_high_watermark() as usize
            || (self.reads.is_empty() && !self.writes.is_empty())
        {
            self.write_mode = true;
            self.counters.drain_batches += 1;
        }
    }

    /// Submit one sector request to this channel (caller must check `has_room` first).
    pub(crate) fn offer(&mut self, req: SectorRequest) {
        self.step_to(req.submit_ps);
        let is_write = matches!(req.op, MemOp::Write);

        match self.fidelity {
            MemoryFidelity::Ideal => {
                let complete_ps = req
                    .submit_ps
                    .saturating_add(self.config.front_ps)
                    .saturating_add(self.config.return_ps);
                self.record_served_bytes(is_write, req.bytes);
                self.push_in_flight(req.internal_id, complete_ps);
            }
            MemoryFidelity::Bandwidth => {
                let visible_ps = req.submit_ps.saturating_add(self.config.front_ps);
                let start_ps = visible_ps.max(self.bw_bus_free_ps);
                let burst_ps = self.ck(self.timing.burst_ck);
                self.bw_bus_free_ps = start_ps.saturating_add(burst_ps);
                let core_ps = if is_write {
                    self.ck(self.timing.wl_ck)
                } else {
                    self.ck(self.timing.rl_ck)
                };
                let complete_ps = start_ps
                    .saturating_add(core_ps)
                    .saturating_add(burst_ps)
                    .saturating_add(self.config.return_ps);
                self.record_served_bytes(is_write, req.bytes);
                if is_write {
                    self.counters.wr_commands += 1;
                } else {
                    self.counters.rd_commands += 1;
                }
                self.push_in_flight(req.internal_id, complete_ps);
            }
            MemoryFidelity::BankLevel | MemoryFidelity::CommandLevel => {
                let seq = self.next_seq;
                self.next_seq += 1;
                let entry = QueueEntry {
                    internal_id: req.internal_id,
                    visible_ps: req.submit_ps.saturating_add(self.config.front_ps),
                    seq,
                    bank: req.bank,
                    bank_group: req.bank_group,
                    row: req.row,
                    bytes: req.bytes,
                    classified: false,
                };
                self.banks[req.bank as usize].queued += 1;
                if is_write {
                    self.writes.push(entry);
                } else {
                    self.reads.push(entry);
                }
                self.update_write_mode();
            }
        }
    }

    #[inline]
    fn record_served_bytes(&mut self, is_write: bool, bytes: u32) {
        if is_write {
            self.counters.served_write_bytes += bytes as u64;
        } else {
            self.counters.served_read_bytes += bytes as u64;
        }
    }

    #[inline]
    fn push_in_flight(&mut self, internal_id: u64, complete_ps: u64) {
        let seq = self.next_seq;
        self.next_seq += 1;
        self.in_flight.push(Reverse(InFlightItem {
            complete_ps,
            seq,
            internal_id,
        }));
    }

    #[inline]
    fn release_completions_up_to(&mut self, now_ps: u64) {
        while let Some(&Reverse(top)) = self.in_flight.peek() {
            if top.complete_ps > now_ps {
                break;
            }
            self.in_flight.pop();
            self.ready_completions.push(SectorCompletion {
                internal_id: top.internal_id,
                complete_ps: top.complete_ps,
            });
        }
    }

    /// Timestamp of the next pending event on this channel, or `None` when completely idle.
    pub(crate) fn next_event_ps(&self) -> Option<u64> {
        let flight_ps = self.in_flight.peek().map(|r| r.0.complete_ps);
        match self.fidelity {
            MemoryFidelity::Ideal | MemoryFidelity::Bandwidth => flight_ps,
            MemoryFidelity::BankLevel => {
                let bank_ps = self.pick_bank_level_next().map(|a| a.cas_ps);
                min_opt(bank_ps, flight_ps)
            }
            MemoryFidelity::CommandLevel => {
                if self.reads.is_empty() && self.writes.is_empty() {
                    return flight_ps;
                }
                let cmd_ps = self.pick_cmd_next().map(|a| a.ps);
                min_opt(cmd_ps, flight_ps)
            }
        }
    }

    /// Advance this channel's state up to `now_ps` (monotonic).
    pub(crate) fn step_to(&mut self, now_ps: u64) {
        let target_ps = now_ps.max(self.horizon_ps);
        match self.fidelity {
            MemoryFidelity::Ideal | MemoryFidelity::Bandwidth => {}
            MemoryFidelity::BankLevel => {
                while let Some(act) = self.pick_bank_level_next() {
                    if act.cas_ps > target_ps {
                        break;
                    }
                    self.execute_bank_level(act);
                }
            }
            MemoryFidelity::CommandLevel => {
                loop {
                    if self.is_refresh_only_idle() {
                        self.settle_refresh_idle(target_ps);
                        break;
                    }
                    let Some(act) = self.pick_cmd_next() else {
                        break;
                    };
                    if act.ps > target_ps {
                        break;
                    }
                    self.execute_cmd(act);
                }
            }
        }
        self.horizon_ps = target_ps;
        self.release_completions_up_to(target_ps);
    }

    /// Drain completions released during prior `step_to` calls.
    pub(crate) fn drain_completions(&mut self, out: &mut Vec<SectorCompletion>) {
        out.append(&mut self.ready_completions);
    }

    // =========================================================================
    // BankLevel implementation
    // =========================================================================

    fn pick_bank_level_next(&self) -> Option<BankLevelAction> {
        let queue = if self.write_mode {
            &self.writes
        } else {
            &self.reads
        };
        if queue.is_empty() {
            return None;
        }
        let is_write = self.write_mode;
        let mut bus_ready = self.chan_bus_free_ps;
        if self.chan_has_cas && self.chan_last_cas_write != is_write {
            let turnaround = if is_write {
                self.timing.rd_to_wr_ck
            } else {
                self.timing.wr_to_rd_ck
            };
            bus_ready = bus_ready.max(self.chan_last_cas_ps + self.ck(turnaround));
        }

        // Track per-bank first hit and first non-hit entry (FR-FCFS + starvation cap).
        let mut first_hit = [usize::MAX; 64];
        let mut first_other = [usize::MAX; 64];
        let mut hit_mask = 0u64;
        let mut other_mask = 0u64;

        for (idx, entry) in queue.iter().enumerate() {
            let b = entry.bank as usize;
            let bit = 1u64 << b;
            let bank = &self.banks[b];
            if bank.active && bank.row == entry.row {
                if (hit_mask & bit) == 0 {
                    hit_mask |= bit;
                    first_hit[b] = idx;
                }
            } else if (other_mask & bit) == 0 {
                other_mask |= bit;
                first_other[b] = idx;
            }
        }

        let mut best: Option<BankLevelAction> = None;
        let mut active_hit_banks = 0u64;

        // Evaluate row hits first.
        let mut pending = hit_mask;
        while pending != 0 {
            let b = pending.trailing_zeros() as usize;
            pending &= pending - 1;
            let bit = 1u64 << b;
            let idx = first_hit[b];
            let entry = &queue[idx];
            let bank = &self.banks[b];
            let cas_ps = entry.visible_ps.max(bank.bank_free_ps).max(bus_ready);

            if (other_mask & bit) != 0 && first_other[b] < idx {
                let aged_ps =
                    queue[first_other[b]].visible_ps + self.ck(self.config.starvation_cap_ck);
                if cas_ps >= aged_ps {
                    continue;
                }
            }
            active_hit_banks |= bit;
            let cand = BankLevelAction {
                cas_ps,
                entry_index: idx,
                outcome: BankOutcome::Hit,
                seq: entry.seq,
            };
            if is_better_bank_action(cand, best) {
                best = Some(cand);
            }
        }

        // Evaluate misses (closed bank) and conflicts (open bank with another row).
        let mut pending_other = other_mask;
        while pending_other != 0 {
            let b = pending_other.trailing_zeros() as usize;
            pending_other &= pending_other - 1;
            let bit = 1u64 << b;
            let idx = first_other[b];
            let entry = &queue[idx];
            let bank = &self.banks[b];

            let (cas_ps, outcome) = if bank.active {
                let mut pre_ps = entry
                    .visible_ps
                    .max(bank.bank_free_ps)
                    .max(bank.act_ps + self.ck(self.timing.nras_ck));
                if (active_hit_banks & bit) != 0 {
                    let aged_ps = entry.visible_ps + self.ck(self.config.starvation_cap_ck);
                    pre_ps = pre_ps.max(aged_ps);
                }
                let act_ps = pre_ps + self.ck(self.timing.nrppb_ck);
                let cas = (act_ps + self.ck(self.timing.nrcd_ck)).max(bus_ready);
                (cas, BankOutcome::Conflict(act_ps))
            } else {
                let act_ps = entry.visible_ps.max(bank.bank_free_ps);
                let cas = (act_ps + self.ck(self.timing.nrcd_ck)).max(bus_ready);
                (cas, BankOutcome::Miss(act_ps))
            };

            let cand = BankLevelAction {
                cas_ps,
                entry_index: idx,
                outcome,
                seq: entry.seq,
            };
            if is_better_bank_action(cand, best) {
                best = Some(cand);
            }
        }

        best
    }

    fn execute_bank_level(&mut self, act: BankLevelAction) {
        let is_write = self.write_mode;
        let entry = if is_write {
            self.writes.remove(act.entry_index)
        } else {
            self.reads.remove(act.entry_index)
        };
        let b = entry.bank as usize;
        let cas_ps = act.cas_ps;
        self.horizon_ps = self.horizon_ps.max(cas_ps);

        let same_bank_ccd = if is_write {
            self.timing.nccd_l_wr_ck
        } else {
            self.timing.nccd_l_ck
        };
        let ccd_ps = self.ck(same_bank_ccd);
        let bank = &mut self.banks[b];
        bank.queued -= 1;
        match act.outcome {
            BankOutcome::Hit => {
                self.counters.row_hits += 1;
                bank.bank_free_ps = cas_ps + ccd_ps;
            }
            BankOutcome::Miss(act_ps) => {
                self.counters.row_misses += 1;
                self.counters.act_commands += 1;
                bank.active = true;
                bank.row = entry.row;
                bank.act_ps = act_ps;
                bank.bank_free_ps = cas_ps + ccd_ps;
            }
            BankOutcome::Conflict(act_ps) => {
                self.counters.row_conflicts += 1;
                self.counters.pre_commands += 1;
                self.counters.act_commands += 1;
                bank.active = true;
                bank.row = entry.row;
                bank.act_ps = act_ps;
                bank.bank_free_ps = cas_ps + ccd_ps;
            }
        }

        if self.chan_has_cas && self.chan_last_cas_write != is_write {
            if is_write {
                self.counters.rd_to_wr_turnarounds += 1;
            } else {
                self.counters.wr_to_rd_turnarounds += 1;
            }
        }
        self.chan_last_cas_ps = cas_ps;
        self.chan_last_cas_bg = entry.bank_group as usize;
        self.chan_last_cas_write = is_write;
        self.chan_has_cas = true;
        self.chan_bus_free_ps = cas_ps + self.ck(self.timing.burst_ck);

        let complete_ps = if is_write {
            self.counters.wr_commands += 1;
            self.counters.served_write_bytes += entry.bytes as u64;
            cas_ps + self.ck(self.timing.wl_ck + self.timing.burst_ck) + self.config.return_ps
        } else {
            self.counters.rd_commands += 1;
            self.counters.served_read_bytes += entry.bytes as u64;
            cas_ps + self.ck(self.timing.rl_ck + self.timing.burst_ck) + self.config.return_ps
        };

        self.push_in_flight(entry.internal_id, complete_ps);
        self.update_write_mode();
    }

    // =========================================================================
    // CommandLevel implementation
    // =========================================================================

    #[inline]
    fn refresh_due_ps(&self) -> u64 {
        self.refresh_next_index.saturating_mul(self.refresh_interval_ps)
    }

    fn pre_ready_ps(&self, bank: &BankState) -> u64 {
        let mut ready = bank.act_ps + self.ck(self.timing.nras_ck);
        if bank.has_rd_cas {
            ready = ready.max(bank.last_rd_cas_ps + self.ck(self.timing.nrtp_ck));
        }
        if bank.has_wr_cas {
            ready = ready.max(bank.last_wr_end_ps + self.ck(self.timing.nwr_ck));
        }
        if self.has_pre {
            ready = ready.max(self.last_pre_ps + self.ck(self.timing.nppd_ck));
        }
        ready
    }

    fn act_ready_ps(&self, bank_idx: usize) -> u64 {
        let bank = &self.banks[bank_idx];
        let mut ready = bank.ready_act_ps;
        if self.has_act {
            ready = ready.max(self.last_act_ps + self.ck(self.timing.nrrd_ck));
        }
        let bg = bank_idx / self.banks_per_group;
        if self.bg_has_act[bg] {
            ready = ready.max(self.bg_last_act_ps[bg] + self.ck(self.timing.nrrd_l_ck));
        }
        if self.act_history.len() >= 4 {
            if let Some(&oldest) = self.act_history.front() {
                ready = ready.max(oldest + self.ck(self.timing.nfaw_ck));
            }
        }
        if self.has_refpb {
            ready = ready.max(self.last_refpb_ps + self.timing.tpbr2act_ps);
        }
        ready
    }

    fn cas_ready_ps(&self, entry: &QueueEntry, is_write: bool) -> u64 {
        let bank = &self.banks[entry.bank as usize];
        let mut ready = entry
            .visible_ps
            .max(self.ca_free_ps)
            .max(bank.act_ps + self.ck(self.timing.nrcd_ck));
        let bg = entry.bank_group as usize;
        if self.bg_has_cas[bg] {
            let same_bg = if is_write {
                self.timing.nccd_l_wr_ck
            } else {
                self.timing.nccd_l_ck
            };
            ready = ready.max(self.bg_last_cas_ps[bg] + self.ck(same_bg));
        }
        if self.chan_has_cas {
            ready = ready.max(self.chan_bus_free_ps);
            if self.chan_last_cas_bg != bg {
                let cross_bg = if is_write {
                    self.timing.nccd_s_wr_ck
                } else {
                    self.timing.nccd_s_ck
                };
                ready = ready.max(self.chan_last_cas_ps + self.ck(cross_bg));
            }
            if self.chan_last_cas_write != is_write {
                let turnaround = if is_write {
                    self.timing.rd_to_wr_ck
                } else if self.chan_last_cas_bg == bg {
                    self.timing.wr_to_rd_l_ck
                } else {
                    self.timing.wr_to_rd_ck
                };
                ready = ready.max(self.chan_last_cas_ps + self.ck(turnaround));
            }
        }
        ready
    }

    /// Compute the bitmask of banks targeted by the next scheduled refresh command.
    fn refresh_target_mask(&self) -> u64 {
        match self.timing.refresh_mode {
            RefreshMode::PerBank => {
                let bank_idx = if matches!(
                    self.timing.standard,
                    DramStandard::Hbm3 | DramStandard::Hbm3e | DramStandard::Hbm4
                ) {
                    // Opportunistic least-busy-bank refresh selection (HBM3 / HBM3E / HBM4):
                    // prefer banks with zero queued requests and closed sense amplifiers.
                    let mut best = 0usize;
                    let mut best_rank = u32::MAX;
                    let mut best_used = 0u64;
                    let mut pending = self.all_banks_mask() & !self.refreshed_mask;
                    while pending != 0 {
                        let idx = pending.trailing_zeros() as usize;
                        pending &= pending - 1;
                        let bank = &self.banks[idx];
                        let rank = (if bank.queued != 0 { 2 } else { 0 })
                            + (if bank.active { 1 } else { 0 });
                        let used = bank.act_ps.max(bank.last_cas_ps);
                        if rank < best_rank || (rank == best_rank && used > best_used) {
                            best_rank = rank;
                            best_used = used;
                            best = idx;
                        }
                    }
                    best
                } else {
                    ((self.refresh_next_index - 1) % self.bank_count as u64) as usize
                };
                1u64 << bank_idx
            }
            RefreshMode::SameBank => {
                let sb_idx = ((self.refresh_next_index - 1) % self.banks_per_group as u64) as usize;
                let mut mask = 0u64;
                let mut b = sb_idx;
                while b < self.bank_count {
                    mask |= 1u64 << b;
                    b += self.banks_per_group;
                }
                mask
            }
            RefreshMode::AllBank => self.all_banks_mask(),
        }
    }

    fn pick_refresh_action(&self, target_mask: u64) -> CmdAction {
        let due = self.refresh_due_ps();
        let mut any_active = false;
        let mut max_pre_ready = 0u64;
        let mut max_act_ready = 0u64;

        let mut pending = target_mask;
        while pending != 0 {
            let idx = pending.trailing_zeros() as usize;
            pending &= pending - 1;
            let bank = &self.banks[idx];
            if bank.active {
                any_active = true;
                max_pre_ready = max_pre_ready.max(self.pre_ready_ps(bank));
            } else {
                max_act_ready = max_act_ready.max(bank.ready_act_ps);
            }
        }

        let first_bank = target_mask.trailing_zeros() as usize;
        if any_active {
            let ps = due.max(max_pre_ready).max(self.row_bus_free_ps());
            CmdAction {
                kind: CmdKind::RefreshPreMask,
                ps,
                bank: first_bank,
                bank_mask: target_mask,
                entry_index: 0,
            }
        } else {
            let mut ps = due.max(max_act_ready).max(self.row_bus_free_ps());
            match self.timing.refresh_mode {
                RefreshMode::PerBank | RefreshMode::SameBank => {
                    if self.has_refpb {
                        ps = ps.max(self.last_refpb_ps + self.timing.tpbr2pbr_ps);
                    }
                    CmdAction {
                        kind: CmdKind::RefPbOrSb,
                        ps,
                        bank: first_bank,
                        bank_mask: target_mask,
                        entry_index: 0,
                    }
                }
                RefreshMode::AllBank => CmdAction {
                    kind: CmdKind::RefAb,
                    ps,
                    bank: first_bank,
                    bank_mask: target_mask,
                    entry_index: 0,
                },
            }
        }
    }

    fn pick_timeout_action(&self) -> Option<CmdAction> {
        let mut channel_ready = self.row_bus_free_ps();
        if self.has_pre {
            channel_ready = channel_ready.max(self.last_pre_ps + self.ck(self.timing.nppd_ck));
        }
        let mut best: Option<CmdAction> = None;
        for (idx, bank) in self.banks.iter().enumerate() {
            if !bank.active {
                continue;
            }
            let idle_from = if bank.cas_since_act {
                bank.last_cas_ps
            } else {
                bank.act_ps
            };
            let timeout_ps = idle_from + self.ck(self.config.page_timeout_ck);
            let ready = timeout_ps.max(self.pre_ready_ps(bank)).max(channel_ready);
            if best.map_or(true, |b| ready < b.ps) {
                best = Some(CmdAction {
                    kind: CmdKind::TimeoutPre,
                    ps: ready,
                    bank: idx,
                    bank_mask: 1u64 << idx,
                    entry_index: 0,
                });
            }
        }
        best
    }

    fn pick_request_action(&self, refresh_target_mask: u64) -> Option<CmdAction> {
        let queue = if self.write_mode {
            &self.writes
        } else {
            &self.reads
        };
        if queue.is_empty() {
            return None;
        }
        let is_write = self.write_mode;
        let due = self.refresh_due_ps();

        let mut first_hit = [usize::MAX; 64];
        let mut first_other = [usize::MAX; 64];
        let mut hit_entries = 0u64;
        let mut other_entries = 0u64;

        for (idx, entry) in queue.iter().enumerate() {
            let b = entry.bank as usize;
            let bit = 1u64 << b;
            let bank = &self.banks[b];
            if bank.active && bank.row == entry.row {
                if (hit_entries & bit) == 0 {
                    hit_entries |= bit;
                    first_hit[b] = idx;
                }
            } else if (other_entries & bit) == 0 {
                other_entries |= bit;
                first_other[b] = idx;
            }
        }

        let mut best_hit: Option<(CmdAction, u64)> = None;
        let mut hit_banks = 0u64;

        let mut pending_hits = hit_entries;
        while pending_hits != 0 {
            let b = pending_hits.trailing_zeros() as usize;
            pending_hits &= pending_hits - 1;
            let bit = 1u64 << b;
            let idx = first_hit[b];
            let entry = &queue[idx];
            let ready = self.cas_ready_ps(entry, is_write);
            if (refresh_target_mask & bit) != 0 && ready >= due {
                continue;
            }
            hit_banks |= bit;
            if (other_entries & bit) != 0 && first_other[b] < idx {
                let aged_ps =
                    queue[first_other[b]].visible_ps + self.ck(self.config.starvation_cap_ck);
                if ready >= aged_ps {
                    continue;
                }
            }
            if best_hit.map_or(true, |(act, seq)| {
                ready < act.ps || (ready == act.ps && entry.seq < seq)
            }) {
                best_hit = Some((
                    CmdAction {
                        kind: CmdKind::RequestCas,
                        ps: ready,
                        bank: b,
                        bank_mask: bit,
                        entry_index: idx,
                    },
                    entry.seq,
                ));
            }
        }

        let mut best_other: Option<(CmdAction, u64)> = None;
        let mut pending_other = other_entries;
        while pending_other != 0 {
            let b = pending_other.trailing_zeros() as usize;
            pending_other &= pending_other - 1;
            let bit = 1u64 << b;
            let idx = first_other[b];
            let entry = &queue[idx];
            let bank = &self.banks[b];

            let (kind, ready) = if bank.active {
                let mut r = entry
                    .visible_ps
                    .max(self.row_bus_free_ps())
                    .max(self.pre_ready_ps(bank));
                if (hit_banks & bit) != 0 {
                    let aged_ps = entry.visible_ps + self.ck(self.config.starvation_cap_ck);
                    r = r.max(aged_ps);
                }
                (CmdKind::RequestPre, r)
            } else {
                let r = entry
                    .visible_ps
                    .max(self.row_bus_free_ps())
                    .max(self.act_ready_ps(b));
                (CmdKind::RequestAct, r)
            };

            if (refresh_target_mask & bit) != 0 && ready >= due {
                continue;
            }
            if best_other.map_or(true, |(act, seq)| {
                ready < act.ps || (ready == act.ps && entry.seq < seq)
            }) {
                best_other = Some((
                    CmdAction {
                        kind,
                        ps: ready,
                        bank: b,
                        bank_mask: bit,
                        entry_index: idx,
                    },
                    entry.seq,
                ));
            }
        }

        match (best_hit, best_other) {
            (Some((h, _)), Some((o, _))) => {
                if o.ps < h.ps {
                    Some(o)
                } else {
                    Some(h)
                }
            }
            (Some((h, _)), None) => Some(h),
            (None, Some((o, _))) => Some(o),
            (None, None) => None,
        }
    }

    fn pick_cmd_next(&self) -> Option<CmdAction> {
        let refresh_target_mask = self.refresh_target_mask();
        let mut best = self.pick_refresh_action(refresh_target_mask);
        if let Some(timeout) = self.pick_timeout_action() {
            if timeout.ps < best.ps {
                best = timeout;
            }
        }
        if let Some(req) = self.pick_request_action(refresh_target_mask) {
            if req.ps < best.ps {
                best = req;
            }
        }
        Some(best)
    }

    fn is_refresh_only_idle(&self) -> bool {
        if !self.reads.is_empty() || !self.writes.is_empty() {
            return false;
        }
        self.banks.iter().all(|b| !b.active)
    }

    /// Fast-forward idle refreshes up to `target_ps` in `O(steps_per_round)` worst case.
    fn settle_refresh_idle(&mut self, target_ps: u64) {
        if self.refresh_due_ps() > target_ps {
            return;
        }

        let steps_per_round = match self.timing.refresh_mode {
            RefreshMode::PerBank => self.bank_count,
            RefreshMode::SameBank => self.banks_per_group,
            RefreshMode::AllBank => 1,
        };

        // Advance to a clean round boundary first.
        let mut guard = 0usize;
        while self.refresh_due_ps() <= target_ps && guard < steps_per_round * 2 {
            let mask = self.refresh_target_mask();
            let act = self.pick_refresh_action(mask);
            if act.ps > target_ps {
                return;
            }
            self.execute_cmd(act);
            guard += 1;
            if self.refreshed_mask == 0 {
                break;
            }
        }

        // Skip complete intermediate refresh rounds in O(1) while preserving the final
        // full round + remainder to execute command-by-command so every bank's recovery
        // timestamp remains bit-exact.
        let due_now = self.refresh_due_ps();
        let ref_bus_ps = self.ck(self.timing.nca_ref_ck);
        let (min_step_ps, min_round_ps) = match self.timing.refresh_mode {
            RefreshMode::PerBank | RefreshMode::SameBank => (
                self.timing.tpbr2pbr_ps.max(ref_bus_ps),
                self.timing.trfcpb_ps,
            ),
            RefreshMode::AllBank => (
                self.timing.trfcab_ps.max(ref_bus_ps),
                self.timing.trfcab_ps,
            ),
        };
        let sr = steps_per_round as u64;
        let can_fast_forward = self.refreshed_mask == 0
            && due_now <= target_ps
            && self.refresh_interval_ps >= min_step_ps
            && self.refresh_interval_ps.saturating_mul(sr) >= min_round_ps
            && due_now >= self.row_bus_free_ps()
            && self.banks.iter().all(|b| b.ready_act_ps <= due_now);
        if can_fast_forward {
            let target_idx = target_ps / self.refresh_interval_ps;
            if target_idx >= self.refresh_next_index {
                let remaining = target_idx - self.refresh_next_index + 1;
                let rounds = remaining / sr;
                if rounds > 1 {
                    let skip_rounds = rounds - 1;
                    let skip_count = skip_rounds * sr;
                    self.refresh_next_index += skip_count;
                    let last_ps = (self.refresh_next_index - 1) * self.refresh_interval_ps;
                    match self.timing.refresh_mode {
                        RefreshMode::PerBank | RefreshMode::SameBank => {
                            self.counters.refpb_commands += skip_count;
                            self.last_refpb_ps = last_ps;
                            self.has_refpb = true;
                        }
                        RefreshMode::AllBank => {
                            self.counters.refab_commands += skip_count;
                        }
                    }
                    self.occupy_row_bus(last_ps + ref_bus_ps);
                    self.horizon_ps = self.horizon_ps.max(last_ps);
                }
            }
        }

        // Execute the final round + remainder individually.
        while self.refresh_due_ps() <= target_ps {
            let mask = self.refresh_target_mask();
            let act = self.pick_refresh_action(mask);
            if act.ps > target_ps {
                break;
            }
            self.execute_cmd(act);
        }
    }

    fn classify_entry(counters: &mut ChannelCounters, entry: &mut QueueEntry, kind: CmdKind) {
        if entry.classified {
            return;
        }
        entry.classified = true;
        match kind {
            CmdKind::RequestCas => counters.row_hits += 1,
            CmdKind::RequestAct => counters.row_misses += 1,
            _ => counters.row_conflicts += 1,
        }
    }

    fn execute_cmd(&mut self, act: CmdAction) {
        let ps = act.ps;
        self.horizon_ps = self.horizon_ps.max(ps);

        match act.kind {
            CmdKind::RefreshPreMask => {
                self.counters.refresh_pre_commands += 1;
                self.occupy_row_bus(ps + self.ck(self.timing.nca_pre_ck));
                let rp_ck = match self.timing.refresh_mode {
                    RefreshMode::AllBank => self.timing.nrpab_ck,
                    RefreshMode::PerBank | RefreshMode::SameBank => self.timing.nrppb_ck,
                };
                let rp = self.ck(rp_ck);
                let mut pending = act.bank_mask;
                while pending != 0 {
                    let b = pending.trailing_zeros() as usize;
                    pending &= pending - 1;
                    let bank = &mut self.banks[b];
                    if bank.active {
                        bank.active = false;
                        bank.ready_act_ps = bank.ready_act_ps.max(ps + rp);
                    }
                }
                self.last_pre_ps = ps;
                self.has_pre = true;
            }
            CmdKind::RefPbOrSb => {
                self.counters.refpb_commands += 1;
                self.occupy_row_bus(ps + self.ck(self.timing.nca_ref_ck));
                let trfcpb = self.timing.trfcpb_ps;
                let mut pending = act.bank_mask;
                while pending != 0 {
                    let b = pending.trailing_zeros() as usize;
                    pending &= pending - 1;
                    let bank = &mut self.banks[b];
                    bank.ready_act_ps = bank.ready_act_ps.max(ps + trfcpb);
                }
                self.last_refpb_ps = ps;
                self.has_refpb = true;
                self.refresh_next_index += 1;
                self.refreshed_mask |= act.bank_mask;
                if self.refreshed_mask == self.all_banks_mask() {
                    self.refreshed_mask = 0;
                }
            }
            CmdKind::RefAb => {
                self.counters.refab_commands += 1;
                self.occupy_row_bus(ps + self.ck(self.timing.nca_ref_ck));
                let trfcab = self.timing.trfcab_ps;
                for bank in &mut self.banks {
                    bank.ready_act_ps = bank.ready_act_ps.max(ps + trfcab);
                }
                self.refresh_next_index += 1;
                self.refreshed_mask = 0;
            }
            CmdKind::TimeoutPre => {
                self.counters.timeout_pre_commands += 1;
                self.occupy_row_bus(ps + self.ck(self.timing.nca_pre_ck));
                let rp = self.ck(self.timing.nrppb_ck);
                let bank = &mut self.banks[act.bank];
                bank.active = false;
                bank.ready_act_ps = bank.ready_act_ps.max(ps + rp);
                self.last_pre_ps = ps;
                self.has_pre = true;
            }
            CmdKind::RequestPre => {
                let queue = if self.write_mode {
                    &mut self.writes
                } else {
                    &mut self.reads
                };
                Self::classify_entry(
                    &mut self.counters,
                    &mut queue[act.entry_index],
                    CmdKind::RequestPre,
                );
                self.counters.pre_commands += 1;
                self.occupy_row_bus(ps + self.ck(self.timing.nca_pre_ck));
                let rp = self.ck(self.timing.nrppb_ck);
                let bank = &mut self.banks[act.bank];
                bank.active = false;
                bank.ready_act_ps = bank.ready_act_ps.max(ps + rp);
                self.last_pre_ps = ps;
                self.has_pre = true;
            }
            CmdKind::RequestAct => {
                let row = {
                    let queue = if self.write_mode {
                        &mut self.writes
                    } else {
                        &mut self.reads
                    };
                    let entry = &mut queue[act.entry_index];
                    Self::classify_entry(&mut self.counters, entry, CmdKind::RequestAct);
                    entry.row
                };
                self.counters.act_commands += 1;
                self.occupy_row_bus(ps + self.ck(self.timing.nca_act_ck));
                let rc = self.ck(self.timing.nrc_ck);
                let bank = &mut self.banks[act.bank];
                bank.active = true;
                bank.row = row;
                bank.act_ps = ps;
                bank.ready_act_ps = bank.ready_act_ps.max(ps + rc);
                bank.cas_since_act = false;
                bank.has_rd_cas = false;
                bank.has_wr_cas = false;

                let bg = act.bank / self.banks_per_group;
                self.bg_last_act_ps[bg] = ps;
                self.bg_has_act[bg] = true;
                self.last_act_ps = ps;
                self.has_act = true;
                self.act_history.push_back(ps);
                if self.act_history.len() > 4 {
                    self.act_history.pop_front();
                }
            }
            CmdKind::RequestCas => {
                let is_write = self.write_mode;
                let mut entry = if is_write {
                    self.writes.remove(act.entry_index)
                } else {
                    self.reads.remove(act.entry_index)
                };
                Self::classify_entry(&mut self.counters, &mut entry, CmdKind::RequestCas);
                self.ca_free_ps = ps + self.ck(self.timing.nca_cas_ck);

                if self.chan_has_cas && self.chan_last_cas_write != is_write {
                    if is_write {
                        self.counters.rd_to_wr_turnarounds += 1;
                    } else {
                        self.counters.wr_to_rd_turnarounds += 1;
                    }
                }

                let bg = entry.bank_group as usize;
                self.bg_last_cas_ps[bg] = ps;
                self.bg_has_cas[bg] = true;
                self.chan_last_cas_ps = ps;
                self.chan_last_cas_bg = bg;
                self.chan_last_cas_write = is_write;
                self.chan_has_cas = true;
                self.chan_bus_free_ps = ps + self.ck(self.timing.burst_ck);

                let complete_ps = if is_write {
                    let wr_end = ps + self.ck(self.timing.wl_ck + self.timing.burst_ck);
                    let bank = &mut self.banks[act.bank];
                    bank.last_cas_ps = ps;
                    bank.cas_since_act = true;
                    bank.queued -= 1;
                    bank.last_wr_end_ps = wr_end;
                    bank.has_wr_cas = true;
                    self.counters.wr_commands += 1;
                    self.counters.served_write_bytes += entry.bytes as u64;
                    wr_end + self.config.return_ps
                } else {
                    let bank = &mut self.banks[act.bank];
                    bank.last_cas_ps = ps;
                    bank.cas_since_act = true;
                    bank.queued -= 1;
                    bank.last_rd_cas_ps = ps;
                    bank.has_rd_cas = true;
                    self.counters.rd_commands += 1;
                    self.counters.served_read_bytes += entry.bytes as u64;
                    ps + self.ck(self.timing.rl_ck + self.timing.burst_ck) + self.config.return_ps
                };

                self.push_in_flight(entry.internal_id, complete_ps);
                self.update_write_mode();
            }
        }
    }
}

#[inline]
fn min_opt(a: Option<u64>, b: Option<u64>) -> Option<u64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

#[inline]
fn is_better_bank_action(cand: BankLevelAction, best: Option<BankLevelAction>) -> bool {
    match best {
        None => true,
        Some(b) => cand.cas_ps < b.cas_ps || (cand.cas_ps == b.cas_ps && cand.seq < b.seq),
    }
}
