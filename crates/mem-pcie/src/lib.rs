//! Host-to-device and memory-expansion link timing, full-duplex byte-rate serialization,
//! and system-scope flush barrier ordering (`PCIe 4.0`, `PCIe 5.0`, `PCIe 6.0 Flit`,
//! `CXL 3.0 .mem`, and `Coherent C2C`).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt;

/// Default accelerator / link reference clock in MHz.
pub const DEFAULT_GPU_CLOCK_MHZ: u32 = 1700;
/// Request packet / TLP header size in bytes.
pub const PCIE_REQUEST_HEADER_BYTES: u64 = 16;
/// Completion packet / TLP header size in bytes.
pub const PCIE_COMPLETION_HEADER_BYTES: u64 = 12;
/// Fixed-point fractional cycle bits (`1/1024` cycle precision).
pub const PCIE_FIXED_BITS: u32 = 10;

/// Scale whole cycles to fixed-point link time (`cycles << PCIE_FIXED_BITS`).
#[inline]
pub const fn pcie_time(cycles: u64) -> u64 {
    cycles << PCIE_FIXED_BITS
}

/// Convert fixed-point link time back to whole cycles (ceiling).
#[inline]
pub const fn pcie_cycles(fixed_time: u64) -> u64 {
    (fixed_time + (1u64 << PCIE_FIXED_BITS) - 1) >> PCIE_FIXED_BITS
}

/// Convert reference clock cycles at `clock_mhz` to picoseconds (floor).
#[inline]
pub const fn cycles_to_ps(cycles: u64, clock_mhz: u32) -> u64 {
    if clock_mhz == 0 {
        return 0;
    }
    ((cycles as u128 * 1_000_000u128) / (clock_mhz as u128)) as u64
}

/// Convert picoseconds to reference clock cycles at `clock_mhz` (ceiling).
#[inline]
pub const fn ps_to_cycles_ceil(ps: u64, clock_mhz: u32) -> u64 {
    if clock_mhz == 0 {
        return 0;
    }
    ((ps as u128 * clock_mhz as u128 + 999_999u128) / 1_000_000u128) as u64
}

/// Host / memory-expansion interconnect protocol preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HostLinkProtocol {
    /// PCIe 4.0 x16 (16.0 GT/s NRZ, 128b/130b + DLLP/TLP framing, 31.508 GB/s per direction).
    Pcie4,
    /// PCIe 5.0 x16 (32.0 GT/s NRZ, 128b/130b + DLLP/TLP framing, 63.015 GB/s per direction).
    Pcie5,
    /// PCIe 6.0 x16 Flit Mode (64.0 GT/s PAM4, 256 B Flit, 117.300 GB/s per direction).
    Pcie6Flit,
    /// CXL 3.0 `.mem` x16 (64.0 GT/s PAM4, 256 B Flit HDM memory-expansion, 121.000 GB/s per direction).
    Cxl3Mem,
    /// Coherent Chip-to-Chip Interconnect (450.000 GB/s per direction, low-latency coherent fabric).
    CoherentC2c,
}

impl HostLinkProtocol {
    /// All five supported host / memory-expansion protocols in canonical order.
    pub const ALL: [HostLinkProtocol; 5] = [
        Self::Pcie4,
        Self::Pcie5,
        Self::Pcie6Flit,
        Self::Cxl3Mem,
        Self::CoherentC2c,
    ];

    /// Human-readable display name.
    #[inline]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Pcie4 => "PCIe 4.0 x16",
            Self::Pcie5 => "PCIe 5.0 x16",
            Self::Pcie6Flit => "PCIe 6.0 x16 Flit",
            Self::Cxl3Mem => "CXL 3.0 .mem x16",
            Self::CoherentC2c => "Coherent C2C",
        }
    }

    /// Lowercase CLI / configuration slug.
    #[inline]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::Pcie4 => "pcie4",
            Self::Pcie5 => "pcie5",
            Self::Pcie6Flit => "pcie6_flit",
            Self::Cxl3Mem => "cxl3_mem",
            Self::CoherentC2c => "coherent_c2c",
        }
    }

    /// Parse a case-insensitive slug, shorthand, or full display name.
    pub fn parse(s: &str) -> Option<Self> {
        let trimmed = s.trim();
        for proto in Self::ALL {
            if trimmed.eq_ignore_ascii_case(proto.slug())
                || trimmed.eq_ignore_ascii_case(proto.name())
            {
                return Some(proto);
            }
        }
        if trimmed.eq_ignore_ascii_case("pcie4_x16") || trimmed.eq_ignore_ascii_case("pcie4-x16") {
            Some(Self::Pcie4)
        } else if trimmed.eq_ignore_ascii_case("pcie5_x16")
            || trimmed.eq_ignore_ascii_case("pcie5-x16")
        {
            Some(Self::Pcie5)
        } else if trimmed.eq_ignore_ascii_case("pcie6")
            || trimmed.eq_ignore_ascii_case("pcie6-flit")
            || trimmed.eq_ignore_ascii_case("pcie6_x16")
            || trimmed.eq_ignore_ascii_case("pcie6-x16")
        {
            Some(Self::Pcie6Flit)
        } else if trimmed.eq_ignore_ascii_case("cxl3")
            || trimmed.eq_ignore_ascii_case("cxl3-mem")
            || trimmed.eq_ignore_ascii_case("cxl3_mem_x16")
        {
            Some(Self::Cxl3Mem)
        } else if trimmed.eq_ignore_ascii_case("c2c")
            || trimmed.eq_ignore_ascii_case("coherent-c2c")
        {
            Some(Self::CoherentC2c)
        } else {
            None
        }
    }
}

impl fmt::Display for HostLinkProtocol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Configuration for a bidirectional host / memory-expansion link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcieLinkConfig {
    /// Reference accelerator clock frequency in MHz (default 1700 MHz).
    pub clock_mhz: u32,
    /// Approximate per-direction byte rate in bytes per reference clock cycle.
    pub bytes_per_cycle: u32,
    /// Optional exact bytes/second override (if 0, derived from `bytes_per_cycle * clock_mhz * 1e6`).
    pub bytes_per_second: u64,
    /// Additional physical/link framing overhead per packet (8 B for PCIe 4.0/5.0, 0 B in flit mode).
    pub tlp_framing_bytes: u32,
    /// Base round-trip host read latency in reference clock cycles.
    pub read_latency_cycles: u32,
    /// Base non-posted/acknowledged host write latency in reference clock cycles.
    pub write_latency_cycles: u32,
    /// Base system-scope flush round-trip latency in reference clock cycles.
    pub flush_latency_cycles: u32,
}

impl PcieLinkConfig {
    /// PCIe 4.0 x16 link profile (31.508 GB/s per direction, 8 B DLLP/framing overhead).
    pub const fn pcie4_x16() -> Self {
        Self {
            clock_mhz: DEFAULT_GPU_CLOCK_MHZ,
            bytes_per_cycle: 19,
            bytes_per_second: 31_508_000_000,
            tlp_framing_bytes: 8,
            read_latency_cycles: 2380,
            write_latency_cycles: 1190,
            flush_latency_cycles: 680,
        }
    }

    /// PCIe 5.0 x16 link profile (63.015 GB/s per direction, 8 B DLLP/framing overhead).
    pub const fn pcie5_x16() -> Self {
        Self {
            clock_mhz: DEFAULT_GPU_CLOCK_MHZ,
            bytes_per_cycle: 37,
            bytes_per_second: 63_015_000_000,
            tlp_framing_bytes: 8,
            read_latency_cycles: 2040,
            write_latency_cycles: 1020,
            flush_latency_cycles: 560,
        }
    }

    /// PCIe 6.0 x16 Flit-mode link profile (117.300 GB/s per direction, 0 B extra framing).
    pub const fn pcie6_x16() -> Self {
        Self {
            clock_mhz: DEFAULT_GPU_CLOCK_MHZ,
            bytes_per_cycle: 69,
            bytes_per_second: 117_300_000_000,
            tlp_framing_bytes: 0,
            read_latency_cycles: 1735,
            write_latency_cycles: 868,
            flush_latency_cycles: 462,
        }
    }

    /// CXL 3.0 `.mem` x16 memory-expansion profile (121.000 GB/s per direction, low-latency HDM flits).
    pub const fn cxl3_mem_x16() -> Self {
        Self {
            clock_mhz: DEFAULT_GPU_CLOCK_MHZ,
            bytes_per_cycle: 71,
            bytes_per_second: 121_000_000_000,
            tlp_framing_bytes: 0,
            read_latency_cycles: 425,
            write_latency_cycles: 220,
            flush_latency_cycles: 180,
        }
    }

    /// Coherent Chip-to-Chip interconnect profile (450.000 GB/s per direction, 150 ns read RTT).
    pub const fn coherent_c2c() -> Self {
        Self {
            clock_mhz: DEFAULT_GPU_CLOCK_MHZ,
            bytes_per_cycle: 265,
            bytes_per_second: 450_000_000_000,
            tlp_framing_bytes: 0,
            read_latency_cycles: 255,
            write_latency_cycles: 136,
            flush_latency_cycles: 102,
        }
    }

    /// Return the default [`PcieLinkConfig`] preset for `proto`.
    #[inline]
    pub const fn for_protocol(proto: HostLinkProtocol) -> Self {
        match proto {
            HostLinkProtocol::Pcie4 => Self::pcie4_x16(),
            HostLinkProtocol::Pcie5 => Self::pcie5_x16(),
            HostLinkProtocol::Pcie6Flit => Self::pcie6_x16(),
            HostLinkProtocol::Cxl3Mem => Self::cxl3_mem_x16(),
            HostLinkProtocol::CoherentC2c => Self::coherent_c2c(),
        }
    }

    /// Effective per-direction link bandwidth in bytes per second.
    #[inline]
    pub const fn effective_bytes_per_second(&self) -> u64 {
        if self.bytes_per_second > 0 {
            self.bytes_per_second
        } else {
            self.bytes_per_cycle as u64 * self.clock_mhz as u64 * 1_000_000
        }
    }
}

impl Default for PcieLinkConfig {
    fn default() -> Self {
        Self::pcie6_x16()
    }
}

/// Kind of host / memory-expansion link transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PcieOp {
    /// Host memory read (outbound request packet + latency + inbound completion payload).
    Read,
    /// Posted host memory write (outbound request + payload packet).
    Write,
    /// Non-posted / acknowledged host memory write (outbound packet + write latency).
    WriteAck,
    /// System-scope host memory flush (zero-byte barrier ordered behind all prior outbound writes).
    Flush,
}

/// Asynchronous host link request submitted to [`PcieLink::submit`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcieRequest {
    pub tag: u64,
    pub op: PcieOp,
    pub bytes: u64,
    pub submit_ps: u64,
}

/// Completed host link transfer produced by [`PcieLink::drain_completions`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcieCompletion {
    pub tag: u64,
    pub complete_cycle: u64,
    pub complete_ps: u64,
}

/// Cumulative telemetry for [`PcieLink`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PcieLinkStats {
    pub read_requests: u64,
    pub write_requests: u64,
    pub flush_requests: u64,
    pub read_bytes: u64,
    pub write_bytes: u64,
    pub total_read_cycles: u64,
    pub total_write_cycles: u64,
    pub total_flush_cycles: u64,
    pub outbound_busy_fixed: u64,
    pub inbound_busy_fixed: u64,
}

impl PcieLinkStats {
    /// Average read completion latency in reference clock cycles.
    pub fn avg_read_cycles(&self) -> f64 {
        if self.read_requests == 0 {
            0.0
        } else {
            self.total_read_cycles as f64 / self.read_requests as f64
        }
    }

    /// Average write completion latency in reference clock cycles.
    pub fn avg_write_cycles(&self) -> f64 {
        if self.write_requests == 0 {
            0.0
        } else {
            self.total_write_cycles as f64 / self.write_requests as f64
        }
    }

    /// Average flush completion latency in reference clock cycles.
    pub fn avg_flush_cycles(&self) -> f64 {
        if self.flush_requests == 0 {
            0.0
        } else {
            self.total_flush_cycles as f64 / self.flush_requests as f64
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct ScheduledCompletion {
    complete_ps: u64,
    seq: u64,
    tag: u64,
    complete_cycle: u64,
}

/// Full-duplex host / memory-expansion link timing model.
///
/// Tracks independent outbound (Device -> Host) and inbound (Host -> Device) byte-rate
/// serialization cursors in fixed-point reference cycles, preserving posted-write
/// vs flush ordering (`Flush` travels behind all prior outbound writes before
/// incurring `flush_latency_cycles` and returning on the inbound channel).
pub struct PcieLink {
    config: PcieLinkConfig,
    outbound_free_fixed: u64,
    inbound_free_fixed: u64,
    now_ps: u64,
    next_seq: u64,
    in_flight: BinaryHeap<Reverse<ScheduledCompletion>>,
    ready: Vec<PcieCompletion>,
    stats: PcieLinkStats,
}

impl PcieLink {
    /// Create a new host link with the supplied configuration.
    pub fn new(config: PcieLinkConfig) -> Self {
        Self {
            config,
            outbound_free_fixed: 0,
            inbound_free_fixed: 0,
            now_ps: 0,
            next_seq: 0,
            in_flight: BinaryHeap::new(),
            ready: Vec::new(),
            stats: PcieLinkStats::default(),
        }
    }

    /// Create a PCIe 4.0 x16 link.
    pub fn pcie4_x16() -> Self {
        Self::new(PcieLinkConfig::pcie4_x16())
    }

    /// Create a PCIe 5.0 x16 link.
    pub fn pcie5_x16() -> Self {
        Self::new(PcieLinkConfig::pcie5_x16())
    }

    /// Create a PCIe 6.0 x16 Flit-mode link.
    pub fn pcie6_x16() -> Self {
        Self::new(PcieLinkConfig::pcie6_x16())
    }

    /// Create a CXL 3.0 `.mem` x16 link.
    pub fn cxl3_mem_x16() -> Self {
        Self::new(PcieLinkConfig::cxl3_mem_x16())
    }

    /// Create a Coherent Chip-to-Chip link.
    pub fn coherent_c2c() -> Self {
        Self::new(PcieLinkConfig::coherent_c2c())
    }

    /// Create a link configured for `proto`.
    pub fn for_protocol(proto: HostLinkProtocol) -> Self {
        Self::new(PcieLinkConfig::for_protocol(proto))
    }

    /// Link configuration.
    #[inline]
    pub fn config(&self) -> &PcieLinkConfig {
        &self.config
    }

    /// Cumulative link statistics.
    #[inline]
    pub fn stats(&self) -> PcieLinkStats {
        self.stats
    }

    /// Current outbound serialization cursor in fixed-point cycles.
    #[inline]
    pub fn outbound_free_fixed(&self) -> u64 {
        self.outbound_free_fixed
    }

    /// Current inbound serialization cursor in fixed-point cycles.
    #[inline]
    pub fn inbound_free_fixed(&self) -> u64 {
        self.inbound_free_fixed
    }

    /// Link occupancy duration in fixed-point cycles for `bytes` on one direction.
    #[inline]
    pub fn occupancy_fixed(&self, bytes: u64) -> u64 {
        let bps = self.config.effective_bytes_per_second() as u128;
        if bps == 0 || bytes == 0 {
            return 0;
        }
        let cycles_per_sec = self.config.clock_mhz as u128 * 1_000_000u128;
        let num = ((bytes as u128) << PCIE_FIXED_BITS) * cycles_per_sec + bps - 1;
        (num / bps) as u64
    }

    /// Serialize `bytes` onto the outbound direction starting no earlier than `time_fixed`.
    #[inline]
    pub fn send_fixed(&mut self, time_fixed: u64, bytes: u64) -> u64 {
        let occ = self.occupancy_fixed(bytes);
        self.outbound_free_fixed = self.outbound_free_fixed.max(time_fixed).saturating_add(occ);
        self.stats.outbound_busy_fixed = self.stats.outbound_busy_fixed.saturating_add(occ);
        self.outbound_free_fixed
    }

    /// Serialize `bytes` onto the inbound direction starting no earlier than `time_fixed`.
    #[inline]
    pub fn receive_fixed(&mut self, time_fixed: u64, bytes: u64) -> u64 {
        let occ = self.occupancy_fixed(bytes);
        self.inbound_free_fixed = self.inbound_free_fixed.max(time_fixed).saturating_add(occ);
        self.stats.inbound_busy_fixed = self.stats.inbound_busy_fixed.saturating_add(occ);
        self.inbound_free_fixed
    }

    /// Submit a host memory read at `start_cycle`; returns the completion cycle.
    ///
    /// Outbound sends `framing + 16 B` request header, waits `read_latency_cycles`,
    /// then inbound serializes `framing + 12 B + payload_bytes`.
    pub fn submit_read_cycle(&mut self, start_cycle: u64, payload_bytes: u64) -> u64 {
        let framing = self.config.tlp_framing_bytes as u64;
        let req_depart = self.send_fixed(
            pcie_time(start_cycle),
            framing + PCIE_REQUEST_HEADER_BYTES,
        );
        let rsp_arrive =
            req_depart.saturating_add(pcie_time(self.config.read_latency_cycles as u64));
        let done_fixed = self.receive_fixed(
            rsp_arrive,
            framing + PCIE_COMPLETION_HEADER_BYTES + payload_bytes,
        );
        let done_cycle = pcie_cycles(done_fixed);
        self.stats.read_requests += 1;
        self.stats.read_bytes += payload_bytes;
        self.stats.total_read_cycles += done_cycle.saturating_sub(start_cycle);
        done_cycle
    }

    /// Submit a posted host memory write at `start_cycle`; returns the cycle when its packet leaves the link.
    pub fn submit_write_cycle(&mut self, start_cycle: u64, payload_bytes: u64) -> u64 {
        let framing = self.config.tlp_framing_bytes as u64;
        let done_fixed = self.send_fixed(
            pcie_time(start_cycle),
            framing + PCIE_REQUEST_HEADER_BYTES + payload_bytes,
        );
        let done_cycle = pcie_cycles(done_fixed);
        self.stats.write_requests += 1;
        self.stats.write_bytes += payload_bytes;
        self.stats.total_write_cycles += done_cycle.saturating_sub(start_cycle);
        done_cycle
    }

    /// Submit an acknowledged host memory write at `start_cycle` (outbound serialization + `write_latency_cycles`).
    pub fn submit_write_ack_cycle(&mut self, start_cycle: u64, payload_bytes: u64) -> u64 {
        let framing = self.config.tlp_framing_bytes as u64;
        let depart_fixed = self.send_fixed(
            pcie_time(start_cycle),
            framing + PCIE_REQUEST_HEADER_BYTES + payload_bytes,
        );
        let done_fixed =
            depart_fixed.saturating_add(pcie_time(self.config.write_latency_cycles as u64));
        let done_cycle = pcie_cycles(done_fixed);
        self.stats.write_requests += 1;
        self.stats.write_bytes += payload_bytes;
        self.stats.total_write_cycles += done_cycle.saturating_sub(start_cycle);
        done_cycle
    }

    /// Submit a system-scope host flush barrier at `start_cycle`; returns the completion cycle.
    ///
    /// Ordered strictly behind all prior outbound posted writes on the outbound channel,
    /// followed by `flush_latency_cycles` and an inbound completion header.
    pub fn submit_flush_cycle(&mut self, start_cycle: u64) -> u64 {
        let framing = self.config.tlp_framing_bytes as u64;
        let req_depart = self.send_fixed(
            pcie_time(start_cycle),
            framing + PCIE_REQUEST_HEADER_BYTES,
        );
        let rsp_arrive =
            req_depart.saturating_add(pcie_time(self.config.flush_latency_cycles as u64));
        let done_fixed = self.receive_fixed(rsp_arrive, framing + PCIE_COMPLETION_HEADER_BYTES);
        let done_cycle = pcie_cycles(done_fixed);
        self.stats.flush_requests += 1;
        self.stats.total_flush_cycles += done_cycle.saturating_sub(start_cycle);
        done_cycle
    }

    /// Submit a host read at `submit_ps` and return its completion timestamp in picoseconds.
    pub fn submit_read_ps(&mut self, submit_ps: u64, payload_bytes: u64) -> u64 {
        let start_cycle = ps_to_cycles_ceil(submit_ps, self.config.clock_mhz);
        let done_cycle = self.submit_read_cycle(start_cycle, payload_bytes);
        cycles_to_ps(done_cycle, self.config.clock_mhz).max(submit_ps)
    }

    /// Submit a posted host write at `submit_ps` and return its completion timestamp in picoseconds.
    pub fn submit_write_ps(&mut self, submit_ps: u64, payload_bytes: u64) -> u64 {
        let start_cycle = ps_to_cycles_ceil(submit_ps, self.config.clock_mhz);
        let done_cycle = self.submit_write_cycle(start_cycle, payload_bytes);
        cycles_to_ps(done_cycle, self.config.clock_mhz).max(submit_ps)
    }

    /// Submit a host flush at `submit_ps` and return its completion timestamp in picoseconds.
    pub fn submit_flush_ps(&mut self, submit_ps: u64) -> u64 {
        let start_cycle = ps_to_cycles_ceil(submit_ps, self.config.clock_mhz);
        let done_cycle = self.submit_flush_cycle(start_cycle);
        cycles_to_ps(done_cycle, self.config.clock_mhz).max(submit_ps)
    }

    /// Submit an asynchronous event-driven host link request.
    pub fn submit(&mut self, req: PcieRequest) {
        let start_cycle = ps_to_cycles_ceil(req.submit_ps, self.config.clock_mhz);
        let complete_cycle = match req.op {
            PcieOp::Read => self.submit_read_cycle(start_cycle, req.bytes),
            PcieOp::Write => self.submit_write_cycle(start_cycle, req.bytes),
            PcieOp::WriteAck => self.submit_write_ack_cycle(start_cycle, req.bytes),
            PcieOp::Flush => self.submit_flush_cycle(start_cycle),
        };
        let complete_ps = cycles_to_ps(complete_cycle, self.config.clock_mhz).max(req.submit_ps);
        let seq = self.next_seq;
        self.next_seq += 1;
        self.in_flight.push(Reverse(ScheduledCompletion {
            complete_ps,
            seq,
            tag: req.tag,
            complete_cycle,
        }));
    }

    /// Timestamp of the next pending completion event, or `None` if idle.
    #[inline]
    pub fn next_event_ps(&self) -> Option<u64> {
        self.in_flight.peek().map(|r| r.0.complete_ps)
    }

    /// Advance the link clock to `now_ps`, releasing all completions with `complete_ps <= now_ps`.
    pub fn step_to(&mut self, now_ps: u64) {
        if now_ps > self.now_ps {
            self.now_ps = now_ps;
        }
        while let Some(&Reverse(top)) = self.in_flight.peek() {
            if top.complete_ps > self.now_ps {
                break;
            }
            self.in_flight.pop();
            self.ready.push(PcieCompletion {
                tag: top.tag,
                complete_cycle: top.complete_cycle,
                complete_ps: top.complete_ps,
            });
        }
    }

    /// Drain all completed transfers released up to the current clock.
    pub fn drain_completions(&mut self) -> Vec<PcieCompletion> {
        std::mem::take(&mut self.ready)
    }
}

impl Default for PcieLink {
    fn default() -> Self {
        Self::pcie6_x16()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_five_host_protocols_roundtrip_and_scale() {
        assert_eq!(HostLinkProtocol::ALL.len(), 5);
        let mut prev_bps = 0u64;
        for proto in HostLinkProtocol::ALL {
            assert_eq!(HostLinkProtocol::parse(proto.slug()), Some(proto));
            assert_eq!(HostLinkProtocol::parse(proto.name()), Some(proto));
            let cfg = PcieLinkConfig::for_protocol(proto);
            let bps = cfg.effective_bytes_per_second();
            assert!(bps > prev_bps);
            prev_bps = bps;
        }
        assert_eq!(PcieLinkConfig::default(), PcieLinkConfig::pcie6_x16());
    }
}
