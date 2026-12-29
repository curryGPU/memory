//! Timing profiles, channel configurations, remote-ingress settings, and telemetry
//! types across ten JEDEC DRAM, HBM, GDDR, and LPDDR memory standards.

use std::fmt;

use mem_addr::{AddrConfigError, AddressMapConfig, DramStandard};

/// Simulation fidelity level for the memory subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MemoryFidelity {
    /// Fixed pipeline latency (`front_ps + return_ps`), unbounded channel bandwidth.
    Ideal,
    /// Per-channel peak data-bus serialization + base DRAM read/write core latency.
    Bandwidth,
    /// Per-bank row-buffer hit/miss/conflict (`tRCD`/`tRP`/`tRAS`/`tCL`) + FR-FCFS arbitration.
    BankLevel,
    /// Cycle-accurate command state machine (`ACT`/`RD`/`WR`/`PRE`/`REF`, `tRRD_S/L`, `tFAW`,
    /// `tCCD_S/L`, row/col CA occupancy, DQ bus occupancy, write-watermark turnaround).
    CommandLevel,
}

/// DRAM refresh command granularity mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RefreshMode {
    /// Per-bank refresh (`REFpb`): refreshes one bank at a time while other banks remain active.
    PerBank,
    /// Same-bank refresh (`REFsb`, JESD79-5): refreshes one bank index simultaneously across all bank groups.
    SameBank,
    /// All-bank refresh (`REFab`): precharges and refreshes all banks in the channel together.
    AllBank,
}

impl RefreshMode {
    /// Short JEDEC mnemonic for this refresh mode.
    #[inline]
    pub const fn name(self) -> &'static str {
        match self {
            Self::PerBank => "REFpb",
            Self::SameBank => "REFsb",
            Self::AllBank => "REFab",
        }
    }
}

impl fmt::Display for RefreshMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Memory request operation type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MemOp {
    Read,
    Write,
    Atomic,
}

/// Asynchronous memory request submitted to [`crate::MemorySystem`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemRequest {
    pub tag: u64,
    pub addr: u64,
    pub bytes: u32,
    pub op: MemOp,
    pub submit_ps: u64,
}

/// Completed memory request returned by [`crate::MemorySystem::drain_completions`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemCompletion {
    pub tag: u64,
    pub complete_ps: u64,
}

/// Error returned when submitting a request fails.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SubmitError {
    /// Target channel read or write queue is full (backpressure).
    QueueFull,
    /// Remote ingress queue is full (backpressure).
    RemoteIngressFull,
    /// Request timestamp is earlier than the system's committed clock horizon.
    NonMonotonicTimestamp,
    /// Request address is not aligned to the channel sector granularity.
    MisalignedAddress,
    /// Request byte size is zero.
    ZeroSize,
}

impl fmt::Display for SubmitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::QueueFull => write!(f, "memory channel request queue is full"),
            Self::RemoteIngressFull => write!(f, "remote ingress request queue is full"),
            Self::NonMonotonicTimestamp => {
                write!(f, "request submit_ps precedes current simulation horizon")
            }
            Self::MisalignedAddress => write!(f, "request address is not sector aligned"),
            Self::ZeroSize => write!(f, "request byte length must be non-zero"),
        }
    }
}

impl std::error::Error for SubmitError {}

/// Configuration validation error.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigError {
    Addr(AddrConfigError),
    InvalidTiming(&'static str),
    InvalidChannel(&'static str),
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Addr(e) => write!(f, "address map error: {e}"),
            Self::InvalidTiming(msg) => write!(f, "invalid DRAM timing: {msg}"),
            Self::InvalidChannel(msg) => write!(f, "invalid channel config: {msg}"),
        }
    }
}

impl std::error::Error for ConfigError {}

impl From<AddrConfigError> for ConfigError {
    fn from(err: AddrConfigError) -> Self {
        Self::Addr(err)
    }
}

#[inline]
const fn ck_ceil(ps: u64, tck_ps: u64) -> u32 {
    ((ps + tck_ps - 1) / tck_ps) as u32
}

/// JEDEC DRAM / HBM / GDDR / LPDDR AC timing and refresh profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DramTimingConfig {
    pub standard: DramStandard,
    pub tck_ps: u64,
    pub burst_ck: u32,
    pub nrcd_ck: u32,
    pub nrppb_ck: u32,
    pub nrpab_ck: u32,
    pub nras_ck: u32,
    pub nrc_ck: u32,
    pub nfaw_ck: u32,
    /// Cross-bank-group ACT-to-ACT minimum spacing (`tRRD_S`) in CK cycles.
    pub nrrd_ck: u32,
    /// Same-bank-group ACT-to-ACT minimum spacing (`tRRD_L >= tRRD_S`) in CK cycles.
    pub nrrd_l_ck: u32,
    pub nccd_s_ck: u32,
    pub nccd_l_ck: u32,
    pub nccd_s_wr_ck: u32,
    pub nccd_l_wr_ck: u32,
    pub rl_ck: u32,
    pub wl_ck: u32,
    pub nrtp_ck: u32,
    pub nwr_ck: u32,
    pub nwtr_s_ck: u32,
    pub nwtr_l_ck: u32,
    pub nppd_ck: u32,
    pub rd_to_wr_ck: u32,
    pub wr_to_rd_ck: u32,
    pub wr_to_rd_l_ck: u32,
    pub nca_act_ck: u32,
    pub nca_cas_ck: u32,
    pub nca_pre_ck: u32,
    pub nca_ref_ck: u32,
    pub refresh_mode: RefreshMode,
    pub trefi_ps: u64,
    pub trfcpb_ps: u64,
    pub tpbr2pbr_ps: u64,
    pub tpbr2act_ps: u64,
    pub trfcab_ps: u64,
}

impl DramTimingConfig {
    /// JEDEC HBM2-2000 timing profile (JESD235B, 1.0 GHz CK, 2.0 Gbps/pin).
    pub const fn hbm2_2000() -> Self {
        Self {
            standard: DramStandard::Hbm2,
            tck_ps: 1000,
            burst_ck: 2,
            nrcd_ck: 14,
            nrppb_ck: 14,
            nrpab_ck: 16,
            nras_ck: 33,
            nrc_ck: 47,
            nfaw_ck: 16,
            nrrd_ck: 4,
            nrrd_l_ck: 6,
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: 18,
            wl_ck: 7,
            nrtp_ck: 6,
            nwr_ck: 16,
            nwtr_s_ck: 4,
            nwtr_l_ck: 8,
            nppd_ck: 2,
            rd_to_wr_ck: 15,
            wr_to_rd_ck: 13,
            wr_to_rd_l_ck: 17,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_900_000,
            trfcpb_ps: 160_000,
            tpbr2pbr_ps: 90_000,
            tpbr2act_ps: 8_000,
            trfcab_ps: 260_000,
        }
    }

    /// JEDEC HBM2E-3600 timing profile (JESD235D, 1.8 GHz CK, 3.6 Gbps/pin).
    pub const fn hbm2e_3600() -> Self {
        let tck = 556u64;
        let nrcd_ck = ck_ceil(14_000, tck);
        let nrppb_ck = ck_ceil(14_000, tck);
        let nrpab_ck = ck_ceil(16_000, tck);
        let nras_ck = ck_ceil(33_000, tck);
        let nrc_ck = nras_ck + nrppb_ck;
        Self {
            standard: DramStandard::Hbm2e,
            tck_ps: tck,
            burst_ck: 2,
            nrcd_ck,
            nrppb_ck,
            nrpab_ck,
            nras_ck,
            nrc_ck,
            nfaw_ck: ck_ceil(20_000, tck),
            nrrd_ck: ck_ceil(4_000, tck),
            nrrd_l_ck: ck_ceil(6_000, tck),
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: ck_ceil(16_000, tck),
            wl_ck: ck_ceil(6_000, tck),
            nrtp_ck: ck_ceil(6_000, tck),
            nwr_ck: ck_ceil(16_000, tck),
            nwtr_s_ck: ck_ceil(5_000, tck),
            nwtr_l_ck: ck_ceil(8_000, tck),
            nppd_ck: 2,
            rd_to_wr_ck: 22,
            wr_to_rd_ck: 22,
            wr_to_rd_l_ck: 28,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_900_000,
            trfcpb_ps: 180_000,
            tpbr2pbr_ps: 75_000,
            tpbr2act_ps: 8_000,
            trfcab_ps: 350_000,
        }
    }

    /// JEDEC HBM3-6400 timing profile (JESD238, 1.6 GHz CK / 3.2 GHz WCK, 6.4 Gbps/pin).
    pub const fn hbm3_6400() -> Self {
        let tck = 625u64;
        let nrcd_ck = ck_ceil(14_000, tck);
        let nrppb_ck = ck_ceil(14_000, tck);
        let nrpab_ck = ck_ceil(15_000, tck);
        let nras_ck = ck_ceil(34_000, tck);
        let nrc_ck = nras_ck + nrppb_ck;
        Self {
            standard: DramStandard::Hbm3,
            tck_ps: tck,
            burst_ck: 2,
            nrcd_ck,
            nrppb_ck,
            nrpab_ck,
            nras_ck,
            nrc_ck,
            nfaw_ck: ck_ceil(25_000, tck),
            nrrd_ck: ck_ceil(4_000, tck),
            nrrd_l_ck: ck_ceil(6_000, tck),
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: ck_ceil(15_000, tck),
            wl_ck: ck_ceil(5_000, tck),
            nrtp_ck: ck_ceil(6_000, tck),
            nwr_ck: ck_ceil(16_000, tck),
            nwtr_s_ck: ck_ceil(6_000, tck),
            nwtr_l_ck: ck_ceil(8_000, tck),
            nppd_ck: 2,
            rd_to_wr_ck: 21,
            wr_to_rd_ck: 20,
            wr_to_rd_l_ck: 23,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_900_000,
            trfcpb_ps: 190_000,
            tpbr2pbr_ps: 8_000,
            tpbr2act_ps: 8_000,
            trfcab_ps: 410_000,
        }
    }

    /// Parameterized JEDEC HBM3E-12H timing profile (JESD238A) for a given command clock period `tck_ps`.
    pub const fn hbm3e(tck_ps: u64) -> Self {
        let tck = if tck_ps == 0 { 417 } else { tck_ps };
        let nrcd_ck = ck_ceil(14_000, tck);
        let nrppb_ck = ck_ceil(14_000, tck);
        let nrpab_ck = ck_ceil(14_000, tck);
        let nras_ck = ck_ceil(34_000, tck);
        let nrc_ck = nras_ck + nrppb_ck;
        let nfaw_ck = ck_ceil(30_000, tck);
        let nrrd_ck = ck_ceil(4_000, tck);
        let nrrd_l_raw = ck_ceil(6_000, tck);
        let nrrd_l_ck = if nrrd_l_raw > nrrd_ck {
            nrrd_l_raw
        } else {
            nrrd_ck
        };
        let nccd_s_ck = 2;
        let ccd_l_calc = ck_ceil(2_500, tck);
        let nccd_l_ck = if ccd_l_calc > 4 { ccd_l_calc } else { 4 };
        let rl_ck = ck_ceil(14_000, tck);
        let wl_ck = ck_ceil(4_000, tck);
        let burst_ck = 2;
        let nrtp_ck = ck_ceil(6_000, tck);
        let nwr_ck = ck_ceil(16_000, tck);
        let nwtr_s_ck = ck_ceil(6_000, tck);
        let nwtr_l_ck = ck_ceil(8_000, tck);
        let nppd_ck = 2;
        let two_tck = 2 * tck;
        let min_term = if two_tck < 2_000 { two_tck } else { 2_000 };
        let analog_ps = 25_200 + 5 * tck - min_term;
        let rd_to_wr_ck =
            rl_ck + burst_ck - wl_ck + ((analog_ps + 10 * tck - 1) / (10 * tck)) as u32;
        let wr_to_rd_ck = wl_ck + burst_ck + nwtr_s_ck;
        let wr_to_rd_l_ck = wl_ck + burst_ck + nwtr_l_ck;
        let three_tck = 3 * tck;
        let tpbr2pbr_ps = if three_tck > 8_000 { three_tck } else { 8_000 };

        Self {
            standard: DramStandard::Hbm3e,
            tck_ps: tck,
            burst_ck,
            nrcd_ck,
            nrppb_ck,
            nrpab_ck,
            nras_ck,
            nrc_ck,
            nfaw_ck,
            nrrd_ck,
            nrrd_l_ck,
            nccd_s_ck,
            nccd_l_ck,
            nccd_s_wr_ck: nccd_s_ck,
            nccd_l_wr_ck: nccd_l_ck,
            rl_ck,
            wl_ck,
            nrtp_ck,
            nwr_ck,
            nwtr_s_ck,
            nwtr_l_ck,
            nppd_ck,
            rd_to_wr_ck,
            wr_to_rd_ck,
            wr_to_rd_l_ck,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_900_000,
            trfcpb_ps: 200_000,
            tpbr2pbr_ps,
            tpbr2act_ps: tpbr2pbr_ps,
            trfcab_ps: 450_000,
        }
    }

    /// JEDEC HBM3E-9600 timing profile (JESD238A, 2.4 GHz CK / 4.8 GHz WCK, 9.6 Gbps/pin).
    pub const fn hbm3e_9600() -> Self {
        Self::hbm3e(417)
    }

    /// JEDEC HBM4-12800 timing profile (JESD270, 2.0 GHz CK, 2048-bit stack / 64-bit PC).
    pub const fn hbm4_12800() -> Self {
        Self {
            standard: DramStandard::Hbm4,
            tck_ps: 500,
            burst_ck: 2,
            nrcd_ck: 26,
            nrppb_ck: 26,
            nrpab_ck: 30,
            nras_ck: 64,
            nrc_ck: 90,
            nfaw_ck: 48,
            nrrd_ck: 7,
            nrrd_l_ck: 10,
            nccd_s_ck: 2,
            nccd_l_ck: 5,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 5,
            rl_ck: 26,
            wl_ck: 8,
            nrtp_ck: 10,
            nwr_ck: 30,
            nwtr_s_ck: 10,
            nwtr_l_ck: 14,
            nppd_ck: 2,
            rd_to_wr_ck: 22,
            wr_to_rd_ck: 20,
            wr_to_rd_l_ck: 24,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_900_000,
            trfcpb_ps: 210_000,
            tpbr2pbr_ps: 8_000,
            tpbr2act_ps: 8_000,
            trfcab_ps: 480_000,
        }
    }

    /// JEDEC GDDR6-20000 timing profile (JESD250C, 1.25 GHz CK, 20 Gbps/pin WCK).
    pub const fn gddr6_20000() -> Self {
        Self {
            standard: DramStandard::Gddr6,
            tck_ps: 800,
            burst_ck: 2,
            nrcd_ck: 18,
            nrppb_ck: 18,
            nrpab_ck: 20,
            nras_ck: 35,
            nrc_ck: 53,
            nfaw_ck: 20,
            nrrd_ck: 5,
            nrrd_l_ck: 7,
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: 20,
            wl_ck: 8,
            nrtp_ck: 8,
            nwr_ck: 20,
            nwtr_s_ck: 6,
            nwtr_l_ck: 9,
            nppd_ck: 2,
            rd_to_wr_ck: 16,
            wr_to_rd_ck: 16,
            wr_to_rd_l_ck: 19,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 1_950_000,
            trfcpb_ps: 110_000,
            tpbr2pbr_ps: 60_000,
            tpbr2act_ps: 8_000,
            trfcab_ps: 210_000,
        }
    }

    /// JEDEC GDDR7-32000 timing profile (JESD253 PAM3, 1.6 GHz CK, 32 Gbps/pin WCK).
    pub const fn gddr7_32000() -> Self {
        Self {
            standard: DramStandard::Gddr7,
            tck_ps: 625,
            burst_ck: 2,
            nrcd_ck: 22,
            nrppb_ck: 22,
            nrpab_ck: 24,
            nras_ck: 44,
            nrc_ck: 66,
            nfaw_ck: 24,
            nrrd_ck: 6,
            nrrd_l_ck: 9,
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: 24,
            wl_ck: 10,
            nrtp_ck: 10,
            nwr_ck: 24,
            nwtr_s_ck: 8,
            nwtr_l_ck: 11,
            nppd_ck: 2,
            rd_to_wr_ck: 18,
            wr_to_rd_ck: 20,
            wr_to_rd_l_ck: 23,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 1_950_000,
            trfcpb_ps: 120_000,
            tpbr2pbr_ps: 60_000,
            tpbr2act_ps: 7_500,
            trfcab_ps: 230_000,
        }
    }

    /// JEDEC DDR5-6400 timing profile (JESD79-5B, 3.2 GHz CK, BL16 = 8 CK, Same-Bank Refresh).
    pub const fn ddr5_6400() -> Self {
        Self {
            standard: DramStandard::Ddr5,
            tck_ps: 313,
            burst_ck: 8,
            nrcd_ck: 46,
            nrppb_ck: 46,
            nrpab_ck: 48,
            nras_ck: 102,
            nrc_ck: 148,
            nfaw_ck: 32,
            nrrd_ck: 8,
            nrrd_l_ck: 16,
            nccd_s_ck: 8,
            nccd_l_ck: 20,
            nccd_s_wr_ck: 8,
            nccd_l_wr_ck: 32,
            rl_ck: 46,
            wl_ck: 44,
            nrtp_ck: 24,
            nwr_ck: 96,
            nwtr_s_ck: 8,
            nwtr_l_ck: 32,
            nppd_ck: 2,
            rd_to_wr_ck: 14,
            wr_to_rd_ck: 60,
            wr_to_rd_l_ck: 84,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::SameBank,
            trefi_ps: 3_900_000,
            trfcpb_ps: 130_000,
            tpbr2pbr_ps: 70_000,
            tpbr2act_ps: 15_000,
            trfcab_ps: 295_000,
        }
    }

    /// JEDEC LPDDR5-6400 timing profile (JESD209-5B, 800 MHz CK / 6400 Mbps WCK).
    pub const fn lpddr5_6400() -> Self {
        Self {
            standard: DramStandard::Lpddr5,
            tck_ps: 1250,
            burst_ck: 2,
            nrcd_ck: 15,
            nrppb_ck: 15,
            nrpab_ck: 17,
            nras_ck: 34,
            nrc_ck: 49,
            nfaw_ck: 16,
            nrrd_ck: 4,
            nrrd_l_ck: 6,
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: 17,
            wl_ck: 9,
            nrtp_ck: 8,
            nwr_ck: 28,
            nwtr_s_ck: 5,
            nwtr_l_ck: 10,
            nppd_ck: 2,
            rd_to_wr_ck: 12,
            wr_to_rd_ck: 21,
            wr_to_rd_l_ck: 21,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_906_000,
            trfcpb_ps: 120_000,
            tpbr2pbr_ps: 90_000,
            tpbr2act_ps: 0,
            trfcab_ps: 210_000,
        }
    }

    /// JEDEC LPDDR5X-8533 timing profile (JESD209-5C, 1.067 GHz CK / 8533 Mbps WCK).
    pub const fn lpddr5x_8533() -> Self {
        Self {
            standard: DramStandard::Lpddr5x,
            tck_ps: 938,
            burst_ck: 2,
            nrcd_ck: 19,
            nrppb_ck: 19,
            nrpab_ck: 22,
            nras_ck: 45,
            nrc_ck: 64,
            nfaw_ck: 22,
            nrrd_ck: 5,
            nrrd_l_ck: 8,
            nccd_s_ck: 2,
            nccd_l_ck: 4,
            nccd_s_wr_ck: 2,
            nccd_l_wr_ck: 4,
            rl_ck: 22,
            wl_ck: 11,
            nrtp_ck: 10,
            nwr_ck: 36,
            nwtr_s_ck: 7,
            nwtr_l_ck: 13,
            nppd_ck: 2,
            rd_to_wr_ck: 16,
            wr_to_rd_ck: 20,
            wr_to_rd_l_ck: 26,
            nca_act_ck: 2,
            nca_cas_ck: 1,
            nca_pre_ck: 1,
            nca_ref_ck: 1,
            refresh_mode: RefreshMode::PerBank,
            trefi_ps: 3_906_000,
            trfcpb_ps: 120_000,
            tpbr2pbr_ps: 90_000,
            tpbr2act_ps: 7_500,
            trfcab_ps: 210_000,
        }
    }

    /// Return the default [`DramTimingConfig`] preset for `standard`.
    #[inline]
    pub const fn for_standard(standard: DramStandard) -> Self {
        match standard {
            DramStandard::Hbm2 => Self::hbm2_2000(),
            DramStandard::Hbm2e => Self::hbm2e_3600(),
            DramStandard::Hbm3 => Self::hbm3_6400(),
            DramStandard::Hbm3e => Self::hbm3e_9600(),
            DramStandard::Hbm4 => Self::hbm4_12800(),
            DramStandard::Gddr6 => Self::gddr6_20000(),
            DramStandard::Gddr7 => Self::gddr7_32000(),
            DramStandard::Ddr5 => Self::ddr5_6400(),
            DramStandard::Lpddr5 => Self::lpddr5_6400(),
            DramStandard::Lpddr5x => Self::lpddr5x_8533(),
        }
    }

    /// Convert DRAM CK cycles to picoseconds.
    #[inline]
    pub const fn ck(&self, cycles: u32) -> u64 {
        cycles as u64 * self.tck_ps
    }

    /// Refresh command interval in picoseconds for this profile's [`RefreshMode`].
    #[inline]
    pub const fn refresh_interval_ps(&self, bank_count: u32, banks_per_group: u32) -> u64 {
        match self.refresh_mode {
            RefreshMode::PerBank => match self.standard {
                DramStandard::Lpddr5 | DramStandard::Lpddr5x => self.trefi_ps / 8,
                _ => {
                    if bank_count == 0 {
                        0
                    } else {
                        self.trefi_ps / bank_count as u64
                    }
                }
            },
            RefreshMode::SameBank => {
                if banks_per_group == 0 {
                    0
                } else {
                    self.trefi_ps / banks_per_group as u64
                }
            }
            RefreshMode::AllBank => self.trefi_ps,
        }
    }

    /// Per-step refresh command interval in picoseconds (assuming 4 banks per group for `SameBank`).
    #[inline]
    pub const fn trefipb_ps(&self, bank_count: u32) -> u64 {
        self.refresh_interval_ps(bank_count, 4)
    }

    /// Validate timing parameters.
    pub fn validate(&self, bank_count: u32) -> Result<(), ConfigError> {
        self.validate_with_geometry(bank_count, 4)
    }

    /// Validate timing parameters against full `(bank_count, banks_per_group)` geometry.
    pub fn validate_with_geometry(
        &self,
        bank_count: u32,
        banks_per_group: u32,
    ) -> Result<(), ConfigError> {
        if self.tck_ps == 0 {
            return Err(ConfigError::InvalidTiming("tck_ps must be positive"));
        }
        if self.burst_ck == 0
            || self.nrcd_ck == 0
            || self.nrppb_ck == 0
            || self.nrpab_ck == 0
            || self.nras_ck == 0
            || self.nrc_ck == 0
            || self.nfaw_ck == 0
            || self.nrrd_ck == 0
            || self.nrrd_l_ck == 0
            || self.nccd_s_ck == 0
            || self.nccd_l_ck == 0
            || self.nccd_s_wr_ck == 0
            || self.nccd_l_wr_ck == 0
            || self.rl_ck == 0
            || self.wl_ck == 0
            || self.nrtp_ck == 0
            || self.nwr_ck == 0
            || self.nppd_ck == 0
            || self.rd_to_wr_ck == 0
            || self.wr_to_rd_ck == 0
            || self.nca_act_ck == 0
            || self.nca_cas_ck == 0
            || self.nca_pre_ck == 0
            || self.nca_ref_ck == 0
        {
            return Err(ConfigError::InvalidTiming("AC timing cycles must be positive"));
        }
        if self.nrrd_l_ck < self.nrrd_ck {
            return Err(ConfigError::InvalidTiming("nrrd_l_ck must be >= nrrd_ck"));
        }
        if self.trefi_ps == 0 {
            return Err(ConfigError::InvalidTiming("trefi_ps must be positive"));
        }
        match self.refresh_mode {
            RefreshMode::PerBank | RefreshMode::SameBank => {
                if self.trfcpb_ps == 0 || self.tpbr2pbr_ps == 0 {
                    return Err(ConfigError::InvalidTiming(
                        "trfcpb_ps and tpbr2pbr_ps must be positive",
                    ));
                }
            }
            RefreshMode::AllBank => {
                if self.trfcab_ps == 0 {
                    return Err(ConfigError::InvalidTiming(
                        "trfcab_ps must be positive for AllBank refresh",
                    ));
                }
            }
        }
        if bank_count == 0
            || banks_per_group == 0
            || self.refresh_interval_ps(bank_count, banks_per_group) == 0
        {
            return Err(ConfigError::InvalidTiming(
                "refresh interval must be positive",
            ));
        }
        Ok(())
    }
}

impl Default for DramTimingConfig {
    fn default() -> Self {
        Self::hbm3e_9600()
    }
}

/// Per-channel controller queue, open-page timeout, starvation cap, and NoC/PHY pipeline parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelConfig {
    pub read_queue_depth: u32,
    pub write_queue_depth: u32,
    pub page_timeout_ck: u32,
    pub starvation_cap_ck: u32,
    pub front_ps: u64,
    pub return_ps: u64,
}

impl ChannelConfig {
    /// Reference HBM3E pseudo-channel controller profile (128-entry R/W queues).
    pub const fn hbm3e_default() -> Self {
        Self {
            read_queue_depth: 128,
            write_queue_depth: 128,
            page_timeout_ck: 6094,
            starvation_cap_ck: 1024,
            front_ps: 0,
            return_ps: 149_432,
        }
    }

    /// Reference HBM2 / HBM2E / HBM3 / HBM4 pseudo-channel controller profile.
    pub const fn hbm_default() -> Self {
        Self {
            read_queue_depth: 128,
            write_queue_depth: 128,
            page_timeout_ck: 4096,
            starvation_cap_ck: 1024,
            front_ps: 20_000,
            return_ps: 100_000,
        }
    }

    /// Reference GDDR6 / GDDR7 channel controller profile.
    pub const fn gddr_default() -> Self {
        Self {
            read_queue_depth: 64,
            write_queue_depth: 64,
            page_timeout_ck: 2048,
            starvation_cap_ck: 512,
            front_ps: 25_000,
            return_ps: 95_000,
        }
    }

    /// Reference DDR5 sub-channel controller profile.
    pub const fn ddr5_default() -> Self {
        Self {
            read_queue_depth: 64,
            write_queue_depth: 64,
            page_timeout_ck: 4096,
            starvation_cap_ck: 512,
            front_ps: 20_000,
            return_ps: 45_000,
        }
    }

    /// Reference LPDDR5 / LPDDR5X channel controller profile.
    pub const fn lpddr5_default() -> Self {
        Self {
            read_queue_depth: 32,
            write_queue_depth: 32,
            page_timeout_ck: 49,
            starvation_cap_ck: 256,
            front_ps: 35_250,
            return_ps: 35_250,
        }
    }

    /// Return the default [`ChannelConfig`] preset for `standard`.
    #[inline]
    pub const fn for_standard(standard: DramStandard) -> Self {
        match standard {
            DramStandard::Hbm3e => Self::hbm3e_default(),
            DramStandard::Hbm2
            | DramStandard::Hbm2e
            | DramStandard::Hbm3
            | DramStandard::Hbm4 => Self::hbm_default(),
            DramStandard::Gddr6 | DramStandard::Gddr7 => Self::gddr_default(),
            DramStandard::Ddr5 => Self::ddr5_default(),
            DramStandard::Lpddr5 | DramStandard::Lpddr5x => Self::lpddr5_default(),
        }
    }

    /// Write queue high watermark (`3/4 * write_queue_depth`).
    #[inline]
    pub const fn write_high_watermark(&self) -> u32 {
        self.write_queue_depth * 3 / 4
    }

    /// Write queue low watermark (`1/4 * write_queue_depth`).
    #[inline]
    pub const fn write_low_watermark(&self) -> u32 {
        self.write_queue_depth / 4
    }

    /// Validate channel parameters.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.read_queue_depth == 0 {
            return Err(ConfigError::InvalidChannel(
                "read_queue_depth must be positive",
            ));
        }
        if self.write_queue_depth < 4 {
            return Err(ConfigError::InvalidChannel(
                "write_queue_depth must be at least 4",
            ));
        }
        if self.page_timeout_ck == 0 {
            return Err(ConfigError::InvalidChannel(
                "page_timeout_ck must be positive",
            ));
        }
        if self.starvation_cap_ck == 0 {
            return Err(ConfigError::InvalidChannel(
                "starvation_cap_ck must be positive",
            ));
        }
        Ok(())
    }
}

impl Default for ChannelConfig {
    fn default() -> Self {
        Self::hbm3e_default()
    }
}

/// Configuration for remote fabric ingress bandwidth & queueing into local memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RemoteIngressConfig {
    /// Enable serialization. A nonzero latency still uses the bounded ingress queue.
    pub enabled: bool,
    /// Aggregate remote ingress bandwidth in bytes/second.
    pub bytes_per_second: u64,
    /// Base one-way ingress pipeline delay in picoseconds before entering the local controller.
    pub base_latency_ps: u64,
    /// Maximum outstanding queued remote requests (`0` = unbounded).
    pub queue_depth: u32,
}

impl Default for RemoteIngressConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            bytes_per_second: 450_000_000_000,
            base_latency_ps: 0,
            queue_depth: 256,
        }
    }
}

/// Telemetry for remote fabric ingress queueing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RemoteIngressStats {
    /// Requests admitted to the ingress queue or directly to a local channel.
    pub accepted_requests: u64,
    /// Attempts that hit ingress or direct-handoff channel backpressure.
    pub refused_requests: u64,
    pub total_bytes: u64,
    pub total_queue_wait_ps: u64,
    pub max_queue_depth: u32,
}

impl RemoteIngressStats {
    /// Average remote ingress queueing wait in picoseconds.
    pub fn avg_queue_wait_ps(&self) -> f64 {
        if self.accepted_requests == 0 {
            0.0
        } else {
            self.total_queue_wait_ps as f64 / self.accepted_requests as f64
        }
    }
}

/// Complete configuration for a multi-channel [`crate::MemorySystem`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemorySystemConfig {
    pub fidelity: MemoryFidelity,
    pub addr_map: AddressMapConfig,
    pub timing: DramTimingConfig,
    pub channel: ChannelConfig,
    pub remote_ingress: RemoteIngressConfig,
}

impl MemorySystemConfig {
    /// Construct the default 16-pseudo-channel HBM3E-9600 configuration at `fidelity`.
    pub const fn hbm3e_default(fidelity: MemoryFidelity) -> Self {
        Self::for_standard(DramStandard::Hbm3e, fidelity)
    }

    /// Construct a validated reference [`MemorySystemConfig`] for any [`DramStandard`] and [`MemoryFidelity`].
    pub const fn for_standard(standard: DramStandard, fidelity: MemoryFidelity) -> Self {
        Self {
            fidelity,
            addr_map: AddressMapConfig::for_standard(standard),
            timing: DramTimingConfig::for_standard(standard),
            channel: ChannelConfig::for_standard(standard),
            remote_ingress: RemoteIngressConfig {
                enabled: false,
                bytes_per_second: 450_000_000_000,
                base_latency_ps: 0,
                queue_depth: 256,
            },
        }
    }

    /// Validate all sub-configurations.
    pub fn validate(&self) -> Result<(), ConfigError> {
        self.addr_map.validate()?;
        self.timing.validate_with_geometry(
            self.addr_map.banks_per_channel(),
            self.addr_map.banks_per_group,
        )?;
        self.channel.validate()?;
        Ok(())
    }
}

impl Default for MemorySystemConfig {
    fn default() -> Self {
        Self::hbm3e_default(MemoryFidelity::CommandLevel)
    }
}

/// Aggregate memory-controller counters and derived statistics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MemStats {
    pub accepted_reads: u64,
    pub accepted_writes: u64,
    pub accepted_atomics: u64,
    pub refused_reads: u64,
    pub refused_writes: u64,
    pub completed_reads: u64,
    pub completed_writes: u64,
    pub completed_atomics: u64,
    pub served_read_bytes: u64,
    pub served_write_bytes: u64,
    pub row_hits: u64,
    pub row_misses: u64,
    pub row_conflicts: u64,
    pub act_commands: u64,
    pub pre_commands: u64,
    pub timeout_pre_commands: u64,
    pub refresh_pre_commands: u64,
    /// Per-bank (`REFpb`) and same-bank (`REFsb`) refresh commands issued.
    pub refpb_commands: u64,
    /// All-bank (`REFab`) refresh commands issued.
    pub refab_commands: u64,
    pub rd_commands: u64,
    pub wr_commands: u64,
    pub rd_to_wr_turnarounds: u64,
    pub wr_to_rd_turnarounds: u64,
    pub drain_batches: u64,
    pub total_read_latency_ps: u64,
    pub total_write_latency_ps: u64,
    pub max_read_latency_ps: u64,
    pub max_write_latency_ps: u64,
    pub remote_ingress: RemoteIngressStats,
}

impl MemStats {
    /// Total row-classified DRAM accesses (`row_hits + row_misses + row_conflicts`).
    #[inline]
    pub fn row_accesses(&self) -> u64 {
        self.row_hits + self.row_misses + self.row_conflicts
    }

    /// Fraction of classified accesses that hit an already-open row (`0.0..=1.0`).
    pub fn row_hit_rate(&self) -> f64 {
        let total = self.row_accesses();
        if total == 0 {
            0.0
        } else {
            self.row_hits as f64 / total as f64
        }
    }

    /// Fraction of classified accesses that opened a closed bank (`0.0..=1.0`).
    pub fn row_miss_rate(&self) -> f64 {
        let total = self.row_accesses();
        if total == 0 {
            0.0
        } else {
            self.row_misses as f64 / total as f64
        }
    }

    /// Fraction of classified accesses that precharged a conflicting row (`0.0..=1.0`).
    pub fn row_conflict_rate(&self) -> f64 {
        let total = self.row_accesses();
        if total == 0 {
            0.0
        } else {
            self.row_conflicts as f64 / total as f64
        }
    }

    /// Average read (including atomic) request latency in picoseconds.
    pub fn avg_read_latency_ps(&self) -> f64 {
        let count = self.completed_reads + self.completed_atomics;
        if count == 0 {
            0.0
        } else {
            self.total_read_latency_ps as f64 / count as f64
        }
    }

    /// Average write request latency in picoseconds.
    pub fn avg_write_latency_ps(&self) -> f64 {
        if self.completed_writes == 0 {
            0.0
        } else {
            self.total_write_latency_ps as f64 / self.completed_writes as f64
        }
    }

    /// Overall average request latency across all completed operations in picoseconds.
    pub fn avg_latency_ps(&self) -> f64 {
        let count = self.completed_reads + self.completed_writes + self.completed_atomics;
        if count == 0 {
            0.0
        } else {
            (self.total_read_latency_ps + self.total_write_latency_ps) as f64 / count as f64
        }
    }

    /// Total DRAM commands issued across `ACT`, `PRE`, `TimeoutPRE`, `RefreshPRE`,
    /// `REFpb`/`REFsb`, `REFab`, `RD`, and `WR`.
    #[inline]
    pub fn total_commands(&self) -> u64 {
        self.act_commands
            + self.pre_commands
            + self.timeout_pre_commands
            + self.refresh_pre_commands
            + self.refpb_commands
            + self.refab_commands
            + self.rd_commands
            + self.wr_commands
    }
}
