//! Physical address decoding (`Slice / Channel / BankGroup / Bank / Row / Column`)
//! and L2 slice hashing across ten JEDEC DRAM, HBM, GDDR, and LPDDR standards.
//!
//! Architectural stages modeled by this crate:
//! 1. **2 MB Page Folding**: Upper physical address bits above bit 20 are XOR-folded in
//!    13-bit chunks into bits `[20:8]`, preventing systematic L2 slice aliasing across
//!    large power-of-two allocation strides.
//! 2. **GF(2) Parity Slice Hashing & Non-Power-of-Two Balancing**: Power-of-two L2 slice
//!    topologies (`2, 4, 8, 16, 64`) evaluate GF(2) parity masks with exact uniform
//!    distribution over every 2 MB page; `48`- and `96`-slice topologies combine a 4-bit
//!    GF(2) slice group with a 2048-entry base-3 lookup table to balance within +/-2 blocks.
//! 3. **Pseudo-Channel Bit Permutation**: Separates L2 cache slice partitioning from
//!    slice-local memory-controller pseudo-channel selection (`channels_per_slice`) and
//!    permutes low channel-line address bits to spread sequential bursts across bank groups.
//! 4. **Intra-Channel Bank/Row XOR Swizzling & Multi-SID Mapping**: Supports HBM split
//!    bank-group/bank XOR swizzling with multi-die stack-ID (`SID`) modulo selection,
//!    DDR5 8-bank-group x 4-bank split XOR swizzling, and GDDR/LPDDR bank/row XOR hashing.

use std::fmt;
use std::sync::OnceLock;

/// Default L2 cache line size in bytes.
pub const DEFAULT_LINE_BYTES: u64 = 128;
/// Default DRAM/L2 sector size in bytes.
pub const DEFAULT_SECTOR_BYTES: u32 = 32;

const L2_PAGE_SHIFT: u32 = 21;
const L2_BLOCK_SHIFT: u32 = 8;
const L2_BLOCK_MASK: u64 = 0x1fff;

const L2_SLICE_GROUP_MASKS: [u64; 4] = [0x005400, 0x038800, 0x0c3000, 0x10bc00];
const L2_SLICE_GROUP_PIVOTS: [u32; 4] = [10, 11, 12, 13];
const L2_SLICE64_EXTRA_MASKS: [u64; 2] = [0x00c100, 0x051100];
const L2_SLICE64_PIVOTS: [u32; 6] = [10, 11, 12, 13, 14, 15];
const L2_CHANNEL_SELECT_MASK: u64 = 0x1252;

/// 2048-entry base-3 in-group slice balancing table for 48- and 96-slice topologies.
const L2_SLICE_IN_GROUP: &[u8] = concat!(
    "0101010101010101010101010101010121020221210202212102022121020221",
    "2110021010021021100210212110021012122020202012122020121212122020",
    "1221200202202112022021121221200201210102020121010201210101210102",
    "2012122020121220201212202012122010101010101010101010101010101010",
    "1021100202102110021021101021100212122020202012122020121212122020",
    "1012102020101210201012101012102021120220200212212002122121120220",
    "1220201212202012122020121220201210101010101010101010101010101010",
    "0202212121210202212102020202212101200112120120011201200101200112",
    "2112022020021221200212212112022021010201010201210102012121010201",
    "1220201212202012122020121220201210101010101010101010101010101010",
    "0210211010211002102110020210211020201212121220201212202020201212",
    "2010121010121020101210202010121020021221211202202112022020021221",
    "2012122020121220201212202012122010101010101010101010101010101010",
    "0202212121210202212102020202212120011201011201200112012020011201",
    "1020101212102010121020101020101202202112122120021221200202202112",
    "0101010101010101010101010101010121020221210202212102022121020221",
    "2121020202022121020221212121020212012001012001120120011212012001",
    "2112022020021221200212212112022021010201010201210102012121010201",
    "0101010101010101010101010101010102212102022121020221210202212102",
    "0210211010211002102110020210211020201212121220201212202020201212",
    "1221200202202112022021121221200201210102020121010201210101210102",
    "2012122020121220201212202012122010101010101010101010101010101010",
    "1002102121100210211002101002102120201212121220201212202020201212",
    "1020101212102010121020101020101202202112122120021221200202202112",
    "0101010101010101010101010101010121020221210202212102022121020221",
    "1002102121100210211002101002102120201212121220201212202020201212",
    "0220211212212002122120020220211202012101012101020121010202012101",
    "2012122020121220201212202012122010101010101010101010101010101010",
    "0210211010211002102110020210211020201212121220201212202020201212",
    "2010121010121020101210202010121020021221211202202112022020021221",
    "1220201212202012122020121220201210101010101010101010101010101010",
    "2121020202022121020221212121020212012001012001120120011212012001",
)
.as_bytes();

const _: () = assert!(L2_SLICE_IN_GROUP.len() == 2048);

/// JEDEC DRAM / HBM / GDDR / LPDDR standard governing command bus geometry and
/// intra-channel bank/row address swizzling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DramStandard {
    /// JEDEC HBM2 (JESD235B): 64-bit pseudo-channel, 1 KB page, separate row/col CA.
    Hbm2,
    /// JEDEC HBM2E (JESD235D): 64-bit pseudo-channel, multi-SID, 1 KB page, separate row/col CA.
    Hbm2e,
    /// JEDEC HBM3 (JESD238): 32-bit pseudo-channel, multi-SID, 1 KB page, separate row/col CA.
    Hbm3,
    /// JEDEC HBM3E (JESD238A): 32-bit pseudo-channel, 12H/16H multi-SID, 1 KB page, separate row/col CA.
    Hbm3e,
    /// JEDEC HBM4 (JESD270): 64-bit pseudo-channel (2048-bit stack), 4-SID, 1 KB page, separate row/col CA.
    Hbm4,
    /// JEDEC GDDR6 (JESD250C): 16-bit channel, 2 KB page, shared CA.
    Gddr6,
    /// JEDEC GDDR7 (JESD253 PAM3): independent sub-channel, 2 KB page, shared CA.
    Gddr7,
    /// JEDEC DDR5 (JESD79-5B): 32-bit sub-channel, BL16 (64 B), 8 BG x 4 banks, 8 KB page, shared CA.
    Ddr5,
    /// JEDEC LPDDR5 (JESD209-5B): 16-bit channel, 2 KB page, shared CA.
    Lpddr5,
    /// JEDEC LPDDR5X (JESD209-5C): 16-bit channel, 8533 Mbps WCK, 2 KB page, shared CA.
    Lpddr5x,
}

impl DramStandard {
    /// All ten supported JEDEC memory standards in canonical order.
    pub const ALL: [DramStandard; 10] = [
        Self::Hbm2,
        Self::Hbm2e,
        Self::Hbm3,
        Self::Hbm3e,
        Self::Hbm4,
        Self::Gddr6,
        Self::Gddr7,
        Self::Ddr5,
        Self::Lpddr5,
        Self::Lpddr5x,
    ];

    /// Canonical speed-bin display name for this standard.
    #[inline]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Hbm2 => "HBM2-2000",
            Self::Hbm2e => "HBM2E-3600",
            Self::Hbm3 => "HBM3-6400",
            Self::Hbm3e => "HBM3E-9600",
            Self::Hbm4 => "HBM4-12800",
            Self::Gddr6 => "GDDR6-20000",
            Self::Gddr7 => "GDDR7-32000",
            Self::Ddr5 => "DDR5-6400",
            Self::Lpddr5 => "LPDDR5-6400",
            Self::Lpddr5x => "LPDDR5X-8533",
        }
    }

    /// Lowercase CLI / configuration slug for this standard.
    #[inline]
    pub const fn slug(self) -> &'static str {
        match self {
            Self::Hbm2 => "hbm2",
            Self::Hbm2e => "hbm2e",
            Self::Hbm3 => "hbm3",
            Self::Hbm3e => "hbm3e",
            Self::Hbm4 => "hbm4",
            Self::Gddr6 => "gddr6",
            Self::Gddr7 => "gddr7",
            Self::Ddr5 => "ddr5",
            Self::Lpddr5 => "lpddr5",
            Self::Lpddr5x => "lpddr5x",
        }
    }

    /// Governing JEDEC specification identifier.
    #[inline]
    pub const fn jedec_spec(self) -> &'static str {
        match self {
            Self::Hbm2 => "JESD235B",
            Self::Hbm2e => "JESD235D",
            Self::Hbm3 => "JESD238",
            Self::Hbm3e => "JESD238A",
            Self::Hbm4 => "JESD270",
            Self::Gddr6 => "JESD250C",
            Self::Gddr7 => "JESD253",
            Self::Ddr5 => "JESD79-5B",
            Self::Lpddr5 => "JESD209-5B",
            Self::Lpddr5x => "JESD209-5C",
        }
    }

    /// Parse a case-insensitive slug (e.g. `"hbm3e"`) or full speed-bin name (e.g. `"HBM3E-9600"`).
    pub fn parse(s: &str) -> Option<Self> {
        let trimmed = s.trim();
        for std in Self::ALL {
            if trimmed.eq_ignore_ascii_case(std.slug())
                || trimmed.eq_ignore_ascii_case(std.name())
            {
                return Some(std);
            }
        }
        None
    }

    /// Returns `true` for HBM family standards (`HBM2`, `HBM2E`, `HBM3`, `HBM3E`, `HBM4`).
    #[inline]
    pub const fn is_hbm_family(self) -> bool {
        matches!(
            self,
            Self::Hbm2 | Self::Hbm2e | Self::Hbm3 | Self::Hbm3e | Self::Hbm4
        )
    }

    /// Returns `true` when the standard provides independent row and column command/address
    /// buses (`true` for HBM2/2E/3/3E/4; `false` for GDDR6/7, DDR5, LPDDR5/5X).
    #[inline]
    pub const fn has_separate_row_col_ca(self) -> bool {
        self.is_hbm_family()
    }
}

impl fmt::Display for DramStandard {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Decoded physical DRAM coordinates for a memory access.
///
/// `slice` identifies the L2 slice (`0..l2_slices`), whereas `channel`
/// identifies the global memory-controller channel or pseudo-channel
/// (`slice * channels_per_slice + local_channel`, in `0..total_channels()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DramAddress {
    pub slice: u16,
    pub channel: u16,
    pub bank_group: u8,
    pub bank: u8,
    pub row: u32,
    pub col: u16,
}

impl DramAddress {
    /// Returns the slice-local channel / pseudo-channel index (`0..channels_per_slice`).
    #[inline]
    pub fn local_channel(&self, channels_per_slice: u16) -> u16 {
        if channels_per_slice == 0 {
            0
        } else {
            self.channel % channels_per_slice
        }
    }
}

/// Validation errors for [`AddressMapConfig`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AddrConfigError {
    ZeroSlices,
    ZeroChannelsPerSlice,
    InvalidLineBytes,
    InvalidSectorBytes,
    InvalidPageBytes,
    InvalidBankGeometry,
    InvalidStackIds,
    TooManyBanks,
    InvalidRowBits,
    TooManyChannels,
}

impl fmt::Display for AddrConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ZeroSlices => write!(f, "l2_slices must be positive"),
            Self::ZeroChannelsPerSlice => write!(f, "channels_per_slice must be positive"),
            Self::InvalidLineBytes => write!(f, "line_bytes must be a positive power of two"),
            Self::InvalidSectorBytes => write!(f, "sector_bytes must be a positive power of two"),
            Self::InvalidPageBytes => {
                write!(f, "page_bytes must be a power of two >= sector_bytes")
            }
            Self::InvalidBankGeometry => {
                write!(f, "bank_groups and banks_per_group must be positive powers of two")
            }
            Self::InvalidStackIds => write!(f, "stack_ids must be in 1..=4"),
            Self::TooManyBanks => write!(f, "total banks per channel must be <= 64"),
            Self::InvalidRowBits => write!(f, "row_bits must be in 1..=32"),
            Self::TooManyChannels => write!(f, "total channels must fit in u16"),
        }
    }
}

impl std::error::Error for AddrConfigError {}

/// Configurable L2-slice and DRAM/HBM/GDDR/LPDDR address-mapping topology.
///
/// Explicitly separates `l2_slices` (L2 cache partition count) from
/// `channels_per_slice` and `total_channels()` (memory-controller channel / pseudo-channel count).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AddressMapConfig {
    /// Number of L2 cache slices.
    pub l2_slices: u32,
    /// Number of memory-controller channels / pseudo-channels attached to each L2 slice.
    pub channels_per_slice: u32,
    /// L2 cache line size in bytes (typically 128 B).
    pub line_bytes: u64,
    /// Minimum DRAM burst / sector granularity in bytes (32 B for HBM/GDDR/LPDDR, 64 B for DDR5).
    pub sector_bytes: u32,
    /// DRAM row/page size per channel in bytes (1 KB HBM, 2 KB GDDR/LPDDR, 8 KB DDR5).
    pub page_bytes: u32,
    /// Bank groups per stack ID (4 for HBM/GDDR/LPDDR, 8 for DDR5).
    pub bank_groups: u32,
    /// Banks per bank group (4).
    pub banks_per_group: u32,
    /// 3D die stack IDs per pseudo-channel (`1..=4`; e.g., 3 for 12-high HBM3E -> 48 banks/PC).
    pub stack_ids: u32,
    /// Row address bit width (`1..=32`).
    pub row_bits: u32,
    /// JEDEC DRAM standard controlling intra-channel bank/row XOR permutation.
    pub standard: DramStandard,
}

impl AddressMapConfig {
    /// Reference HBM2 topology (JESD235B): 8 slices x 2 PCs = 16 PCs,
    /// 16 banks/PC (4 BG x 4 banks x 1 SID), 1 KB row.
    pub const fn hbm2_default() -> Self {
        Self {
            l2_slices: 8,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 1024,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 1,
            row_bits: 14,
            standard: DramStandard::Hbm2,
        }
    }

    /// Reference HBM2E-8H topology (JESD235D): 8 slices x 2 PCs = 16 PCs,
    /// 32 banks/PC (4 BG x 4 banks x 2 SIDs), 1 KB row.
    pub const fn hbm2e_default() -> Self {
        Self {
            l2_slices: 8,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 1024,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 2,
            row_bits: 15,
            standard: DramStandard::Hbm2e,
        }
    }

    /// Reference HBM3-8H topology (JESD238): 8 slices x 2 PCs = 16 PCs,
    /// 32 banks/PC (4 BG x 4 banks x 2 SIDs), 1 KB row.
    pub const fn hbm3_default() -> Self {
        Self {
            l2_slices: 8,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 1024,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 2,
            row_bits: 15,
            standard: DramStandard::Hbm3,
        }
    }

    /// Reference HBM3E-12H topology (JESD238A): 8 slices x 2 PCs = 16 PCs,
    /// 48 banks/PC (4 BG x 4 banks x 3 SIDs), 1 KB row.
    pub const fn hbm3e_default() -> Self {
        Self {
            l2_slices: 8,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 1024,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 3,
            row_bits: 15,
            standard: DramStandard::Hbm3e,
        }
    }

    /// Reference HBM4-16H topology (JESD270): 16 slices x 2 PCs = 32 PCs,
    /// 64 banks/PC (4 BG x 4 banks x 4 SIDs), 1 KB row.
    pub const fn hbm4_default() -> Self {
        Self {
            l2_slices: 16,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 1024,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 4,
            row_bits: 15,
            standard: DramStandard::Hbm4,
        }
    }

    /// Reference GDDR6 topology (JESD250C): 12 slices x 2 channels = 24 channels,
    /// 16 banks/channel (4 BG x 4 banks), 2 KB row.
    pub const fn gddr6_default() -> Self {
        Self {
            l2_slices: 12,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 2048,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 1,
            row_bits: 14,
            standard: DramStandard::Gddr6,
        }
    }

    /// Reference GDDR7 topology (JESD253 PAM3): 16 slices x 4 sub-channels = 64 sub-channels,
    /// 16 banks/sub-channel (4 BG x 4 banks), 2 KB row.
    pub const fn gddr7_default() -> Self {
        Self {
            l2_slices: 16,
            channels_per_slice: 4,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 2048,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 1,
            row_bits: 15,
            standard: DramStandard::Gddr7,
        }
    }

    /// Reference DDR5 topology (JESD79-5B): 8 slices x 2 sub-channels = 16 sub-channels,
    /// 64 B burst (BL16 x 32-bit), 32 banks/sub-channel (8 BG x 4 banks), 8 KB row.
    pub const fn ddr5_default() -> Self {
        Self {
            l2_slices: 8,
            channels_per_slice: 2,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: 64,
            page_bytes: 8192,
            bank_groups: 8,
            banks_per_group: 4,
            stack_ids: 1,
            row_bits: 16,
            standard: DramStandard::Ddr5,
        }
    }

    /// Reference LPDDR5 topology (JESD209-5B): 16 slices x 1 channel = 16 channels,
    /// 16 banks/channel (4 BG x 4 banks), 2 KB row.
    pub const fn lpddr5_default() -> Self {
        Self {
            l2_slices: 16,
            channels_per_slice: 1,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 2048,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 1,
            row_bits: 15,
            standard: DramStandard::Lpddr5,
        }
    }

    /// Reference LPDDR5X topology (JESD209-5C): 16 slices x 1 channel = 16 channels,
    /// 16 banks/channel (4 BG x 4 banks), 2 KB row.
    pub const fn lpddr5x_default() -> Self {
        Self {
            l2_slices: 16,
            channels_per_slice: 1,
            line_bytes: DEFAULT_LINE_BYTES,
            sector_bytes: DEFAULT_SECTOR_BYTES,
            page_bytes: 2048,
            bank_groups: 4,
            banks_per_group: 4,
            stack_ids: 1,
            row_bits: 15,
            standard: DramStandard::Lpddr5x,
        }
    }

    /// Return the default [`AddressMapConfig`] preset for `standard`.
    #[inline]
    pub const fn for_standard(standard: DramStandard) -> Self {
        match standard {
            DramStandard::Hbm2 => Self::hbm2_default(),
            DramStandard::Hbm2e => Self::hbm2e_default(),
            DramStandard::Hbm3 => Self::hbm3_default(),
            DramStandard::Hbm3e => Self::hbm3e_default(),
            DramStandard::Hbm4 => Self::hbm4_default(),
            DramStandard::Gddr6 => Self::gddr6_default(),
            DramStandard::Gddr7 => Self::gddr7_default(),
            DramStandard::Ddr5 => Self::ddr5_default(),
            DramStandard::Lpddr5 => Self::lpddr5_default(),
            DramStandard::Lpddr5x => Self::lpddr5x_default(),
        }
    }

    /// Total memory-controller channels / pseudo-channels (`l2_slices * channels_per_slice`).
    #[inline]
    pub const fn total_channels(&self) -> u32 {
        self.l2_slices * self.channels_per_slice
    }

    /// Total DRAM banks per channel (`bank_groups * banks_per_group * stack_ids`).
    #[inline]
    pub const fn banks_per_channel(&self) -> u32 {
        self.bank_groups * self.banks_per_group * self.stack_ids
    }

    /// Total bank groups per channel (`bank_groups * stack_ids`).
    #[inline]
    pub const fn bank_groups_per_channel(&self) -> u32 {
        self.bank_groups * self.stack_ids
    }

    /// Sector offset bit width (`log2(sector_bytes)`).
    #[inline]
    pub const fn offset_bits(&self) -> u32 {
        self.sector_bytes.trailing_zeros()
    }

    /// Column index bit width (`log2(page_bytes / sector_bytes)`).
    #[inline]
    pub const fn col_bits(&self) -> u32 {
        (self.page_bytes / self.sector_bytes).trailing_zeros()
    }

    /// Per-stack-ID bank index bit width (`log2(bank_groups * banks_per_group)`).
    #[inline]
    pub const fn bank_bits_per_sid(&self) -> u32 {
        (self.bank_groups * self.banks_per_group).trailing_zeros()
    }

    /// Validate all geometry and topology invariants.
    pub fn validate(&self) -> Result<(), AddrConfigError> {
        if self.l2_slices == 0 || self.l2_slices > u16::MAX as u32 {
            return Err(AddrConfigError::ZeroSlices);
        }
        if self.channels_per_slice == 0 {
            return Err(AddrConfigError::ZeroChannelsPerSlice);
        }
        if self
            .l2_slices
            .checked_mul(self.channels_per_slice)
            .map_or(true, |n| n > u16::MAX as u32)
        {
            return Err(AddrConfigError::TooManyChannels);
        }
        if self.line_bytes == 0 || !self.line_bytes.is_power_of_two() {
            return Err(AddrConfigError::InvalidLineBytes);
        }
        if self.sector_bytes == 0 || !self.sector_bytes.is_power_of_two() {
            return Err(AddrConfigError::InvalidSectorBytes);
        }
        if self.page_bytes < self.sector_bytes || !self.page_bytes.is_power_of_two() {
            return Err(AddrConfigError::InvalidPageBytes);
        }
        if self.bank_groups == 0
            || !self.bank_groups.is_power_of_two()
            || self.banks_per_group == 0
            || !self.banks_per_group.is_power_of_two()
        {
            return Err(AddrConfigError::InvalidBankGeometry);
        }
        if self.stack_ids == 0 || self.stack_ids > 4 {
            return Err(AddrConfigError::InvalidStackIds);
        }
        if self.banks_per_channel() > 64 {
            return Err(AddrConfigError::TooManyBanks);
        }
        if self.row_bits == 0 || self.row_bits > 32 {
            return Err(AddrConfigError::InvalidRowBits);
        }
        Ok(())
    }

    /// Compute the L2 slice index (`0..l2_slices`) for a physical address.
    #[inline]
    pub fn slice_of(&self, phys_addr: u64) -> u32 {
        let line_base = phys_addr & !(self.line_bytes - 1);
        l2_slice_of(line_base, self.l2_slices, self.line_bytes)
    }

    /// Compute the dense per-slice line index for a physical address.
    #[inline]
    pub fn slice_line(&self, phys_addr: u64) -> u64 {
        l2_slice_line(phys_addr, self.l2_slices, self.line_bytes)
    }

    /// Compute the slice-local channel / pseudo-channel index (`0..channels_per_slice`).
    #[inline]
    pub fn local_channel_of(&self, phys_addr: u64) -> u32 {
        l2_channel_of(
            phys_addr,
            self.l2_slices,
            self.channels_per_slice,
            self.line_bytes,
        )
    }

    /// Compute the global channel / pseudo-channel index (`0..total_channels()`).
    #[inline]
    pub fn global_channel_of(&self, phys_addr: u64) -> u32 {
        self.slice_of(phys_addr) * self.channels_per_slice + self.local_channel_of(phys_addr)
    }

    /// Compute the channel-local byte address passed to a per-channel DRAM decoder.
    #[inline]
    pub fn channel_address(&self, phys_addr: u64) -> u64 {
        l2_channel_address(
            phys_addr,
            self.l2_slices,
            self.channels_per_slice,
            self.line_bytes,
        )
    }

    /// Decode a full physical address into [`DramAddress`].
    #[inline]
    pub fn decode(&self, phys_addr: u64) -> DramAddress {
        let slice = self.slice_of(phys_addr);
        let local_ch = self.local_channel_of(phys_addr);
        let global_ch = slice * self.channels_per_slice + local_ch;
        let ch_addr = self.channel_address(phys_addr);
        self.decode_channel_address(slice as u16, global_ch as u16, ch_addr)
    }

    /// Decode a channel-local byte address into [`DramAddress`] using the standard's
    /// bank-group / bank / row XOR swizzling and 3D stack-ID (`SID`) mapping.
    #[inline]
    pub fn decode_channel_address(
        &self,
        slice: u16,
        global_channel: u16,
        channel_addr: u64,
    ) -> DramAddress {
        let offset_bits = self.offset_bits();
        let col_bits = self.col_bits();
        let bank_bits = self.bank_bits_per_sid();
        let group_bits = self.bank_groups.trailing_zeros();
        let bank_lo = offset_bits + col_bits;
        let row_lo = bank_lo + bank_bits;

        let col_mask = (1u64 << col_bits) - 1;
        let col = ((channel_addr >> offset_bits) & col_mask) as u16;

        let row_mask = if self.row_bits == 64 {
            u64::MAX
        } else {
            (1u64 << self.row_bits) - 1
        };
        let row = ((channel_addr >> row_lo) & row_mask) as u32;

        let bank_in_sid = match self.standard {
            DramStandard::Hbm2
            | DramStandard::Hbm2e
            | DramStandard::Hbm3
            | DramStandard::Hbm3e
            | DramStandard::Hbm4 => {
                // HBM split bank-group / bank XOR swizzling:
                // Low address bits above column rotate across bank groups first (tCCD_S),
                // XORed with disjoint row bits to eliminate strided bank conflicts.
                let low_bits = bank_bits - group_bits;
                let low_mask = (1u64 << low_bits) - 1;
                let grp_mask = (1u64 << group_bits) - 1;
                let bank_low = ((channel_addr >> (bank_lo + group_bits)) ^ (channel_addr >> row_lo))
                    & low_mask;
                let bank_high = ((channel_addr >> bank_lo)
                    ^ (channel_addr >> (row_lo + low_bits)))
                    & grp_mask;
                (bank_low | (bank_high << low_bits)) as u32
            }
            DramStandard::Ddr5 => {
                // DDR5 8-BG x 4-bank split XOR swizzling:
                // Sequential pages and sequential rows both rotate across all 8 bank groups
                // first, distributing 32 consecutive rows bijectively across all 32 banks.
                let low_bits = bank_bits - group_bits;
                let low_mask = (1u64 << low_bits) - 1;
                let grp_mask = (1u64 << group_bits) - 1;
                let bank_high = ((channel_addr >> bank_lo) ^ (channel_addr >> row_lo)) & grp_mask;
                let bank_low = ((channel_addr >> (bank_lo + group_bits))
                    ^ (channel_addr >> (row_lo + group_bits)))
                    & low_mask;
                (bank_low | (bank_high << low_bits)) as u32
            }
            DramStandard::Gddr6
            | DramStandard::Gddr7
            | DramStandard::Lpddr5
            | DramStandard::Lpddr5x => {
                let bank_mask = (1u64 << bank_bits) - 1;
                (((channel_addr >> bank_lo) ^ (channel_addr >> row_lo)) & bank_mask) as u32
            }
        };

        let banks_per_sid = self.bank_groups * self.banks_per_group;
        let sid = row % self.stack_ids;
        let bank = bank_in_sid + sid * banks_per_sid;
        let bank_group = bank / self.banks_per_group;

        DramAddress {
            slice,
            channel: global_channel,
            bank_group: bank_group as u8,
            bank: bank as u8,
            row,
            col,
        }
    }
}

impl Default for AddressMapConfig {
    fn default() -> Self {
        Self::hbm3e_default()
    }
}

/// Fold physical address bits above the 2 MB page boundary into bits `[20:8]`.
#[inline]
pub fn l2_fold_page(address: u64) -> u64 {
    let mut folded = address & ((1u64 << L2_PAGE_SHIFT) - 1);
    let mut page = address >> L2_PAGE_SHIFT;
    while page != 0 {
        folded ^= (page & L2_BLOCK_MASK) << L2_BLOCK_SHIFT;
        page >>= 13;
    }
    folded
}

/// Compute the 4-bit GF(2) parity L2 slice group (`0..16`) from a page-folded address.
#[inline]
pub fn l2_slice_group(folded: u64) -> u32 {
    let mut group = 0u32;
    for (row, &mask) in L2_SLICE_GROUP_MASKS.iter().enumerate() {
        group |= ((folded & mask).count_ones() & 1) << row;
    }
    group
}

/// Compute the base-3 in-group slice index (`0..3`) for 48- and 96-slice topologies.
#[inline]
pub fn l2_slice_in_group(folded: u64) -> u32 {
    let mut block = (((folded >> L2_BLOCK_SHIFT) & L2_BLOCK_MASK) as u32) & !2u32;
    if (block & 0x40) != 0 {
        block ^= 0x71;
    }
    let index =
        ((block & 1) | (((block >> 2) & 0xf) << 1) | (((block >> 7) & 0x3f) << 5)) as usize;
    (L2_SLICE_IN_GROUP[index] - b'0') as u32
}

/// Map a cache line base address to its L2 slice (`0..slices`).
#[inline]
pub fn l2_slice_of(line_base: u64, slices: u32, line_bytes: u64) -> u32 {
    let folded = l2_fold_page(line_base);
    match slices {
        2 | 4 | 8 => l2_slice_group(folded) & (slices - 1),
        16 => l2_slice_group(folded),
        48 => l2_slice_group(folded) * 3 + l2_slice_in_group(folded),
        64 => {
            l2_slice_group(folded)
                | (((folded & L2_SLICE64_EXTRA_MASKS[0]).count_ones() & 1) << 4)
                | (((folded & L2_SLICE64_EXTRA_MASKS[1]).count_ones() & 1) << 5)
        }
        96 => {
            (l2_slice_group(folded) * 3 + l2_slice_in_group(folded)) * 2
                + (((folded >> 9) & 1) as u32)
        }
        _ => ((line_base / line_bytes) % slices as u64) as u32,
    }
}

struct L2BlockRanks {
    rank: [u16; (L2_BLOCK_MASK as usize) + 1],
    stride: u32,
}

fn make_block_ranks(slices: u32) -> L2BlockRanks {
    let mut rank = [0u16; (L2_BLOCK_MASK as usize) + 1];
    let mut taken = [0u32; 96];
    let mut stride = 0u32;
    for block in 0..=(L2_BLOCK_MASK as usize) {
        let slice = l2_slice_of((block as u64) << L2_BLOCK_SHIFT, slices, DEFAULT_LINE_BYTES)
            as usize;
        rank[block] = taken[slice] as u16;
        taken[slice] += 1;
        if taken[slice] > stride {
            stride = taken[slice];
        }
    }
    L2BlockRanks { rank, stride }
}

static RANKS_48: OnceLock<L2BlockRanks> = OnceLock::new();
static RANKS_96: OnceLock<L2BlockRanks> = OnceLock::new();

/// Compute the dense per-slice line index of a physical address.
#[inline]
pub fn l2_slice_line(address: u64, slices: u32, line_bytes: u64) -> u64 {
    let mut line = address / line_bytes;
    let line_offset_bits = line_bytes.trailing_zeros();
    if line_offset_bits > L2_BLOCK_SHIFT {
        return line / slices as u64;
    }
    if slices == 48 || slices == 96 {
        let ranks = if slices == 48 {
            RANKS_48.get_or_init(|| make_block_ranks(48))
        } else {
            RANKS_96.get_or_init(|| make_block_ranks(96))
        };
        let block = ((l2_fold_page(address) >> L2_BLOCK_SHIFT) & L2_BLOCK_MASK) as usize;
        let lines_per_block = 1u64 << (L2_BLOCK_SHIFT - line_offset_bits);
        return ((address >> L2_PAGE_SHIFT) * ranks.stride as u64 + ranks.rank[block] as u64)
            * lines_per_block
            + (line & (lines_per_block - 1));
    }
    let (pivots, count): (&[u32], usize) = match slices {
        2 => (&L2_SLICE_GROUP_PIVOTS, 1),
        4 => (&L2_SLICE_GROUP_PIVOTS, 2),
        8 => (&L2_SLICE_GROUP_PIVOTS, 3),
        16 => (&L2_SLICE_GROUP_PIVOTS, 4),
        64 => (&L2_SLICE64_PIVOTS, 6),
        _ => return line / slices as u64,
    };
    for &pivot in pivots[..count].iter().rev() {
        let bit = pivot - line_offset_bits;
        line = ((line >> (bit + 1)) << bit) | (line & ((1u64 << bit) - 1));
    }
    line
}

/// Select the slice-local DRAM channel / pseudo-channel (`0..channels_per_slice`).
#[inline]
pub fn l2_channel_of(
    address: u64,
    slices: u32,
    channels_per_slice: u32,
    line_bytes: u64,
) -> u32 {
    let slice_line = l2_slice_line(address, slices, line_bytes);
    if channels_per_slice == 2 {
        (slice_line & L2_CHANNEL_SELECT_MASK).count_ones() & 1
    } else {
        ((slice_line >> 1) % channels_per_slice as u64) as u32
    }
}

/// Map a physical address to its compressed byte offset inside the selected channel.
#[inline]
pub fn l2_channel_address(
    address: u64,
    slices: u32,
    channels_per_slice: u32,
    line_bytes: u64,
) -> u64 {
    let slice_line = l2_slice_line(address, slices, line_bytes);
    let channel_line = if channels_per_slice != 2 {
        (slice_line >> 1) / channels_per_slice as u64 * 2 + (slice_line & 1)
    } else {
        (slice_line & 1)
            | (((slice_line >> 3) & 1) << 1)
            | (((slice_line >> 5) & 1) << 2)
            | (((slice_line >> 2) & 1) << 3)
            | (((slice_line >> 4) & 1) << 4)
            | ((slice_line >> 6) << 5)
    };
    channel_line * line_bytes + address % line_bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_ten_standards_roundtrip_and_validate() {
        assert_eq!(DramStandard::ALL.len(), 10);
        for std in DramStandard::ALL {
            assert_eq!(DramStandard::parse(std.slug()), Some(std));
            assert_eq!(DramStandard::parse(std.name()), Some(std));
            let cfg = AddressMapConfig::for_standard(std);
            assert_eq!(cfg.standard, std);
            assert!(cfg.validate().is_ok());
            assert_eq!(
                std.has_separate_row_col_ca(),
                std.is_hbm_family(),
                "only HBM family has separate row/col CA"
            );
        }
        assert_eq!(AddressMapConfig::default(), AddressMapConfig::hbm3e_default());
        assert_eq!(DramStandard::parse("unknown"), None);
    }

    #[test]
    fn ddr5_sequential_rows_distribute_across_all_bgs_and_banks() {
        let cfg = AddressMapConfig::ddr5_default();
        let row_lo = cfg.offset_bits() + cfg.col_bits() + cfg.bank_bits_per_sid();
        let mut bg_mask = 0u32;
        let mut bank_mask = 0u32;
        for r in 0..32u64 {
            let d = cfg.decode_channel_address(0, 0, r << row_lo);
            if r < 8 {
                bg_mask |= 1u32 << d.bank_group;
            }
            bank_mask |= 1u32 << d.bank;
        }
        assert_eq!(bg_mask, 0xFF);
        assert_eq!(bank_mask, u32::MAX);
    }
}
