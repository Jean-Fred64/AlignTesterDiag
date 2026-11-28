//! High-Precision Low-Level Format Engine & MFM Track Synthesizer
//!
//! Provides zero-allocation MFM bitstream synthesis, pre-compensated flux translation (72 MHz),
//! CRC16-CCITT generation via lookup tables, Paula AmigaDOS split even/odd encoding,
//! and Greaseweazle `GW_FLUX` packet generation for low-level floppy formatting.

use crate::hw::fs::{generate_sector_payload, FsInitMode};
use crate::hw::protocol::PresetProfile;

impl PresetProfile {
    /// Returns the exact ordered list of expected logical sector IDs (`R`) for this profile:
    /// - `Pc35Dd`, `Pc525Dd`, `Pc525DdOnHd`, `Atari35Dd`: `1..=9`
    /// - `Pc35Hd`: `1..=18`
    /// - `Pc525Hd`: `1..=15`
    /// - `Amiga35Dd`: `0..=10` (11 AmigaDOS sectors)
    /// - `Cpc30Data`: `0xC1..=0xC9`
    pub fn expected_sector_ids(&self) -> Vec<u8> {
        match self {
            PresetProfile::Pc35Dd
            | PresetProfile::Pc525Dd
            | PresetProfile::Pc525DdOnHd
            | PresetProfile::Atari35Dd => (1..=9).collect(),
            PresetProfile::Pc35Hd => (1..=18).collect(),
            PresetProfile::Pc525Hd => (1..=15).collect(),
            PresetProfile::Amiga35Dd => (0..=10).collect(),
            PresetProfile::Cpc30Data => (0xC1..=0xC9).collect(),
        }
    }
}

/// Greaseweazle master sample clock frequency (72 MHz)
#[allow(dead_code)]
pub const GW_SAMPLE_FREQ_HZ: f64 = 72_000_000.0;

/// Write pre-compensation timing shift: 125 nanoseconds (9 ticks @ 72 MHz, 6 ticks = 120 ns @ 50 MHz)
pub const WRITE_PRECOMP_TICKS: u32 = 9;

/// Inner track threshold for write pre-compensation on 80-track (96/135 TPI) profiles (>= Cylinder 40)
pub const WRITE_PRECOMP_MIN_CYL: u8 = 40;

/// Inner track threshold for write pre-compensation on 40-track (48 TPI) profiles (>= Cylinder 20)
pub const WRITE_PRECOMP_MIN_CYL_40: u8 = 20;

/// IBM PC / MS-DOS standard post-index Gap 1 (0x4E preamble before Sector 1 sync)
/// MS-DOS 6.22 formats 720K/360K DD disks with ~160 bytes of 0x4E (+ 12 bytes 0x00 sync = 172 bytes,
/// ~5504 µs @ 250 kbps / ~4587 µs @ 300 kbps), giving real PC FDC PLLs (e.g. Sony MPF920)
/// sufficient lock time after the INDEX pulse.
pub const GAP1_PC_DD: usize = 160;

/// IBM PC / MS-DOS standard Gap 3 format lengths (uPD765 / INT 13h DPT)
pub const GAP3_PC_35_HD: usize = 0x6C; // 108 bytes (1.44M, 18 sectors)
pub const GAP3_PC_35_DD: usize = 0x54; // 84 bytes (720K, 9 sectors)
pub const GAP3_PC_525_HD: usize = 0x54; // 84 bytes (1.2M, 15 sectors)
pub const GAP3_PC_525_DD: usize = 0x50; // 80 bytes (360K, 9 sectors — DD & DD on HD)

// ============================================================================
// CRC16-CCITT Acceleration Table (Polynom 0x1021, Init 0xFFFF)
// ============================================================================

/// Compile-time generation of the 256-entry CRC16-CCITT lookup table (polynom 0x1021)
pub const fn generate_crc16_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut curr = (i as u16) << 8;
        let mut j = 0;
        while j < 8 {
            if (curr & 0x8000) != 0 {
                curr = (curr << 1) ^ 0x1021;
            } else {
                curr <<= 1;
            }
            j += 1;
        }
        table[i] = curr;
        i += 1;
    }
    table
}

/// Static CRC16-CCITT lookup table
pub const CRC16_TABLE: [u16; 256] = generate_crc16_table();

/// Accelerated CRC16-CCITT step using precalculated lookup table
#[inline(always)]
pub fn crc16_update(crc: u16, byte: u8) -> u16 {
    let idx = (((crc >> 8) as u8) ^ byte) as usize;
    (crc << 8) ^ CRC16_TABLE[idx]
}

/// Computes CRC16-CCITT over a slice with initial seed 0xFFFF
pub fn compute_crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc = crc16_update(crc, b);
    }
    crc
}

// ============================================================================
// Static MFM Encoding Lookup Table
// ============================================================================

/// Compile-time generation of the 2x256 MFM encoding lookup table.
/// Table index 0: previous data bit was 0.
/// Table index 1: previous data bit was 1.
pub const fn generate_mfm_encode_table() -> [[u16; 256]; 2] {
    let mut table = [[0u16; 256]; 2];
    let mut prev_bit_idx = 0;
    while prev_bit_idx < 2 {
        let mut byte_val = 0;
        while byte_val < 256 {
            let mut mfm_word = 0u16;
            let mut prev = prev_bit_idx != 0;
            let mut bit_pos = 7;
            loop {
                let bit = ((byte_val >> bit_pos) & 1) != 0;
                let clock = !prev && !bit;
                let data = bit;
                let mfm_pair = ((if clock { 1 } else { 0 }) << 1) | (if data { 1 } else { 0 });
                mfm_word = (mfm_word << 2) | mfm_pair;
                prev = bit;
                if bit_pos == 0 {
                    break;
                }
                bit_pos -= 1;
            }
            table[prev_bit_idx][byte_val] = mfm_word;
            byte_val += 1;
        }
        prev_bit_idx += 1;
    }
    table
}

/// Static MFM byte-to-word encoding lookup table (2 x 256 entries)
pub const MFM_ENCODE_TABLE: [[u16; 256]; 2] = generate_mfm_encode_table();

/// Altered MFM sync word for 0xA1 with dropped clock transition: 0x4489 (binary `0100 0100 1000 1001`)
pub const MFM_SYNC_A1_DROPPED: u16 = 0x4489;

/// AmigaDOS sync word: 0x4489
pub const AMIGA_SYNC_WORD: u16 = 0x4489;

// ============================================================================
// Reusable Track & Flux Buffers (Zero-Allocation)
// ============================================================================

/// Reusable scratchpad buffers for synthesizing MFM tracks and Greaseweazle flux streams
pub struct MfmTrackBuffer {
    pub bits: Vec<bool>,
    pub flux_ticks: Vec<u32>,
    pub gw_flux_bytes: Vec<u8>,
}

impl Default for MfmTrackBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl MfmTrackBuffer {
    /// Creates a preallocated buffer capable of holding multiple revolutions of HD/DD flux
    pub fn new() -> Self {
        Self {
            bits: Vec::with_capacity(160_000),
            flux_ticks: Vec::with_capacity(80_000),
            gw_flux_bytes: Vec::with_capacity(131_072),
        }
    }

    /// Resets all buffers without deallocating their heap capacity
    #[allow(dead_code)]
    pub fn clear(&mut self) {
        self.bits.clear();
        self.flux_ticks.clear();
        self.gw_flux_bytes.clear();
    }
}

// ============================================================================
// MFM Track Encoder
// ============================================================================

/// High-Precision MFM Track Encoder for standard retro diskette layouts
pub struct MfmTrackEncoder;

impl MfmTrackEncoder {
    /// Encodes a single byte into the output bit stream using the static MFM lookup table,
    /// updating `last_bit` in place.
    #[inline(always)]
    pub fn push_mfm_byte(bits: &mut Vec<bool>, byte: u8, last_bit: &mut bool) {
        let prev_idx = if *last_bit { 1 } else { 0 };
        let mfm_word = MFM_ENCODE_TABLE[prev_idx][byte as usize];
        for shift in (0..16).rev() {
            bits.push(((mfm_word >> shift) & 1) != 0);
        }
        *last_bit = (byte & 1) != 0;
    }

    /// Encodes multiple identical bytes with MFM formatting
    pub fn push_mfm_repeat(bits: &mut Vec<bool>, byte: u8, count: usize, last_bit: &mut bool) {
        for _ in 0..count {
            Self::push_mfm_byte(bits, byte, last_bit);
        }
    }

    /// Appends the altered sync word `0xA1*` (MFM `0x4489`) with dropped clock bit
    #[inline(always)]
    pub fn push_altered_sync_a1(bits: &mut Vec<bool>, last_bit: &mut bool) {
        for shift in (0..16).rev() {
            bits.push(((MFM_SYNC_A1_DROPPED >> shift) & 1) != 0);
        }
        *last_bit = true; // 0x4489 ends with data bit 1
    }

    /// Appends an Amiga sync word `0x4489`
    #[inline(always)]
    pub fn push_amiga_sync_word(bits: &mut Vec<bool>, last_bit: &mut bool) {
        for shift in (0..16).rev() {
            bits.push(((AMIGA_SYNC_WORD >> shift) & 1) != 0);
        }
        *last_bit = true;
    }

    /// Appends a raw 32-bit word directly to the bit stream (MSB first)
    #[allow(dead_code)]
    pub fn push_u32_bits(bits: &mut Vec<bool>, val: u32) {
        for shift in (0..32).rev() {
            bits.push(((val >> shift) & 1) != 0);
        }
    }

    /// Synthesizes a full MFM track bitstream into the provided buffer based on the active PresetProfile with standard Blank fill
    #[allow(dead_code)]
    pub fn encode_track_into(
        preset: PresetProfile,
        cyl: u8,
        head: u8,
        buffer: &mut MfmTrackBuffer,
    ) {
        Self::encode_track_into_with_fs(preset, cyl, head, FsInitMode::Blank, buffer);
    }

    /// Synthesizes a full MFM track bitstream into the provided buffer based on the active PresetProfile and FsInitMode
    pub fn encode_track_into_with_fs(
        preset: PresetProfile,
        cyl: u8,
        head: u8,
        fs_mode: FsInitMode,
        buffer: &mut MfmTrackBuffer,
    ) {
        buffer.bits.clear();
        let mut last_bit = false;

        match preset {
            PresetProfile::Amiga35Dd => {
                Self::encode_amiga_track(cyl, head, fs_mode, &mut buffer.bits, &mut last_bit);
            }
            PresetProfile::Pc35Hd => {
                // IBM PC 1.44M HD: 18 sectors, 512B, Gap1=80, Gap2=22, Gap3=0x6C (108), 500 kbps @ 300 RPM
                // 1 rev @ 300 RPM = 200,000 MFM bit cells (200.0 ms). Target 198,500 MFM bits (198.5 ms)
                // leaving >= 1.5 ms safety margin before next INDEX.
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    18,
                    1,
                    80,
                    22,
                    GAP3_PC_35_HD,
                    fs_mode,
                    198_500,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
            PresetProfile::Pc35Dd => {
                // IBM PC 720K DD: 9 sectors, 512B, Gap1=160 (~5120 µs 0x4E + 12B 0x00 -> ~5504 µs Gap0),
                // Gap2=22, Gap3=0x54 (84), 250 kbps @ 300 RPM.
                // 1 rev @ 300 RPM = 100,000 MFM bit cells (200.0 ms). Target 99,250 MFM bits (198.5 ms).
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    9,
                    1,
                    GAP1_PC_DD,
                    22,
                    GAP3_PC_35_DD,
                    fs_mode,
                    99_250,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
            PresetProfile::Pc525Hd => {
                // 5.25" HD (1.2M): 15 sectors, 512B, Gap1=80, Gap2=22, Gap3=0x54 (84), 500 kbps @ 360 RPM
                // 1 rev @ 360 RPM = 166,667 MFM bit cells (166.67 ms). Target 165,000 MFM bits (165.0 ms).
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    15,
                    1,
                    80,
                    22,
                    GAP3_PC_525_HD,
                    fs_mode,
                    165_000,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
            PresetProfile::Pc525DdOnHd => {
                // 5.25" DD on HD (360K @ 360 RPM): 9 sectors, 512B, Gap1=160 (~4587 µs Gap0),
                // Gap2=22, Gap3=0x50 (80), 300 kbps @ 360 RPM.
                // 1 rev @ 360 RPM = 100,000 MFM bit cells (166.67 ms). Target 99,000 MFM bits (165.0 ms).
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    9,
                    1,
                    GAP1_PC_DD,
                    22,
                    GAP3_PC_525_DD,
                    fs_mode,
                    99_000,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
            PresetProfile::Pc525Dd => {
                // 5.25" DD (360K @ 300 RPM): 9 sectors, 512B, Gap1=160 (~5504 µs Gap0),
                // Gap2=22, Gap3=0x50 (80), 250 kbps @ 300 RPM.
                // 1 rev @ 300 RPM = 100,000 MFM bit cells (200.0 ms). Target 99,250 MFM bits (198.5 ms).
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    9,
                    1,
                    GAP1_PC_DD,
                    22,
                    GAP3_PC_525_DD,
                    fs_mode,
                    99_250,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
            PresetProfile::Atari35Dd => {
                // Atari ST 720K: 9 sectors, 512B, Gap1=32, Gap2=22, Gap3=54, 250 kbps @ 300 RPM
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    9,
                    1,
                    32,
                    22,
                    54,
                    fs_mode,
                    99_250,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
            PresetProfile::Cpc30Data => {
                // Amstrad CPC 3.0" Data: 9 sectors (0xC1..0xC9), 512B, Gap1=32, Gap2=22, Gap3=54, 250 kbps @ 300 RPM
                Self::encode_ibm_track(
                    preset,
                    cyl,
                    head,
                    9,
                    0xC1,
                    32,
                    22,
                    54,
                    fs_mode,
                    99_250,
                    &mut buffer.bits,
                    &mut last_bit,
                );
            }
        }
    }

    /// Internal generator for standard IBM PC / ISO track format (WD177x / uPD765 compliant)
    #[allow(clippy::too_many_arguments)]
    fn encode_ibm_track(
        preset: PresetProfile,
        cyl: u8,
        head: u8,
        sector_count: u8,
        first_sector_id: u8,
        gap1_len: usize,
        gap2_len: usize,
        gap3_len: usize,
        fs_mode: FsInitMode,
        target_track_mfm_bits: usize,
        bits: &mut Vec<bool>,
        last_bit: &mut bool,
    ) {
        // 1. Post-Index Gap 1 (Lead-in Gap)
        Self::push_mfm_repeat(bits, 0x4E, gap1_len, last_bit);

        let mut payload = [0u8; 512];

        // 2. Sectors
        for sec_idx in 0..sector_count {
            let sec_id = first_sector_id + sec_idx;

            // Generate sector payload (Blank 0xE5 or OS structure)
            generate_sector_payload(preset, cyl, head, sec_id, fs_mode, &mut payload);

            // --- ID Field ---
            // Sync: 12 bytes 0x00
            Self::push_mfm_repeat(bits, 0x00, 12, last_bit);

            // Altered Sync: 3x 0xA1* (0x4489)
            Self::push_altered_sync_a1(bits, last_bit);
            Self::push_altered_sync_a1(bits, last_bit);
            Self::push_altered_sync_a1(bits, last_bit);

            // IDAM (0xFE) + Cyl + Head + Sector + Size (2 = 512 bytes)
            let id_data = [0xA1, 0xA1, 0xA1, 0xFE, cyl, head, sec_id, 2];
            let id_crc = compute_crc16(&id_data);

            Self::push_mfm_byte(bits, 0xFE, last_bit);
            Self::push_mfm_byte(bits, cyl, last_bit);
            Self::push_mfm_byte(bits, head, last_bit);
            Self::push_mfm_byte(bits, sec_id, last_bit);
            Self::push_mfm_byte(bits, 2, last_bit);
            Self::push_mfm_byte(bits, (id_crc >> 8) as u8, last_bit);
            Self::push_mfm_byte(bits, (id_crc & 0xFF) as u8, last_bit);

            // Gap 2 (Inter-field Gap): 22 bytes 0x4E
            Self::push_mfm_repeat(bits, 0x4E, gap2_len, last_bit);

            // --- Data Field ---
            // Sync: 12 bytes 0x00
            Self::push_mfm_repeat(bits, 0x00, 12, last_bit);

            // Altered Sync: 3x 0xA1* (0x4489)
            Self::push_altered_sync_a1(bits, last_bit);
            Self::push_altered_sync_a1(bits, last_bit);
            Self::push_altered_sync_a1(bits, last_bit);

            // DAM (0xFB) + 512 bytes of data + CRC16
            let mut data_crc = 0xFFFFu16;
            data_crc = crc16_update(data_crc, 0xA1);
            data_crc = crc16_update(data_crc, 0xA1);
            data_crc = crc16_update(data_crc, 0xA1);
            data_crc = crc16_update(data_crc, 0xFB);

            Self::push_mfm_byte(bits, 0xFB, last_bit);
            for &byte in &payload {
                data_crc = crc16_update(data_crc, byte);
                Self::push_mfm_byte(bits, byte, last_bit);
            }
            Self::push_mfm_byte(bits, (data_crc >> 8) as u8, last_bit);
            Self::push_mfm_byte(bits, (data_crc & 0xFF) as u8, last_bit);

            // Gap 3 (Inter-sector Gap)
            Self::push_mfm_repeat(bits, 0x4E, gap3_len, last_bit);
        }

        // 3. Gap 4b (Lead-out & Index Splice Area)
        // Pad with 0x4E up to target_track_mfm_bits (198.5 ms @ 300 RPM / 165.0 ms @ 360 RPM)
        // so the full MFM track fits cleanly inside one revolution with >= 1.5 ms margin before INDEX.
        while bits.len() + 16 <= target_track_mfm_bits {
            Self::push_mfm_byte(bits, 0x4E, last_bit);
        }
    }

    /// Splits a 32-bit longword into (even, odd) 32-bit masked words (0x55555555) for Paula MFM encoding
    #[inline(always)]
    pub fn split_amiga_even_odd(val: u32) -> (u32, u32) {
        let even = (val >> 1) & 0x5555_5555;
        let odd = val & 0x5555_5555;
        (even, odd)
    }

    /// Encodes a 32-bit masked halfword (with 16 data bits in 0x55555555 format) into 32 MFM bits with clock bit insertion
    #[inline(always)]
    pub fn push_amiga_mfm_halfword(bits: &mut Vec<bool>, half: u32, last_bit: &mut bool) {
        let mut hi_byte = 0u8;
        let mut lo_byte = 0u8;
        for i in 0..8 {
            let bit_hi = ((half >> (16 + 2 * i)) & 1) as u8;
            let bit_lo = ((half >> (2 * i)) & 1) as u8;
            hi_byte |= bit_hi << i;
            lo_byte |= bit_lo << i;
        }
        MfmTrackEncoder::push_mfm_byte(bits, hi_byte, last_bit);
        MfmTrackEncoder::push_mfm_byte(bits, lo_byte, last_bit);
    }

    /// Encodes a 32-bit word into 64 MFM bits via its 4 big-endian bytes with clock transitions
    #[allow(dead_code)]
    #[inline(always)]
    pub fn push_mfm_u32(bits: &mut Vec<bool>, val: u32, last_bit: &mut bool) {
        for &byte in &val.to_be_bytes() {
            MfmTrackEncoder::push_mfm_byte(bits, byte, last_bit);
        }
    }

    /// Encodes a single Amiga sector (sync 0x44894489, header, label, header CRC, data, data CRC, inter-sector gap 0xAAAA)
    fn encode_amiga_sector(
        cyl: u8,
        head: u8,
        sec_id: u8,
        fs_mode: FsInitMode,
        payload_buf: &mut [u8; 512],
        bits: &mut Vec<bool>,
        last_bit: &mut bool,
    ) {
        generate_sector_payload(
            PresetProfile::Amiga35Dd,
            cyl,
            head,
            sec_id,
            fs_mode,
            payload_buf,
        );

        let track_num = (cyl << 1) | (head & 1);

        // 1. Sync: 2 raw words 0x44894489 (32 bits MFM)
        Self::push_amiga_sync_word(bits, last_bit);
        Self::push_amiga_sync_word(bits, last_bit);

        // 2. Info longword: format (0xFF) | track_num | sec_id | secs_to_gap (11 - sec_id)
        let format_byte = 0xFFu32;
        let secs_to_gap = (11 - (sec_id % 11)) as u32;
        let info = (format_byte << 24)
            | ((track_num as u32) << 16)
            | ((sec_id as u32) << 8)
            | secs_to_gap;

        let (even_info, odd_info) = Self::split_amiga_even_odd(info);
        Self::push_amiga_mfm_halfword(bits, even_info, last_bit);
        Self::push_amiga_mfm_halfword(bits, odd_info, last_bit);

        // 3. Sector Label (16 bytes = 4 longwords of 0x00000000)
        let label = [0x00000000u32; 4];
        let mut even_labels = [0u32; 4];
        let mut odd_labels = [0u32; 4];
        for i in 0..4 {
            let (e, o) = Self::split_amiga_even_odd(label[i]);
            even_labels[i] = e;
            odd_labels[i] = o;
            Self::push_amiga_mfm_halfword(bits, even_labels[i], last_bit);
        }
        for &odd in &odd_labels {
            Self::push_amiga_mfm_halfword(bits, odd, last_bit);
        }

        // 4. Header Checksum: XOR over info + labels masked to 0x55555555
        let mut hdr_chk = even_info ^ odd_info;
        for i in 0..4 {
            hdr_chk ^= even_labels[i] ^ odd_labels[i];
        }
        hdr_chk &= 0x5555_5555;

        let even_hdr_chk = 0u32;
        let odd_hdr_chk = hdr_chk;
        Self::push_amiga_mfm_halfword(bits, even_hdr_chk, last_bit);
        Self::push_amiga_mfm_halfword(bits, odd_hdr_chk, last_bit);

        // 5. Data Field: 512 bytes = 128 longwords
        let mut data_lws = [0u32; 128];
        for (i, lw) in data_lws.iter_mut().enumerate() {
            let offset = i * 4;
            *lw = u32::from_be_bytes([
                payload_buf[offset],
                payload_buf[offset + 1],
                payload_buf[offset + 2],
                payload_buf[offset + 3],
            ]);
        }

        let mut even_data = [0u32; 128];
        let mut odd_data = [0u32; 128];
        let mut data_chk = 0u32;

        for i in 0..128 {
            let (e, o) = Self::split_amiga_even_odd(data_lws[i]);
            even_data[i] = e;
            odd_data[i] = o;
            data_chk ^= e ^ o;
        }
        data_chk &= 0x5555_5555;

        let even_data_chk = 0u32;
        let odd_data_chk = data_chk;
        Self::push_amiga_mfm_halfword(bits, even_data_chk, last_bit);
        Self::push_amiga_mfm_halfword(bits, odd_data_chk, last_bit);

        for &d in &even_data {
            Self::push_amiga_mfm_halfword(bits, d, last_bit);
        }
        for &d in &odd_data {
            Self::push_amiga_mfm_halfword(bits, d, last_bit);
        }

        // 6. Inter-sector gap: 1 byte of 0x00 MFM (16 bits / 2 bytes MFM 0xAAAA)
        Self::push_mfm_repeat(bits, 0x00, 1, last_bit);
    }

    /// Internal generator for AmigaDOS DD track format (11 sectors of 512B, Paula split even/odd MFM)
    /// Continuous un-indexed track stream with overlap loop (approx 108,000 MFM bits ~ 1.08 rev)
    fn encode_amiga_track(
        cyl: u8,
        head: u8,
        fs_mode: FsInitMode,
        bits: &mut Vec<bool>,
        last_bit: &mut bool,
    ) {
        let mut payload = [0u8; 512];
        let mut sec_idx = 0u8;

        // Encode consecutive sectors starting with 0..10 and repeating from start (overlap loop)
        // until reaching target stream length of at least 108,000 MFM bits (~1.08 rev / ~216 ms)
        while bits.len() < 108_000 {
            let sec_id = sec_idx % 11;
            Self::encode_amiga_sector(cyl, head, sec_id, fs_mode, &mut payload, bits, last_bit);
            sec_idx = sec_idx.wrapping_add(1);
        }
    }
}

// ============================================================================
// Flux Synthesizer (72 MHz Master Clock & Write Pre-compensation)
// ============================================================================

/// Translates MFM bit patterns into Greaseweazle 72 MHz sample intervals
/// with optional write pre-compensation and RLE byte emission.
pub struct FluxSynthesizer;

impl FluxSynthesizer {
    /// Computes the base clock tick length at 72 MHz for a given preset profile
    #[inline(always)]
    pub fn base_tick_clock_for_preset(preset: PresetProfile) -> u32 {
        match preset {
            PresetProfile::Amiga35Dd => 142, // Amiga DD: ~1.973559 µs = 142 ticks @ 72 MHz (14 / 7.093790 MHz)
            PresetProfile::Pc35Hd | PresetProfile::Pc525Hd => 72, // 500 kbps (1.0 µs = 72 ticks)
            PresetProfile::Pc525DdOnHd => 120, // 300 kbps (1.667 µs = 120 ticks)
            _ => 144, // 250 kbps (2.0 µs = 144 ticks)
        }
    }

    /// Computes the base clock tick length at 72 MHz for a given bitrate in kbps
    #[allow(dead_code)]
    #[inline(always)]
    pub fn base_tick_clock(bitrate_kbps: u16) -> u32 {
        match bitrate_kbps {
            500 => 72,  // 1 µs = 72 ticks
            300 => 120, // 1.667 µs = 120 ticks
            250 => 144, // 2.0 µs = 144 ticks
            _ => 144,
        }
    }

    /// Returns the write pre-compensation trigger cylinder for a given preset profile:
    /// - 40-track (48 TPI) profiles (`Pc525Dd`, `Pc525DdOnHd`, `Cpc30Data`): `cyl >= 20`
    /// - 80-track (96/135 TPI) profiles (`Pc35Hd`, `Pc35Dd`, `Pc525Hd`, `Amiga35Dd`, `Atari35Dd`): `cyl >= 40`
    #[inline(always)]
    pub fn wpc_min_cyl_for_preset(preset: PresetProfile) -> u8 {
        if preset.is_48_tpi() {
            WRITE_PRECOMP_MIN_CYL_40
        } else {
            WRITE_PRECOMP_MIN_CYL
        }
    }

    /// Synthesizes raw MFM bits into 72 MHz flux interval ticks with write pre-compensation (default threshold cyl >= 40)
    #[allow(dead_code)]
    pub fn bits_to_flux_ticks(
        bits: &[bool],
        bitrate_kbps: u16,
        cyl: u8,
        out_flux: &mut Vec<u32>,
    ) {
        let tick_unit = Self::base_tick_clock(bitrate_kbps);
        Self::bits_to_flux_ticks_with_wpc(bits, tick_unit, cyl, WRITE_PRECOMP_MIN_CYL, out_flux);
    }

    /// Synthesizes raw MFM bits into 72 MHz flux interval ticks for a specific preset profile
    /// using its native write pre-compensation threshold (cyl >= 20 for 40-track, cyl >= 40 for 80-track).
    pub fn bits_to_flux_ticks_for_preset(
        bits: &[bool],
        preset: PresetProfile,
        cyl: u8,
        out_flux: &mut Vec<u32>,
    ) {
        let tick_unit = Self::base_tick_clock_for_preset(preset);
        let wpc_min_cyl = Self::wpc_min_cyl_for_preset(preset);
        Self::bits_to_flux_ticks_with_wpc(bits, tick_unit, cyl, wpc_min_cyl, out_flux);
    }

    /// Internal synthesizer mapping bit cells to 72 MHz ticks (default WPC threshold cyl >= 40)
    #[allow(dead_code)]
    pub fn bits_to_flux_ticks_with_unit(
        bits: &[bool],
        tick_unit: u32,
        cyl: u8,
        out_flux: &mut Vec<u32>,
    ) {
        Self::bits_to_flux_ticks_with_wpc(bits, tick_unit, cyl, WRITE_PRECOMP_MIN_CYL, out_flux);
    }

    /// Internal synthesizer mapping bit cells to 72 MHz ticks with configurable WPC cylinder threshold
    pub fn bits_to_flux_ticks_with_wpc(
        bits: &[bool],
        tick_unit: u32,
        cyl: u8,
        wpc_min_cyl: u8,
        out_flux: &mut Vec<u32>,
    ) {
        out_flux.clear();

        // 1. Extract raw transition interval counts (in bit cells)
        let mut count = 0u32;
        let mut first_transition = true;

        for &bit in bits {
            count += 1;
            if bit {
                if first_transition {
                    first_transition = false;
                } else {
                    out_flux.push(count * tick_unit);
                }
                count = 0;
            }
        }
        if count > 0 && !out_flux.is_empty() {
            out_flux.push(count * tick_unit);
        }

        // 2. Apply symmetric Write Pre-compensation for inner tracks (cyl >= wpc_min_cyl:
        //    >= 40 for 80-track profiles, >= 20 for 40-track 48 TPI profiles).
        // Compute per-interval signed deltas from the un-modified intervals so adjacent
        // patterns (e.g. 3T-2T-3T and 2T-3T-2T) are compensated symmetrically with zero
        // cumulative timing drift across the track.
        if cyl >= wpc_min_cyl && out_flux.len() >= 2 {
            let t2_nominal = 2 * tick_unit;
            let t3_nominal = 3 * tick_unit;
            let precomp = WRITE_PRECOMP_TICKS as i32;

            let len = out_flux.len();
            let mut deltas = vec![0i32; len];

            for i in 0..len - 1 {
                let curr = out_flux[i];
                let next = out_flux[i + 1];

                // Short interval (2T, or 1T for 110/011 doublets) adjacent to wide interval (>= 3T)
                let is_curr_short = curr <= t2_nominal + 5;
                let is_next_short = next <= t2_nominal + 5;
                let is_curr_wide = curr >= t3_nominal - 5;
                let is_next_wide = next >= t3_nominal - 5;

                if is_curr_short && is_next_wide {
                    // Transition between curr and next is shifted EARLY (-precomp on curr, +precomp on next)
                    deltas[i] -= precomp;
                    deltas[i + 1] += precomp;
                } else if is_curr_wide && is_next_short {
                    // Transition between curr and next is shifted LATE (+precomp on curr, -precomp on next)
                    deltas[i] += precomp;
                    deltas[i + 1] -= precomp;
                }
            }

            for i in 0..len {
                let adjusted = (out_flux[i] as i32) + deltas[i];
                out_flux[i] = adjusted.max(1) as u32;
            }
        }
    }

    /// Encodes a list of 72 MHz flux interval ticks into the Greaseweazle v4 byte format
    pub fn flux_ticks_to_gw_bytes(flux_ticks: &[u32], out_bytes: &mut Vec<u8>) {
        out_bytes.clear();

        for &ticks in flux_ticks {
            if ticks == 0 {
                continue;
            }
            if ticks < 250 {
                out_bytes.push(ticks as u8);
            } else if ticks < 250 + 5 * 255 {
                let delta = ticks - 250;
                let high = 250 + (delta / 255) as u8;
                let low = ((delta % 255) + 1) as u8;
                out_bytes.push(high);
                out_bytes.push(low);
            } else {
                // Large intervals encoded as space packets: [0x00, 0x02, b0, b1, b2, b3]
                let val_28 = ticks & 0x0FFF_FFFF;
                let b0 = ((val_28 & 0x7F) << 1) as u8;
                let b1 = (((val_28 >> 7) & 0x7F) << 1) as u8;
                let b2 = (((val_28 >> 14) & 0x7F) << 1) as u8;
                let b3 = (((val_28 >> 21) & 0x7F) << 1) as u8;
                out_bytes.extend_from_slice(&[0x00, 0x02, b0, b1, b2, b3]);
            }
        }

        // FLUXOP_END terminator: [0x00, 0x00]
        out_bytes.push(0x00);
        out_bytes.push(0x00);
    }

    /// High-level single-pass synthesizer with filesystem mode: transforms MFM bitstream into final Greaseweazle flux packet
    pub fn synthesize_track_with_fs(
        preset: PresetProfile,
        cyl: u8,
        head: u8,
        fs_mode: FsInitMode,
        buffer: &mut MfmTrackBuffer,
    ) {
        MfmTrackEncoder::encode_track_into_with_fs(preset, cyl, head, fs_mode, buffer);
        Self::bits_to_flux_ticks_for_preset(&buffer.bits, preset, cyl, &mut buffer.flux_ticks);
        Self::flux_ticks_to_gw_bytes(&buffer.flux_ticks, &mut buffer.gw_flux_bytes);
    }

    /// High-level single-pass synthesizer: transforms MFM bitstream into final Greaseweazle flux packet (Blank 0xE5)
    #[allow(dead_code)]
    pub fn synthesize_track(
        preset: PresetProfile,
        cyl: u8,
        head: u8,
        buffer: &mut MfmTrackBuffer,
    ) {
        Self::synthesize_track_with_fs(preset, cyl, head, FsInitMode::Blank, buffer);
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hw::decode_amiga_sectors_from_bits;

    #[test]
    fn test_crc16_lookup_table_matches_reference() {
        let test_data = [
            vec![0x00u8; 10],
            vec![0xFFu8; 10],
            vec![0xA1, 0xA1, 0xA1, 0xFE, 0, 0, 1, 2],
            vec![0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0],
        ];

        for data in test_data {
            let mut crc_table = 0xFFFFu16;
            for &b in &data {
                crc_table = crc16_update(crc_table, b);
            }

            // Reference bit-by-bit calculation
            let mut crc_ref = 0xFFFFu16;
            for &b in &data {
                crc_ref ^= (b as u16) << 8;
                for _ in 0..8 {
                    if (crc_ref & 0x8000) != 0 {
                        crc_ref = (crc_ref << 1) ^ 0x1021;
                    } else {
                        crc_ref <<= 1;
                    }
                }
            }

            assert_eq!(crc_table, crc_ref, "CRC mismatch for {:?}", data);

            // Self-zeroing check: appending CRC MSB-first should result in CRC 0
            let mut full = data.clone();
            full.push((crc_table >> 8) as u8);
            full.push((crc_table & 0xFF) as u8);
            assert_eq!(compute_crc16(&full), 0, "CRC self-verification failed");
        }
    }

    #[test]
    fn test_mfm_encode_table_rule_verification() {
        // Bit 1 -> 01
        // Bit 0 after 0 -> 10
        // Bit 0 after 1 -> 00

        // 0x00 after 0 -> 10 10 10 10 10 10 10 10 = 0xAAAA
        assert_eq!(MFM_ENCODE_TABLE[0][0x00], 0xAAAA);
        // 0x00 after 1 -> 00 10 10 10 10 10 10 10 = 0x2AAA
        assert_eq!(MFM_ENCODE_TABLE[1][0x00], 0x2AAA);
        // 0xFF after 0 -> 01 01 01 01 01 01 01 01 = 0x5555
        assert_eq!(MFM_ENCODE_TABLE[0][0xFF], 0x5555);
        // 0xFF after 1 -> 01 01 01 01 01 01 01 01 = 0x5555
        assert_eq!(MFM_ENCODE_TABLE[1][0xFF], 0x5555);
    }

    #[test]
    fn test_altered_sync_a1_drop_clock_word() {
        assert_eq!(MFM_SYNC_A1_DROPPED, 0x4489);
    }

    #[test]
    fn test_split_amiga_even_odd() {
        let val = 0x1234_5678;
        let (even, odd) = MfmTrackEncoder::split_amiga_even_odd(val);
        assert_eq!(even, (val >> 1) & 0x5555_5555);
        assert_eq!(odd, val & 0x5555_5555);
        assert_eq!(((even & 0x5555_5555) << 1) | (odd & 0x5555_5555), val);
    }

    #[test]
    fn test_flux_synthesizer_timings_250k_300k_500k_and_amiga() {
        assert_eq!(FluxSynthesizer::base_tick_clock(500), 72);
        assert_eq!(FluxSynthesizer::base_tick_clock(300), 120);
        assert_eq!(FluxSynthesizer::base_tick_clock(250), 144);
        assert_eq!(FluxSynthesizer::base_tick_clock_for_preset(PresetProfile::Amiga35Dd), 142);
    }

    #[test]
    fn test_write_precompensation_outer_vs_inner_track() {
        // Pattern with 2T followed by 4T: 1010001
        let bits = vec![true, false, true, false, false, false, true];
        let mut flux_outer = Vec::new();
        let mut flux_inner = Vec::new();

        // Track 10 (no precomp)
        FluxSynthesizer::bits_to_flux_ticks(&bits, 500, 10, &mut flux_outer);
        // Track 60 (with precomp)
        FluxSynthesizer::bits_to_flux_ticks(&bits, 500, 60, &mut flux_inner);

        assert_eq!(flux_outer[0], 144); // 2T = 144 ticks
        assert_eq!(flux_outer[1], 288); // 4T = 288 ticks

        // With precomp: 2T followed by 4T is shifted early (-9 ticks on 2T, +9 ticks on 4T)
        assert_eq!(flux_inner[0], 144 - WRITE_PRECOMP_TICKS);
        assert_eq!(flux_inner[1], 288 + WRITE_PRECOMP_TICKS);
        assert_eq!(
            flux_outer.iter().sum::<u32>(),
            flux_inner.iter().sum::<u32>(),
            "Precompensation must preserve total track duration"
        );
    }

    #[test]
    fn test_write_precompensation_symmetric_at_cyl_40() {
        // Pattern 3T, 2T, 3T: 1 001 01 001
        let bits_323 = vec![true, false, false, true, false, true, false, false, true];
        let mut flux_39 = Vec::new();
        let mut flux_40 = Vec::new();
        FluxSynthesizer::bits_to_flux_ticks(&bits_323, 500, 39, &mut flux_39);
        FluxSynthesizer::bits_to_flux_ticks(&bits_323, 500, 40, &mut flux_40);

        assert_eq!(flux_39, vec![216, 144, 216]);
        assert_eq!(
            flux_40,
            vec![
                216 + WRITE_PRECOMP_TICKS,
                144 - 2 * WRITE_PRECOMP_TICKS,
                216 + WRITE_PRECOMP_TICKS
            ]
        );
        assert_eq!(flux_39.iter().sum::<u32>(), flux_40.iter().sum::<u32>());

        // Pattern 2T, 3T, 2T: 1 01 001 01
        let bits_232 = vec![true, false, true, false, false, true, false, true];
        let mut flux_232_39 = Vec::new();
        let mut flux_232_40 = Vec::new();
        FluxSynthesizer::bits_to_flux_ticks(&bits_232, 500, 39, &mut flux_232_39);
        FluxSynthesizer::bits_to_flux_ticks(&bits_232, 500, 40, &mut flux_232_40);

        assert_eq!(flux_232_39, vec![144, 216, 144]);
        assert_eq!(
            flux_232_40,
            vec![
                144 - WRITE_PRECOMP_TICKS,
                216 + 2 * WRITE_PRECOMP_TICKS,
                144 - WRITE_PRECOMP_TICKS
            ]
        );
        assert_eq!(
            flux_232_39.iter().sum::<u32>(),
            flux_232_40.iter().sum::<u32>()
        );
    }

    #[test]
    fn test_gw_flux_rle_roundtrip_decoding() {
        use crate::hw::decode_gw_flux;

        let sample_ticks = vec![72, 144, 216, 288, 360, 432, 576, 1200];
        let mut gw_bytes = Vec::new();
        FluxSynthesizer::flux_ticks_to_gw_bytes(&sample_ticks, &mut gw_bytes);

        let decoded = decode_gw_flux(&gw_bytes);
        assert_eq!(decoded, sample_ticks);
    }

    #[test]
    fn test_amiga_track_encoding_and_decoder_roundtrip() {
        let mut buffer = MfmTrackBuffer::new();
        MfmTrackEncoder::encode_track_into(PresetProfile::Amiga35Dd, 12, 1, &mut buffer);

        // Bitstream must reach ~108,000 to 115,000 bits (continuous stream with overlap loop)
        assert!(buffer.bits.len() >= 108_000, "Bitstream must be at least 108k bits, got {}", buffer.bits.len());

        let sectors = decode_amiga_sectors_from_bits(&buffer.bits);
        assert_eq!(sectors.len(), 11, "Should decode exactly 11 Amiga sectors");

        for (i, sec) in sectors.iter().enumerate() {
            assert_eq!(sec.cyl, 12);
            assert_eq!(sec.head, 1);
            assert_eq!(sec.sec_id, i as u8);
            assert_eq!(sec.status, crate::hw::SectorStatus::Ok);
            assert!(sec.crc_ok, "Amiga sector {} checksum should be valid", i);
        }
    }

    #[test]
    fn test_amiga_track_synthesis_os_ready_roundtrip() {
        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track_with_fs(PresetProfile::Amiga35Dd, 40, 0, FsInitMode::OsReady, &mut buffer);

        assert!(buffer.bits.len() >= 108_000);
        assert!(!buffer.flux_ticks.is_empty());
        assert_eq!(&buffer.gw_flux_bytes[buffer.gw_flux_bytes.len() - 2..], &[0x00, 0x00]);

        let sectors = decode_amiga_sectors_from_bits(&buffer.bits);
        assert_eq!(sectors.len(), 11, "Should decode 11 sectors in OS-Ready format");
        for (i, sec) in sectors.iter().enumerate() {
            assert_eq!(sec.cyl, 40);
            assert_eq!(sec.head, 0);
            assert_eq!(sec.sec_id, i as u8);
            assert_eq!(sec.status, crate::hw::SectorStatus::Ok);
            assert!(sec.crc_ok);
        }
    }

    #[test]
    fn test_amiga_track_encoding_length_and_margin() {
        let mut buffer = MfmTrackBuffer::new();
        MfmTrackEncoder::encode_track_into(PresetProfile::Amiga35Dd, 0, 0, &mut buffer);

        // Continuous stream with overlap loop reaches >= 108_000 bits (~1.08 rev)
        assert!(buffer.bits.len() >= 108_000, "Bitstream should reach at least 108k bits, got {}", buffer.bits.len());

        // Decode sectors and verify all 11 are valid
        let sectors = decode_amiga_sectors_from_bits(&buffer.bits);
        assert_eq!(sectors.len(), 11);
    }

    #[test]
    fn test_ibm_pc_hd_144m_track_synthesis_and_lengths() {
        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track(PresetProfile::Pc35Hd, 45, 0, &mut buffer);

        // Full 1.44M HD track with Gap 4b fits comfortably inside 198.5 ms (<= 198,500 MFM bits @ 500 kbps)
        // leaving >= 1.5 ms safety margin before next INDEX @ 300 RPM (and ~1.37 ms @ 300.2 RPM).
        assert!(
            (198_000..=198_500).contains(&buffer.bits.len()),
            "1.44M HD bitstream must be 198.0..=198.5 ms (198,000..=198,500 MFM bits), got {}",
            buffer.bits.len()
        );
        let total_ticks_72mhz: u64 = buffer.flux_ticks.iter().map(|&t| t as u64).sum();
        let total_ms = (total_ticks_72mhz as f64) / 72_000.0;
        assert!(
            (198.0..=198.5).contains(&total_ms),
            "1.44M HD flux duration must be 198.0..=198.5 ms, got {:.3} ms",
            total_ms
        );
        assert!(!buffer.flux_ticks.is_empty());
        assert!(!buffer.gw_flux_bytes.is_empty());
        // Must terminate with [0x00, 0x00]
        assert_eq!(&buffer.gw_flux_bytes[buffer.gw_flux_bytes.len() - 2..], &[0x00, 0x00]);
    }

    #[test]
    fn test_ibm_pc_dd_720k_track_synthesis_and_lengths() {
        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track(PresetProfile::Pc35Dd, 40, 1, &mut buffer);

        assert!(buffer.bits.len() >= 50_000, "Bitstream must be at least 50k bits, got {}", buffer.bits.len());
        assert!(!buffer.flux_ticks.is_empty());
        assert_eq!(&buffer.gw_flux_bytes[buffer.gw_flux_bytes.len() - 2..], &[0x00, 0x00]);
    }

    #[test]
    fn test_pc_525_hd_12m_track_synthesis() {
        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track(PresetProfile::Pc525Hd, 10, 0, &mut buffer);

        assert!(buffer.bits.len() >= 83_333, "Bitstream must be at least 83.3k bits, got {}", buffer.bits.len());
        assert_eq!(&buffer.gw_flux_bytes[buffer.gw_flux_bytes.len() - 2..], &[0x00, 0x00]);
    }

    #[test]
    fn test_pc_525_dd_on_hd_300k_track_synthesis() {
        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track(PresetProfile::Pc525DdOnHd, 20, 1, &mut buffer);

        assert!(buffer.bits.len() >= 50_000, "Bitstream must be at least 50k bits, got {}", buffer.bits.len());
        assert_eq!(&buffer.gw_flux_bytes[buffer.gw_flux_bytes.len() - 2..], &[0x00, 0x00]);
    }

    #[test]
    fn test_atari_and_cpc_track_synthesis() {
        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track(PresetProfile::Atari35Dd, 0, 0, &mut buffer);
        assert!(buffer.bits.len() >= 50_000);

        FluxSynthesizer::synthesize_track(PresetProfile::Cpc30Data, 0, 0, &mut buffer);
        assert!(buffer.bits.len() >= 50_000);
    }

    #[test]
    fn test_fat12_boot_sector_x86_stub_and_signature() {
        use crate::hw::fs::build_fat12_boot_sector;

        let pc_presets = [
            PresetProfile::Pc35Hd,
            PresetProfile::Pc35Dd,
            PresetProfile::Pc525Hd,
            PresetProfile::Pc525Dd,
            PresetProfile::Pc525DdOnHd,
        ];

        for preset in pc_presets {
            let mut sector = [0u8; 512];
            build_fat12_boot_sector(preset, &mut sector);

            // Starts with JMP SHORT 0x3E; NOP
            assert_eq!(&sector[0x00..=0x02], &[0xEB, 0x3C, 0x90]);
            // OEM ID "MSDOS5.0"
            assert_eq!(&sector[0x03..=0x0A], b"MSDOS5.0");
            // Authentic x86 16-bit boot prologue at 0x3E:
            // CLI; XOR AX, AX; MOV DS, AX; MOV SS, AX; MOV SP, 7C00h; STI
            assert_eq!(
                &sector[0x3E..0x49],
                &[0xFA, 0x33, 0xC0, 0x8E, 0xD8, 0x8E, 0xD0, 0xBC, 0x00, 0x7C, 0xFB]
            );
            // Contains standard "Non-System disk" message
            let needle = b"Non-System disk";
            assert!(
                sector[0x3E..0x1FE].windows(needle.len()).any(|w| w == needle),
                "Boot sector for {:?} must contain \"Non-System disk\"",
                preset
            );
            // Ends with 0x55 0xAA boot signature
            assert_eq!(&sector[0x1FE..=0x1FF], &[0x55, 0xAA]);
        }
    }

    #[test]
    fn test_wpc_threshold_40_vs_80_track_profiles() {
        // Pattern 2T followed by 4T: 1010001
        let bits = vec![true, false, true, false, false, false, true];

        // 40-track profiles (Pc525Dd, Pc525DdOnHd): WPC triggers at cyl >= 20, NOT at cyl 19
        for preset in [PresetProfile::Pc525Dd, PresetProfile::Pc525DdOnHd] {
            assert_eq!(FluxSynthesizer::wpc_min_cyl_for_preset(preset), 20);
            let tick = FluxSynthesizer::base_tick_clock_for_preset(preset);
            let mut flux_19 = Vec::new();
            let mut flux_20 = Vec::new();
            FluxSynthesizer::bits_to_flux_ticks_for_preset(&bits, preset, 19, &mut flux_19);
            FluxSynthesizer::bits_to_flux_ticks_for_preset(&bits, preset, 20, &mut flux_20);

            assert_eq!(flux_19, vec![2 * tick, 4 * tick]);
            assert_eq!(
                flux_20,
                vec![2 * tick - WRITE_PRECOMP_TICKS, 4 * tick + WRITE_PRECOMP_TICKS]
            );
            assert_eq!(
                flux_19.iter().sum::<u32>(),
                flux_20.iter().sum::<u32>(),
                "WPC must preserve total track duration for {:?}",
                preset
            );
        }

        // 80-track profiles (Pc35Hd, Pc35Dd, Pc525Hd): WPC triggers at cyl >= 40, NOT at cyl 39
        for preset in [PresetProfile::Pc35Hd, PresetProfile::Pc35Dd, PresetProfile::Pc525Hd] {
            assert_eq!(FluxSynthesizer::wpc_min_cyl_for_preset(preset), 40);
            let tick = FluxSynthesizer::base_tick_clock_for_preset(preset);
            let mut flux_39 = Vec::new();
            let mut flux_40 = Vec::new();
            FluxSynthesizer::bits_to_flux_ticks_for_preset(&bits, preset, 39, &mut flux_39);
            FluxSynthesizer::bits_to_flux_ticks_for_preset(&bits, preset, 40, &mut flux_40);

            assert_eq!(flux_39, vec![2 * tick, 4 * tick]);
            assert_eq!(
                flux_40,
                vec![2 * tick - WRITE_PRECOMP_TICKS, 4 * tick + WRITE_PRECOMP_TICKS]
            );
        }
    }

    #[test]
    fn test_all_five_pc_profiles_durations_gw_and_pauline() {
        use crate::backend::pauline::{decode_pauline_flux_stream, encode_pauline_write_flux_stream, PAULINE_SAMPLE_FREQ_HZ};

        let cases: &[(PresetProfile, u16, f64, f64, f64)] = &[
            (PresetProfile::Pc35Hd, 500, 200.0, 198.0, 198.6),
            (PresetProfile::Pc35Dd, 250, 200.0, 198.0, 198.6),
            (PresetProfile::Pc525Hd, 500, 166.67, 164.5, 165.1),
            (PresetProfile::Pc525Dd, 250, 200.0, 198.0, 198.6),
            (PresetProfile::Pc525DdOnHd, 300, 166.67, 164.5, 165.1),
        ];

        assert_eq!(GAP3_PC_35_HD, 0x6C);
        assert_eq!(GAP3_PC_35_DD, 0x54);
        assert_eq!(GAP3_PC_525_HD, 0x54);
        assert_eq!(GAP3_PC_525_DD, 0x50);

        let mut buffer = MfmTrackBuffer::new();
        for &(preset, expected_kbps, index_ms, min_ms, max_ms) in cases {
            assert_eq!(preset.target_data_rate(), expected_kbps);
            FluxSynthesizer::synthesize_track_with_fs(preset, 0, 0, FsInitMode::OsReady, &mut buffer);

            let gw_ticks: u64 = buffer.flux_ticks.iter().map(|&t| t as u64).sum();
            let gw_ms = (gw_ticks as f64) / 72_000.0;
            assert!(
                (min_ms..=max_ms).contains(&gw_ms) && gw_ms < index_ms - 1.4,
                "{:?} GW duration {:.3} ms out of range [{:.1}, {:.1}] (index {:.2} ms)",
                preset, gw_ms, min_ms, max_ms, index_ms
            );

            // Verify Pauline 50 MHz scaling preserves exact track duration with zero cumulative drift
            let raw_50m = encode_pauline_write_flux_stream(&buffer.flux_ticks);
            let roundtrip = decode_pauline_flux_stream(&raw_50m, PAULINE_SAMPLE_FREQ_HZ);
            let pauline_ticks_72m: u64 = roundtrip.flux.iter().map(|&t| t as u64).sum();
            let pauline_ms = (pauline_ticks_72m as f64) / 72_000.0;
            assert!(
                (gw_ms - pauline_ms).abs() < 0.01,
                "{:?} Pauline duration drift: GW={:.4} ms vs Pauline={:.4} ms",
                preset, gw_ms, pauline_ms
            );
        }
    }

    #[test]
    fn test_pc_35_dd_gap0_timing_msdos622_compatibility() {
        use crate::backend::pauline::{
            decode_pauline_flux_stream, encode_pauline_write_flux_stream, PAULINE_SAMPLE_FREQ_HZ,
        };
        use crate::hw::{get_valid_gap0, pll_flux_to_mfm_bits};

        const SYNC_48: [bool; 48] = [
            false, true, false, false, false, true, false, false, true, false, false, false, true,
            false, false, true, false, true, false, false, false, true, false, false, true, false,
            false, false, true, false, false, true, false, true, false, false, false, true, false,
            false, true, false, false, false, true, false, false, true,
        ];

        let mut buffer = MfmTrackBuffer::new();
        FluxSynthesizer::synthesize_track_with_fs(
            PresetProfile::Pc35Dd,
            0,
            0,
            FsInitMode::OsReady,
            &mut buffer,
        );

        let clock = FluxSynthesizer::base_tick_clock_for_preset(PresetProfile::Pc35Dd) as f64;
        assert_eq!(clock, 144.0);

        // 1. Measure Gap0 on raw Greaseweazle 72 MHz synthesized flux via SoftwarePll
        let gw_bits = pll_flux_to_mfm_bits(&buffer.flux_ticks, clock);
        let first_idam_bit = gw_bits
            .windows(48)
            .position(|w| w == SYNC_48)
            .expect("Must detect 3x 0xA1* IDAM sync in Pc35Dd track");
        let raw_gap0_us = (first_idam_bit as f64 * clock / 72.0).round() as u32;
        let valid_gap0 = get_valid_gap0(250, raw_gap0_us)
            .expect("Pc35Dd Gap0 must pass get_valid_gap0(250, ...)");

        assert!(
            (4500..=5800).contains(&valid_gap0),
            "Pc35Dd GW Gap0 must be within [4500, 5800] µs for MS-DOS 6.22 compatibility, got {} µs",
            valid_gap0
        );

        // 2. Measure Gap0 after Pauline 50 MHz write-stream roundtrip
        let raw_50m = encode_pauline_write_flux_stream(&buffer.flux_ticks);
        let roundtrip = decode_pauline_flux_stream(&raw_50m, PAULINE_SAMPLE_FREQ_HZ);
        let pauline_bits = pll_flux_to_mfm_bits(&roundtrip.flux, clock);
        let pauline_idam_bit = pauline_bits
            .windows(48)
            .position(|w| w == SYNC_48)
            .expect("Must detect 3x 0xA1* IDAM sync in Pauline Pc35Dd track");
        let pauline_gap0_us = (pauline_idam_bit as f64 * clock / 72.0).round() as u32;
        assert!(
            (4500..=5800).contains(&pauline_gap0_us),
            "Pc35Dd Pauline Gap0 must be within [4500, 5800] µs, got {} µs",
            pauline_gap0_us
        );
    }

    #[test]
    fn test_preset_profile_expected_sector_ids_all_profiles() {
        assert_eq!(PresetProfile::Pc35Dd.expected_sector_ids(), (1..=9).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Pc525Dd.expected_sector_ids(), (1..=9).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Pc525DdOnHd.expected_sector_ids(), (1..=9).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Atari35Dd.expected_sector_ids(), (1..=9).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Pc35Hd.expected_sector_ids(), (1..=18).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Pc525Hd.expected_sector_ids(), (1..=15).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Amiga35Dd.expected_sector_ids(), (0..=10).collect::<Vec<u8>>());
        assert_eq!(PresetProfile::Cpc30Data.expected_sector_ids(), (0xC1..=0xC9).collect::<Vec<u8>>());
    }
}
