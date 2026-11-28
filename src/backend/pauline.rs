//! Pauline Ethernet UDP binary bridge backend.
//!
//! Communicates with the `pauline` daemon running on the DE10-Nano over UDP
//! (default port 9000) using a minimal Little-Endian binary protocol.
//!
//! ## Wire Format (Little-Endian)
//! Request header (7 bytes):
//! - `magic`: `u32` LE = `0x504C4E01` ("PLN\x01")
//! - `seq`: `u16` LE
//! - `opcode`: `u8`
//! - `payload`: command-specific bytes
//!
//! Response packet (9 bytes):
//! - `magic`: `u32` LE = `0x504C4E01`
//! - `seq`: `u16` LE (echoed from request)
//! - `opcode`: `u8` (echoed from request)
//! - `status`: `u8` (`0x00` = OK)
//! - `value`: `u8` (protocol version for LOCK_HW, TRK00 state for RECALIBRATE/SEEK/READ_TRK00)

use std::io::ErrorKind;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};

use crate::backend::FloppyHardwareBackend;
use crate::hw::protocol::PresetProfile;
use crate::hw::DecodedGwFlux;

pub const PAULINE_DEFAULT_PORT: u16 = 9000;
pub const PAULINE_MAGIC: u32 = 0x504C_4E01;
#[allow(dead_code)]
pub const PAULINE_PROTO_VERSION: u8 = 0x01;
pub const PAULINE_SAMPLE_FREQ_HZ: u32 = 50_000_000;
pub const PAULINE_DEFAULT_STEP_DELAY_US: u16 = 3000;

/// Computes the optimal mechanical step delay (µs) for Pauline based on the active drive profile:
/// - 3.5" (HD / DD / Amiga / Atari ST) and 5.25" HD (1.2M) -> 3000 µs (3 ms)
/// - 5.25" DD (360K / IBM PC / C64 / Apple II) -> 6000 µs (6 ms)
/// - 3" (Amstrad CPC / Spectrum +3) -> 12000 µs (12 ms)
pub fn pauline_step_delay_for_profile(preset: PresetProfile) -> u16 {
    match preset {
        PresetProfile::Pc35Hd
        | PresetProfile::Pc35Dd
        | PresetProfile::Amiga35Dd
        | PresetProfile::Atari35Dd
        | PresetProfile::Pc525Hd => 3000,
        PresetProfile::Pc525Dd | PresetProfile::Pc525DdOnHd => 6000,
        PresetProfile::Cpc30Data => 12000,
    }
}

// Bus wiring modes (matches Pauline_UDP_Standalone/main_udp.c)
pub const PAULINE_BUS_SHUGART: u8 = 0;
pub const PAULINE_BUS_IBM_PC: u8 = 1;

// Opcodes
pub const CMD_LOCK_HW: u8 = 0x01;
pub const CMD_UNLOCK_HW: u8 = 0x02;
pub const CMD_SELECT_DRIVE: u8 = 0x10;
pub const CMD_MOTOR: u8 = 0x11;
pub const CMD_RECALIBRATE: u8 = 0x12;
pub const CMD_SEEK: u8 = 0x13;
pub const CMD_READ_TRK00: u8 = 0x14;
pub const CMD_GET_STATUS: u8 = 0x15;
pub const CMD_PANIC_RESET: u8 = 0x16;
pub const CMD_READ_FLUX: u8 = 0x20;
pub const CMD_WRITE_FLUX: u8 = 0x21;
pub const CMD_WRITE_FLUX_CHUNK: u8 = 0x22;

// Response status codes
pub const STATUS_OK: u8 = 0x00;
pub const STATUS_ERR_BAD_CMD: u8 = 0x01;
pub const STATUS_ERR_LOCKED: u8 = 0x02;
pub const STATUS_ERR_NOT_LOCKED: u8 = 0x03;
pub const STATUS_ERR_HW_FAIL: u8 = 0x04;
pub const STATUS_ERR_BAD_PARAM: u8 = 0x05;
pub const STATUS_ERR_WPROT: u8 = 0x06;
pub const STATUS_ERR_MISSING_CHUNK: u8 = 0x07;
pub const STATUS_ERR_CRC: u8 = 0x08;
pub const STATUS_ERR_LZ4: u8 = 0x09;
pub const STATUS_ERR_TIMEOUT: u8 = 0x0A;

pub const UDP_HEADER_LEN: usize = 7;
pub const UDP_RESPONSE_LEN: usize = 9;
pub const UDP_WRITE_RESP_LEN: usize = 16;
pub const UDP_WRITE_CHUNK_HDR_LEN: usize = 16;
pub const UDP_WRITE_CHUNK_MAX_PAYLOAD: usize = 1200;
pub const UDP_FLUX_HDR_LEN: usize = 26;
pub const UDP_FLUX_MAX_PAYLOAD: usize = 1360;
pub const WRITE_FLAG_DC_ERASE: u8 = 0x01;
pub const WRITE_FLAG_HEAD1: u8 = 0x02;
pub const WRITE_FLAG_HAS_HEAD: u8 = 0x04;

// Compact uncompressed flux stream opcodes (before LZ4 compression, from main_udp.c)
const FLUX_OP_END: u8 = 0x00;
const FLUX_OP_DELTA_U16: u8 = 0xFA;
const FLUX_OP_DELTA_U32: u8 = 0xFB;
const FLUX_OP_INDEX: u8 = 0xFC;

const DEFAULT_UDP_TIMEOUT_MS: u64 = 1500;
const SEEK_UDP_TIMEOUT_MS: u64 = 5000;
const WRITE_FLUX_UDP_TIMEOUT_MS: u64 = 4500;
const WRITE_FLUX_MAX_TIMEOUT_RETRIES: usize = 3;
const WRITE_TO_READ_RECOVERY_MS: u64 = 5;
const FLUX_FIRST_CHUNK_TIMEOUT_MS: u64 = 5000;
const FLUX_INTER_CHUNK_TIMEOUT_MS: u64 = 600;

/// Standard IEEE 802.3 CRC-32 (polynomial 0xEDB88320, matches Pauline_UDP_Standalone).
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    crc ^ 0xFFFF_FFFF
}

/// Decodes Pauline's compact 50 MHz flux+index byte stream (post-LZ4 decompression)
/// into AlignTesterDiag's native 72 MHz [`DecodedGwFlux`] representation.
///
/// Uses cumulative 64-bit timestamp scaling (`50 MHz -> 72 MHz`) so there is zero
/// cumulative rounding drift across an entire track revolution.
pub fn decode_pauline_flux_stream(raw: &[u8], sample_rate_hz: u32) -> DecodedGwFlux {
    let sr = if sample_rate_hz == 0 {
        PAULINE_SAMPLE_FREQ_HZ as u64
    } else {
        sample_rate_hz as u64
    };
    const TARGET_HZ: u64 = 72_000_000;

    let mut flux = Vec::with_capacity(raw.len());
    let mut index_timestamps = Vec::new();
    let mut index_flux_indices = Vec::new();

    let mut cum_src: u64 = 0;
    let mut prev_dst: u64 = 0;
    let mut pos = 0usize;
    let len = raw.len();

    while pos < len {
        let op = raw[pos];
        pos += 1;

        match op {
            FLUX_OP_END => break,
            FLUX_OP_DELTA_U16 => {
                if pos + 2 > len {
                    break;
                }
                let d = u16::from_le_bytes([raw[pos], raw[pos + 1]]) as u64;
                pos += 2;
                if d > 0 {
                    cum_src += d;
                    let cur_dst = (cum_src * TARGET_HZ + sr / 2) / sr;
                    let delta_dst = cur_dst.saturating_sub(prev_dst).max(1) as u32;
                    flux.push(delta_dst);
                    prev_dst = cur_dst;
                }
            }
            FLUX_OP_DELTA_U32 => {
                if pos + 4 > len {
                    break;
                }
                let d = u32::from_le_bytes([raw[pos], raw[pos + 1], raw[pos + 2], raw[pos + 3]]) as u64;
                pos += 4;
                if d > 0 {
                    cum_src += d;
                    let cur_dst = (cum_src * TARGET_HZ + sr / 2) / sr;
                    let delta_dst = cur_dst.saturating_sub(prev_dst).max(1) as u32;
                    flux.push(delta_dst);
                    prev_dst = cur_dst;
                }
            }
            FLUX_OP_INDEX => {
                if pos + 4 > len {
                    break;
                }
                let ts_src = u32::from_le_bytes([raw[pos], raw[pos + 1], raw[pos + 2], raw[pos + 3]]) as u64;
                pos += 4;
                let ts_dst = (((ts_src * TARGET_HZ + sr / 2) / sr) as u32) & 0x0FFF_FFFF;
                index_timestamps.push(ts_dst);
                index_flux_indices.push(flux.len());
            }
            1..=249 => {
                cum_src += op as u64;
                let cur_dst = (cum_src * TARGET_HZ + sr / 2) / sr;
                let delta_dst = cur_dst.saturating_sub(prev_dst).max(1) as u32;
                flux.push(delta_dst);
                prev_dst = cur_dst;
            }
            _ => {
                // Unknown reserved opcode: stop gracefully
                break;
            }
        }
    }

    DecodedGwFlux {
        flux,
        index_timestamps,
        index_flux_indices,
    }
}

/// Converts a duration or interval in AlignTesterDiag's 72 MHz clock to Pauline's 50 MHz clock.
#[inline]
pub fn scale_72mhz_to_50mhz(ticks_72mhz: u32) -> u32 {
    const SRC_HZ: u64 = 72_000_000;
    const DST_HZ: u64 = PAULINE_SAMPLE_FREQ_HZ as u64;
    (((ticks_72mhz as u64) * DST_HZ + (SRC_HZ / 2)) / SRC_HZ) as u32
}

/// Encodes AlignTesterDiag's 72 MHz flux transition intervals into Pauline's compact
/// 50 MHz byte stream (ready for `lz4_flex::block::compress`).
///
/// Uses cumulative 64-bit integer scaling (`72 MHz -> 50 MHz`) so there is zero
/// cumulative rounding drift across an entire track revolution.
pub fn encode_pauline_write_flux_stream(flux_ticks_72mhz: &[u32]) -> Vec<u8> {
    const SRC_HZ: u64 = 72_000_000;
    const DST_HZ: u64 = PAULINE_SAMPLE_FREQ_HZ as u64;

    let mut out = Vec::with_capacity(flux_ticks_72mhz.len() + 16);
    let mut cum_src: u64 = 0;
    let mut prev_dst: u64 = 0;

    for &t72 in flux_ticks_72mhz {
        if t72 == 0 {
            continue;
        }
        cum_src += t72 as u64;
        let cur_dst = (cum_src * DST_HZ + (SRC_HZ / 2)) / SRC_HZ;
        let delta = cur_dst.saturating_sub(prev_dst).max(1);
        prev_dst = cur_dst;

        if delta <= 249 {
            out.push(delta as u8);
        } else if delta <= u16::MAX as u64 {
            out.push(FLUX_OP_DELTA_U16);
            out.extend_from_slice(&(delta as u16).to_le_bytes());
        } else {
            out.push(FLUX_OP_DELTA_U32);
            out.extend_from_slice(&(delta as u32).to_le_bytes());
        }
    }

    out.push(FLUX_OP_END);
    out
}

/// Pre-encoded 50 MHz Pauline flux track, LZ4-compressed in memory before the formatting loop
/// to eliminate CPU encoding latency between passes.
#[derive(Clone, Debug)]
pub struct PreencodedPaulineTrack {
    pub uncompressed_len: u32,
    pub compressed: Vec<u8>,
}

impl PreencodedPaulineTrack {
    /// Converts 72 MHz flux transition intervals to Pauline's 50 MHz stream and LZ4-compresses it.
    pub fn from_flux_72mhz(flux_ticks_72mhz: &[u32]) -> Result<Self, String> {
        if flux_ticks_72mhz.is_empty() {
            return Err("Pauline pre-encode called with empty flux stream".to_string());
        }
        let raw_stream = encode_pauline_write_flux_stream(flux_ticks_72mhz);
        let compressed = lz4_flex::block::compress(&raw_stream);
        if compressed.len() > 512 * 1024 {
            return Err(format!(
                "Pauline write_flux compressed payload too large ({} bytes > 512 KB)",
                compressed.len()
            ));
        }
        let total_chunks = compressed.len().div_ceil(UDP_WRITE_CHUNK_MAX_PAYLOAD).max(1);
        if total_chunks > 512 {
            return Err(format!(
                "Pauline write_flux too many chunks ({} > 512)",
                total_chunks
            ));
        }
        Ok(Self {
            uncompressed_len: raw_stream.len() as u32,
            compressed,
        })
    }
}

/// Builds a `CMD_WRITE_FLUX_CHUNK (0x22)` UDP packet with Little-Endian header and IEEE CRC-32.
///
/// Header after 7-byte common UDP header (16 bytes):
/// `[session_id: u16, chunk_seq: u16, total_chunks: u16, offset: u32, chunk_len: u16, crc32: u32]`
pub fn build_write_flux_chunk_packet(
    req_seq: u16,
    session_id: u16,
    chunk_seq: u16,
    total_chunks: u16,
    offset: u32,
    payload: &[u8],
) -> Vec<u8> {
    let crc = crc32_ieee(payload);
    let mut body = Vec::with_capacity(UDP_WRITE_CHUNK_HDR_LEN + payload.len());
    body.extend_from_slice(&session_id.to_le_bytes());
    body.extend_from_slice(&chunk_seq.to_le_bytes());
    body.extend_from_slice(&total_chunks.to_le_bytes());
    body.extend_from_slice(&offset.to_le_bytes());
    body.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    body.extend_from_slice(&crc.to_le_bytes());
    body.extend_from_slice(payload);
    encode_request(req_seq, CMD_WRITE_FLUX_CHUNK, &body)
}

/// Builds a `CMD_WRITE_FLUX (0x21)` UDP execution packet.
///
/// Parameters after 7-byte common UDP header (9 bytes):
/// `[session_id: u16, uncompressed_len: u32, cue_at_index: u8, terminate_at_index: u8, flags: u8]`
pub fn build_write_flux_packet(
    req_seq: u16,
    session_id: u16,
    uncompressed_len: u32,
    cue_at_index: bool,
    terminate_at_index: bool,
    flags: u8,
) -> Vec<u8> {
    let mut body = [0u8; 9];
    body[0..2].copy_from_slice(&session_id.to_le_bytes());
    body[2..6].copy_from_slice(&uncompressed_len.to_le_bytes());
    body[6] = if cue_at_index { 1 } else { 0 };
    body[7] = if terminate_at_index { 1 } else { 0 };
    body[8] = flags;
    encode_request(req_seq, CMD_WRITE_FLUX, &body)
}

/// Decoded 16-byte Pauline `CMD_WRITE_FLUX (0x21)` response packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PaulineWriteResponse {
    pub seq: u16,
    pub opcode: u8,
    pub status: u8,
    /// Number of transitions written on `STATUS_OK`, or `first_missing_chunk` index on `STATUS_ERR_MISSING_CHUNK`.
    pub transitions_or_missing: u32,
    pub duration_us: u32,
}

/// Decodes a 16-byte Pauline `CMD_WRITE_FLUX (0x21)` response packet (Little-Endian).
pub fn decode_write_response(buf: &[u8]) -> Result<PaulineWriteResponse, String> {
    if buf.len() < UDP_WRITE_RESP_LEN {
        return Err(format!(
            "Short WRITE_FLUX response ({} bytes, expected {})",
            buf.len(),
            UDP_WRITE_RESP_LEN
        ));
    }
    let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
    if magic != PAULINE_MAGIC {
        return Err(format!(
            "Invalid Pauline magic 0x{:08X} (expected 0x{:08X})",
            magic, PAULINE_MAGIC
        ));
    }
    let seq = u16::from_le_bytes([buf[4], buf[5]]);
    let opcode = buf[6];
    let status = buf[7];
    let transitions_or_missing = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
    let duration_us = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
    Ok(PaulineWriteResponse {
        seq,
        opcode,
        status,
        transitions_or_missing,
        duration_us,
    })
}

/// Normalizes a `--pauline <IP[:PORT]>` argument, appending `:9000` when no port is given.
pub fn normalize_pauline_addr(raw: &str) -> String {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return format!("127.0.0.1:{}", PAULINE_DEFAULT_PORT);
    }
    // IPv6 bracketed form: [::1]:9000 or [::1]
    if trimmed.starts_with('[') {
        if trimmed.contains("]:") {
            return trimmed.to_string();
        }
        return format!("{}:{}", trimmed, PAULINE_DEFAULT_PORT);
    }
    // IPv4 or hostname with explicit port
    if let Some((host, port)) = trimmed.rsplit_once(':') {
        if !host.contains(':') && port.parse::<u16>().is_ok() {
            return trimmed.to_string();
        }
    }
    format!("{}:{}", trimmed, PAULINE_DEFAULT_PORT)
}

/// Encodes a Pauline UDP request packet (Little-Endian).
pub fn encode_request(seq: u16, opcode: u8, payload: &[u8]) -> Vec<u8> {
    let mut pkt = Vec::with_capacity(UDP_HEADER_LEN + payload.len());
    pkt.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
    pkt.extend_from_slice(&seq.to_le_bytes());
    pkt.push(opcode);
    pkt.extend_from_slice(payload);
    pkt
}

/// Decoded Pauline UDP response packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PaulineResponse {
    pub seq: u16,
    pub opcode: u8,
    pub status: u8,
    pub value: u8,
}

/// Decodes a 9-byte Pauline UDP response packet (Little-Endian).
pub fn decode_response(buf: &[u8]) -> Result<PaulineResponse, String> {
    if buf.len() < UDP_RESPONSE_LEN {
        return Err(format!(
            "Short UDP response ({} bytes, expected {})",
            buf.len(),
            UDP_RESPONSE_LEN
        ));
    }
    let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
    if magic != PAULINE_MAGIC {
        return Err(format!(
            "Invalid Pauline magic 0x{:08X} (expected 0x{:08X})",
            magic, PAULINE_MAGIC
        ));
    }
    let seq = u16::from_le_bytes([buf[4], buf[5]]);
    let opcode = buf[6];
    let status = buf[7];
    let value = buf[8];
    Ok(PaulineResponse {
        seq,
        opcode,
        status,
        value,
    })
}

fn status_str(status: u8) -> &'static str {
    match status {
        STATUS_OK => "OK",
        STATUS_ERR_BAD_CMD => "BAD_CMD",
        STATUS_ERR_LOCKED => "HW_LOCKED_BY_OTHER_CLIENT",
        STATUS_ERR_NOT_LOCKED => "HW_NOT_LOCKED",
        STATUS_ERR_HW_FAIL => "HW_FAIL",
        STATUS_ERR_BAD_PARAM => "BAD_PARAM",
        STATUS_ERR_WPROT => "WRITE_PROTECTED",
        STATUS_ERR_MISSING_CHUNK => "MISSING_CHUNK",
        STATUS_ERR_CRC => "CRC32_MISMATCH",
        STATUS_ERR_LZ4 => "LZ4_DECOMPRESS_ERROR",
        STATUS_ERR_TIMEOUT => "WRITE_TIMEOUT",
        _ => "UNKNOWN_ERROR",
    }
}

/// Ethernet UDP client backend for Pauline DE10-Nano.
pub struct PaulineBackend {
    socket: UdpSocket,
    target: SocketAddr,
    target_display: String,
    seq: u16,
    write_session_id: u16,
    protocol_version: u8,
    drive: u8,
    side: u8,
    bus_mode: u8,
    step_delay_us: u16,
    motor_on: bool,
    locked: bool,
    last_trk00: bool,
}

impl PaulineBackend {
    /// Connects to Pauline at `addr` (`IP` or `IP:PORT`, default port 9000) and acquires `LOCK_HW`.
    pub fn connect(addr: &str) -> Result<Self, String> {
        let normalized = normalize_pauline_addr(addr);
        let target = normalized
            .to_socket_addrs()
            .map_err(|e| format!("Invalid Pauline address '{}': {}", normalized, e))?
            .next()
            .ok_or_else(|| format!("Could not resolve Pauline address '{}'", normalized))?;

        let bind_addr = if target.is_ipv6() { "[::]:0" } else { "0.0.0.0:0" };
        let socket = UdpSocket::bind(bind_addr)
            .map_err(|e| format!("Failed to bind local UDP socket: {}", e))?;
        socket
            .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)))
            .map_err(|e| format!("Failed to set UDP read timeout: {}", e))?;
        socket
            .set_write_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)))
            .map_err(|e| format!("Failed to set UDP write timeout: {}", e))?;

        let mut backend = Self {
            socket,
            target,
            target_display: normalized,
            seq: 0,
            write_session_id: 0,
            protocol_version: 0,
            drive: 0,
            side: 0,
            bus_mode: PAULINE_BUS_IBM_PC,
            step_delay_us: PAULINE_DEFAULT_STEP_DELAY_US,
            motor_on: false,
            locked: false,
            last_trk00: false,
        };

        let resp = backend.exchange(CMD_LOCK_HW, &[], Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS))?;
        backend.protocol_version = resp.value;
        backend.locked = true;
        Ok(backend)
    }

    /// Protocol version returned by Pauline on `CMD_LOCK_HW`.
    pub fn protocol_version(&self) -> u8 {
        self.protocol_version
    }

    fn select_drive_payload(&self) -> [u8; 5] {
        let step_le = self.step_delay_us.to_le_bytes();
        [self.drive, self.side, self.bus_mode, step_le[0], step_le[1]]
    }

    /// Synchronizes floppy bus wiring mode (`0 = Shugart`, `1 = IBM PC`) with Pauline
    /// via `CMD_SELECT_DRIVE (0x10)` 5-byte payload `[drive, side, bus_mode, step_delay_us(u16 LE)]`.
    #[allow(dead_code)]
    pub fn set_bus_mode(&mut self, bus_mode: u8) -> Result<(), String> {
        self.bus_mode = if bus_mode != 0 {
            PAULINE_BUS_IBM_PC
        } else {
            PAULINE_BUS_SHUGART
        };
        let payload = self.select_drive_payload();
        self.exchange(
            CMD_SELECT_DRIVE,
            &payload,
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        Ok(())
    }

    /// Synchronizes mechanical step delay (µs) with Pauline via `CMD_SELECT_DRIVE (0x10)`.
    pub fn set_step_delay_us(&mut self, step_delay_us: u16) -> Result<(), String> {
        self.step_delay_us = step_delay_us.clamp(500, 30_000);
        let payload = self.select_drive_payload();
        self.exchange(
            CMD_SELECT_DRIVE,
            &payload,
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        Ok(())
    }

    /// Synchronizes both bus wiring mode and mechanical step delay (µs) in a single UDP datagram.
    pub fn set_bus_and_step_delay(&mut self, bus_mode: u8, step_delay_us: u16) -> Result<(), String> {
        self.bus_mode = if bus_mode != 0 {
            PAULINE_BUS_IBM_PC
        } else {
            PAULINE_BUS_SHUGART
        };
        self.step_delay_us = step_delay_us.clamp(500, 30_000);
        let payload = self.select_drive_payload();
        self.exchange(
            CMD_SELECT_DRIVE,
            &payload,
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        Ok(())
    }

    /// Queries Pauline's hardware status bitmask via `CMD_GET_STATUS (0x15)`:
    /// `b0=TRK00, b1=INDEX, b2=WPT, b3=MOTOR, b4=SIDE, b5=LOCKED`.
    pub fn get_status(&mut self) -> Result<u8, String> {
        let resp = self.exchange(
            CMD_GET_STATUS,
            &[],
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        self.last_trk00 = (resp.value & 0x01) != 0;
        Ok(resp.value)
    }

    /// Immediately cuts WGATE, stops the write/dump DMA engine, turns motor OFF, and selects Side 0
    /// via `CMD_PANIC_RESET (0x16)`.
    pub fn panic_reset(&mut self) -> Result<(), String> {
        self.exchange(
            CMD_PANIC_RESET,
            &[],
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        self.motor_on = false;
        self.side = 0;
        Ok(())
    }

    fn next_write_session_id(&mut self) -> u16 {
        self.write_session_id = self.write_session_id.wrapping_add(1);
        if self.write_session_id == 0 {
            self.write_session_id = 1;
        }
        self.write_session_id
    }

    fn send_write_flux_exec(
        &mut self,
        session_id: u16,
        uncompressed_len: u32,
        cue_at_index: bool,
        terminate_at_index: bool,
        flags: u8,
    ) -> Result<PaulineWriteResponse, String> {
        let mut buf = [0u8; 64];
        let timeout = Duration::from_millis(WRITE_FLUX_UDP_TIMEOUT_MS);

        for retry in 0..=WRITE_FLUX_MAX_TIMEOUT_RETRIES {
            let seq = self.next_seq();
            let pkt = build_write_flux_packet(
                seq,
                session_id,
                uncompressed_len,
                cue_at_index,
                terminate_at_index,
                flags,
            );

            let _ = self.socket.set_read_timeout(Some(timeout));
            self.socket
                .send_to(&pkt, self.target)
                .map_err(|e| format!("UDP send_to {} (WRITE_FLUX) failed: {}", self.target, e))?;

            let start = Instant::now();
            loop {
                if start.elapsed() > timeout {
                    if retry < WRITE_FLUX_MAX_TIMEOUT_RETRIES {
                        break;
                    }
                    let _ = self
                        .socket
                        .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)));
                    return Err(format!(
                        "Pauline WRITE_FLUX response timeout after {} retries (session_id={})",
                        WRITE_FLUX_MAX_TIMEOUT_RETRIES, session_id
                    ));
                }
                match self.socket.recv_from(&mut buf) {
                    Ok((n, _from)) => {
                        if n < UDP_RESPONSE_LEN {
                            continue;
                        }
                        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
                        if magic != PAULINE_MAGIC {
                            continue;
                        }
                        let rx_seq = u16::from_le_bytes([buf[4], buf[5]]);
                        // Ignore ACKs belonging to 0x22 chunks or stale commands
                        if rx_seq != seq {
                            continue;
                        }
                        let op = buf[6];
                        if op != CMD_WRITE_FLUX {
                            continue;
                        }
                        let _ = self
                            .socket
                            .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)));
                        return decode_write_response(&buf[..n]);
                    }
                    Err(e)
                        if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) =>
                    {
                        if retry < WRITE_FLUX_MAX_TIMEOUT_RETRIES {
                            break;
                        }
                        let _ = self
                            .socket
                            .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)));
                        return Err(format!(
                            "Pauline WRITE_FLUX UDP timeout after {} retries (session_id={}): {}",
                            WRITE_FLUX_MAX_TIMEOUT_RETRIES, session_id, e
                        ));
                    }
                    Err(e) => {
                        let _ = self
                            .socket
                            .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)));
                        return Err(format!("Pauline WRITE_FLUX UDP recv error: {}", e));
                    }
                }
            }
        }

        let _ = self
            .socket
            .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)));
        Err("Pauline WRITE_FLUX response timeout".to_string())
    }

    /// Captures raw 50 MHz magnetic flux from Pauline's DDR3 DMA buffer via `CMD_READ_FLUX (0x20)`.
    ///
    /// Receives LZ4-compressed UDP chunks (<= 1360 bytes payload each), verifies per-chunk
    /// IEEE CRC-32, decompresses via `lz4_flex::block::decompress`, and converts the 50 MHz
    /// flux + INDEX stream to AlignTesterDiag's native 72 MHz [`DecodedGwFlux`].
    pub fn read_flux(&mut self, revs: u8, duration_ms: u16) -> Result<DecodedGwFlux, String> {
        let seq = self.next_seq();
        let dur_le = duration_ms.to_le_bytes();
        let pkt = encode_request(seq, CMD_READ_FLUX, &[revs, dur_le[0], dur_le[1]]);

        let _ = self
            .socket
            .set_read_timeout(Some(Duration::from_millis(FLUX_FIRST_CHUNK_TIMEOUT_MS)));
        self.socket
            .send_to(&pkt, self.target)
            .map_err(|e| format!("UDP send_to {} (READ_FLUX) failed: {}", self.target, e))?;

        let mut buf = [0u8; UDP_FLUX_HDR_LEN + UDP_FLUX_MAX_PAYLOAD + 64];
        let mut chunks: Vec<Option<Vec<u8>>> = Vec::new();
        let mut received_count: usize = 0;
        let mut total_chunks_expected: usize = 0;
        let mut uncompressed_size: usize = 0;
        let mut sample_rate_hz: u32 = PAULINE_SAMPLE_FREQ_HZ;
        let start = Instant::now();
        let overall_deadline = Duration::from_millis(FLUX_FIRST_CHUNK_TIMEOUT_MS + 3000);

        loop {
            if start.elapsed() > overall_deadline {
                return Err(format!(
                    "Pauline READ_FLUX overall timeout ({}/{} chunks received)",
                    received_count, total_chunks_expected
                ));
            }

            let (n, _from) = self.socket.recv_from(&mut buf).map_err(|e| {
                format!(
                    "Pauline READ_FLUX UDP recv error ({}/{} chunks): {}",
                    received_count, total_chunks_expected, e
                )
            })?;

            if n < UDP_RESPONSE_LEN {
                continue;
            }
            let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
            if magic != PAULINE_MAGIC {
                continue;
            }
            let req_seq = u16::from_le_bytes([buf[4], buf[5]]);
            if req_seq != seq {
                continue;
            }
            let opcode = buf[6];
            if opcode != CMD_READ_FLUX {
                continue;
            }
            let status = buf[7];
            if status != STATUS_OK {
                return Err(format!(
                    "Pauline READ_FLUX rejected: {} (0x{:02X})",
                    status_str(status),
                    status
                ));
            }

            if n < UDP_FLUX_HDR_LEN {
                return Err(format!(
                    "Pauline READ_FLUX short chunk header ({} bytes, expected >= {})",
                    n, UDP_FLUX_HDR_LEN
                ));
            }

            let chunk_idx = u16::from_le_bytes([buf[8], buf[9]]) as usize;
            let total_chunks = u16::from_le_bytes([buf[10], buf[11]]) as usize;
            let raw_len = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]) as usize;
            let payload_len = u16::from_le_bytes([buf[16], buf[17]]) as usize;
            let expected_crc = u32::from_le_bytes([buf[18], buf[19], buf[20], buf[21]]);
            let sr_hz = u32::from_le_bytes([buf[22], buf[23], buf[24], buf[25]]);

            if total_chunks == 0 || chunk_idx >= total_chunks {
                return Err(format!(
                    "Pauline READ_FLUX invalid chunk index {}/{}",
                    chunk_idx, total_chunks
                ));
            }
            if UDP_FLUX_HDR_LEN + payload_len > n {
                return Err(format!(
                    "Pauline READ_FLUX truncated chunk {} (hdr+payload {} > datagram {})",
                    chunk_idx,
                    UDP_FLUX_HDR_LEN + payload_len,
                    n
                ));
            }

            let payload = &buf[UDP_FLUX_HDR_LEN..UDP_FLUX_HDR_LEN + payload_len];
            let actual_crc = crc32_ieee(payload);
            if actual_crc != expected_crc {
                return Err(format!(
                    "Pauline READ_FLUX CRC32 mismatch on chunk {} (got 0x{:08X}, expected 0x{:08X})",
                    chunk_idx, actual_crc, expected_crc
                ));
            }

            if chunks.is_empty() {
                chunks = vec![None; total_chunks];
                total_chunks_expected = total_chunks;
                uncompressed_size = raw_len;
                sample_rate_hz = if sr_hz > 0 { sr_hz } else { PAULINE_SAMPLE_FREQ_HZ };
                let _ = self
                    .socket
                    .set_read_timeout(Some(Duration::from_millis(FLUX_INTER_CHUNK_TIMEOUT_MS)));
            } else if total_chunks != total_chunks_expected {
                return Err(format!(
                    "Pauline READ_FLUX inconsistent total_chunks ({} vs {})",
                    total_chunks, total_chunks_expected
                ));
            }

            if chunks[chunk_idx].is_none() {
                chunks[chunk_idx] = Some(payload.to_vec());
                received_count += 1;
            }

            if received_count == total_chunks_expected {
                break;
            }
        }

        let _ = self
            .socket
            .set_read_timeout(Some(Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS)));

        let total_comp_len: usize = chunks
            .iter()
            .map(|c| c.as_ref().map_or(0, |v| v.len()))
            .sum();
        let mut compressed = Vec::with_capacity(total_comp_len);
        for (idx, chunk_opt) in chunks.into_iter().enumerate() {
            let data = chunk_opt.ok_or_else(|| {
                format!(
                    "Pauline READ_FLUX missing chunk {}/{}",
                    idx, total_chunks_expected
                )
            })?;
            compressed.extend_from_slice(&data);
        }

        let decompressed = lz4_flex::block::decompress(&compressed, uncompressed_size)
            .map_err(|e| format!("Pauline READ_FLUX LZ4 decompress error: {}", e))?;

        Ok(decode_pauline_flux_stream(&decompressed, sample_rate_hz))
    }

    /// Transmits a pre-encoded, LZ4-compressed 50 MHz flux track via `CMD_WRITE_FLUX_CHUNK (0x22)`
    /// and executes it on Pauline's FPGA via `CMD_WRITE_FLUX (0x21)` with targeted missing-chunk
    /// retransmission and idempotent session retry.
    pub fn write_preencoded_flux(
        &mut self,
        track: &PreencodedPaulineTrack,
        cue_at_index: bool,
        terminate_at_index: bool,
    ) -> Result<bool, String> {
        let session_id = self.next_write_session_id();
        let chunks: Vec<&[u8]> = track
            .compressed
            .chunks(UDP_WRITE_CHUNK_MAX_PAYLOAD)
            .collect();
        let total_chunks = chunks.len().max(1);
        if total_chunks > 512 {
            return Err(format!(
                "Pauline write_flux too many chunks ({} > 512)",
                total_chunks
            ));
        }

        // 1. Transmit all 0x22 chunks with CRC-32
        for (idx, chunk_data) in chunks.iter().enumerate() {
            let offset = (idx * UDP_WRITE_CHUNK_MAX_PAYLOAD) as u32;
            let seq = self.next_seq();
            let pkt = build_write_flux_chunk_packet(
                seq,
                session_id,
                idx as u16,
                total_chunks as u16,
                offset,
                chunk_data,
            );
            self.socket.send_to(&pkt, self.target).map_err(|e| {
                format!(
                    "UDP send_to {} (WRITE_FLUX_CHUNK {}) failed: {}",
                    self.target, idx, e
                )
            })?;
        }

        // 2. Trigger CMD_WRITE_FLUX (0x21) with targeted retransmission on STATUS_ERR_MISSING_CHUNK
        let write_flags = WRITE_FLAG_HAS_HEAD | if self.side != 0 { WRITE_FLAG_HEAD1 } else { 0 };
        const MAX_MISSING_RETRIES: usize = 8;
        for _attempt in 0..=MAX_MISSING_RETRIES {
            let resp = self.send_write_flux_exec(
                session_id,
                track.uncompressed_len,
                cue_at_index,
                terminate_at_index,
                write_flags,
            )?;

            match resp.status {
                STATUS_OK => return Ok(true),
                STATUS_ERR_WPROT => return Ok(false),
                STATUS_ERR_MISSING_CHUNK => {
                    let missing_idx = resp.transitions_or_missing as usize;
                    if missing_idx >= chunks.len() {
                        return Err(format!(
                            "Pauline WRITE_FLUX reported invalid missing chunk index {} (total {})",
                            missing_idx,
                            chunks.len()
                        ));
                    }
                    let offset = (missing_idx * UDP_WRITE_CHUNK_MAX_PAYLOAD) as u32;
                    let seq = self.next_seq();
                    let pkt = build_write_flux_chunk_packet(
                        seq,
                        session_id,
                        missing_idx as u16,
                        total_chunks as u16,
                        offset,
                        chunks[missing_idx],
                    );
                    self.socket.send_to(&pkt, self.target).map_err(|e| {
                        format!(
                            "UDP retransmit chunk {} to {} failed: {}",
                            missing_idx, self.target, e
                        )
                    })?;
                }
                other => {
                    return Err(format!(
                        "Pauline WRITE_FLUX failed: {} (0x{:02X})",
                        status_str(other),
                        other
                    ));
                }
            }
        }

        Err("Pauline WRITE_FLUX failed: too many missing-chunk retransmissions".to_string())
    }

    /// Performs a zero-overhead Read-After-Write cycle using a pre-encoded LZ4 track:
    /// writes via `CMD_WRITE_FLUX`, waits for head write-to-read recovery (`5 ms`),
    /// then captures the freshly written track via `CMD_READ_FLUX (0x20)`.
    pub fn write_preencoded_flux_and_read_back(
        &mut self,
        track: &PreencodedPaulineTrack,
        cue_at_index: bool,
        terminate_at_index: bool,
        verify_revs: u8,
        verify_duration_ms: u16,
    ) -> Result<Option<DecodedGwFlux>, String> {
        let written = self.write_preencoded_flux(track, cue_at_index, terminate_at_index)?;
        if !written {
            return Ok(None);
        }
        std::thread::sleep(Duration::from_millis(WRITE_TO_READ_RECOVERY_MS));
        let captured = self.read_flux(verify_revs, verify_duration_ms)?;
        Ok(Some(captured))
    }

    /// Performs a Read-After-Write cycle: writes 72 MHz flux transitions via `CMD_WRITE_FLUX`,
    /// waits for head write-to-read recovery, then captures the freshly written track via
    /// `CMD_READ_FLUX (0x20)` for sector & CRC verification.
    ///
    /// Returns:
    /// - `Ok(Some(DecodedGwFlux))` when the write succeeded and the read-back capture completed.
    /// - `Ok(None)` when the diskette is hardware write-protected (`STATUS_ERR_WPROT`).
    /// - `Err(msg)` on UDP/hardware failure during write or read-back.
    #[allow(dead_code)]
    pub fn write_flux_and_read_back(
        &mut self,
        flux_ticks_72mhz: &[u32],
        cue_at_index: bool,
        terminate_at_index: bool,
        verify_revs: u8,
        verify_duration_ms: u16,
    ) -> Result<Option<DecodedGwFlux>, String> {
        let written = self.write_flux(flux_ticks_72mhz, cue_at_index, terminate_at_index)?;
        if !written {
            return Ok(None);
        }
        std::thread::sleep(Duration::from_millis(WRITE_TO_READ_RECOVERY_MS));
        let captured = self.read_flux(verify_revs, verify_duration_ms)?;
        Ok(Some(captured))
    }

    fn next_seq(&mut self) -> u16 {
        self.seq = self.seq.wrapping_add(1);
        if self.seq == 0 {
            self.seq = 1;
        }
        self.seq
    }

    fn exchange(
        &mut self,
        opcode: u8,
        payload: &[u8],
        timeout: Duration,
    ) -> Result<PaulineResponse, String> {
        let seq = self.next_seq();
        let pkt = encode_request(seq, opcode, payload);

        let _ = self.socket.set_read_timeout(Some(timeout));
        self.socket
            .send_to(&pkt, self.target)
            .map_err(|e| format!("UDP send_to {} failed: {}", self.target, e))?;

        let mut buf = [0u8; 64];
        loop {
            let (n, _from) = self
                .socket
                .recv_from(&mut buf)
                .map_err(|e| format!("UDP recv timeout/error from {}: {}", self.target, e))?;
            let resp = decode_response(&buf[..n])?;
            // Ignore stale/out-of-order replies if any
            if resp.seq != seq {
                continue;
            }
            if resp.opcode != opcode {
                return Err(format!(
                    "UDP opcode mismatch: sent 0x{:02X}, got 0x{:02X}",
                    opcode, resp.opcode
                ));
            }
            if resp.status != STATUS_OK {
                return Err(format!(
                    "Pauline rejected cmd 0x{:02X}: {} (0x{:02X})",
                    opcode,
                    status_str(resp.status),
                    resp.status
                ));
            }
            return Ok(resp);
        }
    }
}

impl FloppyHardwareBackend for PaulineBackend {
    fn name(&self) -> String {
        format!("Pauline {}", self.target_display)
    }

    fn motor_on(&mut self) -> Result<(), String> {
        self.exchange(
            CMD_MOTOR,
            &[1],
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        self.motor_on = true;
        Ok(())
    }

    fn motor_off(&mut self) -> Result<(), String> {
        self.exchange(
            CMD_MOTOR,
            &[0],
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        self.motor_on = false;
        Ok(())
    }

    fn recalibrate(&mut self) -> Result<bool, String> {
        let resp = self.exchange(
            CMD_RECALIBRATE,
            &[],
            Duration::from_millis(SEEK_UDP_TIMEOUT_MS),
        )?;
        let trk00 = resp.value != 0;
        self.last_trk00 = trk00;
        Ok(trk00)
    }

    fn seek_track(&mut self, track: u8) -> Result<bool, String> {
        let resp = self.exchange(
            CMD_SEEK,
            &[track],
            Duration::from_millis(SEEK_UDP_TIMEOUT_MS),
        )?;
        let trk00 = resp.value != 0;
        self.last_trk00 = trk00;
        Ok(trk00)
    }

    fn read_trk00(&mut self) -> Result<bool, String> {
        let resp = self.exchange(
            CMD_READ_TRK00,
            &[],
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        let trk00 = resp.value != 0;
        self.last_trk00 = trk00;
        Ok(trk00)
    }

    fn select_drive(&mut self, drive: u8) -> Result<(), String> {
        self.drive = drive;
        let payload = self.select_drive_payload();
        self.exchange(
            CMD_SELECT_DRIVE,
            &payload,
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        Ok(())
    }

    fn select_side(&mut self, side: u8) -> Result<(), String> {
        self.side = if side > 0 { 1 } else { 0 };
        let payload = self.select_drive_payload();
        self.exchange(
            CMD_SELECT_DRIVE,
            &payload,
            Duration::from_millis(DEFAULT_UDP_TIMEOUT_MS),
        )?;
        Ok(())
    }

    /// Note: On Pauline Rev_A FPGA (`floppy_ctrl_control` @ 0x8C), Pin 2 (`FLOPPY_I_PIN02`) is
    /// wired as a capture input only (`DUMP_MUX_SEL_FLOPPY_I_PIN02 = 10`) with no output control
    /// bit in `ctrl_control_reg`. Density/write-current selection on 5.25" HD drives (e.g. TEAC
    /// FD-55GFR, Panasonic JU-475) must therefore be configured via the drive's jumpers/sensor.
    fn set_density(&mut self, _is_hd: bool) -> Result<(), String> {
        Ok(())
    }

    fn write_flux(
        &mut self,
        flux_ticks_72mhz: &[u32],
        cue_at_index: bool,
        terminate_at_index: bool,
    ) -> Result<bool, String> {
        let preencoded = PreencodedPaulineTrack::from_flux_72mhz(flux_ticks_72mhz)?;
        self.write_preencoded_flux(&preencoded, cue_at_index, terminate_at_index)
    }

    fn erase_track(&mut self, duration_ticks_72mhz: u32) -> Result<bool, String> {
        let ticks_50mhz = scale_72mhz_to_50mhz(duration_ticks_72mhz).max(1);
        let session_id = self.next_write_session_id();
        let erase_flags = WRITE_FLAG_DC_ERASE
            | WRITE_FLAG_HAS_HEAD
            | if self.side != 0 { WRITE_FLAG_HEAD1 } else { 0 };
        let resp = self.send_write_flux_exec(
            session_id,
            ticks_50mhz,
            false,
            false,
            erase_flags,
        )?;
        match resp.status {
            STATUS_OK => Ok(true),
            STATUS_ERR_WPROT => Ok(false),
            other => Err(format!(
                "Pauline ERASE_TRACK failed: {} (0x{:02X})",
                status_str(other),
                other
            )),
        }
    }

    fn shutdown(&mut self) {
        if self.locked {
            if self.motor_on {
                let _ = self.exchange(
                    CMD_MOTOR,
                    &[0],
                    Duration::from_millis(500),
                );
                self.motor_on = false;
            }
            let _ = self.exchange(CMD_UNLOCK_HW, &[], Duration::from_millis(500));
            self.locked = false;
        }
    }
}

impl Drop for PaulineBackend {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    #[test]
    fn test_normalize_pauline_addr() {
        assert_eq!(normalize_pauline_addr("192.168.1.28"), "192.168.1.28:9000");
        assert_eq!(
            normalize_pauline_addr("192.168.1.28:9001"),
            "192.168.1.28:9001"
        );
        assert_eq!(normalize_pauline_addr("pauline.local"), "pauline.local:9000");
        assert_eq!(normalize_pauline_addr("[::1]"), "[::1]:9000");
        assert_eq!(normalize_pauline_addr("[::1]:9500"), "[::1]:9500");
    }

    #[test]
    fn test_encode_decode_protocol_little_endian() {
        let req = encode_request(0x1234, CMD_SELECT_DRIVE, &[1, 0]);
        assert_eq!(
            req,
            vec![0x01, 0x4E, 0x4C, 0x50, 0x34, 0x12, CMD_SELECT_DRIVE, 1, 0]
        );

        let raw_resp = [0x01, 0x4E, 0x4C, 0x50, 0x34, 0x12, CMD_SEEK, STATUS_OK, 1];
        let resp = decode_response(&raw_resp).expect("valid response");
        assert_eq!(resp.seq, 0x1234);
        assert_eq!(resp.opcode, CMD_SEEK);
        assert_eq!(resp.status, STATUS_OK);
        assert_eq!(resp.value, 1);
    }

    #[test]
    fn test_pauline_udp_loopback_session() {
        let server = UdpSocket::bind("127.0.0.1:0").expect("bind mock server");
        let addr = server.local_addr().unwrap();
        server
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();

        let handle = thread::spawn(move || {
            let mut buf = [0u8; 64];
            let mut cur_track: u8 = 5;
            for _ in 0..8 {
                let (n, peer) = server.recv_from(&mut buf).expect("recv");
                assert!(n >= UDP_HEADER_LEN);
                let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
                assert_eq!(magic, PAULINE_MAGIC);
                let seq = u16::from_le_bytes([buf[4], buf[5]]);
                let op = buf[6];
                let val = match op {
                    CMD_LOCK_HW => PAULINE_PROTO_VERSION,
                    CMD_UNLOCK_HW => 0,
                    CMD_SELECT_DRIVE => 0,
                    CMD_MOTOR => buf[7],
                    CMD_RECALIBRATE => {
                        cur_track = 0;
                        1
                    }
                    CMD_SEEK => {
                        cur_track = buf[7];
                        if cur_track == 0 { 1 } else { 0 }
                    }
                    CMD_READ_TRK00 => if cur_track == 0 { 1 } else { 0 },
                    _ => 0,
                };
                let mut reply = Vec::with_capacity(UDP_RESPONSE_LEN);
                reply.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                reply.extend_from_slice(&seq.to_le_bytes());
                reply.push(op);
                reply.push(STATUS_OK);
                reply.push(val);
                server.send_to(&reply, peer).expect("send reply");
                if op == CMD_UNLOCK_HW {
                    break;
                }
            }
        });

        let mut client = PaulineBackend::connect(&addr.to_string()).expect("connect");
        assert_eq!(client.protocol_version(), PAULINE_PROTO_VERSION);
        client.select_drive(0).expect("select_drive");
        client.select_side(1).expect("select_side");
        client.motor_on().expect("motor_on");
        assert!(client.recalibrate().expect("recalibrate"));
        assert!(!client.seek_track(40).expect("seek 40"));
        assert!(!client.read_trk00().expect("read_trk00 at 40"));
        client.shutdown();

        handle.join().expect("server thread finished");
    }

    #[test]
    fn test_decode_pauline_flux_stream_50mhz_to_72mhz() {
        // Build a synthetic 50 MHz stream:
        // INDEX @ 0, then 100 pulses of 100 ticks (2 us each @ 50 MHz -> 144 ticks @ 72 MHz),
        // then INDEX @ 10_000_000 (200 ms = 300.0 RPM @ 50 MHz -> 14_400_000 ticks @ 72 MHz)
        let mut raw = Vec::new();
        raw.push(FLUX_OP_INDEX);
        raw.extend_from_slice(&0u32.to_le_bytes());
        for _ in 0..100 {
            raw.push(100u8); // 2.0 us @ 50 MHz
        }
        raw.push(FLUX_OP_DELTA_U16);
        raw.extend_from_slice(&300u16.to_le_bytes()); // 6.0 us @ 50 MHz -> 432 ticks @ 72 MHz
        raw.push(FLUX_OP_INDEX);
        raw.extend_from_slice(&10_000_000u32.to_le_bytes());
        raw.push(FLUX_OP_END);

        let decoded = decode_pauline_flux_stream(&raw, PAULINE_SAMPLE_FREQ_HZ);
        assert_eq!(decoded.flux.len(), 101);
        assert!(decoded.flux[..100].iter().all(|&d| d == 144));
        assert_eq!(decoded.flux[100], 432);
        assert_eq!(decoded.index_timestamps, vec![0, 14_400_000]);
        assert_eq!(decoded.index_flux_indices, vec![0, 101]);
    }

    #[test]
    fn test_pauline_read_flux_lz4_chunked_loopback() {
        let server = UdpSocket::bind("127.0.0.1:0").expect("bind mock server");
        let addr = server.local_addr().unwrap();
        server
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();

        let handle = thread::spawn(move || {
            let mut buf = [0u8; 64];
            for _ in 0..3 {
                let (n, peer) = server.recv_from(&mut buf).expect("recv");
                assert!(n >= UDP_HEADER_LEN);
                let seq = u16::from_le_bytes([buf[4], buf[5]]);
                let op = buf[6];
                if op == CMD_LOCK_HW || op == CMD_UNLOCK_HW {
                    let mut reply = Vec::with_capacity(UDP_RESPONSE_LEN);
                    reply.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                    reply.extend_from_slice(&seq.to_le_bytes());
                    reply.push(op);
                    reply.push(STATUS_OK);
                    reply.push(if op == CMD_LOCK_HW { PAULINE_PROTO_VERSION } else { 0 });
                    server.send_to(&reply, peer).expect("send ctrl reply");
                    if op == CMD_UNLOCK_HW {
                        break;
                    }
                } else if op == CMD_READ_FLUX {
                    // Build synthetic raw 50 MHz stream (~4000 bytes -> multiple chunks if needed)
                    let mut raw = Vec::new();
                    raw.push(FLUX_OP_INDEX);
                    raw.extend_from_slice(&0u32.to_le_bytes());
                    for k in 0..3000u32 {
                        raw.push(((k % 200) + 50) as u8);
                    }
                    raw.push(FLUX_OP_INDEX);
                    raw.extend_from_slice(&10_000_000u32.to_le_bytes());
                    raw.push(FLUX_OP_END);

                    let comp = lz4_flex::block::compress(&raw);
                    let chunk_size = 512usize;
                    let total_chunks = comp.len().div_ceil(chunk_size).max(1);
                    for (idx, slice) in comp.chunks(chunk_size).enumerate() {
                        let crc = crc32_ieee(slice);
                        let mut pkt = Vec::with_capacity(UDP_FLUX_HDR_LEN + slice.len());
                        pkt.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        pkt.extend_from_slice(&seq.to_le_bytes());
                        pkt.push(CMD_READ_FLUX);
                        pkt.push(STATUS_OK);
                        pkt.extend_from_slice(&(idx as u16).to_le_bytes());
                        pkt.extend_from_slice(&(total_chunks as u16).to_le_bytes());
                        pkt.extend_from_slice(&(raw.len() as u32).to_le_bytes());
                        pkt.extend_from_slice(&(slice.len() as u16).to_le_bytes());
                        pkt.extend_from_slice(&crc.to_le_bytes());
                        pkt.extend_from_slice(&PAULINE_SAMPLE_FREQ_HZ.to_le_bytes());
                        pkt.extend_from_slice(slice);
                        server.send_to(&pkt, peer).expect("send flux chunk");
                    }
                }
            }
        });

        let mut client = PaulineBackend::connect(&addr.to_string()).expect("connect");
        let decoded = client.read_flux(2, 0).expect("read_flux");
        assert_eq!(decoded.flux.len(), 3000);
        assert_eq!(decoded.index_timestamps, vec![0, 14_400_000]);
        assert_eq!(decoded.index_flux_indices, vec![0, 3000]);
        client.shutdown();

        handle.join().expect("server thread finished");
    }

    #[test]
    fn test_pauline_step_delay_for_profile() {
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Pc35Hd), 3000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Pc35Dd), 3000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Amiga35Dd), 3000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Atari35Dd), 3000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Pc525Hd), 3000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Pc525Dd), 6000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Pc525DdOnHd), 6000);
        assert_eq!(pauline_step_delay_for_profile(PresetProfile::Cpc30Data), 12000);
    }

    #[test]
    fn test_encode_pauline_write_flux_72mhz_to_50mhz_and_roundtrip() {
        // 72 MHz intervals: 144 ticks = 2.0 us (100 @ 50MHz), 216 ticks = 3.0 us (150 @ 50MHz),
        // 288 ticks = 4.0 us (200 @ 50MHz), 432 ticks = 6.0 us (300 @ 50MHz -> U16 op),
        // 144_000 ticks = 2.0 ms (100_000 @ 50MHz -> U32 op)
        let input_72m = vec![144, 216, 288, 432, 144_000];
        let raw_50m = encode_pauline_write_flux_stream(&input_72m);

        // Verify compact opcodes
        assert_eq!(raw_50m[0], 100);
        assert_eq!(raw_50m[1], 150);
        assert_eq!(raw_50m[2], 200);
        assert_eq!(raw_50m[3], FLUX_OP_DELTA_U16);
        assert_eq!(u16::from_le_bytes([raw_50m[4], raw_50m[5]]), 300);
        assert_eq!(raw_50m[6], FLUX_OP_DELTA_U32);
        assert_eq!(
            u32::from_le_bytes([raw_50m[7], raw_50m[8], raw_50m[9], raw_50m[10]]),
            100_000
        );
        assert_eq!(raw_50m[11], FLUX_OP_END);

        // Round-trip back to 72 MHz via decode_pauline_flux_stream
        let decoded = decode_pauline_flux_stream(&raw_50m, PAULINE_SAMPLE_FREQ_HZ);
        assert_eq!(decoded.flux, input_72m);

        // Verify zero cumulative drift over 10,000 non-integer-ratio transitions (142 ticks @ 72 MHz, Amiga DD)
        let amiga_flux = vec![142u32; 10_000];
        let raw_amiga = encode_pauline_write_flux_stream(&amiga_flux);
        let decoded_amiga = decode_pauline_flux_stream(&raw_amiga, PAULINE_SAMPLE_FREQ_HZ);
        let sum_in: u64 = amiga_flux.iter().map(|&x| x as u64).sum();
        let sum_out: u64 = decoded_amiga.flux.iter().map(|&x| x as u64).sum();
        assert!(
            sum_in.abs_diff(sum_out) <= 2,
            "Cumulative drift too large: in={} out={}",
            sum_in,
            sum_out
        );
    }

    #[test]
    fn test_crc32_ieee_standard_vector() {
        // Standard IEEE 802.3 CRC-32 check value for "123456789" is 0xCBF43926
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32_ieee(&[]), 0x0000_0000);
    }

    #[test]
    fn test_write_flux_chunk_0x22_and_exec_0x21_packet_format() {
        let payload = b"LZ4_PAYLOAD_TEST_DATA";
        let pkt = build_write_flux_chunk_packet(0x0042, 0x1234, 2, 5, 2400, payload);
        assert_eq!(pkt.len(), UDP_HEADER_LEN + UDP_WRITE_CHUNK_HDR_LEN + payload.len());
        assert_eq!(u32::from_le_bytes([pkt[0], pkt[1], pkt[2], pkt[3]]), PAULINE_MAGIC);
        assert_eq!(u16::from_le_bytes([pkt[4], pkt[5]]), 0x0042);
        assert_eq!(pkt[6], CMD_WRITE_FLUX_CHUNK);
        assert_eq!(u16::from_le_bytes([pkt[7], pkt[8]]), 0x1234); // session_id
        assert_eq!(u16::from_le_bytes([pkt[9], pkt[10]]), 2); // chunk_seq
        assert_eq!(u16::from_le_bytes([pkt[11], pkt[12]]), 5); // total_chunks
        assert_eq!(u32::from_le_bytes([pkt[13], pkt[14], pkt[15], pkt[16]]), 2400); // offset
        assert_eq!(u16::from_le_bytes([pkt[17], pkt[18]]), payload.len() as u16); // chunk_len
        assert_eq!(
            u32::from_le_bytes([pkt[19], pkt[20], pkt[21], pkt[22]]),
            crc32_ieee(payload)
        );
        assert_eq!(&pkt[23..], payload);

        let exec_pkt = build_write_flux_packet(0x0043, 0x1234, 54321, true, false, 0);
        assert_eq!(exec_pkt.len(), UDP_HEADER_LEN + 9);
        assert_eq!(exec_pkt[6], CMD_WRITE_FLUX);
        assert_eq!(u16::from_le_bytes([exec_pkt[7], exec_pkt[8]]), 0x1234);
        assert_eq!(u32::from_le_bytes([exec_pkt[9], exec_pkt[10], exec_pkt[11], exec_pkt[12]]), 54321);
        assert_eq!(exec_pkt[13], 1); // cue_at_index
        assert_eq!(exec_pkt[14], 0); // terminate_at_index
        assert_eq!(exec_pkt[15], 0); // flags

        // Decode 16-byte WRITE_FLUX response
        let mut raw_resp = [0u8; UDP_WRITE_RESP_LEN];
        raw_resp[0..4].copy_from_slice(&PAULINE_MAGIC.to_le_bytes());
        raw_resp[4..6].copy_from_slice(&0x0043u16.to_le_bytes());
        raw_resp[6] = CMD_WRITE_FLUX;
        raw_resp[7] = STATUS_OK;
        raw_resp[8..12].copy_from_slice(&42_000u32.to_le_bytes());
        raw_resp[12..16].copy_from_slice(&201_500u32.to_le_bytes());
        let decoded = decode_write_response(&raw_resp).expect("valid write response");
        assert_eq!(decoded.seq, 0x0043);
        assert_eq!(decoded.status, STATUS_OK);
        assert_eq!(decoded.transitions_or_missing, 42_000);
        assert_eq!(decoded.duration_us, 201_500);
    }

    #[test]
    fn test_pauline_write_flux_loopback_missing_chunk_retransmit_and_wprot() {
        let server = UdpSocket::bind("127.0.0.1:0").expect("bind mock server");
        let addr = server.local_addr().unwrap();
        server
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();

        let handle = thread::spawn(move || {
            let mut buf = [0u8; 2048];
            let mut dropped_chunk1_once = false;
            let mut received_chunks: Vec<Option<Vec<u8>>> = Vec::new();
            let mut write_count = 0u32;

            loop {
                let (n, peer) = server.recv_from(&mut buf).expect("recv");
                assert!(n >= UDP_HEADER_LEN);
                let seq = u16::from_le_bytes([buf[4], buf[5]]);
                let op = buf[6];

                match op {
                    CMD_LOCK_HW | CMD_UNLOCK_HW => {
                        let mut reply = Vec::with_capacity(UDP_RESPONSE_LEN);
                        reply.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        reply.extend_from_slice(&seq.to_le_bytes());
                        reply.push(op);
                        reply.push(STATUS_OK);
                        reply.push(if op == CMD_LOCK_HW { PAULINE_PROTO_VERSION } else { 0 });
                        server.send_to(&reply, peer).expect("send ctrl reply");
                        if op == CMD_UNLOCK_HW {
                            break;
                        }
                    }
                    CMD_WRITE_FLUX_CHUNK => {
                        let chunk_seq = u16::from_le_bytes([buf[9], buf[10]]) as usize;
                        let total_chunks = u16::from_le_bytes([buf[11], buf[12]]) as usize;
                        let chunk_len = u16::from_le_bytes([buf[17], buf[18]]) as usize;
                        let expected_crc = u32::from_le_bytes([buf[19], buf[20], buf[21], buf[22]]);
                        let payload = &buf[23..23 + chunk_len];
                        assert_eq!(crc32_ieee(payload), expected_crc);

                        if received_chunks.len() != total_chunks {
                            received_chunks = vec![None; total_chunks];
                        }
                        // Simulate dropping chunk 1 on the first pass to test targeted retransmission
                        if chunk_seq == 1 && !dropped_chunk1_once {
                            dropped_chunk1_once = true;
                            continue;
                        }
                        received_chunks[chunk_seq] = Some(payload.to_vec());

                        let mut reply = Vec::with_capacity(UDP_RESPONSE_LEN);
                        reply.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        reply.extend_from_slice(&seq.to_le_bytes());
                        reply.push(op);
                        reply.push(STATUS_OK);
                        reply.push(0);
                        server.send_to(&reply, peer).expect("send chunk ack");
                    }
                    CMD_WRITE_FLUX => {
                        let flags = buf[15];
                        let mut reply = [0u8; UDP_WRITE_RESP_LEN];
                        reply[0..4].copy_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        reply[4..6].copy_from_slice(&seq.to_le_bytes());
                        reply[6] = CMD_WRITE_FLUX;

                        if (flags & WRITE_FLAG_DC_ERASE) != 0 {
                            // Verify DC erase returns WPROT on this call
                            reply[7] = STATUS_ERR_WPROT;
                        } else if let Some(missing) = received_chunks.iter().position(|c| c.is_none()) {
                            reply[7] = STATUS_ERR_MISSING_CHUNK;
                            reply[8..12].copy_from_slice(&(missing as u32).to_le_bytes());
                        } else {
                            write_count += 1;
                            reply[7] = if write_count == 1 { STATUS_OK } else { STATUS_ERR_WPROT };
                            reply[8..12].copy_from_slice(&5000u32.to_le_bytes());
                            reply[12..16].copy_from_slice(&200_000u32.to_le_bytes());
                        }
                        server.send_to(&reply, peer).expect("send write reply");
                    }
                    _ => {}
                }
            }
        });

        let mut client = PaulineBackend::connect(&addr.to_string()).expect("connect");

        // Build non-trivial flux pattern (~5000 transitions) so LZ4 output spans multiple 1200B chunks
        let mut flux = Vec::with_capacity(5000);
        let mut lfsr: u32 = 0xACE1;
        for _ in 0..5000 {
            let bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1;
            lfsr = (lfsr >> 1) | (bit << 15);
            flux.push(144 + (lfsr % 288));
        }

        // First write: chunk 1 is dropped by mock server -> client retransmits chunk 1 -> Ok(true)
        assert!(client.write_flux(&flux, true, false).expect("write_flux ok"));

        // Second write: mock server returns STATUS_ERR_WPROT -> Ok(false)
        assert!(!client.write_flux(&flux, true, false).expect("write_flux wprot"));

        // Erase track: mock server returns STATUS_ERR_WPROT -> Ok(false)
        assert!(!client.erase_track(15_840_000).expect("erase_track wprot"));

        client.shutdown();
        handle.join().expect("server thread finished");
    }

    #[test]
    fn test_pauline_write_flux_and_read_back_loopback() {
        let server = UdpSocket::bind("127.0.0.1:0").expect("bind mock server");
        let addr = server.local_addr().unwrap();
        server
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();

        let handle = thread::spawn(move || {
            let mut buf = [0u8; 2048];
            let mut written_raw = Vec::new();
            let mut comp_buf = Vec::new();

            loop {
                let (n, peer) = server.recv_from(&mut buf).expect("recv");
                assert!(n >= UDP_HEADER_LEN);
                let seq = u16::from_le_bytes([buf[4], buf[5]]);
                let op = buf[6];

                match op {
                    CMD_LOCK_HW | CMD_UNLOCK_HW => {
                        let mut reply = Vec::with_capacity(UDP_RESPONSE_LEN);
                        reply.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        reply.extend_from_slice(&seq.to_le_bytes());
                        reply.push(op);
                        reply.push(STATUS_OK);
                        reply.push(if op == CMD_LOCK_HW { PAULINE_PROTO_VERSION } else { 0 });
                        server.send_to(&reply, peer).expect("send ctrl reply");
                        if op == CMD_UNLOCK_HW {
                            break;
                        }
                    }
                    CMD_WRITE_FLUX_CHUNK => {
                        let chunk_len = u16::from_le_bytes([buf[17], buf[18]]) as usize;
                        comp_buf.extend_from_slice(&buf[23..23 + chunk_len]);
                        let mut reply = Vec::with_capacity(UDP_RESPONSE_LEN);
                        reply.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        reply.extend_from_slice(&seq.to_le_bytes());
                        reply.push(op);
                        reply.push(STATUS_OK);
                        reply.push(0);
                        server.send_to(&reply, peer).expect("send chunk ack");
                    }
                    CMD_WRITE_FLUX => {
                        let uncomp_len = u32::from_le_bytes([buf[9], buf[10], buf[11], buf[12]]) as usize;
                        written_raw = lz4_flex::block::decompress(&comp_buf, uncomp_len)
                            .expect("decompress written flux");
                        let mut reply = [0u8; UDP_WRITE_RESP_LEN];
                        reply[0..4].copy_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        reply[4..6].copy_from_slice(&seq.to_le_bytes());
                        reply[6] = CMD_WRITE_FLUX;
                        reply[7] = STATUS_OK;
                        reply[8..12].copy_from_slice(&128u32.to_le_bytes());
                        reply[12..16].copy_from_slice(&200_000u32.to_le_bytes());
                        server.send_to(&reply, peer).expect("send write reply");
                    }
                    CMD_READ_FLUX => {
                        let comp = lz4_flex::block::compress(&written_raw);
                        let crc = crc32_ieee(&comp);
                        let mut pkt = Vec::with_capacity(UDP_FLUX_HDR_LEN + comp.len());
                        pkt.extend_from_slice(&PAULINE_MAGIC.to_le_bytes());
                        pkt.extend_from_slice(&seq.to_le_bytes());
                        pkt.push(CMD_READ_FLUX);
                        pkt.push(STATUS_OK);
                        pkt.extend_from_slice(&0u16.to_le_bytes());
                        pkt.extend_from_slice(&1u16.to_le_bytes());
                        pkt.extend_from_slice(&(written_raw.len() as u32).to_le_bytes());
                        pkt.extend_from_slice(&(comp.len() as u16).to_le_bytes());
                        pkt.extend_from_slice(&crc.to_le_bytes());
                        pkt.extend_from_slice(&PAULINE_SAMPLE_FREQ_HZ.to_le_bytes());
                        pkt.extend_from_slice(&comp);
                        server.send_to(&pkt, peer).expect("send read-back flux");
                    }
                    _ => {}
                }
            }
        });

        let mut client = PaulineBackend::connect(&addr.to_string()).expect("connect");
        let input_flux = vec![144u32, 216, 288, 144, 216, 288];
        let captured = client
            .write_flux_and_read_back(&input_flux, true, false, 2, 420)
            .expect("write_flux_and_read_back")
            .expect("not write protected");
        assert_eq!(captured.flux, input_flux);
        client.shutdown();
        handle.join().expect("server thread finished");
    }

    #[test]
    fn test_preencoded_pauline_track_and_terminate_at_index_flag() {
        let input_flux = vec![144u32, 216, 288, 144, 216, 288];
        let pre = PreencodedPaulineTrack::from_flux_72mhz(&input_flux).expect("preencode");
        assert!(pre.uncompressed_len > 0);
        assert!(!pre.compressed.is_empty());

        let exec_pkt = build_write_flux_packet(0x0055, 0x0007, pre.uncompressed_len, true, true, 0);
        assert_eq!(exec_pkt[13], 1); // cue_at_index = true
        assert_eq!(exec_pkt[14], 1); // terminate_at_index = true
        assert_eq!(exec_pkt[15], 0); // flags = 0
    }
}
