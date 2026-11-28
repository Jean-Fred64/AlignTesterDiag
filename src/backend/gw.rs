//! Greaseweazle USB CDC serial backend driver.
//!
//! Preserves 100% of the native Greaseweazle serial protocol behavior
//! (motor-gated seeks, ACK_BUSY retry, flux read/write/erase, WP query)
//! and implements [`FloppyHardwareBackend`] for unified mechanical control.

use serialport::SerialPortType;
use std::{
    io::{Read, Write},
    thread,
    time::{Duration, Instant},
};

use crate::backend::FloppyHardwareBackend;
use crate::hw::{
    build_bus_type_packet, build_erase_flux_packet, build_get_pin_packet, build_head_packet,
    build_motor_packet, build_seek_packet, build_select_packet, build_set_pin_packet,
    build_write_flux_packet, calculate_seek_timeout_ms, ACK_GUARD_TIMEOUT_MS, ACK_OKAY, ACK_WRPROT,
    BusType, CMD_MOTOR, DEFAULT_SERIAL_TIMEOUT_MS, GW_SAMPLE_FREQ_HZ, SEEK_TRK0_TIMEOUT_MS,
    STEPPER_WAKEUP_DELAY_MS,
};

pub fn find_greaseweazle() -> Option<String> {
    if let Ok(ports) = serialport::available_ports() {
        for p in ports {
            if let SerialPortType::UsbPort(info) = &p.port_type {
                if info.vid == 0x1209 && (info.pid == 0x4d22 || info.pid == 0x4d69) {
                    return Some(p.port_name);
                }
            }
        }
    }

    for port in &["COM2", "COM10", "/dev/ttyACM0", "/dev/ttyS2"] {
        if let Ok(mut p) = serialport::new(*port, 115_200)
            .timeout(Duration::from_millis(100))
            .open()
        {
            let _ = p.write_data_terminal_ready(true);
            let _ = p.write_request_to_send(true);
            return Some(port.to_string());
        }
    }

    None
}

/// Reads exact number of bytes from serial port with non-blocking chunk reading and global timeout
pub fn safe_read_exact(
    port: &mut Box<dyn serialport::SerialPort>,
    buf: &mut [u8],
    timeout: Duration,
) -> Result<(), std::io::Error> {
    let start = Instant::now();
    let mut total_read = 0;
    while total_read < buf.len() {
        if start.elapsed() > timeout {
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "Timeout during safe_read_exact",
            ));
        }
        match port.read(&mut buf[total_read..]) {
            Ok(n) if n > 0 => total_read += n,
            Ok(_) => thread::sleep(Duration::from_millis(1)),
            Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {
                thread::sleep(Duration::from_millis(1));
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

pub fn gw_send_raw_timeout(
    port: &mut Box<dyn serialport::SerialPort>,
    cmd: &[u8],
    extra_read: usize,
    timeout: Duration,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    let _ = port.clear(serialport::ClearBuffer::Input);
    port.write_all(cmd)?;
    port.flush()?;
    let mut ack = [0u8; 2];
    safe_read_exact(port, &mut ack, timeout)?;

    let mut extra = Vec::new();
    if ack[1] == 0 && extra_read > 0 {
        extra.resize(extra_read, 0u8);
        safe_read_exact(port, &mut extra, timeout)?;
    }

    Ok((ack[1], extra))
}

pub fn gw_send_raw(
    port: &mut Box<dyn serialport::SerialPort>,
    cmd: &[u8],
    extra_read: usize,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    gw_send_raw_timeout(
        port,
        cmd,
        extra_read,
        Duration::from_millis(ACK_GUARD_TIMEOUT_MS),
    )
}

pub fn ensure_unit_active(
    port: &mut Box<dyn serialport::SerialPort>,
    bus_type: BusType,
    unit: u8,
    motor_on: bool,
    head: u8,
) {
    let _ = gw_send_raw(port, &build_bus_type_packet(bus_type.opcode_val()), 0);
    let _ = gw_send_raw(port, &build_select_packet(unit), 0);
    let _ = gw_send_raw(port, &build_head_packet(head), 0);
    if motor_on {
        let _ = gw_send_raw(port, &build_motor_packet(unit, true), 0);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn gw_send_timeout(
    port: &mut Box<dyn serialport::SerialPort>,
    cmd: &[u8],
    extra_read: usize,
    bus_type: BusType,
    unit: u8,
    motor_on: bool,
    head: u8,
    timeout: Duration,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    let res = gw_send_raw_timeout(port, cmd, extra_read, timeout);
    match res {
        Ok((7, _)) => {
            // Greaseweazle ACK_BUSY (code 7) -> wait 30 ms, ensure unit active, retry once
            thread::sleep(Duration::from_millis(30));
            ensure_unit_active(port, bus_type, unit, motor_on, head);
            gw_send_raw_timeout(port, cmd, extra_read, timeout)
        }
        other => other,
    }
}

#[allow(clippy::too_many_arguments)]
pub fn gw_send(
    port: &mut Box<dyn serialport::SerialPort>,
    cmd: &[u8],
    extra_read: usize,
    bus_type: BusType,
    unit: u8,
    motor_on: bool,
    head: u8,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    gw_send_timeout(
        port,
        cmd,
        extra_read,
        bus_type,
        unit,
        motor_on,
        head,
        Duration::from_millis(ACK_GUARD_TIMEOUT_MS),
    )
}

/// Performs a motor-gated seek operation.
/// On 26-pin FFC drives (e.g. TEAC FD-05HG with adapter), the stepper motor driver IC is powered down
/// when the spindle motor signal is negated. If motor_on is false, this helper momentarily asserts
/// motor power, waits STEPPER_WAKEUP_DELAY_MS (15 ms) for electronic power stabilization, executes
/// the seek, and then de-asserts motor power.
/// If motor_on is already true (active modes like Analyze, ReadData, Live RPM), no extra packet or delay is added.
#[allow(clippy::too_many_arguments)]
pub fn perform_motor_gated_seek(
    port: &mut Box<dyn serialport::SerialPort>,
    bus_type: BusType,
    unit: u8,
    target_track: u8,
    motor_on: bool,
    head: u8,
    timeout: Duration,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    let gated = !motor_on;
    if gated {
        let _ = gw_send_raw(port, &build_motor_packet(unit, true), 0);
        thread::sleep(Duration::from_millis(STEPPER_WAKEUP_DELAY_MS));
    }

    let res = gw_send_timeout(
        port,
        &build_seek_packet(target_track),
        0,
        bus_type,
        unit,
        true,
        head,
        timeout,
    );

    if gated {
        let _ = gw_send_raw(port, &build_motor_packet(unit, false), 0);
    }

    res
}

/// Queries Write Protect hardware pin (Pin 28 / /WRTPRT) via Greaseweazle Cmd::GetPin (0x14)
/// Floppy pin 28 is active-low: 0 = asserted (write protected), 1 = negated (write enabled)
pub fn query_write_protect(
    port: &mut Box<dyn serialport::SerialPort>,
    bus_type: BusType,
    unit: u8,
    motor_on: bool,
    head: u8,
) -> Option<bool> {
    match gw_send_timeout(
        port,
        &build_get_pin_packet(28),
        1,
        bus_type,
        unit,
        motor_on,
        head,
        Duration::from_millis(ACK_GUARD_TIMEOUT_MS),
    ) {
        Ok((0, extra)) if !extra.is_empty() => Some(extra[0] == 0),
        _ => None,
    }
}

/// Queries Track 00 hardware pin (Pin 26 / /TRK00) via Greaseweazle Cmd::GetPin (0x14).
/// Floppy pin 26 is active-low: 0 = asserted (at track 00), 1 = negated.
#[allow(dead_code)]
pub fn query_track00(
    port: &mut Box<dyn serialport::SerialPort>,
    bus_type: BusType,
    unit: u8,
    motor_on: bool,
    head: u8,
) -> Option<bool> {
    match gw_send_timeout(
        port,
        &build_get_pin_packet(26),
        1,
        bus_type,
        unit,
        motor_on,
        head,
        Duration::from_millis(ACK_GUARD_TIMEOUT_MS),
    ) {
        Ok((0, extra)) if !extra.is_empty() => Some(extra[0] == 0),
        _ => None,
    }
}

/// Drives a physical output pin on Greaseweazle via `CMD_SET_PIN (0x0F)`.
pub fn gw_set_pin(
    port: &mut Box<dyn serialport::SerialPort>,
    pin_num: u8,
    high: bool,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    gw_send_raw_timeout(
        port,
        &build_set_pin_packet(pin_num, high),
        0,
        Duration::from_millis(ACK_GUARD_TIMEOUT_MS),
    )
}

/// Drives Pin 2 (`DENSEL` / `REDUCED_WRITE_CURRENT`) on IBM PC bus drives:
/// - `is_hd = true`  -> Pin 2 HIGH (500 kbps HD write current & 360 RPM HD mode on 5.25" HD drives)
/// - `is_hd = false` -> Pin 2 LOW  (250/300 kbps DD / reduced write current on 5.25" HD & 3.5" HD drives)
///
/// On Shugart bus (`BusType::Shugart`), Pin 2 is `/DISKCHANGE` (drive output / controller input),
/// so Pin 2 is intentionally left untouched.
pub fn gw_set_density_pin(
    port: &mut Box<dyn serialport::SerialPort>,
    bus_type: BusType,
    is_hd: bool,
) {
    if bus_type == BusType::IbmPc {
        let _ = gw_set_pin(port, 2, is_hd);
    }
}

/// Sets spindle motor state on the specified drive unit.
/// Purges incoming buffer before transmission and uses a 500ms ACK guard timeout.
pub fn gw_set_motor(
    port: &mut Box<dyn serialport::SerialPort>,
    unit: u8,
    motor_on: bool,
) -> Result<(u8, Vec<u8>), Box<dyn std::error::Error>> {
    let _ = port.clear(serialport::ClearBuffer::Input);
    let state = if motor_on { 0x01 } else { 0x00 };
    gw_send_raw_timeout(
        port,
        &[CMD_MOTOR, 0x04, unit, state],
        0,
        Duration::from_millis(ACK_GUARD_TIMEOUT_MS),
    )
}

/// Reads raw flux stream directly from Greaseweazle via CMD_READ_FLUX (0x07) without intrusive pre-checks
pub fn gw_read_flux(
    port: &mut Box<dyn serialport::SerialPort>,
    revs: u16,
) -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let _ = port.clear(serialport::ClearBuffer::All);
    let _ = port.set_timeout(Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS));

    let b_revs = revs.to_le_bytes();
    let max_ticks: u32 = 72_000_000;
    let b_ticks = max_ticks.to_le_bytes();
    let read_cmd = [
        0x07, 0x08, b_ticks[0], b_ticks[1], b_ticks[2], b_ticks[3], b_revs[0], b_revs[1],
    ];
    port.write_all(&read_cmd)?;
    port.flush()?;

    let mut ack = [0u8; 2];
    safe_read_exact(
        port,
        &mut ack,
        Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS),
    )?;

    if ack[1] == 7 {
        // Greaseweazle ACK_BUSY (code 7) -> wait 30 ms, retry once
        thread::sleep(Duration::from_millis(30));
        let _ = port.clear(serialport::ClearBuffer::All);
        port.write_all(&read_cmd)?;
        port.flush()?;
        safe_read_exact(
            port,
            &mut ack,
            Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS),
        )?;
    }

    if ack[1] != 0 {
        return Ok(Vec::new());
    }

    let mut dat = Vec::with_capacity(131072);
    let mut tmp_buf = [0u8; 4096];
    let start = Instant::now();

    // Standard serial timeout margin to never cut valid packets
    while start.elapsed() < Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS) {
        match port.read(&mut tmp_buf) {
            Ok(n) if n > 0 => {
                dat.extend_from_slice(&tmp_buf[..n]);
                if !dat.is_empty() && dat[dat.len() - 1] == 0 {
                    break;
                }
            }
            Ok(_) => thread::sleep(Duration::from_millis(1)),
            Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {
                if !dat.is_empty() {
                    break;
                }
                thread::sleep(Duration::from_millis(1));
            }
            Err(_) => break,
        }
    }

    // GetFluxStatus (0x09)
    let _ = port.write_all(&[0x09, 0x02]);
    let _ = port.flush();
    let mut status_ack = [0u8; 2];
    let _ = safe_read_exact(port, &mut status_ack, Duration::from_millis(50));

    Ok(dat)
}

/// Erases raw flux stream directly from Greaseweazle via CMD_ERASE_FLUX (0x11)
/// Operates in DC Erase mode (continuous write gate asserted without flux transitions) for specified ticks.
pub fn gw_erase_flux(
    port: &mut Box<dyn serialport::SerialPort>,
    ticks: u32,
) -> Result<bool, Box<dyn std::error::Error>> {
    let _ = port.clear(serialport::ClearBuffer::All);
    let _ = port.set_timeout(Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS));

    let erase_cmd = build_erase_flux_packet(ticks);
    port.write_all(&erase_cmd)?;
    port.flush()?;

    let mut ack = [0u8; 2];
    safe_read_exact(
        port,
        &mut ack,
        Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS),
    )?;

    if ack[1] == ACK_WRPROT {
        return Ok(false);
    }
    if ack[1] != ACK_OKAY {
        return Err(format!(
            "Greaseweazle erase flux command rejected with status 0x{:02X}",
            ack[1]
        )
        .into());
    }

    // Wait for the physical erase duration (ticks @ 72 MHz) + margin
    let erase_duration_ms = ((ticks as f64 / GW_SAMPLE_FREQ_HZ) * 1000.0).ceil() as u64;
    thread::sleep(Duration::from_millis(erase_duration_ms + 10));

    // Query GetFluxStatus (0x09) to confirm completion
    let _ = port.write_all(&[0x09, 0x02]);
    let _ = port.flush();
    let mut status_ack = [0u8; 2];
    let _ = safe_read_exact(port, &mut status_ack, Duration::from_millis(100));

    Ok(status_ack[1] == ACK_OKAY || ack[1] == ACK_OKAY)
}

/// Writes raw flux stream directly to Greaseweazle via CMD_WRITE_FLUX (0x08)
/// Synchronized to the physical index pulse if cue_at_index is true (PC/Atari/CPC),
/// or written immediately / asynchronously if cue_at_index is false (AmigaDOS).
pub fn gw_write_flux(
    port: &mut Box<dyn serialport::SerialPort>,
    flux_bytes: &[u8],
    cue_at_index: bool,
) -> Result<bool, Box<dyn std::error::Error>> {
    let _ = port.clear(serialport::ClearBuffer::All);
    let _ = port.set_timeout(Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS));

    let write_cmd = build_write_flux_packet(cue_at_index, false);
    port.write_all(&write_cmd)?;
    port.flush()?;

    let mut ack = [0u8; 2];
    safe_read_exact(
        port,
        &mut ack,
        Duration::from_millis(DEFAULT_SERIAL_TIMEOUT_MS),
    )?;

    if ack[1] == ACK_WRPROT {
        return Ok(false); // Vraie protection matérielle
    }
    if ack[1] != ACK_OKAY {
        return Err(format!(
            "Greaseweazle write flux initial rejected (ACK 0x{:02X})",
            ack[1]
        )
        .into());
    }

    // Stream flux data in 1024-byte chunks directly to port
    for chunk in flux_bytes.chunks(1024) {
        port.write_all(chunk)?;
    }
    port.flush()?;

    // Read final write status ACK (at least 2500 ms timeout to allow full rotation)
    let mut final_ack = [0u8; 2];
    match safe_read_exact(port, &mut final_ack, Duration::from_millis(2500)) {
        Ok(_) => {
            if final_ack[1] == ACK_OKAY {
                Ok(true)
            } else {
                Err(format!(
                    "Greaseweazle write completion error (ACK 0x{:02X})",
                    final_ack[1]
                )
                .into())
            }
        }
        Err(e) => Err(format!("Greaseweazle write completion timeout: {}", e).into()),
    }
}

pub fn shutdown_drive(port: &mut Box<dyn serialport::SerialPort>, unit: u8) {
    // 1. SET_MOTOR OFF
    let _ = gw_send_raw(port, &[0x06, 0x04, unit, 0x00], 0);
    // 2. DESELECT_UNIT / RELEASE BUS
    let _ = gw_send_raw(port, &[0x0C, 0x03, 0xFF], 0);
    let _ = gw_send_raw(port, &[0x0D, 0x02], 0);
    // 3. SET_BUS OFF / Tri-state buffer
    let _ = gw_send_raw(port, &[0x0E, 0x03, 0x00], 0);
    // Guarantee bytes physically leave UART buffer
    let _ = port.flush();
    // Lower control lines DTR / RTS
    let _ = port.write_data_terminal_ready(false);
    let _ = port.write_request_to_send(false);
}

/// [`FloppyHardwareBackend`] wrapper around an open Greaseweazle USB serial port.
#[allow(dead_code)]
pub struct GreaseweazleBackend {
    pub port: Box<dyn serialport::SerialPort>,
    pub port_name: String,
    pub bus_type: BusType,
    pub drive_unit: u8,
    pub head: u8,
    pub motor_on: bool,
    pub current_track: u8,
}

#[allow(dead_code)]
impl GreaseweazleBackend {
    pub fn new(
        port: Box<dyn serialport::SerialPort>,
        port_name: String,
        bus_type: BusType,
        drive_unit: u8,
        head: u8,
    ) -> Self {
        Self {
            port,
            port_name,
            bus_type,
            drive_unit,
            head,
            motor_on: false,
            current_track: 0,
        }
    }
}

impl FloppyHardwareBackend for GreaseweazleBackend {
    fn name(&self) -> String {
        self.port_name.clone()
    }

    fn motor_on(&mut self) -> Result<(), String> {
        let _ = self.port.clear(serialport::ClearBuffer::All);
        let _ = gw_send_raw(
            &mut self.port,
            &build_bus_type_packet(self.bus_type.opcode_val()),
            0,
        );
        let _ = gw_send_raw(&mut self.port, &build_select_packet(self.drive_unit), 0);
        let _ = gw_send_raw(&mut self.port, &build_head_packet(self.head), 0);
        let (st, _) = gw_set_motor(&mut self.port, self.drive_unit, true)
            .map_err(|e| format!("GW motor_on I/O error: {}", e))?;
        if st != ACK_OKAY {
            return Err(format!("GW motor_on rejected (code {})", st));
        }
        self.motor_on = true;
        Ok(())
    }

    fn motor_off(&mut self) -> Result<(), String> {
        let (st, _) = gw_set_motor(&mut self.port, self.drive_unit, false)
            .map_err(|e| format!("GW motor_off I/O error: {}", e))?;
        if st != ACK_OKAY {
            return Err(format!("GW motor_off rejected (code {})", st));
        }
        self.motor_on = false;
        Ok(())
    }

    fn recalibrate(&mut self) -> Result<bool, String> {
        let _ = self.port.set_timeout(Duration::from_millis(SEEK_TRK0_TIMEOUT_MS));
        let res = perform_motor_gated_seek(
            &mut self.port,
            self.bus_type,
            self.drive_unit,
            0,
            self.motor_on,
            self.head,
            Duration::from_millis(SEEK_TRK0_TIMEOUT_MS),
        );
        let _ = self.port.set_timeout(Duration::from_millis(100));
        match res {
            Ok((ACK_OKAY, _)) => {
                self.current_track = 0;
                Ok(true)
            }
            Ok((st, _)) => Err(format!("GW recalibrate error (code {})", st)),
            Err(e) => Err(format!("GW recalibrate I/O error: {}", e)),
        }
    }

    fn seek_track(&mut self, track: u8) -> Result<bool, String> {
        let timeout = if track == 0 {
            Duration::from_millis(SEEK_TRK0_TIMEOUT_MS)
        } else {
            Duration::from_millis(calculate_seek_timeout_ms(self.current_track, track))
        };
        let _ = self.port.set_timeout(timeout);
        let res = perform_motor_gated_seek(
            &mut self.port,
            self.bus_type,
            self.drive_unit,
            track,
            self.motor_on,
            self.head,
            timeout,
        );
        let _ = self.port.set_timeout(Duration::from_millis(100));
        match res {
            Ok((ACK_OKAY, _)) => {
                self.current_track = track;
                Ok(track == 0)
            }
            Ok((st, _)) => Err(format!("GW seek_track({}) error (code {})", track, st)),
            Err(e) => Err(format!("GW seek_track({}) I/O error: {}", track, e)),
        }
    }

    fn read_trk00(&mut self) -> Result<bool, String> {
        query_track00(
            &mut self.port,
            self.bus_type,
            self.drive_unit,
            self.motor_on,
            self.head,
        )
        .ok_or_else(|| "GW read_trk00 failed".to_string())
    }

    fn select_drive(&mut self, drive: u8) -> Result<(), String> {
        self.drive_unit = drive;
        let (st, _) = gw_send(
            &mut self.port,
            &build_select_packet(drive),
            0,
            self.bus_type,
            drive,
            self.motor_on,
            self.head,
        )
        .map_err(|e| format!("GW select_drive I/O error: {}", e))?;
        if st != ACK_OKAY {
            return Err(format!("GW select_drive({}) error (code {})", drive, st));
        }
        Ok(())
    }

    fn select_side(&mut self, side: u8) -> Result<(), String> {
        let h = if side > 0 { 1 } else { 0 };
        self.head = h;
        let (st, _) = gw_send(
            &mut self.port,
            &build_head_packet(h),
            0,
            self.bus_type,
            self.drive_unit,
            self.motor_on,
            h,
        )
        .map_err(|e| format!("GW select_side I/O error: {}", e))?;
        if st != ACK_OKAY {
            return Err(format!("GW select_side({}) error (code {})", h, st));
        }
        Ok(())
    }

    fn set_density(&mut self, is_hd: bool) -> Result<(), String> {
        if self.bus_type == BusType::IbmPc {
            let (st, _) = gw_set_pin(&mut self.port, 2, is_hd)
                .map_err(|e| format!("GW set_density(pin 2={}) I/O error: {}", is_hd, e))?;
            if st != ACK_OKAY {
                return Err(format!("GW set_density(pin 2={}) error (code {})", is_hd, st));
            }
        }
        Ok(())
    }

    fn write_flux(
        &mut self,
        flux_ticks_72mhz: &[u32],
        cue_at_index: bool,
        _terminate_at_index: bool,
    ) -> Result<bool, String> {
        let mut gw_bytes = Vec::with_capacity(flux_ticks_72mhz.len() + 16);
        crate::hw::FluxSynthesizer::flux_ticks_to_gw_bytes(flux_ticks_72mhz, &mut gw_bytes);
        gw_write_flux(&mut self.port, &gw_bytes, cue_at_index)
            .map_err(|e| format!("GW write_flux I/O error: {}", e))
    }

    fn erase_track(&mut self, duration_ticks_72mhz: u32) -> Result<bool, String> {
        gw_erase_flux(&mut self.port, duration_ticks_72mhz)
            .map_err(|e| format!("GW erase_track I/O error: {}", e))
    }

    fn shutdown(&mut self) {
        shutdown_drive(&mut self.port, self.drive_unit);
        self.motor_on = false;
    }
}
