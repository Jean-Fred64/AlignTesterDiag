//! Hardware backend abstraction for floppy drive controllers.
//!
//! Supports both local USB serial Greaseweazle controllers (`gw`) and
//! remote Ethernet UDP Pauline FPGA controllers (`pauline`).

pub mod gw;
pub mod pauline;

/// Common mechanical control interface implemented by all floppy hardware backends.
pub trait FloppyHardwareBackend: Send {
    /// Human-readable identifier of the connected backend (e.g. `COM3` or `Pauline 192.168.1.28:9000`).
    fn name(&self) -> String;

    /// Turn spindle motor ON for the currently selected drive.
    fn motor_on(&mut self) -> Result<(), String>;

    /// Turn spindle motor OFF for the currently selected drive.
    fn motor_off(&mut self) -> Result<(), String>;

    /// Recalibrate head carriage to physical Track 00.
    /// Returns `Ok(true)` if the TRK00 sensor is asserted after recalibration.
    fn recalibrate(&mut self) -> Result<bool, String>;

    /// Seek head carriage to the specified physical cylinder.
    /// Returns `Ok(true)` if the TRK00 sensor is asserted after the seek.
    fn seek_track(&mut self, track: u8) -> Result<bool, String>;

    /// Read the current state of the physical Track 00 (`/TRK00`) sensor.
    fn read_trk00(&mut self) -> Result<bool, String>;

    /// Select physical drive unit (0..3).
    fn select_drive(&mut self, drive: u8) -> Result<(), String>;

    /// Select active floppy head / side (0 or 1).
    fn select_side(&mut self, side: u8) -> Result<(), String>;

    /// Configure hardware Pin 2 (`DENSEL` / `REDUCED_WRITE_CURRENT`) for IBM PC drives:
    /// `is_hd = true` (High / 500 kbps) or `is_hd = false` (Low / DD 250/300 kbps).
    #[allow(dead_code)]
    fn set_density(&mut self, _is_hd: bool) -> Result<(), String> {
        Ok(())
    }

    /// Write raw magnetic flux transition intervals (in AlignTesterDiag's 72 MHz clock)
    /// to the currently selected drive/cylinder/head.
    /// Returns `Ok(true)` on success, `Ok(false)` if the diskette is hardware write-protected,
    /// or `Err(msg)` on transport/hardware failure.
    #[allow(dead_code)]
    fn write_flux(
        &mut self,
        flux_ticks_72mhz: &[u32],
        cue_at_index: bool,
        terminate_at_index: bool,
    ) -> Result<bool, String>;

    /// Perform a DC flux erase on the currently selected drive/cylinder/head
    /// for the specified duration in AlignTesterDiag's 72 MHz clock.
    /// Returns `Ok(true)` on success, `Ok(false)` if the diskette is hardware write-protected,
    /// or `Err(msg)` on transport/hardware failure.
    fn erase_track(&mut self, duration_ticks_72mhz: u32) -> Result<bool, String>;

    /// Gracefully release hardware resources (stop motor, deselect / unlock).
    fn shutdown(&mut self) {}
}
