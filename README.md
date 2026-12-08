<img src="assets/icon.svg" width="64" height="64" alt="">

# Bambu Lab S1 USB SDK

Direct USB SuperSpeed control and sensor capture for the Bambu Lab S1 (`39ed:0004`). The Rust SDK, `s1-probe`, and `s1-gui` run without the Windows application or its DLLs. The GUI provides three live camera views, scan and illumination presets, IMU telemetry, a raw wire inspector, calibration summaries, register access, snapshots, and stream recording.

## Build and run

The project uses Rust 1.99.1 through `rust-toolchain.toml`. The operating system must grant the current user access to the scanner’s USB interfaces.

```bash
cargo test
cargo build --release
target/release/s1-probe          # All scan/image modes and a live preset change, illumination off
target/release/s1-probe --optics # Also projectors and fill lights, stopped and switched live
target/release/s1-gui            # Auto-connect to a visible S1
```

The GUI is behind the default `gui` feature. A headless consumer avoids the egui stack with:

```toml
bambu-s1 = { path = "…", default-features = false }
```

## SDK example

```rust
use bambu_s1::{BambuS1, Camera, CameraSettings, ImageMode, LaserMode, ScanPreset};
use std::time::Duration;

fn capture() -> anyhow::Result<()> {
    let scanner = BambuS1::connect_usb()?;
    let result = (|| -> anyhow::Result<()> {
        scanner.set_scan_preset(ScanPreset {
            image_mode: ImageMode::Jpeg,
            ..ScanPreset::default()
        })?;
        scanner.set_camera_settings(Camera::Stereo, CameraSettings {
            exposure_us: Some(4_000),
            ..CameraSettings::default()
        })?;
        scanner.start_streaming()?;
        // Live switches keep the stream running.
        scanner.set_laser_mode(Some(LaserMode::BlueCross), 300)?;
        let [left, right] = scanner.capture_stereo_pair(Duration::from_secs(2))?;
        let color = scanner.capture_color_frame(Duration::from_secs(2))?;
        let imu = scanner.drain_imu(); // every buffered sample, oldest first
        println!("{} capture bytes, {} IMU samples",
            left.pixels.len() + right.pixels.len() + color.pixels.len(), imu.len());
        Ok(())
    })();
    scanner.safe_idle()?;
    result
}
```

`capture_stereo_pair` returns two eyes with the same frame ID and capture clock. `capture_color_frame` waits for a separate fresh color frame. Stereo and color packets of the same trigger share `frame_id` and `timestamp`, so either pairs them in a continuous stream. Both capture calls start Continue temporarily when the scanner is idle. JPEG Gray provides stereo and IMU only. Color `CameraBuffer`s are always RGB24; stereo eyes are Gray8.

### Changing settings while streaming

| Change | Method | While streaming |
| --- | --- | --- |
| Projector and pulse | `set_laser_mode` | Live. No dropped frames; new pattern by the fifth frame (up to 3 in-flight old frames, then 1 dark frame). |
| Fill light and pulse | `set_led_illumination` | Live, as above. |
| Camera exposure, gain, gamma, black level | `set_camera_settings` and per-field setters | Live. |
| Work mode | `set_work_mode` | Live. |
| Image mode, frame rate | `set_image_mode`, `set_framerate` | Paused and resumed automatically. Writing both live stalled the stream until the next trigger restart. |
| Everything at once | `set_scan_preset` | Paused and resumed automatically; streaming state is preserved. |

On error the pause-and-resume paths leave triggering stopped; `is_streaming()` reports the result. `scan_preset()` reads the whole configuration back.

| Area | API |
| --- | --- |
| Device and files | `enumerate_s1_devices`, `connect_usb`, `open_usb`, `open_usb_vid_pid`, `description`, `serial`, `get_versions`, `load_camera_xml`, `list_files`, `get_file_info`, `download_file`, `upload_file`, `read_calibration`, `Calibration::from_file`, `Calibration::intrinsics`, `Calibration::extrinsics`, `Calibration::distortion`, `Calibration::parse_imu_calibration`, `OpticalRecord::decrypt` |
| Scan, streaming and capture | `scan_preset` / `set_scan_preset`, `start_streaming`, `stop_streaming`, `is_streaming`, `capture_stereo_pair`, `capture_color_frame`, `capture_synchronized_bundle`, `subscribe_frames`, `trigger_mode` / `set_trigger_mode`, `framerate` / `set_framerate`, `image_mode` / `set_image_mode`, `image_mode_raw` / `set_image_mode_raw`, `work_mode` / `set_work_mode`, `interleaved_exposure` / `set_interleaved_exposure`, `safe_idle`, `wait_stream_quiet` |
| Lighting and multi-bank optics | `set_laser_mode`, `set_led_illumination`, `illumination` / `set_illumination` (`LaserMask`, `LedMask`, `IlluminationConfig`), `blue_expo_scale` / `set_blue_expo_scale`, `indicator_led_raw` / `set_indicator_led`, `distance_indicator` / `set_distance_indicator`, `set_laser_enable_mask`, `set_led_enable_mask`, `set_laser_exposure_us`, `set_led_exposure_us` |
| Camera settings | `camera_settings` / `set_camera_settings`, `color_tuning` / `set_color_tuning`, stereo and color exposure/gain/gamma getters and setters, `is_camera_decrypted`, `reset_camera` |
| Telemetry, events and outputs | `drain_imu`, `read_telemetry`, `read_hardware_fps`, `last_use_time_raw` / `set_last_use_time`, `set_system_time`, `send_json_rpc`, `poll_events`, `poll_typed_events` (`TypedScannerEvent`), `camera_buffer`, `stream_stats`, `save_snapshot`, `start_raw_dump`, `stop_raw_dump`, `is_dumping_raw`, `raw_dump_bytes`, `wire_log`, `text_log`, `clear_logs` |
| Rejected by firmware 01.01.00.00 (status 1 or timeout) | `trigger_one_frame`, `set_laser_group`, `commit_group_registers`, `set_alarm_beep`, `TriggerMode::PreEnable` |
| Registers and protocol | `find_register`, `read_register_entry`, `read_all_registers`, `get_param_i64`, `set_param_i64`, `get_param_f32`, `set_param_f32`, `read_register_raw`, `write_register_raw`, `send_command` |

`ScanPreset::default()` selects dark Raw/Scan at 20 FPS. Presets disable interleaving and set both group counts to one. The firmware clamps the frame rate to 17–25 FPS. Use `LaserMode` and `LedChannel` to choose a projector or fill light with an exposure in microseconds. `safe_idle()` stops triggering, clears both illumination masks and the nine individual pulse widths, and verifies those registers by reading them back. Dropping a `BambuS1` also stops triggering and clears both masks, best effort and unverified.

IMU samples arrive in blocks inside stereo packets. `drain_imu()` returns every sample since the last call from a 4,096-sample ring (about 20 s); `StreamStats::imu_dropped_samples` counts overflow.

The [protocol notes](docs/PROTOCOL.md) record the tested wire formats, optical measurements, factory database contents, and firmware-specific command behavior.
