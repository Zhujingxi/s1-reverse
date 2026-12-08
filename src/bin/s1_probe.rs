//! Live verification for the Bambu Lab S1 USB SDK.

use anyhow::{bail, ensure, Result};
use bambu_s1::{
    enumerate_s1_devices, BambuS1, CameraBuffer, ImageMode, LaserMode, LedChannel, ScanPreset,
    WorkMode, BAMBU_S1_PID, BAMBU_S1_VID,
};
use std::{collections::BTreeMap, thread, time::Duration};

fn main() -> Result<()> {
    let (optics, calib_only) = match std::env::args().nth(1).as_deref() {
        None => (false, false),
        Some("--optics") => (true, false),
        Some("--calib") => (false, true),
        Some("--help" | "-h") => {
            println!("Usage: s1-probe [--optics | --calib]\nDefault: test all stream modes and a preset change while streaming, with illumination off.\n--optics also measures the projectors and fill lights on a fixed scene, both stopped and switched live while streaming.\n--calib downloads and decrypts factory calibration metadata without streaming.");
            return Ok(());
        }
        Some(arg) => bail!("Unknown argument {arg}. Run s1-probe --help."),
    };
    for device in enumerate_s1_devices(BAMBU_S1_VID, BAMBU_S1_PID)? {
        println!(
            "USB {}:{} {} SN {}",
            device.bus, device.address, device.speed, device.serial
        );
    }
    let scanner = BambuS1::connect_usb()?;
    let mut cleanup = IdleOnDrop(Some(&scanner));
    let result = inspect(&scanner, optics, calib_only);
    let idle = scanner.safe_idle();
    if idle.is_ok() {
        cleanup.0 = None;
        println!(
            "Safe idle verified: trigger, illumination masks and all nine pulse widths are zero"
        );
    }
    match (result, idle) {
        (Ok(()), Ok(())) => Ok(()),
        (Err(error), Ok(())) | (Ok(()), Err(error)) => Err(error),
        (Err(error), Err(idle)) => bail!("{error:#}; {idle:#}"),
    }
}

struct IdleOnDrop<'a>(Option<&'a BambuS1>);

impl Drop for IdleOnDrop<'_> {
    fn drop(&mut self) {
        if let Some(scanner) = self.0 {
            if let Err(error) = scanner.safe_idle() {
                eprintln!("{error:#}");
            }
        }
    }
}

fn inspect(scanner: &BambuS1, optics: bool, calib_only: bool) -> Result<()> {
    let original = [
        "ImageMode",
        "WorkMode",
        "TriggerFrameRateSet",
        "EnableInterleavedExposure",
        "GrayGroupNum",
        "ColorGroupNum",
    ]
    .into_iter()
    .map(|name| Ok((name, scanner.get_param_i64(name)?)))
    .collect::<Result<Vec<_>>>()?;
    scanner.safe_idle()?;
    println!(
        "{} | {} registers",
        scanner.description(),
        scanner.registers.len()
    );
    println!("Firmware {:?}", scanner.get_versions()?);
    println!("Last use timestamp {:?}", scanner.last_use_time_raw()?);
    for file in scanner.list_files()? {
        println!("File type {:2} {}", file.file_type, file.file_name);
    }
    let calibration = scanner.read_calibration()?;
    let mut decrypted_ok = 0usize;
    let mut utf8_count = 0usize;
    for rec in &calibration.optical_records {
        if let Ok(plain) = rec.decrypt() {
            decrypted_ok += 1;
            if std::str::from_utf8(&plain).is_ok() {
                utf8_count += 1;
            }
        }
    }
    println!(
        "Calibration schema {:?}: {} reports, {} laser-plane reports, {} IMU reports, {}/{} optical records decrypted ({} UTF-8), {} common_config keys",
        calibration.schema_version,
        calibration.reports.len(),
        calibration.laser_plane_reports.len(),
        calibration.imu_reports.len(),
        decrypted_ok,
        calibration.optical_records.len(),
        utf8_count,
        calibration.common_config.len(),
    );
    if let Some(imu_cal) = calibration.parse_imu_calibration() {
        println!(
            "  IMU calibration parsed: {} arrays, quat={:?}, trans={:?}",
            imu_cal.arrays.len(),
            imu_cal.extr_quaternion.is_some(),
            imu_cal.extr_translation.is_some()
        );
    }
    for (cam, label) in [(0, "Left IR"), (1, "Right IR"), (2, "Color RGB")] {
        if let Some(k) = calibration.intrinsics(cam, 0)? {
            println!(
                "  Intrinsics {label} (cam {cam}): fx={:.2} fy={:.2} cx={:.2} cy={:.2}",
                k.fx, k.fy, k.cx, k.cy
            );
        }
        if let Some(d) = calibration.distortion(cam, 0)? {
            println!("  Distortion {label} (cam {cam}): {} coeffs", d.coeffs.len());
        }
    }
    if let Some(ext) = calibration.extrinsics(-1, 0)? {
        println!(
            "  Stereo extrinsics: baseline={:.2} mm T=[{:.2}, {:.2}, {:.2}]",
            ext.baseline_mm(),
            ext.translation_mm[0],
            ext.translation_mm[1],
            ext.translation_mm[2]
        );
    }
    if calib_only {
        return Ok(());
    }
    if let Some(im) = scanner.find_register("ImageMode") {
        println!(
            "ImageMode XML enum items: {:?}",
            im.enum_items
                .iter()
                .map(|e| (e.value, e.name.as_str()))
                .collect::<Vec<_>>()
        );
    }
    println!(
        "Interleaved={:?} | BlueScale={:?} | ColorTuning={:?} | DistInd={:?}",
        scanner.interleaved_exposure()?,
        scanner.blue_expo_scale()?,
        scanner.color_tuning()?,
        scanner.distance_indicator()?,
    );
    for report in calibration
        .reports
        .iter()
        .chain(&calibration.laser_plane_reports)
        .chain(&calibration.imu_reports)
    {
        println!("Calibration report timestamp {}", report.timestamp);
    }
    for record in calibration
        .optical_records
        .iter()
        .filter(|r| r.bytes.len() > 4096)
    {
        println!(
            "Calibration BLOB {} camera {:?}: {} bytes",
            record.name,
            record.camera_index,
            record.bytes.len()
        );
    }
    let stream_result = (|| {
        for work_mode in [WorkMode::Scan, WorkMode::Photogrammetry] {
            for image_mode in [ImageMode::RawImage, ImageMode::Jpeg, ImageMode::JpegGray] {
                let preset = ScanPreset {
                    work_mode,
                    image_mode,
                    ..ScanPreset::default()
                };
                scanner.set_scan_preset(preset)?;
                wait_for_drain(scanner)?;
                let before = scanner.stream_stats();
                let color_version = scanner.camera_buffer(2).version;
                scanner.start_streaming()?;
                let [left, right] = scanner.capture_stereo_pair(Duration::from_secs(2))?;
                let expected_stereo = if image_mode == ImageMode::RawImage {
                    0x0507
                } else {
                    0x050a
                };
                ensure!(
                    [&left, &right]
                        .into_iter()
                        .all(|f| (f.proto_id, f.width, f.height, f.channels)
                            == (expected_stereo, 1920, 1200, 1)),
                    "Unexpected {work_mode:?}/{image_mode:?} stereo format"
                );
                let color = if image_mode == ImageMode::JpegGray {
                    thread::sleep(Duration::from_millis(350));
                    ensure!(
                        scanner.camera_buffer(2).version == color_version,
                        "JPEG Gray returned color"
                    );
                    None
                } else {
                    let color = scanner.capture_color_frame(Duration::from_secs(2))?;
                    let expected_color = if image_mode == ImageMode::RawImage {
                        0x0500
                    } else {
                        0x0502
                    };
                    ensure!(
                        (color.proto_id, color.width, color.height, color.channels)
                            == (expected_color, 2048, 1536, 3),
                        "Unexpected {work_mode:?}/{image_mode:?} color format"
                    );
                    Some(color)
                };
                let telemetry = scanner.read_telemetry()?;
                scanner.stop_streaming()?;
                let after = scanner.stream_stats();
                ensure!(
                    after.imu_total_samples > before.imu_total_samples
                        && telemetry.imu.is_some_and(|sample| sample.rate_hz == 200),
                    "Missing 200 Hz IMU in {work_mode:?}/{image_mode:?}"
                );
                if image_mode == ImageMode::JpegGray {
                    ensure!(
                        after.color_frames == before.color_frames,
                        "JPEG Gray sent color packets"
                    );
                }
                println!("{work_mode:?}/{image_mode:?}: L {} | R {} | RGB {} | packets stereo={} color={} | IMU +{}",
                    describe(&left), describe(&right), color.as_ref().map_or_else(|| "—".into(), describe),
                    after.stereo_frames - before.stereo_frames, after.color_frames - before.color_frames,
                    after.imu_total_samples - before.imu_total_samples);
                println!(
                    "  Active hardware FPS {:?}, IMU rate {:?}",
                    telemetry.camera_fps,
                    telemetry.imu.map(|sample| sample.rate_hz)
                );
            }
        }
        check_live_switching(scanner, optics)?;
        if optics {
            measure_optics(scanner)?;
        }
        scanner.set_scan_preset(ScanPreset::default())?;
        let sub = scanner.subscribe_frames(8);
        let bundle = scanner.capture_synchronized_bundle(true, Duration::from_secs(3))?;
        let color_id = bundle.color.as_ref().map(|c| (c.frame_id, c.timestamp));
        ensure!(
            color_id == Some((bundle.left.frame_id, bundle.left.timestamp)),
            "Synchronized bundle mismatch: stereo=({}, {}) vs color={color_id:?}",
            bundle.left.frame_id,
            bundle.left.timestamp
        );
        let mut sub_events = 0usize;
        while sub.try_recv().is_some() {
            sub_events += 1;
        }
        ensure!(sub_events >= 2, "Expected subscribed stereo+color events, got {sub_events}");
        ensure!(
            scanner.get_param_i64("TriggerEN")? == 0,
            "Idle capture left the trigger active"
        );
        println!(
            "Synchronized bundle captured from idle: id={} ts={} imu={} sub_events={} dropped={}; TriggerEN returned to zero",
            bundle.left.frame_id,
            bundle.left.timestamp,
            bundle.imu.len(),
            sub_events,
            sub.dropped(),
        );
        Ok(())
    })();
    scanner.safe_idle()?;
    for (name, value) in original {
        scanner.set_param_i64(name, value)?;
    }
    stream_result?;
    println!("Telemetry {:?}", scanner.read_telemetry()?);
    let events = scanner.poll_events();
    println!("Queued unsolicited packets: {}", events.len());
    let mut kinds = BTreeMap::new();
    for event in events {
        let packet = event.packet;
        let key = format!(
            "{:?} {:06x} {:?}",
            event.channel, packet.opcode, packet.msg_type
        );
        let (count, _) = kinds.entry(key).or_insert_with(|| {
            let sample = packet.json_rpc().unwrap_or_else(|| {
                format!("{:02x?}", &packet.payload[..packet.payload.len().min(96)])
            });
            (0, sample)
        });
        *count += 1;
    }
    for (kind, (count, sample)) in kinds {
        println!("  {kind} ×{count}, sample {sample}");
    }
    Ok(())
}

/// Change settings while streaming and require that frames keep flowing.
fn check_live_switching(scanner: &BambuS1, optics: bool) -> Result<()> {
    let raw = ScanPreset {
        fps: 25,
        ..ScanPreset::default()
    };
    scanner.set_scan_preset(raw)?;
    scanner.start_streaming()?;
    let result = (|| {
        streaming_frames(scanner, "raw 25 FPS", 3)?;
        // Writing ImageMode and the frame rate live stalls firmware 01.01.00.00; the preset
        // must pause and resume around them.
        for preset in [
            ScanPreset {
                image_mode: ImageMode::Jpeg,
                fps: 17,
                ..raw
            },
            raw,
        ] {
            scanner.set_scan_preset(preset)?;
            ensure!(
                scanner.scan_preset()?
                    == ScanPreset {
                        fps: scanner.framerate()?,
                        ..preset
                    }
            );
            streaming_frames(
                scanner,
                &format!("preset {:?} {} FPS", preset.image_mode, preset.fps),
                3,
            )?;
        }
        if optics {
            // A live switch shows up to three in-flight old frames and one dark frame first.
            scanner.set_framerate(17)?;
            let dark = streaming_frames(scanner, "dark", 4)?;
            for mode in LaserMode::ALL {
                scanner.set_laser_mode(Some(mode), 300)?;
                let lit = streaming_frames(scanner, &format!("live {mode:?} 300 µs"), 8)?;
                ensure!(
                    lit.1 >= dark.1 + 4,
                    "{mode:?} did not light up live: {dark:?} -> {lit:?}"
                );
            }
            scanner.set_laser_mode(None, 0)?;
            scanner.set_led_illumination(Some(LedChannel::Infrared), 2000)?;
            let lit = streaming_frames(scanner, "live IR LED 2000 µs", 8)?;
            ensure!(
                lit.0 >= dark.0 + 1.0,
                "IR fill did not light up live: {dark:?} -> {lit:?}"
            );
            scanner.set_led_illumination(None, 0)?;
            let off = streaming_frames(scanner, "live lights off", 8)?;
            ensure!(
                off.0 < dark.0 + 0.5,
                "Lights stayed on: {dark:?} -> {off:?}"
            );
        }
        Ok(())
    })();
    scanner.stop_streaming()?;
    scanner.set_scan_preset(ScanPreset::default())?;
    result
}

/// Capture `count` pairs from a running stream; return the last left-eye mean and 99.9th percentile.
fn streaming_frames(scanner: &BambuS1, label: &str, count: usize) -> Result<(f64, u8)> {
    ensure!(scanner.is_streaming()?, "{label}: streaming stopped");
    let before = scanner.stream_stats();
    let mut ids = Vec::new();
    let mut left = CameraBuffer::default();
    for _ in 0..count {
        [left, _] = scanner.capture_stereo_pair(Duration::from_secs(2))?;
        ids.push(left.frame_id);
    }
    ensure!(scanner.is_streaming()?, "{label}: streaming stopped");
    let after = scanner.stream_stats();
    let skips = ids.windows(2).filter(|pair| pair[1] != pair[0] + 1).count();
    let mut sorted = left.pixels.clone();
    sorted.sort_unstable();
    let p999 = sorted[sorted.len() * 999 / 1000];
    let mean = left.pixels.iter().map(|&p| f64::from(p)).sum::<f64>() / left.pixels.len() as f64;
    println!(
        "{label}: stereo +{} color +{} ids {:?} (skips {skips}) | L mean {mean:.2} p99.9 {p999}",
        after.stereo_frames - before.stereo_frames,
        after.color_frames - before.color_frames,
        ids
    );
    Ok((mean, p999))
}

fn describe(frame: &CameraBuffer) -> String {
    format!(
        "{}x{}x{} 0x{:04x} id={} ts={} flags=0x{:02x}",
        frame.width,
        frame.height,
        frame.channels,
        frame.proto_id,
        frame.frame_id,
        frame.timestamp,
        frame.camera_flags
    )
}

fn measure_optics(scanner: &BambuS1) -> Result<()> {
    let dark = ScanPreset {
        fps: 10,
        ..ScanPreset::default()
    };
    scanner.set_scan_preset(dark)?;
    wait_for_drain(scanner)?;
    let baseline = frames(scanner)?;
    let presets = LaserMode::ALL
        .into_iter()
        .map(|mode| {
            (
                format!("{mode:?}"),
                ScanPreset {
                    laser: Some((mode, 300)),
                    ..dark
                },
            )
        })
        .chain(
            [LedChannel::White, LedChannel::Blue, LedChannel::Infrared]
                .into_iter()
                .map(|channel| {
                    (
                        format!("{channel:?} LED"),
                        ScanPreset {
                            led: Some((channel, 800)),
                            ..dark
                        },
                    )
                }),
        );
    for (name, preset) in presets {
        scanner.set_scan_preset(preset)?;
        wait_for_drain(scanner)?;
        let sample = frames(scanner)?;
        println!(
            "{name}: mean byte delta / 99.9th percentile | L {} | R {} | RGB {}",
            delta(&baseline[0], &sample[0])?,
            delta(&baseline[1], &sample[1])?,
            delta(&baseline[2], &sample[2])?
        );
    }
    Ok(())
}

fn wait_for_drain(scanner: &BambuS1) -> Result<()> {
    scanner.wait_stream_quiet(Duration::from_millis(120), Duration::from_secs(2))
}

fn frames(scanner: &BambuS1) -> Result<[CameraBuffer; 3]> {
    scanner.start_streaming()?;
    let result = (|| {
        let [left, right] = scanner.capture_stereo_pair(Duration::from_secs(2))?;
        let color = scanner.capture_color_frame(Duration::from_secs(2))?;
        Ok([left, right, color])
    })();
    scanner.stop_streaming()?;
    result
}

fn delta(before: &CameraBuffer, after: &CameraBuffer) -> Result<String> {
    ensure!(
        !before.pixels.is_empty() && before.pixels.len() == after.pixels.len(),
        "Incompatible sample dimensions"
    );
    let mut hist = [0usize; 511];
    let mut sum = 0i64;
    for (&base, &sample) in before.pixels.iter().zip(&after.pixels) {
        let delta = i16::from(sample) - i16::from(base);
        hist[(delta + 255) as usize] += 1;
        sum += i64::from(delta);
    }
    let mut count = 0;
    let percentile = hist
        .iter()
        .enumerate()
        .rev()
        .find(|(_, n)| {
            count += **n;
            count >= before.pixels.len().div_ceil(1000)
        })
        .map_or(0, |(index, _)| index as i32 - 255);
    Ok(format!(
        "{:+.2}/{percentile:+}",
        sum as f64 / before.pixels.len() as f64
    ))
}
