//! Pure-Rust Immediate-Mode GUI (`eframe`/`egui`) for Bambu Lab S1 3D Scanner.
//! Provides live USB 3.0 Stereo IR + RGB camera readout, 200Hz IMU telemetry,
//! wrapped laser/LED/exposure controls, full camera2.xml register editor, file browser,
//! raw `.bin` stream recorder, and SKKJ wire packet inspector.

use bambu_s1::protocol::{self, FileInfo};
use bambu_s1::regmap::RegValueType;
use bambu_s1::{
    enumerate_s1_devices, BambuS1, BlueExpoScale, Calibration, CameraBuffer, HardwareFps,
    IlluminationConfig, ImageMode, IndicatorLedColor, InterleavedExposureConfig, LaserMask,
    LaserMode, LedChannel, LedMask, ScanPreset, UsbDeviceSummary, VersionComponent, WorkMode,
    BAMBU_S1_PID, BAMBU_S1_VID,
};
use eframe::egui;
use std::time::{Duration, Instant};

#[derive(Default)]
struct CachedTexture {
    handle: Option<egui::TextureHandle>,
    version: u64,
    width: u16,
    height: u16,
    channels: u8,
    proto_id: u16,
    auto_gain_last: bool,
}

impl CachedTexture {
    fn update_from(
        &mut self,
        ctx: &egui::Context,
        name: &str,
        cam: &CameraBuffer,
        auto_gain: bool,
    ) {
        if cam.width == 0 || cam.height == 0 || cam.pixels.is_empty() {
            return;
        }
        if cam.version == self.version && auto_gain == self.auto_gain_last && self.handle.is_some()
        {
            return;
        }

        // Downsample large 1920x1200 / 2048x1536 frames by 2x for fast 60fps UI texture upload
        // (full-res raw frames remain untouched in S1Device for lossless snapshot saving)
        let stride = if cam.width >= 1280 { 2usize } else { 1usize };
        let w = (cam.width as usize) / stride;
        let h = (cam.height as usize) / stride;
        if w == 0 || h == 0 {
            return;
        }

        let mut rgba = Vec::with_capacity(w * h * 4);
        if cam.channels == 1 {
            // Optional percentile/max auto-stretch for dark narrowband IR cameras
            let scale = if auto_gain {
                let mut mx = 1u8;
                for &b in cam.pixels.iter().step_by(31) {
                    if b > mx {
                        mx = b;
                    }
                }
                (255.0f32 / (mx as f32)).min(24.0)
            } else {
                1.0
            };

            let src_w = cam.width as usize;
            for y in 0..h {
                let row = y * stride * src_w;
                for x in 0..w {
                    let raw = cam.pixels.get(row + x * stride).copied().unwrap_or(0);
                    let g = if auto_gain {
                        ((raw as f32) * scale).min(255.0) as u8
                    } else {
                        raw
                    };
                    rgba.extend_from_slice(&[g, g, g, 255]);
                }
            }
        } else if cam.channels == 3 {
            let src_w = cam.width as usize;
            for y in 0..h {
                let row = y * stride * src_w;
                for x in 0..w {
                    let base = (row + x * stride) * 3;
                    if base + 2 < cam.pixels.len() {
                        rgba.extend_from_slice(&[
                            cam.pixels[base],
                            cam.pixels[base + 1],
                            cam.pixels[base + 2],
                            255,
                        ]);
                    } else {
                        rgba.extend_from_slice(&[0, 0, 0, 255]);
                    }
                }
            }
        } else {
            return;
        }

        let img = egui::ColorImage::from_rgba_unmultiplied([w, h], &rgba);
        if let Some(tex) = &mut self.handle {
            tex.set(img, egui::TextureOptions::LINEAR);
        } else {
            self.handle = Some(ctx.load_texture(name, img, egui::TextureOptions::LINEAR));
        }
        self.version = cam.version;
        self.width = cam.width;
        self.height = cam.height;
        self.channels = cam.channels;
        self.proto_id = cam.proto_id;
        self.auto_gain_last = auto_gain;
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum BottomTab {
    WireInspector,
    Console,
    CameraXml,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LeftTab {
    QuickControls,
    AllRegisters,
    FilesAndRaw,
}

struct S1GuiApp {
    s1: Option<BambuS1>,
    usb_devices: Vec<UsbDeviceSummary>,
    versions: Vec<VersionComponent>,
    remote_files: Vec<FileInfo>,
    calibration: Option<Calibration>,
    status_msg: String,

    // Cached quick control values
    streaming: bool,
    fps: u16,
    image_mode: ImageMode,
    work_mode: WorkMode,
    projector: Option<LaserMode>,
    laser_us: u16,
    fill_light: Option<LedChannel>,
    led_us: u16,
    gray_exp_us: u32,
    gray_gain: f32,
    color_exp_us: u32,
    color_gain: f32,
    ir_auto_gain: bool,
    interleaved: InterleavedExposureConfig,
    blue_scale: BlueExpoScale,
    custom_laser_mask: u16,

    // Live hardware FPS cache
    hw_fps: HardwareFps,
    last_hw_poll: Instant,

    // Dynamic register cache
    reg_int_vals: Vec<i64>,
    reg_float_vals: Vec<f32>,
    reg_str_vals: Vec<String>,
    reg_filter: String,

    // Raw tools
    raw_reg_addr: String,
    raw_reg_len: u32,
    raw_reg_val: String,
    raw_reg_result: String,
    raw_opcode: String,
    raw_payload_hex: String,
    raw_cmd_result: String,
    dump_path: String,

    // View state
    left_tab: LeftTab,
    bottom_tab: BottomTab,
    selected_wire_idx: Option<usize>,
    tex_left: CachedTexture,
    tex_right: CachedTexture,
    tex_rgb: CachedTexture,
}

impl S1GuiApp {
    fn new() -> Self {
        let usb_devices = enumerate_s1_devices(BAMBU_S1_VID, BAMBU_S1_PID).unwrap_or_default();
        let mut app = Self {
            s1: None,
            usb_devices,
            versions: Vec::new(),
            remote_files: Vec::new(),
            calibration: None,
            status_msg: "Ready.".into(),
            streaming: false,
            fps: 20,
            image_mode: ImageMode::RawImage,
            work_mode: WorkMode::Scan,
            projector: None,
            laser_us: 300,
            fill_light: None,
            led_us: 800,
            gray_exp_us: 4000,
            gray_gain: 1.0,
            color_exp_us: 4000,
            color_gain: 32.0,
            ir_auto_gain: true,
            interleaved: InterleavedExposureConfig::default(),
            blue_scale: BlueExpoScale::default(),
            custom_laser_mask: 0,
            hw_fps: HardwareFps::default(),
            last_hw_poll: Instant::now(),
            reg_int_vals: Vec::new(),
            reg_float_vals: Vec::new(),
            reg_str_vals: Vec::new(),
            reg_filter: String::new(),
            raw_reg_addr: "0x00005070".into(),
            raw_reg_len: 2,
            raw_reg_val: "0".into(),
            raw_reg_result: String::new(),
            raw_opcode: "0x010001".into(),
            raw_payload_hex: String::new(),
            raw_cmd_result: String::new(),
            dump_path: "s1_raw_stream.bin".into(),
            left_tab: LeftTab::QuickControls,
            bottom_tab: BottomTab::WireInspector,
            selected_wire_idx: None,
            tex_left: CachedTexture::default(),
            tex_right: CachedTexture::default(),
            tex_rgb: CachedTexture::default(),
        };

        // Auto-connect if Bambu Lab S1 is already attached
        if !app.usb_devices.is_empty() {
            app.connect_usb();
        }
        app
    }

    fn connect_usb(&mut self) {
        match BambuS1::connect_usb() {
            Ok(s1) => {
                self.versions = s1.get_versions().unwrap_or_default();
                self.remote_files = s1.list_files().unwrap_or_default();
                self.status_msg = format!(
                    "Connected: {} ({} registers synced)",
                    s1.description(),
                    s1.registers.len()
                );
                self.s1 = Some(s1);
                self.sync_controls_from_device();
            }
            Err(e) => {
                self.status_msg = format!("USB connect failed: {e}");
            }
        }
    }

    fn disconnect(&mut self) {
        if let Some(s1) = &self.s1 {
            if let Err(error) = s1.safe_idle() {
                self.status_msg = format!("Safe idle failed: {error}");
                return;
            }
            s1.stop_raw_dump();
        }
        self.s1 = None;
        self.calibration = None;
        self.streaming = false;
        self.status_msg = "Disconnected.".into();
    }

    fn sync_controls_from_device(&mut self) {
        let Some(s1) = &self.s1 else { return };
        self.fps = s1.framerate().unwrap_or(20);
        self.image_mode = s1.image_mode().unwrap_or(ImageMode::RawImage);
        self.work_mode = s1.work_mode().unwrap_or(WorkMode::Scan);
        self.streaming = s1.is_streaming().unwrap_or(false);
        if let Ok(preset) = s1.scan_preset() {
            self.projector = preset.laser.map(|(mode, _)| mode);
            self.fill_light = preset.led.map(|(channel, _)| channel);
            self.laser_us = preset.laser.map_or(self.laser_us, |(_, us)| us);
            self.led_us = preset.led.map_or(self.led_us, |(_, us)| us);
        }
        self.gray_exp_us = s1.gray_exposure_us().unwrap_or(4000);
        self.gray_gain = s1.gray_gain().unwrap_or(10.0);
        self.color_exp_us = s1.color_exposure_us().unwrap_or(4000);
        self.color_gain = s1.color_gain().unwrap_or(10.0);
        self.interleaved = s1.interleaved_exposure().unwrap_or_default();
        self.blue_scale = s1.blue_expo_scale().unwrap_or_default();
        self.custom_laser_mask = s1
            .illumination()
            .map(|c| c.laser_mask.bits())
            .unwrap_or(0);
        let n = s1.registers.len();
        self.reg_int_vals.resize(n, 0);
        self.reg_float_vals.resize(n, 0.0);
        self.reg_str_vals.resize(n, String::new());
        for (i, r) in s1.registers.iter().enumerate() {
            if let Ok((iv, fv, sv)) = s1.read_register_entry(r) {
                self.reg_int_vals[i] = iv;
                self.reg_float_vals[i] = fv;
                self.reg_str_vals[i] = sv;
            }
        }
    }

    fn draw_camera_card(
        ui: &mut egui::Ui,
        title: &str,
        slot: usize,
        tex: &CachedTexture,
        s1: Option<&BambuS1>,
        status: &mut String,
    ) {
        let size = ui.available_size();
        let frame = egui::Frame::group(ui.style());
        let margin = frame.total_margin().sum();
        frame.show(ui, |ui| {
            ui.set_min_size(size - margin);
            ui.horizontal(|ui| {
                ui.strong(title);
                if tex.handle.is_some() {
                    if let Some(dev) = s1 {
                        if ui.small_button("Save Full-Res").clicked() {
                            let ext = if tex.channels == 3 { "ppm" } else { "pgm" };
                            let path = format!("s1_cam{slot}_{}.{ext}", tex.version);
                            match dev.save_snapshot(slot, &path) {
                                Ok(()) => *status = format!("Saved full-res snapshot: {path}"),
                                Err(e) => *status = format!("Save failed: {e}"),
                            }
                        }
                    }
                } else {
                    ui.label(egui::RichText::new("(waiting for frames)").small().weak());
                }
            });
            if tex.handle.is_some() {
                ui.small(format!(
                    "{}×{} {} | 0x{:04X} | #{}",
                    tex.width,
                    tex.height,
                    if tex.channels == 3 { "RGB" } else { "Gray8" },
                    tex.proto_id,
                    tex.version
                ));
            }
            ui.separator();

            let avail = ui.available_size();
            if let Some(handle) = &tex.handle {
                let sz = handle.size_vec2();
                let aspect = sz.x / sz.y.max(1.0);
                let mut dw = avail.x;
                let mut dh = dw / aspect;
                if dh > avail.y {
                    dh = avail.y;
                    dw = dh * aspect;
                }
                let (rect, _) = ui.allocate_exact_size(avail, egui::Sense::hover());
                ui.painter().image(
                    handle.id(),
                    egui::Rect::from_center_size(rect.center(), egui::vec2(dw, dh)),
                    egui::Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0)),
                    egui::Color32::WHITE,
                );
            } else {
                ui.allocate_space(avail);
            }
        });
    }
}

impl S1GuiApp {
    /// Show the outcome of a device write and refresh the streaming flag, since a failed
    /// pause-apply-resume can leave triggering stopped.
    fn report(&mut self, what: String, result: anyhow::Result<()>) {
        let Some(s1) = &self.s1 else { return };
        self.streaming = s1.is_streaming().unwrap_or(self.streaming);
        let state = if self.streaming {
            "streaming"
        } else {
            "stopped"
        };
        self.status_msg = match result {
            Ok(()) => format!("{what} ({state})."),
            Err(error) => format!("{what} failed: {error:#} ({state})"),
        };
    }
}

/// Apply slider values on release or keyboard edits, not on every drag frame.
fn released(response: &egui::Response) -> bool {
    response.drag_stopped() || (response.changed() && !response.dragged())
}

fn format_hex(bytes: &[u8]) -> String {
    let mut out = String::new();
    for (i, b) in bytes.iter().enumerate() {
        if i > 0 && i % 16 == 0 {
            out.push('\n');
        }
        out.push_str(&format!("{b:02X} "));
    }
    out
}

fn parse_hex(s: &str) -> Vec<u8> {
    s.split(|c: char| c.is_whitespace() || c == ',' || c == ':')
        .filter(|tok| !tok.is_empty())
        .filter_map(|tok| u8::from_str_radix(tok.trim_start_matches("0x"), 16).ok())
        .collect()
}

fn parse_u64_hex_or_dec(s: &str) -> u64 {
    let s = s.trim();
    if let Some(h) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(h, 16).unwrap_or(0)
    } else {
        s.parse::<u64>().unwrap_or(0)
    }
}

impl Drop for S1GuiApp {
    fn drop(&mut self) {
        if let Some(scanner) = &self.s1 {
            if let Err(error) = scanner.safe_idle() {
                eprintln!("{error:#}");
            }
        }
    }
}

impl eframe::App for S1GuiApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Keep repainting smoothly while connected to show live camera & IMU frames
        if self.s1.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        }

        // Update GPU textures from latest camera frames
        if let Some(s1) = &self.s1 {
            let c0 = s1.camera_buffer(0);
            let c1 = s1.camera_buffer(1);
            let c2 = s1.camera_buffer(2);
            self.tex_left
                .update_from(ctx, "cam_left", &c0, self.ir_auto_gain);
            self.tex_right
                .update_from(ctx, "cam_right", &c1, self.ir_auto_gain);
            if self.image_mode == ImageMode::JpegGray {
                self.tex_rgb = CachedTexture::default();
            } else {
                self.tex_rgb.update_from(ctx, "cam_rgb", &c2, false);
            }

            if self.streaming && self.last_hw_poll.elapsed() >= Duration::from_secs(1) {
                if let Ok(telemetry) = s1.read_telemetry() {
                    self.hw_fps = telemetry.camera_fps;
                }
                self.last_hw_poll = Instant::now();
            }
        }

        // ---- Top Toolbar ----
        egui::TopBottomPanel::top("top_bar").show(ctx, |ui| {
            ui.horizontal(|ui| {
                let connected = self.s1.is_some();
                if connected {
                    ui.colored_label(egui::Color32::from_rgb(70, 230, 120), "● CONNECTED");
                    if let Some(s1) = &self.s1 {
                        ui.label(s1.description());
                    }
                    if ui.button("Disconnect").clicked() {
                        self.disconnect();
                    }
                } else {
                    ui.colored_label(egui::Color32::from_rgb(240, 100, 90), "● DISCONNECTED");
                    if ui.button("Scan USB").clicked() {
                        self.usb_devices =
                            enumerate_s1_devices(BAMBU_S1_VID, BAMBU_S1_PID).unwrap_or_default();
                        self.status_msg = format!("Found {} S1 device(s)", self.usb_devices.len());
                    }
                    if ui.button("Connect USB (39ed:0004)").clicked() {
                        self.connect_usb();
                    }
                }

                ui.separator();
                if let Some(s1) = &self.s1 {
                    let st = s1.stream_stats();
                    ui.label(format!(
                        "FPS: {:.1} | {:.1} MB/s | Stereo: {} Color: {} | IMU: ({:+.2}, {:+.2}, {:+.2})g",
                        st.fps,
                        st.mb_per_sec,
                        st.stereo_frames,
                        st.color_frames,
                        st.latest_imu.accel_g[0],
                        st.latest_imu.accel_g[1],
                        st.latest_imu.accel_g[2],
                    ));
                }
            });
        });

        // ---- Status Footer ----
        egui::TopBottomPanel::bottom("status_bar").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new(format!("Status: {}", self.status_msg)).small());
            });
        });

        // ---- Left Control Sidebar ----
        egui::SidePanel::left("controls")
            .default_width(390.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.left_tab, LeftTab::QuickControls, "Controls");
                    ui.selectable_value(&mut self.left_tab, LeftTab::AllRegisters, "All 60 Regs");
                    ui.selectable_value(&mut self.left_tab, LeftTab::FilesAndRaw, "Files & Raw");
                });
                ui.separator();

                egui::ScrollArea::vertical().show(ui, |ui| match self.left_tab {
                    LeftTab::QuickControls => self.ui_quick_controls(ui),
                    LeftTab::AllRegisters => self.ui_all_registers(ui),
                    LeftTab::FilesAndRaw => self.ui_files_and_raw(ui),
                });
            });

        // ---- Center: 3 Live Viewports + Bottom Inspector ----
        egui::CentralPanel::default().show(ctx, |ui| {
            let total_h = ui.available_height();
            let cam_h = (total_h * 0.66).max(240.0);

            ui.columns(3, |columns| {
                for (slot, (ui, (title, tex))) in columns
                    .iter_mut()
                    .zip([
                        ("Stereo Left IR", &self.tex_left),
                        ("Stereo Right IR", &self.tex_right),
                        ("Color RGB", &self.tex_rgb),
                    ])
                    .enumerate()
                {
                    ui.allocate_ui(egui::vec2(ui.available_width(), cam_h), |ui| {
                        ui.set_max_height(cam_h);
                        Self::draw_camera_card(
                            ui,
                            title,
                            slot,
                            tex,
                            self.s1.as_ref(),
                            &mut self.status_msg,
                        );
                    });
                }
            });

            ui.separator();

            ui.horizontal(|ui| {
                ui.selectable_value(
                    &mut self.bottom_tab,
                    BottomTab::WireInspector,
                    "Wire Packet Inspector (SKKJ)",
                );
                ui.selectable_value(&mut self.bottom_tab, BottomTab::Console, "Console Log");
                ui.selectable_value(&mut self.bottom_tab, BottomTab::CameraXml, "camera2.xml");
                if let Some(s1) = &self.s1 {
                    if ui.small_button("Clear Logs").clicked() {
                        s1.clear_logs();
                        self.selected_wire_idx = None;
                    }
                }
            });
            ui.separator();

            match self.bottom_tab {
                BottomTab::WireInspector => self.ui_wire_inspector(ui),
                BottomTab::Console => {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        if let Some(s1) = &self.s1 {
                            for line in s1.text_log().into_iter().rev() {
                                ui.monospace(line);
                            }
                        }
                    });
                }
                BottomTab::CameraXml => {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        if let Some(s1) = &self.s1 {
                            ui.monospace(&s1.camera_xml_raw);
                        }
                    });
                }
            }
        });
    }
}

impl S1GuiApp {
    fn ui_quick_controls(&mut self, ui: &mut egui::Ui) {
        let connected = self.s1.is_some();

        // Firmware & IMU Telemetry summary
        if let Some(s1) = &self.s1 {
            let st = s1.stream_stats();
            egui::CollapsingHeader::new("Telemetry & 200Hz IMU")
                .default_open(true)
                .show(ui, |ui| {
                    for v in &self.versions {
                        let label = match v.kind {
                            0 => "App/USB FW",
                            2 => "XML Schema",
                            3 => "FPGA FW",
                            _ => "Component",
                        };
                        ui.label(format!("{label}: {}", v.version));
                    }
                    ui.label(format!(
                        "HW FPS: Left={} | Right={} | Color={}",
                        self.hw_fps.gray_left, self.hw_fps.gray_right, self.hw_fps.color
                    ));
                    ui.monospace(format!(
                        "Accel: X={:+.3}g  Y={:+.3}g  Z={:+.3}g\nGyro : X={:+.2}   Y={:+.2}   Z={:+.2} °/s\nIMU: {} ({}Hz, type {})  Temp: {:.1} °C",
                        st.latest_imu.accel_g[0],
                        st.latest_imu.accel_g[1],
                        st.latest_imu.accel_g[2],
                        st.latest_imu.gyro_dps[0],
                        st.latest_imu.gyro_dps[1],
                        st.latest_imu.gyro_dps[2],
                        st.imu_total_samples,
                        st.latest_imu.rate_hz,
                        st.latest_imu.imu_type,
                        st.latest_imu.temp_c,
                    ));
                });
        }

        ui.add_enabled_ui(connected, |ui| {
            // Capture & Stream Control
            egui::CollapsingHeader::new("Capture & Stream Control")
                .default_open(true)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        if !self.streaming {
                            if ui
                                .button(egui::RichText::new("▶ Start Streaming").strong())
                                .clicked()
                            {
                                if let Some(s1) = &self.s1 {
                                    match s1.start_streaming() {
                                        Ok(()) => {
                                            self.streaming = true;
                                            self.status_msg =
                                                "Streaming started (TriggerEN=1).".into();
                                        }
                                        Err(e) => self.status_msg = format!("Start failed: {e}"),
                                    }
                                }
                            }
                        } else if ui
                            .button(
                                egui::RichText::new("■ Stop Streaming")
                                    .strong()
                                    .color(egui::Color32::from_rgb(255, 110, 100)),
                            )
                            .clicked()
                        {
                            if let Some(s1) = &self.s1 {
                                match s1.stop_streaming() {
                                    Ok(()) => {
                                        self.streaming = false;
                                        self.status_msg = "Streaming stopped (TriggerEN=0).".into();
                                    }
                                    Err(e) => self.status_msg = format!("Stop failed: {e}"),
                                }
                            }
                        }

                        if ui.button("Capture Stereo Pair").clicked() {
                            if let Some(s1) = &self.s1 {
                                self.status_msg =
                                    match s1.capture_stereo_pair(Duration::from_secs(2)) {
                                        Ok([left, _]) => {
                                            format!("Captured stereo frame {}", left.frame_id)
                                        }
                                        Err(error) => format!("Capture failed: {error}"),
                                    };
                            }
                        }
                    });

                    ui.checkbox(
                        &mut self.ir_auto_gain,
                        "Auto-Stretch Stereo IR Display Gain",
                    );

                    // Firmware 01.01.00.00 clamps TriggerFrameRateSet to 17–25.
                    let fps = ui.add(egui::Slider::new(&mut self.fps, 17..=25).text("Trigger FPS"));
                    if released(&fps) {
                        if let Some(s1) = &self.s1 {
                            let result = s1.set_framerate(self.fps);
                            self.fps = s1.framerate().unwrap_or(self.fps);
                            self.report(format!("Trigger FPS = {}", self.fps), result);
                        }
                    }

                    ui.horizontal(|ui| {
                        ui.label("ImageMode:");
                        for (m, lbl) in [
                            (ImageMode::RawImage, "Raw (0)"),
                            (ImageMode::Jpeg, "JPEG (6)"),
                            (ImageMode::JpegGray, "JPEG Gray (7)"),
                        ] {
                            if ui.selectable_label(self.image_mode == m, lbl).clicked() {
                                self.image_mode = m;
                                if let Some(s1) = &self.s1 {
                                    let result = s1.set_image_mode(m);
                                    self.report(format!("ImageMode = {m:?}"), result);
                                }
                            }
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label("WorkMode:");
                        for (w, lbl) in [
                            (WorkMode::Scan, "Scan (0)"),
                            (WorkMode::Photogrammetry, "Photogrammetry (1)"),
                        ] {
                            if ui.selectable_label(self.work_mode == w, lbl).clicked() {
                                self.work_mode = w;
                                if let Some(s1) = &self.s1 {
                                    let result = s1.set_work_mode(w);
                                    self.report(format!("WorkMode = {w:?}"), result);
                                }
                            }
                        }
                    });
                });

            // Camera Exposure & Gain
            egui::CollapsingHeader::new("Cameras (Stereo IR & Color RGB)")
                .default_open(true)
                .show(ui, |ui| {
                    let mut gexp = self.gray_exp_us as i32;
                    if ui
                        .add(egui::Slider::new(&mut gexp, 10..=15000).text("Gray Exp (µs)"))
                        .changed()
                    {
                        self.gray_exp_us = gexp as u32;
                        if let Some(s1) = &self.s1 {
                            let _ = s1.set_gray_exposure_us(self.gray_exp_us);
                        }
                    }
                    if ui
                        .add(egui::Slider::new(&mut self.gray_gain, 1.0..=246.0).text("Gray Gain"))
                        .changed()
                    {
                        if let Some(s1) = &self.s1 {
                            let _ = s1.set_gray_gain(self.gray_gain);
                        }
                    }

                    let mut cexp = self.color_exp_us as i32;
                    if ui
                        .add(egui::Slider::new(&mut cexp, 10..=15000).text("Color Exp (µs)"))
                        .changed()
                    {
                        self.color_exp_us = cexp as u32;
                        if let Some(s1) = &self.s1 {
                            let _ = s1.set_color_exposure_us(self.color_exp_us);
                        }
                    }
                    if ui
                        .add(
                            egui::Slider::new(&mut self.color_gain, 1.0..=355.0).text("Color Gain"),
                        )
                        .changed()
                    {
                        if let Some(s1) = &self.s1 {
                            let _ = s1.set_color_gain(self.color_gain);
                        }
                    }
                });

            // Lasers & Illumination LEDs
            egui::CollapsingHeader::new("Lasers & Illumination LEDs")
                .default_open(true)
                .show(ui, |ui| {
                    // Projector and fill-light changes apply live; the stream keeps running.
                    let mut projector_changed = false;
                    egui::ComboBox::from_label("Projector")
                        .selected_text(
                            self.projector
                                .map_or_else(|| "Off".into(), |mode| format!("{mode:?}")),
                        )
                        .show_ui(ui, |ui| {
                            projector_changed |= ui
                                .selectable_value(&mut self.projector, None, "Off")
                                .changed();
                            for (mode, name) in LaserMode::ALL.into_iter().zip([
                                "Blue parallel",
                                "Blue cross",
                                "Blue single",
                                "NIR speckle",
                            ]) {
                                projector_changed |= ui
                                    .selectable_value(&mut self.projector, Some(mode), name)
                                    .changed();
                            }
                        });
                    let pulse = ui.add_enabled(
                        self.projector.is_some(),
                        egui::Slider::new(&mut self.laser_us, 0..=10000).text("Laser pulse (µs)"),
                    );
                    if projector_changed || released(&pulse) {
                        if let Some(s1) = &self.s1 {
                            let result = s1.set_laser_mode(self.projector, self.laser_us);
                            self.report(format!("Projector {:?} {} µs", self.projector, self.laser_us), result);
                        }
                    }
                    let mut fill_changed = false;
                    egui::ComboBox::from_label("Fill light")
                        .selected_text(
                            self.fill_light
                                .map_or_else(|| "Off".into(), |channel| format!("{channel:?}")),
                        )
                        .show_ui(ui, |ui| {
                            fill_changed |= ui
                                .selectable_value(&mut self.fill_light, None, "Off")
                                .changed();
                            for channel in
                                [LedChannel::White, LedChannel::Blue, LedChannel::Infrared]
                            {
                                fill_changed |= ui
                                    .selectable_value(
                                        &mut self.fill_light,
                                        Some(channel),
                                        format!("{channel:?}"),
                                    )
                                    .changed();
                            }
                        });
                    let pulse = ui.add_enabled(
                        self.fill_light.is_some(),
                        egui::Slider::new(&mut self.led_us, 0..=5000).text("Fill pulse (µs)"),
                    );
                    if fill_changed || released(&pulse) {
                        if let Some(s1) = &self.s1 {
                            let result = s1.set_led_illumination(self.fill_light, self.led_us);
                            self.report(format!("Fill light {:?} {} µs", self.fill_light, self.led_us), result);
                        }
                    }
                    if ui
                        .button("Apply Scan Preset")
                        .on_hover_text("Write work mode, image mode, FPS and lights together. Streaming continues if it was running.")
                        .clicked()
                    {
                        if let Some(s1) = &self.s1 {
                            let preset = ScanPreset {
                                work_mode: self.work_mode,
                                image_mode: self.image_mode,
                                fps: self.fps,
                                laser: self.projector.map(|mode| (mode, self.laser_us)),
                                led: self.fill_light.map(|channel| (channel, self.led_us)),
                            };
                            let result = s1.set_scan_preset(preset);
                            self.report("Preset applied".into(), result);
                        }
                    }
                    if ui.button("Safe Idle").clicked() {
                        if let Some(s1) = &self.s1 {
                            self.status_msg = match s1.safe_idle() {
                                Ok(()) => {
                                    self.streaming = false;
                                    self.projector = None;
                                    self.fill_light = None;
                                    "Trigger, projector and fill lights off.".into()
                                }
                                Err(error) => format!("Safe idle failed: {error}"),
                            };
                        }
                    }
                    ui.horizontal(|ui| {
                        ui.label("Indicator LED");
                        for (color, name) in [
                            (IndicatorLedColor::Red, "Red"),
                            (IndicatorLedColor::Green, "Green"),
                            (IndicatorLedColor::Blue, "Blue"),
                        ] {
                            if ui.small_button(name).clicked() {
                                if let Some(s1) = &self.s1 {
                                    if let Err(error) = s1.set_indicator_led(color) {
                                        self.status_msg =
                                            format!("Indicator write failed: {error}");
                                    }
                                }
                            }
                        }
                    });
                });

            // Advanced Optics, Multi-Bank Masks & FPGA Interleaved Exposure
            egui::CollapsingHeader::new("Advanced Optics & Multi-Exposure")
                .default_open(false)
                .show(ui, |ui| {
                    ui.label("Multi-Bank Laser Mask (live):");
                    let banks = [
                        (LaserMask::CROSS_BANK_A, "Cross A (0x01)"),
                        (LaserMask::CROSS_BANK_B, "Cross B (0x02)"),
                        (LaserMask::BLUE_PARALLEL, "Parallel (0x04)"),
                        (LaserMask::NIR_VCSEL, "NIR (0x08)"),
                        (LaserMask::BLUE_SINGLE, "Single (0x20)"),
                        (LaserMask::AUX_BANK, "Aux (0x0200)"),
                    ];
                    ui.horizontal_wrapped(|ui| {
                        for (bit, label) in banks {
                            let mut on = (self.custom_laser_mask & bit.bits()) != 0;
                            if ui.checkbox(&mut on, label).changed() {
                                if on {
                                    self.custom_laser_mask |= bit.bits();
                                } else {
                                    self.custom_laser_mask &= !bit.bits();
                                }
                            }
                        }
                    });
                    if ui
                        .button(format!(
                            "Apply Custom Mask 0x{:04X}",
                            self.custom_laser_mask
                        ))
                        .clicked()
                    {
                        if let Some(s1) = &self.s1 {
                            let led_mask = match self.fill_light {
                                Some(LedChannel::Infrared) => LedMask::INFRARED,
                                Some(LedChannel::White | LedChannel::Blue) => LedMask::WHITE_OR_BLUE,
                                None => LedMask::NONE,
                            };
                            let cfg = IlluminationConfig {
                                laser_mask: LaserMask(self.custom_laser_mask),
                                blue_parallel_us: self.laser_us,
                                blue_cross_us: self.laser_us,
                                blue_single_us: self.laser_us,
                                blue_general_us: self.laser_us,
                                infrared_laser_us: 0,
                                vcsel_us: self.laser_us,
                                led_mask,
                                white_led_us: if self.fill_light == Some(LedChannel::White) {
                                    self.led_us
                                } else {
                                    0
                                },
                                infrared_led_us: if self.fill_light == Some(LedChannel::Infrared) {
                                    self.led_us
                                } else {
                                    0
                                },
                                blue_led_us: if self.fill_light == Some(LedChannel::Blue) {
                                    self.led_us
                                } else {
                                    0
                                },
                            };
                            let res = s1.set_illumination(cfg);
                            self.report(
                                format!("Illumination mask 0x{:04X}", self.custom_laser_mask),
                                res,
                            );
                        }
                    }

                    ui.separator();
                    ui.label("FPGA Interleaved / Multi-Exposure Groups:");
                    ui.checkbox(&mut self.interleaved.enabled, "EnableInterleavedExposure");
                    ui.horizontal(|ui| {
                        ui.label("GrayGroupNum:");
                        ui.add(
                            egui::DragValue::new(&mut self.interleaved.gray_group_num).range(1..=8),
                        );
                        ui.label("ColorGroupNum:");
                        ui.add(
                            egui::DragValue::new(&mut self.interleaved.color_group_num)
                                .range(1..=8),
                        );
                    });
                    if ui.button("Apply Interleaved Config").clicked() {
                        if let Some(s1) = &self.s1 {
                            let res = s1.set_interleaved_exposure(self.interleaved);
                            self.report("Interleaved exposure".into(), res);
                        }
                    }

                    ui.separator();
                    ui.label("Blue Exposure Scale (×1000):");
                    ui.add(
                        egui::Slider::new(&mut self.blue_scale.single, 100..=2000).text("Single"),
                    );
                    ui.add(
                        egui::Slider::new(&mut self.blue_scale.parallel, 100..=2000)
                            .text("Parallel"),
                    );
                    ui.add(
                        egui::Slider::new(&mut self.blue_scale.cross_1, 100..=2000)
                            .text("Cross Bank 1"),
                    );
                    ui.add(
                        egui::Slider::new(&mut self.blue_scale.cross_2, 100..=2000)
                            .text("Cross Bank 2"),
                    );
                    if ui.button("Apply Blue Expo Scale").clicked() {
                        if let Some(s1) = &self.s1 {
                            let res = s1.set_blue_expo_scale(self.blue_scale);
                            self.report("Blue exposure scale".into(), res);
                        }
                    }
                });

            // Raw Stream Recorder
            egui::CollapsingHeader::new("Raw EP 0x83 Stream Recorder")
                .default_open(false)
                .show(ui, |ui| {
                    ui.text_edit_singleline(&mut self.dump_path);
                    if let Some(s1) = &self.s1 {
                        if !s1.is_dumping_raw() {
                            if ui.button("Start Raw Dump (.bin)").clicked() {
                                match s1.start_raw_dump(&self.dump_path) {
                                    Ok(()) => {
                                        self.status_msg = format!("Recording to {}", self.dump_path)
                                    }
                                    Err(e) => self.status_msg = format!("Dump failed: {e}"),
                                }
                            }
                        } else {
                            if ui.button("Stop Raw Dump").clicked() {
                                s1.stop_raw_dump();
                            }
                            ui.label(format!(
                                "{:.2} MB written",
                                (s1.raw_dump_bytes() as f64) / (1024.0 * 1024.0)
                            ));
                        }
                    }
                });
        });
    }

    fn ui_all_registers(&mut self, ui: &mut egui::Ui) {
        if self.s1.is_none() {
            ui.label("Connect scanner to load camera2.xml registers.");
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Filter:");
            ui.text_edit_singleline(&mut self.reg_filter);
            if ui.button("Refresh All").clicked() {
                self.sync_controls_from_device();
                self.status_msg = "Refreshed all 60 registers.".into();
            }
        });
        ui.separator();

        let filter_lc = self.reg_filter.to_lowercase();
        let regs = self.s1.as_ref().unwrap().registers.clone();
        let mut categories = Vec::new();
        for r in &regs {
            if !categories.contains(&r.category) {
                categories.push(r.category.clone());
            }
        }

        for cat in categories {
            egui::CollapsingHeader::new(&cat)
                .default_open(true)
                .show(ui, |ui| {
                    for (i, r) in regs.iter().enumerate() {
                        if r.category != cat {
                            continue;
                        }
                        if !filter_lc.is_empty() && !r.name.to_lowercase().contains(&filter_lc) {
                            continue;
                        }
                        ui.horizontal(|ui| {
                            ui.add_enabled_ui(!r.read_only, |ui| {
                                let mut write_now = false;
                                if r.value_type == RegValueType::Enumeration
                                    && !r.enum_items.is_empty()
                                {
                                    let cur = self.reg_int_vals[i];
                                    let cur_lbl = r
                                        .enum_items
                                        .iter()
                                        .find(|it| it.value == cur)
                                        .map(|it| it.name.as_str())
                                        .unwrap_or("?");
                                    egui::ComboBox::from_id_salt(format!("reg_{i}"))
                                        .width(150.0)
                                        .selected_text(cur_lbl)
                                        .show_ui(ui, |ui| {
                                            for it in &r.enum_items {
                                                if ui
                                                    .selectable_value(
                                                        &mut self.reg_int_vals[i],
                                                        it.value,
                                                        &it.name,
                                                    )
                                                    .changed()
                                                {
                                                    write_now = true;
                                                }
                                            }
                                        });
                                } else if r.value_type == RegValueType::Float {
                                    let resp = if r.has_range {
                                        ui.add(egui::Slider::new(
                                            &mut self.reg_float_vals[i],
                                            (r.min_val as f32)..=(r.max_val as f32),
                                        ))
                                    } else {
                                        ui.add(egui::DragValue::new(&mut self.reg_float_vals[i]))
                                    };
                                    if resp.changed() {
                                        write_now = true;
                                    }
                                } else if r.value_type == RegValueType::String {
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.reg_str_vals[i])
                                            .desired_width(130.0),
                                    );
                                } else {
                                    let mut v = self.reg_int_vals[i];
                                    let resp = if r.has_range && r.max_val <= 1_000_000.0 {
                                        ui.add(egui::Slider::new(
                                            &mut v,
                                            (r.min_val as i64)..=(r.max_val as i64),
                                        ))
                                    } else if r.is_hex {
                                        ui.add(
                                            egui::DragValue::new(&mut v)
                                                .prefix("0x")
                                                .hexadecimal(4, false, true),
                                        )
                                    } else {
                                        ui.add(egui::DragValue::new(&mut v))
                                    };
                                    if resp.changed() {
                                        self.reg_int_vals[i] = v;
                                        write_now = true;
                                    }
                                }

                                if write_now {
                                    if let Some(s1) = &self.s1 {
                                        let res = match r.value_type {
                                            RegValueType::Float => {
                                                s1.set_param_f32(&r.name, self.reg_float_vals[i])
                                            }
                                            _ => s1.set_param_i64(&r.name, self.reg_int_vals[i]),
                                        };
                                        match res {
                                            Ok(()) => {
                                                self.status_msg = format!(
                                                    "Wrote {} (0x{:X})",
                                                    r.name, r.reg_addr
                                                );
                                            }
                                            Err(e) => {
                                                self.status_msg =
                                                    format!("Write {} failed: {e}", r.name);
                                            }
                                        }
                                    }
                                }
                            });
                            let lbl = ui.label(&r.name);
                            lbl.on_hover_text(format!(
                                "{}\nAddr: 0x{:X} | Len: {}B{}",
                                r.tooltip,
                                r.reg_addr,
                                r.reg_len,
                                if r.read_only { " (Read-Only)" } else { "" }
                            ));
                        });
                    }
                });
        }
    }

    fn ui_files_and_raw(&mut self, ui: &mut egui::Ui) {
        let connected = self.s1.is_some();
        ui.add_enabled_ui(connected, |ui| {
            ui.strong("Scanner Files (0x0B0001..0x0B0003)");
            if ui.button("Read Calibration").clicked() {
                if let Some(s1) = &self.s1 {
                    match s1.read_calibration() {
                        Ok(calibration) => self.calibration = Some(calibration),
                        Err(error) => self.status_msg = format!("Calibration failed: {error:#}"),
                    }
                }
            }
            if let Some(calibration) = &self.calibration {
                let decrypted_ok = calibration
                    .optical_records
                    .iter()
                    .filter(|r| r.decrypt().is_ok())
                    .count();
                ui.label(format!(
                    "Calibration schema {} | SN {}",
                    calibration.schema_version.as_deref().unwrap_or("unknown"),
                    calibration.serial.as_deref().unwrap_or("unknown")
                ));
                ui.label(format!(
                    "{} calibration, {} laser-plane and {} IMU reports",
                    calibration.reports.len(),
                    calibration.laser_plane_reports.len(),
                    calibration.imu_reports.len()
                ));
                ui.label(format!(
                    "{}/{} optical records decrypted (AES-256-CBC)",
                    decrypted_ok,
                    calibration.optical_records.len()
                ));
                for (cam, lbl) in [(0, "Left IR"), (1, "Right IR"), (2, "Color RGB")] {
                    if let Ok(Some(k)) = calibration.intrinsics(cam, 0) {
                        ui.small(format!(
                            "{lbl}: fx={:.1} fy={:.1} cx={:.1} cy={:.1}",
                            k.fx, k.fy, k.cx, k.cy
                        ));
                    }
                }
                if let Ok(Some(ext)) = calibration.extrinsics(-1, 0) {
                    ui.small(format!(
                        "Stereo baseline: {:.2} mm (T=[{:.2}, {:.2}, {:.2}])",
                        ext.baseline_mm(),
                        ext.translation_mm[0],
                        ext.translation_mm[1],
                        ext.translation_mm[2],
                    ));
                }
                if let Some(imu) = calibration.parse_imu_calibration() {
                    ui.small(format!(
                        "IMU calib: {} arrays | quat={} | trans={}",
                        imu.arrays.len(),
                        imu.extr_quaternion.is_some(),
                        imu.extr_translation.is_some()
                    ));
                }
            }
            if ui.button("Refresh File List").clicked() {
                if let Some(s1) = &self.s1 {
                    match s1.list_files() {
                        Ok(f) => {
                            self.remote_files = f;
                            self.status_msg =
                                format!("Found {} files on scanner.", self.remote_files.len());
                        }
                        Err(e) => self.status_msg = format!("GetFileList failed: {e}"),
                    }
                }
            }
            for f in self.remote_files.clone() {
                ui.horizontal(|ui| {
                    ui.label(format!("[type={}] {}", f.file_type, f.file_name));
                    if ui.small_button("Download").clicked() {
                        if let Some(s1) = &self.s1 {
                            match s1.download_file(&f.file_name, f.file_type) {
                                Ok(bytes) => {
                                    let _ = std::fs::write(&f.file_name, &bytes);
                                    self.status_msg = format!(
                                        "Saved {} ({} bytes) to disk.",
                                        f.file_name,
                                        bytes.len()
                                    );
                                }
                                Err(e) => self.status_msg = format!("Download failed: {e}"),
                            }
                        }
                    }
                });
            }

            ui.separator();
            ui.strong("Raw FPGA Register R/W (0x0C0001 / 0x0C0002)");
            ui.horizontal(|ui| {
                ui.label("Addr:");
                ui.add(egui::TextEdit::singleline(&mut self.raw_reg_addr).desired_width(110.0));
                ui.label("Len:");
                ui.add(egui::DragValue::new(&mut self.raw_reg_len).range(1..=64));
            });
            ui.horizontal(|ui| {
                ui.label("Val:");
                ui.add(egui::TextEdit::singleline(&mut self.raw_reg_val).desired_width(110.0));
                if ui.button("Read").clicked() {
                    if let Some(s1) = &self.s1 {
                        let addr = parse_u64_hex_or_dec(&self.raw_reg_addr);
                        match s1.read_register_raw(addr, self.raw_reg_len, 0) {
                            Ok(rd) => {
                                self.raw_reg_result =
                                    format!("OK ({}B): {}", rd.data.len(), format_hex(&rd.data));
                            }
                            Err(e) => self.raw_reg_result = format!("Err: {e}"),
                        }
                    }
                }
                if ui.button("Write").clicked() {
                    if let Some(s1) = &self.s1 {
                        let addr = parse_u64_hex_or_dec(&self.raw_reg_addr);
                        let val = parse_u64_hex_or_dec(&self.raw_reg_val);
                        let len = (self.raw_reg_len as usize).clamp(1, 8);
                        match s1.write_register_raw(addr, &val.to_le_bytes()[..len], 0) {
                            Ok(()) => self.raw_reg_result = "Write OK.".into(),
                            Err(e) => self.raw_reg_result = format!("Err: {e}"),
                        }
                    }
                }
            });
            if !self.raw_reg_result.is_empty() {
                ui.monospace(&self.raw_reg_result);
            }

            ui.separator();
            ui.strong("Raw SKKJ Command Probe");
            ui.horizontal(|ui| {
                ui.label("Opcode:");
                ui.add(egui::TextEdit::singleline(&mut self.raw_opcode).desired_width(100.0));
            });
            ui.label("FlatBuffers Hex (empty = empty table):");
            ui.text_edit_singleline(&mut self.raw_payload_hex);
            if ui.button("Send SKKJ Request").clicked() {
                if let Some(s1) = &self.s1 {
                    let op = parse_u64_hex_or_dec(&self.raw_opcode) as u32;
                    let mut payload = parse_hex(&self.raw_payload_hex);
                    if payload.is_empty() {
                        payload = protocol::build_empty_fb();
                    }
                    match s1.send_command(op, payload, Duration::from_secs(2)) {
                        Ok(resp) => {
                            self.raw_cmd_result = format!(
                                "Resp op=0x{:06X} status={} ({}B)\n{}",
                                resp.opcode,
                                resp.status_code,
                                resp.payload.len(),
                                format_hex(&resp.payload)
                            );
                        }
                        Err(e) => self.raw_cmd_result = format!("Err: {e}"),
                    }
                }
            }
            if !self.raw_cmd_result.is_empty() {
                ui.monospace(&self.raw_cmd_result);
            }
        });
    }

    fn ui_wire_inspector(&mut self, ui: &mut egui::Ui) {
        let Some(s1) = &self.s1 else {
            ui.label("Not connected.");
            return;
        };
        let wlog = s1.wire_log();
        ui.columns(2, |cols| {
            egui::ScrollArea::vertical()
                .id_salt("wire_list")
                .show(&mut cols[0], |ui| {
                    for (i, e) in wlog.iter().enumerate().rev() {
                        let color = match e.direction {
                            "TX" => egui::Color32::from_rgb(100, 200, 255),
                            "RX" => egui::Color32::from_rgb(90, 235, 140),
                            _ => egui::Color32::from_rgb(255, 200, 90),
                        };
                        let text = egui::RichText::new(format!(
                            "[{}] 0x{:06X} {}",
                            e.direction, e.opcode, e.summary
                        ))
                        .monospace()
                        .color(color);
                        if ui
                            .selectable_label(self.selected_wire_idx == Some(i), text)
                            .clicked()
                        {
                            self.selected_wire_idx = Some(i);
                        }
                    }
                });
            egui::ScrollArea::vertical()
                .id_salt("wire_hex")
                .show(&mut cols[1], |ui| {
                    if let Some(idx) = self.selected_wire_idx {
                        if let Some(e) = wlog.get(idx) {
                            ui.strong(format!("{} | {}", e.direction, e.summary));
                            ui.separator();
                            ui.monospace(format_hex(&e.hex_preview));
                        }
                    } else {
                        ui.label("Click a packet to inspect raw hex bytes.");
                    }
                });
        });
    }
}

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1520.0, 920.0])
            .with_title("Bambu Lab S1 — Pure-Rust Raw Stream & Control (egui)"),
        ..Default::default()
    };
    eframe::run_native(
        "Bambu Lab S1 Tester",
        options,
        Box::new(|_cc| Ok(Box::new(S1GuiApp::new()))),
    )
}
