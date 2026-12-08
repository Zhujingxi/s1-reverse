//! High-level Rust SDK wrapping Bambu Lab S1 control, register map, file transfer, IMU, and raw streaming.

use crate::flatbuf;
use crate::lock;
use crate::protocol::{
    self, opcode, ControlPacket, FileInfo, ImuSample, MsgType, RegisterData, StreamFrame,
    TypedScannerEvent, VersionComponent,
};
use crate::regmap::{parse_camera_xml, RegValueType, RegisterEntry};
use crate::usb::{Channel, UsbTransport, BAMBU_S1_PID, BAMBU_S1_VID};

use anyhow::{anyhow, bail, ensure, Result};
use std::collections::{HashMap, VecDeque};
use std::fs::File;
use std::io::Write;
use std::sync::{
    atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
    mpsc, Arc, Condvar, Mutex, PoisonError,
};
use std::time::{Duration, Instant};

/// Stream reassembly buffer cap. Larger than two of the biggest packets (raw color, ~9.4 MB).
const STREAM_BUFFER_CAP: usize = 32 * 1024 * 1024;
/// IMU ring capacity: about 20 s at the measured ~185 samples/s.
pub const IMU_CAPACITY: usize = 4096;

// ============================================================================
// Typed Hardware Enums (verified directly from Bambu Lab S1 camera2.xml)
// ============================================================================

/// `TriggerEN` values.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TriggerMode {
    /// Stop triggering. The stream drains within about two frames.
    Disable = 0,
    /// Free-running capture. "Streaming" in this SDK means `Continue`.
    Continue = 1,
    /// Timed out on firmware 01.01.00.00.
    PreEnable = 2,
    /// Rejected with status 1 on firmware 01.01.00.00.
    OneFrame = 3,
}

/// `ImageMode` values: the stream encoding.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ImageMode {
    /// Raw stereo Gray8 (`0x0507`) and raw color (`0x0500`).
    RawImage = 0,
    /// JPEG stereo (`0x050A`) and JPEG color (`0x0502`).
    Jpeg = 6,
    /// JPEG stereo only. No color packets.
    JpegGray = 7,
}

/// `WorkMode` values. Both produced the same stream layout in every tested image mode.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WorkMode {
    Scan = 0,
    Photogrammetry = 1,
}

/// `LaserGroupType` values. Accepted, but the group commit fails on firmware 01.01.00.00.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LaserGroupType {
    Common = 0,
    Indicate = 1,
}

/// `LaserGroupMode` values. Accepted, but the group commit fails on firmware 01.01.00.00.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LaserGroupMode {
    Blue1Single = 0,
    Blue4Single = 1,
    Vcsel2RedCross = 2,
    ParallelBlue = 3,
    FastCalibration = 4,
    HoleMode = 5,
    FarBlueCross = 6,
    NearBlueCalibration = 7,
}

impl LaserGroupMode {
    pub const ALL: &'static [(LaserGroupMode, &'static str)] = &[
        (LaserGroupMode::Blue1Single, "1 Blue Single + Blue LED"),
        (LaserGroupMode::Blue4Single, "4 Blue Single + Blue LED"),
        (
            LaserGroupMode::Vcsel2RedCross,
            "VCSEL 2 Red Cross + Red LED (NIR)",
        ),
        (
            LaserGroupMode::ParallelBlue,
            "Parallel Blue Laser + Blue LED",
        ),
        (LaserGroupMode::FastCalibration, "Fast Calibration"),
        (LaserGroupMode::HoleMode, "Hole Mode"),
        (LaserGroupMode::FarBlueCross, "Far Blue Cross + Blue LED"),
        (LaserGroupMode::NearBlueCalibration, "Near Blue Calibration"),
    ];
}

/// `LedColor` values for the status indicator.
#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IndicatorLedColor {
    Test = 14,
    Red = 16,
    Green = 17,
    Blue = 18,
}

/// Individual laser pulse-width registers. Prefer [`LaserMode`], which pairs a pulse with its mask.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LaserChannel {
    BlueParallel,
    BlueCross,
    BlueSingle,
    BlueGeneral,
    Infrared,
    Vcsel,
}

impl LaserChannel {
    pub const ALL: [Self; 6] = [
        Self::BlueParallel,
        Self::BlueCross,
        Self::BlueSingle,
        Self::BlueGeneral,
        Self::Infrared,
        Self::Vcsel,
    ];

    pub fn param_name(&self) -> &'static str {
        match self {
            LaserChannel::BlueParallel => "BlueParallelLaserExposureUS",
            LaserChannel::BlueCross => "BlueCrossLaserExposureUS",
            LaserChannel::BlueSingle => "BlueSingleLaserExposureUS",
            LaserChannel::BlueGeneral => "BlueLaserExposureUS",
            LaserChannel::Infrared => "InfraredLaserExposureUS",
            LaserChannel::Vcsel => "VcselLaserExposureUS",
        }
    }
}

/// Fill lights. White and blue share `LEDChannelEN` bit `0x08`; the pulse register selects one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LedChannel {
    White,
    Infrared,
    Blue,
}

impl LedChannel {
    pub const ALL: [Self; 3] = [Self::White, Self::Infrared, Self::Blue];

    /// `LEDChannelEN` bit measured for this light.
    pub fn mask(self) -> u16 {
        match self {
            Self::White | Self::Blue => 0x0008,
            Self::Infrared => 0x0002,
        }
    }

    pub fn param_name(&self) -> &'static str {
        match self {
            LedChannel::White => "WhiteLEDExposureUS",
            LedChannel::Infrared => "InfraredLEDExposureUS",
            LedChannel::Blue => "BlueLEDExposureUS",
        }
    }
}

/// Projector modes measured on S1 firmware 01.01.00.00.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LaserMode {
    BlueParallel,
    BlueCross,
    BlueSingle,
    NirSpeckle,
}

impl LaserMode {
    pub const ALL: [Self; 4] = [
        Self::BlueParallel,
        Self::BlueCross,
        Self::BlueSingle,
        Self::NirSpeckle,
    ];

    /// Pulse register and `LaserEnableFlag` mask for this mode.
    pub fn registers(self) -> (LaserChannel, u16) {
        match self {
            Self::BlueParallel => (LaserChannel::BlueParallel, 0x0004),
            Self::BlueCross => (LaserChannel::BlueCross, 0x0003),
            Self::BlueSingle => (LaserChannel::BlueSingle, 0x0020),
            Self::NirSpeckle => (LaserChannel::Vcsel, 0x0008),
        }
    }
}

/// Bitmask for `LaserEnableFlag` (allows multi-bank and simultaneous projector combinations).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct LaserMask(pub u16);

impl LaserMask {
    pub const NONE: Self = Self(0x0000);
    /// Blue cross laser bank A (individual half-cross).
    pub const CROSS_BANK_A: Self = Self(0x0001);
    /// Blue cross laser bank B (individual half-cross).
    pub const CROSS_BANK_B: Self = Self(0x0002);
    /// Blue cross laser (both banks A + B).
    pub const CROSS_BOTH: Self = Self(0x0003);
    /// Blue parallel laser lines.
    pub const BLUE_PARALLEL: Self = Self(0x0004);
    /// NIR / VCSEL speckle projector.
    pub const NIR_VCSEL: Self = Self(0x0008);
    /// Blue single deep-hole laser line.
    pub const BLUE_SINGLE: Self = Self(0x0020);
    /// Secondary cross-like optical bank observed at bit `0x0200`.
    pub const AUX_BANK: Self = Self(0x0200);

    pub const fn bits(self) -> u16 {
        self.0
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    pub const fn without(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }
}

/// Bitmask for `LEDChannelEN` fill lights.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct LedMask(pub u16);

impl LedMask {
    pub const NONE: Self = Self(0x0000);
    /// Infrared fill LEDs (`0x0002`).
    pub const INFRARED: Self = Self(0x0002);
    /// White / Blue fill LEDs (`0x0008`; pulse widths select white vs blue).
    pub const WHITE_OR_BLUE: Self = Self(0x0008);

    pub const fn bits(self) -> u16 {
        self.0
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

/// Full illumination state: raw laser/LED bitmasks plus every per-channel pulse width (µs).
///
/// Unlike [`BambuS1::set_laser_mode`] / [`BambuS1::set_led_illumination`] (which select a single
/// verified emitter), [`BambuS1::set_illumination`] lets advanced callers combine individual
/// cross banks, simultaneous laser + fill emitters, or custom per-channel pulses live.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct IlluminationConfig {
    pub laser_mask: LaserMask,
    pub blue_parallel_us: u16,
    pub blue_cross_us: u16,
    pub blue_single_us: u16,
    pub blue_general_us: u16,
    pub infrared_laser_us: u16,
    pub vcsel_us: u16,
    pub led_mask: LedMask,
    pub white_led_us: u16,
    pub infrared_led_us: u16,
    pub blue_led_us: u16,
}

/// Per-channel blue laser exposure scaling registers (`Blue*ExpoScalex1000`, nominal 1000 = 1.0×)
/// verified from `camera2.xml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BlueExpoScale {
    pub single: u16,
    pub parallel: u16,
    pub cross_1: u16,
    pub cross_2: u16,
}

impl Default for BlueExpoScale {
    fn default() -> Self {
        Self {
            single: 1000,
            parallel: 1000,
            cross_1: 1000,
            cross_2: 1000,
        }
    }
}

/// FPGA hardware multi-exposure / interleaved exposure group registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct InterleavedExposureConfig {
    pub enabled: bool,
    pub gray_group_num: u16,
    pub color_group_num: u16,
}

impl Default for InterleavedExposureConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            gray_group_num: 1,
            color_group_num: 1,
        }
    }
}

/// Typed register value returned by [`BambuS1::read_all_registers`].
#[derive(Debug, Clone, PartialEq)]
pub enum RegisterValue {
    Int(i64),
    Float(f32),
    Str(String),
}

/// Synchronized multi-sensor snapshot: matched stereo pair, optional matched RGB frame,
/// and all buffered IMU samples collected up to capture completion.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameBundle {
    pub left: CameraBuffer,
    pub right: CameraBuffer,
    /// Color RGB frame matched by `frame_id` and `timestamp`, when color streaming is enabled.
    pub color: Option<CameraBuffer>,
    /// All IMU samples drained from the ring buffer up to this capture.
    pub imu: Vec<ImuSample>,
}

/// Real-time frame event pushed to [`FrameReceiver`] subscribers without polling.
#[derive(Debug, Clone, PartialEq)]
pub enum StreamFrameEvent {
    StereoPair {
        left: CameraBuffer,
        right: CameraBuffer,
        imu: Vec<ImuSample>,
    },
    Color(CameraBuffer),
}

/// Bounded push subscriber returned by [`BambuS1::subscribe_frames`].
///
/// Every decoded stereo pair or color frame is pushed here from the USB stream thread without
/// blocking USB reception. If the consumer falls behind `capacity`, new frames are dropped and
/// counted by [`dropped`](Self::dropped).
pub struct FrameReceiver {
    rx: mpsc::Receiver<StreamFrameEvent>,
    dropped: Arc<AtomicU64>,
}

impl FrameReceiver {
    pub fn recv(&self) -> Result<StreamFrameEvent> {
        self.rx
            .recv()
            .map_err(|_| anyhow!("Frame stream closed (scanner disconnected)"))
    }

    pub fn recv_timeout(&self, timeout: Duration) -> Result<StreamFrameEvent> {
        self.rx
            .recv_timeout(timeout)
            .map_err(|err| anyhow!("Waiting for subscribed frame failed: {err}"))
    }

    pub fn try_recv(&self) -> Option<StreamFrameEvent> {
        self.rx.try_recv().ok()
    }

    /// Number of frames dropped because this subscriber's bounded queue was full.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

struct FrameSubscriber {
    tx: mpsc::SyncSender<StreamFrameEvent>,
    dropped: Arc<AtomicU64>,
}

/// Complete scan configuration. The default is dark raw scan at 20 FPS.
///
/// [`BambuS1::set_scan_preset`] applies it and keeps streaming if it was streaming;
/// [`BambuS1::scan_preset`] reads the current configuration back.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ScanPreset {
    pub work_mode: WorkMode,
    pub image_mode: ImageMode,
    /// Requested trigger rate. Firmware 01.01.00.00 clamps it to 17–25.
    pub fps: u16,
    /// Projector and pulse width in µs. `None` turns every projector off.
    pub laser: Option<(LaserMode, u16)>,
    /// Fill light and pulse width in µs. `None` turns every fill light off.
    pub led: Option<(LedChannel, u16)>,
}

impl Default for ScanPreset {
    fn default() -> Self {
        Self {
            work_mode: WorkMode::Scan,
            image_mode: ImageMode::RawImage,
            fps: 20,
            laser: None,
            led: None,
        }
    }
}

/// Camera selector for exposure, gain, gamma and black level.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Camera {
    Stereo,
    Color,
}

/// Fields to change. An empty setting leaves the camera configuration alone.
/// Values are clamped to the register ranges; non-finite gain or gamma is rejected.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CameraSettings {
    pub exposure_us: Option<u32>,
    pub gain: Option<f32>,
    pub gamma: Option<f32>,
    pub black_level: Option<u16>,
}

/// Color camera image processing registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ColorTuning {
    pub contrast: u8,
    pub brightness: u8,
    pub saturation: u8,
    pub hue: u8,
}

/// Device frame rates plus the latest IMU sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Telemetry {
    pub camera_fps: HardwareFps,
    pub imu: Option<ImuSample>,
}

/// The complete SKKJ event envelope, with the originating USB interface.
#[derive(Debug, Clone)]
pub struct ScannerEvent {
    pub channel: Channel,
    pub packet: ControlPacket,
}

/// Frame rates the device reports for each sensor.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct HardwareFps {
    pub gray_left: u32,
    pub gray_right: u32,
    pub color: u32,
}

/// The latest decoded image of one camera slot.
///
/// Stereo eyes are Gray8 (`channels == 1`); color is RGB24 (`channels == 3`) in both raw and
/// JPEG modes, because the SDK swaps the BGR24 wire order of raw color.
/// Stereo and color packets of the same trigger share `frame_id` and `timestamp`, so use those
/// to pair a color frame with a stereo pair.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CameraBuffer {
    pub width: u16,
    pub height: u16,
    pub channels: u8,
    pub frame_id: u64,
    /// Header field at `0x50`. It is not a monotonic clock for raw color; use `timestamp`.
    pub header_timestamp: u64,
    /// Shared capture clock from the packet trailer, in nanoseconds.
    pub timestamp: u64,
    pub proto_id: u16,
    pub camera_flags: u8,
    /// Increments each time the SDK stores a new frame in this slot.
    pub version: u64,
    pub pixels: Vec<u8>,
}

/// One logged control packet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WireLogEntry {
    pub direction: &'static str,
    pub opcode: u32,
    pub msg_id: u32,
    pub status: u32,
    pub byte_len: usize,
    pub summary: String,
    pub hex_preview: Vec<u8>,
}

/// Counters for the camera stream since connecting.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StreamStats {
    /// Counts well-framed camera packets, including packets with undecodable images.
    pub total_frames: u64,
    pub stereo_frames: u64,
    pub color_frames: u64,
    pub total_bytes: u64,
    pub fps: f64,
    pub mb_per_sec: f64,
    pub last_proto_id: u16,
    pub last_serial: String,
    pub imu_total_samples: u64,
    /// IMU samples discarded because [`BambuS1::drain_imu`] was not called often enough.
    pub imu_dropped_samples: u64,
    pub latest_imu: ImuSample,
}

struct SharedState {
    imu: Mutex<VecDeque<ImuSample>>,
    subscribers: Mutex<Vec<FrameSubscriber>>,
    pending: Mutex<HashMap<(u32, u32), mpsc::Sender<ControlPacket>>>,
    ctrl_buf: Mutex<Vec<u8>>,
    evt_buf: Mutex<Vec<u8>>,
    stream_buf: Mutex<Vec<u8>>,
    cams: Mutex<[CameraBuffer; 3]>, // 0=Stereo Left IR, 1=Stereo Right IR, 2=Color RGB
    frame_ready: Condvar,
    stats: Mutex<(StreamStats, Instant, u64, u64)>,
    wire_log: Mutex<VecDeque<WireLogEntry>>,
    events: Mutex<VecDeque<ScannerEvent>>,
    text_log: Mutex<VecDeque<String>>,
    dump_file: Mutex<Option<File>>,
    dumping_raw: AtomicBool,
    dump_bytes: AtomicU64,
}

impl SharedState {
    fn new() -> Self {
        Self {
            imu: Mutex::new(VecDeque::with_capacity(IMU_CAPACITY)),
            subscribers: Mutex::new(Vec::new()),
            pending: Mutex::new(HashMap::new()),
            ctrl_buf: Mutex::new(Vec::with_capacity(65536)),
            evt_buf: Mutex::new(Vec::with_capacity(65536)),
            stream_buf: Mutex::new(Vec::with_capacity(16 * 1024 * 1024)),
            cams: Mutex::new([
                CameraBuffer::default(),
                CameraBuffer::default(),
                CameraBuffer::default(),
            ]),
            frame_ready: Condvar::new(),
            stats: Mutex::new((StreamStats::default(), Instant::now(), 0, 0)),
            wire_log: Mutex::new(VecDeque::with_capacity(300)),
            events: Mutex::new(VecDeque::with_capacity(128)),
            text_log: Mutex::new(VecDeque::with_capacity(300)),
            dump_file: Mutex::new(None),
            dumping_raw: AtomicBool::new(false),
            dump_bytes: AtomicU64::new(0),
        }
    }

    fn log_text(&self, msg: String) {
        let mut g = lock(&self.text_log);
        g.push_back(msg);
        if g.len() > 300 {
            g.pop_front();
        }
    }

    fn log_wire(&self, entry: WireLogEntry) {
        let mut g = lock(&self.wire_log);
        g.push_back(entry);
        if g.len() > 300 {
            g.pop_front();
        }
    }

    fn on_raw_data(&self, ch: Channel, data: &[u8]) {
        match ch {
            Channel::Control => {
                let mut buf = lock(&self.ctrl_buf);
                buf.extend_from_slice(data);
                loop {
                    let (consumed, pkt) = protocol::try_parse_control_packet(&buf);
                    if consumed > 0 {
                        buf.drain(..consumed);
                    }
                    let Some(pkt) = pkt else { break };
                    self.handle_control_packet(ch, pkt);
                }
            }
            Channel::Event => {
                let mut buf = lock(&self.evt_buf);
                buf.extend_from_slice(data);
                loop {
                    let (consumed, pkt) = protocol::try_parse_control_packet(&buf);
                    if consumed > 0 {
                        buf.drain(..consumed);
                    }
                    let Some(pkt) = pkt else { break };
                    self.handle_control_packet(ch, pkt);
                }
            }
            Channel::Stream => {
                if self.dumping_raw.load(Ordering::Relaxed) {
                    if let Some(f) = lock(&self.dump_file).as_mut() {
                        if f.write_all(data).is_ok() {
                            self.dump_bytes
                                .fetch_add(data.len() as u64, Ordering::Relaxed);
                        }
                    }
                }
                {
                    let mut st = lock(&self.stats);
                    st.0.total_bytes += data.len() as u64;
                    st.3 += data.len() as u64;
                }
                let mut buf = lock(&self.stream_buf);
                buf.extend_from_slice(data);
                if buf.len() > STREAM_BUFFER_CAP {
                    // Unparseable backlog: keep the newest half and resynchronize on it.
                    let drop_n = buf.len() - STREAM_BUFFER_CAP / 2;
                    buf.drain(..drop_n);
                }
                loop {
                    let (consumed, frame) = protocol::try_parse_stream_packet(&buf);
                    if consumed > 0 {
                        buf.drain(..consumed);
                    }
                    let Some(frame) = frame else { break };
                    self.handle_stream_frame(frame);
                }
            }
        }
    }

    fn handle_control_packet(&self, channel: Channel, pkt: ControlPacket) {
        let response = if channel == Channel::Control && pkt.msg_type == MsgType::Response {
            lock(&self.pending).remove(&(pkt.msg_id, pkt.opcode))
        } else {
            None
        };
        let dir = if response.is_some() { "RX" } else { "EVT" };
        self.log_wire(WireLogEntry {
            direction: dir,
            opcode: pkt.opcode,
            msg_id: pkt.msg_id,
            status: pkt.status_code,
            byte_len: pkt.payload.len(),
            summary: format!(
                "{} id={} status={} ({} B)",
                protocol::opcode_name(pkt.opcode),
                pkt.msg_id,
                pkt.status_code,
                pkt.payload.len()
            ),
            hex_preview: pkt.payload.iter().take(96).copied().collect(),
        });

        if let Some(response) = response {
            let _ = response.send(pkt);
        } else {
            let mut events = lock(&self.events);
            if events.len() == 128 {
                events.pop_front();
            }
            events.push_back(ScannerEvent {
                channel,
                packet: pkt,
            });
        }
    }

    fn handle_stream_frame(&self, frame: StreamFrame) {
        {
            let mut st = lock(&self.stats);
            st.0.total_frames += 1;
            if frame.is_color_camera {
                st.0.color_frames += 1;
            } else {
                st.0.stereo_frames += 1;
            }
            st.0.last_proto_id = frame.proto_id;
            if !frame.serial.is_empty() {
                st.0.last_serial = frame.serial.clone();
            }
            if let Some(&last_imu) = frame.imu_samples.last() {
                st.0.imu_total_samples += frame.imu_samples.len() as u64;
                st.0.latest_imu = last_imu;
                let mut imu = lock(&self.imu);
                imu.extend(&frame.imu_samples);
                let excess = imu.len().saturating_sub(IMU_CAPACITY);
                imu.drain(..excess);
                st.0.imu_dropped_samples += excess as u64;
            }
            st.2 += 1;
            let dt = st.1.elapsed().as_secs_f64();
            if dt >= 0.5 {
                st.0.fps = (st.2 as f64) / dt;
                st.0.mb_per_sec = ((st.3 as f64) / (1024.0 * 1024.0)) / dt;
                st.2 = 0;
                st.3 = 0;
                st.1 = Instant::now();
            }
        }
        if frame.image_primary.is_empty() {
            return;
        }

        let mut cams = lock(&self.cams);
        let fanout_event = if !frame.image_secondary.is_empty() {
            // Stereo Left (slot 0) + Stereo Right (slot 1)
            for (slot, pixels, ch) in [
                (0usize, frame.image_primary, frame.primary_channels),
                (1usize, frame.image_secondary, frame.secondary_channels),
            ] {
                let c = &mut cams[slot];
                c.width = frame.width;
                c.height = frame.height;
                c.channels = ch;
                c.frame_id = frame.frame_id;
                c.header_timestamp = frame.header_timestamp;
                c.timestamp = frame.timestamp;
                c.proto_id = frame.proto_id;
                c.camera_flags = frame.camera_flags;
                c.pixels = pixels;
                c.version += 1;
            }
            let has_subs = !lock(&self.subscribers).is_empty();
            has_subs.then(|| StreamFrameEvent::StereoPair {
                left: cams[0].clone(),
                right: cams[1].clone(),
                imu: frame.imu_samples,
            })
        } else {
            let slot = if frame.is_color_camera { 2 } else { 0 };
            let c = &mut cams[slot];
            c.width = frame.width;
            c.height = frame.height;
            c.channels = frame.primary_channels;
            c.frame_id = frame.frame_id;
            c.header_timestamp = frame.header_timestamp;
            c.timestamp = frame.timestamp;
            c.proto_id = frame.proto_id;
            c.camera_flags = frame.camera_flags;
            c.pixels = frame.image_primary;
            c.version += 1;
            let has_subs = !lock(&self.subscribers).is_empty();
            if has_subs && frame.is_color_camera {
                Some(StreamFrameEvent::Color(cams[2].clone()))
            } else {
                None
            }
        };
        drop(cams);
        self.frame_ready.notify_all();

        if let Some(event) = fanout_event {
            let mut subs = lock(&self.subscribers);
            subs.retain(|sub| match sub.tx.try_send(event.clone()) {
                Ok(()) => true,
                Err(mpsc::TrySendError::Full(_)) => {
                    sub.dropped.fetch_add(1, Ordering::Relaxed);
                    true
                }
                Err(mpsc::TrySendError::Disconnected(_)) => false,
            });
        }
    }
}

/// High-level Rust SDK handle to a live Bambu Lab S1 3D Scanner.
///
/// All methods take `&self` and are safe to call from several threads. Dropping the handle
/// stops triggering and clears both illumination masks (best effort), then joins the USB
/// reader threads. Call [`safe_idle`](Self::safe_idle) first if you need a verified result.
pub struct BambuS1 {
    transport: UsbTransport,
    state: Arc<SharedState>,
    next_msg_id: AtomicU32,
    pub camera_xml_raw: String,
    pub registers: Vec<RegisterEntry>,
    reg_by_name: HashMap<String, usize>,
    capture_lock: Mutex<()>,
}

impl BambuS1 {
    /// Connects to the Bambu Lab S1 over USB 3.0 (`39ed:0004`) and automatically syncs `camera2.xml`.
    pub fn connect_usb() -> Result<Self> {
        let mut s1 = Self::open_usb_vid_pid(BAMBU_S1_VID, BAMBU_S1_PID)?;
        s1.load_camera_xml()?;
        Ok(s1)
    }

    pub fn open_usb() -> Result<Self> {
        Self::open_usb_vid_pid(BAMBU_S1_VID, BAMBU_S1_PID)
    }

    pub fn open_usb_vid_pid(vid: u16, pid: u16) -> Result<Self> {
        let state = Arc::new(SharedState::new());
        let st_data = state.clone();
        let st_log = state.clone();
        let transport = UsbTransport::open(
            vid,
            pid,
            move |ch, bytes| st_data.on_raw_data(ch, bytes),
            move |msg| st_log.log_text(msg),
        )?;
        Ok(Self {
            transport,
            state,
            next_msg_id: AtomicU32::new(1),
            camera_xml_raw: String::new(),
            registers: Vec::new(),
            reg_by_name: HashMap::new(),
            capture_lock: Mutex::new(()),
        })
    }

    pub fn description(&self) -> &str {
        &self.transport.description
    }

    pub fn serial(&self) -> &str {
        &self.transport.serial
    }

    // ---- Control RPC ----

    pub fn send_command(
        &self,
        op: u32,
        fb_payload: Vec<u8>,
        timeout: Duration,
    ) -> Result<ControlPacket> {
        let id = self.next_msg_id.fetch_add(1, Ordering::Relaxed);
        let key = (id, op);
        let req = ControlPacket::request(id, op, fb_payload);
        let raw = req.encode();

        let (tx, rx) = mpsc::channel();
        lock(&self.state.pending).insert(key, tx);

        self.state.log_wire(WireLogEntry {
            direction: "TX",
            opcode: op,
            msg_id: id,
            status: 0,
            byte_len: raw.len(),
            summary: format!("{} id={} ({} B)", protocol::opcode_name(op), id, raw.len()),
            hex_preview: raw.iter().take(96).copied().collect(),
        });

        if let Err(e) = self.transport.send(Channel::Control, &raw) {
            lock(&self.state.pending).remove(&key);
            return Err(e);
        }

        match rx.recv_timeout(timeout) {
            Ok(resp) => Ok(resp),
            Err(_) => {
                lock(&self.state.pending).remove(&key);
                let msg = format!(
                    "Timeout waiting for {} (id={id})",
                    protocol::opcode_name(op)
                );
                self.state.log_text(msg.clone());
                bail!("{msg}")
            }
        }
    }

    pub fn get_versions(&self) -> Result<Vec<VersionComponent>> {
        let resp = self.send_command(
            opcode::GET_VERSION,
            protocol::build_empty_fb(),
            Duration::from_secs(2),
        )?;
        if resp.status_code != 0 {
            bail!("GetVersion status={}", resp.status_code);
        }
        Ok(protocol::parse_version_resp(&resp.payload))
    }

    // ---- Low-Level Register & File Transfer ----

    pub fn read_register_raw(&self, addr: u64, len: u32, reg_type: u8) -> Result<RegisterData> {
        let resp = self.send_command(
            opcode::READ_REGISTER,
            protocol::build_read_register_req(reg_type, addr, len),
            Duration::from_secs(3),
        )?;
        if resp.status_code != 0 {
            bail!("ReadRegister(0x{addr:x}) status={}", resp.status_code);
        }
        protocol::parse_register_data(&resp.payload)
            .ok_or_else(|| anyhow!("Failed to decode ReadRegisterResponse FlatBuffer"))
    }

    pub fn write_register_raw(&self, addr: u64, data: &[u8], reg_type: u8) -> Result<()> {
        let resp = self.send_command(
            opcode::WRITE_REGISTER,
            protocol::build_write_register_req(reg_type, addr, data),
            Duration::from_secs(3),
        )?;
        if resp.status_code != 0 {
            bail!("WriteRegister(0x{addr:x}) status={}", resp.status_code);
        }
        Ok(())
    }

    pub fn list_files(&self) -> Result<Vec<FileInfo>> {
        let resp = self.send_command(
            opcode::GET_FILE_LIST,
            protocol::build_empty_fb(),
            Duration::from_secs(3),
        )?;
        if resp.status_code != 0 {
            bail!("GetFileList status={}", resp.status_code);
        }
        protocol::parse_file_list_resp(&resp.payload)
            .ok_or_else(|| anyhow!("Failed to parse FileList response"))
    }

    pub fn get_file_info(&self, file_type: u16, file_name: &str) -> Result<FileInfo> {
        let resp = self.send_command(
            opcode::GET_FILE_INFO,
            protocol::build_get_file_info_req(file_type, file_name),
            Duration::from_secs(3),
        )?;
        if resp.status_code != 0 {
            bail!(
                "GetFileInfo({file_name}, type={file_type}) status={}",
                resp.status_code
            );
        }
        protocol::parse_file_info_resp(&resp.payload)
            .ok_or_else(|| anyhow!("Failed to parse FileInfo response"))
    }

    pub fn download_file(&self, file_name: &str, file_type: u16) -> Result<Vec<u8>> {
        let info = self.get_file_info(file_type, file_name)?;
        if info.file_size == 0 {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        const CHUNK: u64 = 32768;
        let mut offset = 0u64;
        while offset < info.file_size {
            let req_sz = CHUNK.min(info.file_size - offset);
            let resp = self.send_command(
                opcode::GET_FILE_CHUNK,
                protocol::build_get_file_chunk_req(file_type, file_name, offset, req_sz),
                Duration::from_secs(5),
            )?;
            if resp.status_code != 0 {
                bail!(
                    "GetFileChunk({file_name}@{offset}) status={}",
                    resp.status_code
                );
            }
            let chunk = protocol::parse_file_chunk_resp(&resp.payload)
                .ok_or_else(|| anyhow!("Failed to parse FileChunk at offset {offset}"))?;
            ensure!(
                !chunk.is_empty() && chunk.len() as u64 <= req_sz,
                "Invalid chunk length for {file_name} at {offset}"
            );
            offset += chunk.len() as u64;
            out.extend_from_slice(&chunk);
        }
        self.state.log_text(format!(
            "Downloaded {file_name} (type={file_type}, {} bytes)",
            out.len()
        ));
        Ok(out)
    }

    pub fn load_camera_xml(&mut self) -> Result<usize> {
        let mut raw = None;
        if let Ok(files) = self.list_files() {
            if let Some(f) = files.iter().find(|f| f.file_name == "camera2.xml") {
                if let Ok(d) = self.download_file(&f.file_name, f.file_type) {
                    raw = Some(d);
                }
            }
        }
        if raw.is_none() {
            raw = Some(self.download_file("camera2.xml", 14)?);
        }
        let raw = raw.expect("set above");
        self.camera_xml_raw = String::from_utf8_lossy(&raw).into_owned();
        self.registers = parse_camera_xml(&self.camera_xml_raw);
        self.reg_by_name.clear();
        for (i, r) in self.registers.iter().enumerate() {
            self.reg_by_name.insert(r.name.clone(), i);
        }
        self.state.log_text(format!(
            "Loaded camera2.xml: {} registers ready",
            self.registers.len()
        ));
        Ok(self.registers.len())
    }

    // ---- Dynamic Named Register Access ----

    pub fn find_register(&self, name: &str) -> Option<&RegisterEntry> {
        self.reg_by_name.get(name).map(|&i| &self.registers[i])
    }

    pub fn get_param_i64(&self, name: &str) -> Result<i64> {
        let reg = self
            .find_register(name)
            .ok_or_else(|| anyhow!("Register '{name}' not in camera2.xml"))?;
        let rd = self.read_register_raw(reg.reg_addr, reg.reg_len, 0)?;
        let mut buf = [0u8; 8];
        let n = rd.data.len().min(8);
        buf[..n].copy_from_slice(&rd.data[..n]);
        Ok(i64::from_le_bytes(buf))
    }

    pub fn set_param_i64(&self, name: &str, value: i64) -> Result<()> {
        let reg = self
            .find_register(name)
            .ok_or_else(|| anyhow!("Register '{name}' not in camera2.xml"))?;
        let len = (reg.reg_len as usize).clamp(1, 8);
        let bytes = value.to_le_bytes();
        self.write_register_raw(reg.reg_addr, &bytes[..len], 0)
    }

    pub fn get_param_f32(&self, name: &str) -> Result<f32> {
        let reg = self
            .find_register(name)
            .ok_or_else(|| anyhow!("Register '{name}' not in camera2.xml"))?;
        let rd = self.read_register_raw(reg.reg_addr, reg.reg_len.max(4), 0)?;
        flatbuf::read_f32(&rd.data, 0).ok_or_else(|| anyhow!("Short float read for '{name}'"))
    }

    pub fn set_param_f32(&self, name: &str, value: f32) -> Result<()> {
        let reg = self
            .find_register(name)
            .ok_or_else(|| anyhow!("Register '{name}' not in camera2.xml"))?;
        self.write_register_raw(reg.reg_addr, &value.to_le_bytes(), 0)
    }

    pub fn read_register_entry(&self, reg: &RegisterEntry) -> Result<(i64, f32, String)> {
        let rd = self.read_register_raw(reg.reg_addr, reg.reg_len, 0)?;
        match reg.value_type {
            RegValueType::Float => {
                let f = flatbuf::read_f32(&rd.data, 0).unwrap_or(0.0);
                Ok((f as i64, f, format!("{f:.3}")))
            }
            RegValueType::String => {
                let end = rd
                    .data
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(rd.data.len());
                let s = String::from_utf8_lossy(&rd.data[..end]).into_owned();
                Ok((0, 0.0, s))
            }
            _ => {
                let mut buf = [0u8; 8];
                let n = rd.data.len().min(8);
                buf[..n].copy_from_slice(&rd.data[..n]);
                let v = i64::from_le_bytes(buf);
                let s = if reg.is_hex {
                    format!("0x{v:X}")
                } else {
                    v.to_string()
                };
                Ok((v, v as f32, s))
            }
        }
    }

    // ---- Properly Wrapped High-Level Scanner Controls ----

    /// Write `TriggerEN` directly. Prefer [`start_streaming`](Self::start_streaming) and
    /// [`stop_streaming`](Self::stop_streaming).
    pub fn set_trigger_mode(&self, mode: TriggerMode) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.set_param_i64("TriggerEN", mode as i64)
    }

    /// Read `TriggerEN`.
    pub fn trigger_mode(&self) -> Result<TriggerMode> {
        match self.get_param_i64("TriggerEN")? {
            0 => Ok(TriggerMode::Disable),
            1 => Ok(TriggerMode::Continue),
            2 => Ok(TriggerMode::PreEnable),
            3 => Ok(TriggerMode::OneFrame),
            value => bail!("Unknown TriggerEN {value}"),
        }
    }

    /// True while the scanner is free-running (`TriggerEN == Continue`).
    pub fn is_streaming(&self) -> Result<bool> {
        Ok(self.trigger_mode()? == TriggerMode::Continue)
    }

    /// Start free-running capture (`TriggerEN = Continue`).
    pub fn start_streaming(&self) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.enable_streaming()
    }

    fn enable_streaming(&self) -> Result<()> {
        // Optional register: not every camera2.xml defines it.
        let _ = self.set_param_i64("StopSendStream", 0);
        self.set_param_i64("TriggerEN", TriggerMode::Continue as i64)
    }

    /// Stop triggering. Packets already in flight still arrive; see
    /// [`wait_stream_quiet`](Self::wait_stream_quiet).
    pub fn stop_streaming(&self) -> Result<()> {
        self.set_trigger_mode(TriggerMode::Disable)
    }

    /// Request a single frame. Firmware 01.01.00.00 rejects this with status 1; use
    /// [`capture_stereo_pair`](Self::capture_stereo_pair) instead.
    pub fn trigger_one_frame(&self) -> Result<()> {
        self.set_trigger_mode(TriggerMode::OneFrame)
    }

    /// Run `apply` with triggering paused, then resume if the scanner was streaming.
    /// On error the trigger stays off. Callers hold `capture_lock`.
    fn with_trigger_paused<T>(&self, apply: impl FnOnce() -> Result<T>) -> Result<T> {
        let streaming = self.get_param_i64("TriggerEN")? == TriggerMode::Continue as i64;
        if streaming {
            self.set_param_i64("TriggerEN", TriggerMode::Disable as i64)?;
        }
        let value = apply()?;
        if streaming {
            self.enable_streaming()?;
        }
        Ok(value)
    }

    /// Set the trigger rate. An active stream is paused for the write and resumed, because
    /// changing rate and image mode live stalled the stream on firmware 01.01.00.00.
    /// The firmware clamps the rate to 17–25 FPS; read it back with [`framerate`](Self::framerate).
    pub fn set_framerate(&self, fps: u16) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.with_trigger_paused(|| self.write_framerate(fps))
    }

    fn write_framerate(&self, fps: u16) -> Result<()> {
        self.set_param_i64("TriggerFrameRateSet", fps.clamp(1, 300).into())
    }

    /// Trigger rate as clamped by the firmware.
    pub fn framerate(&self) -> Result<u16> {
        Ok(u16::try_from(self.get_param_i64("TriggerFrameRateSet")?)?)
    }

    /// Set the stream encoding. An active stream is paused and resumed; see
    /// [`set_framerate`](Self::set_framerate).
    pub fn set_image_mode(&self, mode: ImageMode) -> Result<()> {
        self.set_image_mode_raw(mode as u16)
    }

    /// Write an arbitrary raw `ImageMode` register value (for exploring/using additional
    /// FPGA stream encodings). An active stream is paused and resumed automatically.
    pub fn set_image_mode_raw(&self, raw: u16) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.with_trigger_paused(|| self.set_param_i64("ImageMode", i64::from(raw)))
    }

    /// Read the raw `ImageMode` register value.
    pub fn image_mode_raw(&self) -> Result<u16> {
        Ok(u16::try_from(self.get_param_i64("ImageMode")?)?)
    }

    pub fn image_mode(&self) -> Result<ImageMode> {
        match self.image_mode_raw()? {
            0 => Ok(ImageMode::RawImage),
            6 => Ok(ImageMode::Jpeg),
            7 => Ok(ImageMode::JpegGray),
            mode => bail!("Unknown ImageMode {mode}"),
        }
    }

    /// Configure FPGA hardware interleaved / multi-exposure cycling
    /// (`EnableInterleavedExposure`, `GrayGroupNum`, `ColorGroupNum`).
    ///
    /// An active stream is paused and resumed so group counts reconfigure cleanly.
    pub fn set_interleaved_exposure(&self, cfg: InterleavedExposureConfig) -> Result<()> {
        ensure!(
            cfg.gray_group_num >= 1 && cfg.color_group_num >= 1,
            "GrayGroupNum and ColorGroupNum must be >= 1"
        );
        let _capture = lock(&self.capture_lock);
        self.with_trigger_paused(|| {
            self.set_param_i64("EnableInterleavedExposure", i64::from(cfg.enabled))?;
            self.set_param_i64("GrayGroupNum", i64::from(cfg.gray_group_num))?;
            self.set_param_i64("ColorGroupNum", i64::from(cfg.color_group_num))
        })
    }

    /// Read the FPGA interleaved / multi-exposure configuration.
    pub fn interleaved_exposure(&self) -> Result<InterleavedExposureConfig> {
        Ok(InterleavedExposureConfig {
            enabled: self.get_param_i64("EnableInterleavedExposure")? != 0,
            gray_group_num: u16::try_from(self.get_param_i64("GrayGroupNum")?)?,
            color_group_num: u16::try_from(self.get_param_i64("ColorGroupNum")?)?,
        })
    }

    /// Apply full multi-bank laser & LED illumination state live while streaming.
    ///
    /// Both masks are cleared before updating per-channel pulse widths and then written to
    /// the requested target masks, preventing unintended pulses during transitions.
    pub fn set_illumination(&self, cfg: IlluminationConfig) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.set_laser_enable_mask(0)?;
        self.set_led_enable_mask(0)?;
        self.set_laser_exposure_us(LaserChannel::BlueParallel, cfg.blue_parallel_us)?;
        self.set_laser_exposure_us(LaserChannel::BlueCross, cfg.blue_cross_us)?;
        self.set_laser_exposure_us(LaserChannel::BlueSingle, cfg.blue_single_us)?;
        self.set_laser_exposure_us(LaserChannel::BlueGeneral, cfg.blue_general_us)?;
        self.set_laser_exposure_us(LaserChannel::Infrared, cfg.infrared_laser_us)?;
        self.set_laser_exposure_us(LaserChannel::Vcsel, cfg.vcsel_us)?;
        self.set_led_exposure_us(LedChannel::White, cfg.white_led_us)?;
        self.set_led_exposure_us(LedChannel::Infrared, cfg.infrared_led_us)?;
        self.set_led_exposure_us(LedChannel::Blue, cfg.blue_led_us)?;
        if !cfg.laser_mask.is_empty() {
            self.set_laser_enable_mask(cfg.laser_mask.bits())?;
        }
        if !cfg.led_mask.is_empty() {
            self.set_led_enable_mask(cfg.led_mask.bits())?;
        }
        Ok(())
    }

    /// Read the complete illumination state (laser/LED masks and all nine pulse widths).
    pub fn illumination(&self) -> Result<IlluminationConfig> {
        Ok(IlluminationConfig {
            laser_mask: LaserMask(u16::try_from(self.get_param_i64("LaserEnableFlag")?)?),
            blue_parallel_us: self.pulse_us(LaserChannel::BlueParallel.param_name())?,
            blue_cross_us: self.pulse_us(LaserChannel::BlueCross.param_name())?,
            blue_single_us: self.pulse_us(LaserChannel::BlueSingle.param_name())?,
            blue_general_us: self.pulse_us(LaserChannel::BlueGeneral.param_name())?,
            infrared_laser_us: self.pulse_us(LaserChannel::Infrared.param_name())?,
            vcsel_us: self.pulse_us(LaserChannel::Vcsel.param_name())?,
            led_mask: LedMask(u16::try_from(self.get_param_i64("LEDChannelEN")?)?),
            white_led_us: self.pulse_us(LedChannel::White.param_name())?,
            infrared_led_us: self.pulse_us(LedChannel::Infrared.param_name())?,
            blue_led_us: self.pulse_us(LedChannel::Blue.param_name())?,
        })
    }

    /// Write all four `Blue*ExpoScalex1000` exposure scale registers.
    pub fn set_blue_expo_scale(&self, scale: BlueExpoScale) -> Result<()> {
        self.set_param_i64("BlueSingleLaserExpoScalex1000", i64::from(scale.single))?;
        self.set_param_i64("BlueParallelLaserExpoScalex1000", i64::from(scale.parallel))?;
        self.set_param_i64("BlueCrossLaser1ExpoScalex1000", i64::from(scale.cross_1))?;
        self.set_param_i64("BlueCrossLaser2ExpoScalex1000", i64::from(scale.cross_2))
    }

    /// Read all four `Blue*ExpoScalex1000` exposure scale registers.
    pub fn blue_expo_scale(&self) -> Result<BlueExpoScale> {
        Ok(BlueExpoScale {
            single: u16::try_from(self.get_param_i64("BlueSingleLaserExpoScalex1000")?)?,
            parallel: u16::try_from(self.get_param_i64("BlueParallelLaserExpoScalex1000")?)?,
            cross_1: u16::try_from(self.get_param_i64("BlueCrossLaser1ExpoScalex1000")?)?,
            cross_2: u16::try_from(self.get_param_i64("BlueCrossLaser2ExpoScalex1000")?)?,
        })
    }

    /// Set the work mode. Live changes kept the stream running in testing.
    pub fn set_work_mode(&self, mode: WorkMode) -> Result<()> {
        self.set_param_i64("WorkMode", mode as i64)
    }

    pub fn work_mode(&self) -> Result<WorkMode> {
        match self.get_param_i64("WorkMode")? {
            0 => Ok(WorkMode::Scan),
            1 => Ok(WorkMode::Photogrammetry),
            mode => bail!("Unknown WorkMode {mode}"),
        }
    }

    /// Stop triggering and verify that all projector and fill-light masks and pulse widths are zero.
    pub fn safe_idle(&self) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.disable_illumination()?;
        for name in Self::idle_registers() {
            ensure!(
                self.get_param_i64(name)? == 0,
                "Safe idle: {name} is nonzero"
            );
        }
        Ok(())
    }

    fn idle_registers() -> impl Iterator<Item = &'static str> {
        ["TriggerEN", "LaserEnableFlag", "LEDChannelEN"]
            .into_iter()
            .chain(LaserChannel::ALL.iter().map(LaserChannel::param_name))
            .chain(LedChannel::ALL.iter().map(LedChannel::param_name))
    }

    fn disable_illumination(&self) -> Result<()> {
        let mut errors = Vec::new();
        for name in Self::idle_registers() {
            if let Err(err) = self.set_param_i64(name, 0) {
                errors.push(format!("{name}: {err:#}"));
            }
        }
        ensure!(errors.is_empty(), "Safe idle: {}", errors.join(", "));
        Ok(())
    }

    /// Apply a complete preset, including illumination (`None` turns it off).
    ///
    /// Streaming state is preserved: if the scanner was streaming, triggering is paused for the
    /// writes (about 80 ms) and resumed. If a write fails, every light is turned off and
    /// triggering stays stopped.
    pub fn set_scan_preset(&self, preset: ScanPreset) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        let result = self.with_trigger_paused(|| {
            self.set_param_i64("WorkMode", preset.work_mode as i64)?;
            self.set_param_i64("ImageMode", preset.image_mode as i64)?;
            self.write_framerate(preset.fps)?;
            self.set_param_i64("EnableInterleavedExposure", 0)?;
            self.set_param_i64("GrayGroupNum", 1)?;
            self.set_param_i64("ColorGroupNum", 1)?;
            let (laser, laser_us) = preset.laser.unzip();
            self.configure_projector(laser, laser_us.unwrap_or(0))?;
            let (led, led_us) = preset.led.unzip();
            self.configure_fill_light(led, led_us.unwrap_or(0))
        });
        if let Err(error) = result {
            if let Err(cleanup) = self.disable_illumination() {
                bail!("{error:#}; {cleanup:#}");
            }
            return Err(error);
        }
        Ok(())
    }

    /// Read the current configuration back from the device. Fails if the masks hold a
    /// combination that no [`LaserMode`] or [`LedChannel`] produces.
    pub fn scan_preset(&self) -> Result<ScanPreset> {
        let laser = match self.get_param_i64("LaserEnableFlag")? {
            0 => None,
            mask => {
                let mode = LaserMode::ALL
                    .into_iter()
                    .find(|mode| i64::from(mode.registers().1) == mask)
                    .ok_or_else(|| anyhow!("LaserEnableFlag 0x{mask:x} is not a LaserMode"))?;
                Some((mode, self.pulse_us(mode.registers().0.param_name())?))
            }
        };
        let led = match self.get_param_i64("LEDChannelEN")? {
            0 => None,
            mask => {
                let mut lit = None;
                for channel in LedChannel::ALL {
                    if i64::from(channel.mask()) == mask {
                        let us = self.pulse_us(channel.param_name())?;
                        if us != 0 {
                            lit = Some((channel, us));
                            break;
                        }
                    }
                }
                Some(lit.ok_or_else(|| anyhow!("LEDChannelEN 0x{mask:x} has no lit channel"))?)
            }
        };
        Ok(ScanPreset {
            work_mode: self.work_mode()?,
            image_mode: self.image_mode()?,
            fps: self.framerate()?,
            laser,
            led,
        })
    }

    fn pulse_us(&self, name: &str) -> Result<u16> {
        Ok(u16::try_from(self.get_param_i64(name)?)?)
    }

    /// Select one verified projector, or `None` (or a zero pulse) to turn projectors off.
    ///
    /// Safe while streaming. On firmware 01.01.00.00 the writes return status 0 and no frames
    /// are dropped. Up to three frames already in flight still show the old pattern, then one
    /// frame is dark (the mask is cleared first so two projectors never fire together), so the
    /// new pattern is visible by the fifth frame after the call returns.
    pub fn set_laser_mode(&self, mode: Option<LaserMode>, exposure_us: u16) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.configure_projector(mode, exposure_us)
    }

    fn configure_projector(&self, mode: Option<LaserMode>, exposure_us: u16) -> Result<()> {
        // Clear the mask first so no other projector fires during the switch.
        self.set_laser_enable_mask(0)?;
        for channel in LaserChannel::ALL {
            self.set_laser_exposure_us(channel, 0)?;
        }
        if let Some(mode) = mode.filter(|_| exposure_us != 0) {
            let (channel, mask) = mode.registers();
            self.set_laser_exposure_us(channel, exposure_us)?;
            self.set_laser_enable_mask(mask)?;
        }
        Ok(())
    }

    /// Select one verified fill light, or `None` (or a zero pulse) to turn fill lights off.
    /// Safe while streaming, like [`set_laser_mode`](Self::set_laser_mode).
    pub fn set_led_illumination(
        &self,
        channel: Option<LedChannel>,
        exposure_us: u16,
    ) -> Result<()> {
        let _capture = lock(&self.capture_lock);
        self.configure_fill_light(channel, exposure_us)
    }

    fn configure_fill_light(&self, channel: Option<LedChannel>, exposure_us: u16) -> Result<()> {
        self.set_led_enable_mask(0)?;
        for channel in LedChannel::ALL {
            self.set_led_exposure_us(channel, 0)?;
        }
        if let Some(channel) = channel.filter(|_| exposure_us != 0) {
            self.set_led_exposure_us(channel, exposure_us)?;
            self.set_led_enable_mask(channel.mask())?;
        }
        Ok(())
    }

    /// Apply only the specified exposure, gain, gamma and black-level settings.
    pub fn set_camera_settings(&self, camera: Camera, settings: CameraSettings) -> Result<()> {
        let (exposure, gain, gamma, black, max_gain) = Self::camera_registers(camera);
        ensure!(
            settings.gain.is_none_or(f32::is_finite) && settings.gamma.is_none_or(f32::is_finite),
            "Camera gain and gamma must be finite"
        );
        if let Some(us) = settings.exposure_us {
            self.set_param_i64(exposure, i64::from(us.clamp(10, 15000)))?;
        }
        if let Some(value) = settings.gain {
            self.set_param_f32(gain, value.clamp(1.0, max_gain))?;
        }
        if let Some(value) = settings.gamma {
            self.set_param_f32(gamma, value.clamp(0.0, 100.0))?;
        }
        if let Some(value) = settings.black_level {
            self.set_param_i64(black, i64::from(value.min(256)))?;
        }
        Ok(())
    }

    /// Read exposure, gain, gamma and black level of one camera.
    pub fn camera_settings(&self, camera: Camera) -> Result<CameraSettings> {
        let (exposure, gain, gamma, black, _) = Self::camera_registers(camera);
        Ok(CameraSettings {
            exposure_us: Some(u32::try_from(self.get_param_i64(exposure)?)?),
            gain: Some(self.get_param_f32(gain)?),
            gamma: Some(self.get_param_f32(gamma)?),
            black_level: Some(u16::try_from(self.get_param_i64(black)?)?),
        })
    }

    fn camera_registers(
        camera: Camera,
    ) -> (&'static str, &'static str, &'static str, &'static str, f32) {
        match camera {
            Camera::Stereo => ("GrayExposureUS", "GrayGain", "GrayGamma", "GrayBLC", 246.0),
            Camera::Color => (
                "ColorExposureUS",
                "ColorGain",
                "ColorGamma",
                "ColorBLC",
                355.0,
            ),
        }
    }

    pub fn set_color_tuning(&self, tuning: ColorTuning) -> Result<()> {
        self.set_param_i64("ColorContrast", tuning.contrast.into())?;
        self.set_param_i64("ColorBrightness", tuning.brightness.into())?;
        self.set_param_i64("ColorSaturation", tuning.saturation.into())?;
        self.set_param_i64("ColorHue", tuning.hue.into())
    }

    pub fn color_tuning(&self) -> Result<ColorTuning> {
        Ok(ColorTuning {
            contrast: u8::try_from(self.get_param_i64("ColorContrast")?)?,
            brightness: u8::try_from(self.get_param_i64("ColorBrightness")?)?,
            saturation: u8::try_from(self.get_param_i64("ColorSaturation")?)?,
            hue: u8::try_from(self.get_param_i64("ColorHue")?)?,
        })
    }

    /// Set the distance indicator level (register 0x5000, range 0–7).
    pub fn set_distance_indicator(&self, level: u8) -> Result<()> {
        ensure!(level <= 7, "Distance indicator level must be 0–7");
        self.set_param_i64("LaserLumen", level.into())
    }

    /// Read the distance indicator level (`LaserLumen`, 0–7).
    pub fn distance_indicator(&self) -> Result<u8> {
        Ok(u8::try_from(self.get_param_i64("LaserLumen")?)?)
    }

    /// Configure a laser group and commit it with `GroupRegWrite`.
    ///
    /// Not supported by firmware 01.01.00.00: `LaserExposureDuration` and the commit return
    /// status 1, and the masks and pulses stay zero. Use [`set_laser_mode`](Self::set_laser_mode).
    pub fn set_laser_group(
        &self,
        group_type: LaserGroupType,
        mode: LaserGroupMode,
        exposure_us: u16,
    ) -> Result<()> {
        self.set_param_i64("LaserGroupType", group_type as i64)?;
        self.set_param_i64("LaserGroupMode", mode as i64)?;
        self.set_param_i64("LaserExposureDuration", exposure_us.min(5000) as i64)?;
        self.commit_group_registers()
    }

    /// Write `GroupRegWrite = 1`. Returns status 1 on firmware 01.01.00.00.
    pub fn commit_group_registers(&self) -> Result<()> {
        self.set_param_i64("GroupRegWrite", 1)
    }

    /// Raw `LaserEnableFlag`. Live writes are safe; see [`LaserMode::registers`] for known masks.
    pub fn set_laser_enable_mask(&self, mask: u16) -> Result<()> {
        self.set_param_i64("LaserEnableFlag", mask as i64)
    }

    /// Raw `LEDChannelEN`. Live writes are safe; see [`LedChannel::mask`].
    pub fn set_led_enable_mask(&self, mask: u16) -> Result<()> {
        self.set_param_i64("LEDChannelEN", mask as i64)
    }

    /// Laser pulse width in µs, capped at 10 000.
    pub fn set_laser_exposure_us(&self, ch: LaserChannel, us: u16) -> Result<()> {
        self.set_param_i64(ch.param_name(), us.min(10000) as i64)
    }

    /// Fill-light pulse width in µs, capped at 5 000.
    pub fn set_led_exposure_us(&self, ch: LedChannel, us: u16) -> Result<()> {
        self.set_param_i64(ch.param_name(), us.min(5000) as i64)
    }

    pub fn set_gray_exposure_us(&self, us: u32) -> Result<()> {
        self.set_camera_settings(
            Camera::Stereo,
            CameraSettings {
                exposure_us: Some(us),
                ..Default::default()
            },
        )
    }

    pub fn gray_exposure_us(&self) -> Result<u32> {
        Ok(u32::try_from(self.get_param_i64("GrayExposureUS")?)?)
    }

    /// Clamped to 1–246. Non-finite values are rejected.
    pub fn set_gray_gain(&self, gain: f32) -> Result<()> {
        self.set_camera_settings(
            Camera::Stereo,
            CameraSettings {
                gain: Some(gain),
                ..Default::default()
            },
        )
    }

    pub fn gray_gain(&self) -> Result<f32> {
        self.get_param_f32("GrayGain")
    }

    /// Clamped to 0–100. Non-finite values are rejected.
    pub fn set_gray_gamma(&self, gamma: f32) -> Result<()> {
        self.set_camera_settings(
            Camera::Stereo,
            CameraSettings {
                gamma: Some(gamma),
                ..Default::default()
            },
        )
    }

    pub fn gray_gamma(&self) -> Result<f32> {
        self.get_param_f32("GrayGamma")
    }

    pub fn set_color_exposure_us(&self, us: u32) -> Result<()> {
        self.set_camera_settings(
            Camera::Color,
            CameraSettings {
                exposure_us: Some(us),
                ..Default::default()
            },
        )
    }

    pub fn color_exposure_us(&self) -> Result<u32> {
        Ok(u32::try_from(self.get_param_i64("ColorExposureUS")?)?)
    }

    /// Clamped to 1–355. Non-finite values are rejected.
    pub fn set_color_gain(&self, gain: f32) -> Result<()> {
        self.set_camera_settings(
            Camera::Color,
            CameraSettings {
                gain: Some(gain),
                ..Default::default()
            },
        )
    }

    pub fn color_gain(&self) -> Result<f32> {
        self.get_param_f32("ColorGain")
    }

    /// Clamped to 0–100. Non-finite values are rejected.
    pub fn set_color_gamma(&self, gamma: f32) -> Result<()> {
        self.set_camera_settings(
            Camera::Color,
            CameraSettings {
                gamma: Some(gamma),
                ..Default::default()
            },
        )
    }

    pub fn color_gamma(&self) -> Result<f32> {
        self.get_param_f32("ColorGamma")
    }

    /// Write `ScanAlarmBeepEN`. Returns status 1 on firmware 01.01.00.00.
    pub fn set_alarm_beep(&self, on: bool) -> Result<()> {
        self.set_param_i64("ScanAlarmBeepEN", if on { 1 } else { 0 })
    }

    pub fn set_indicator_led(&self, color: IndicatorLedColor) -> Result<()> {
        self.set_param_i64("LedColor", color as i64)
    }

    /// Read the raw `LedColor` indicator register value.
    pub fn indicator_led_raw(&self) -> Result<u16> {
        Ok(u16::try_from(self.get_param_i64("LedColor")?)?)
    }

    /// Read every readable register defined in `camera2.xml` as a typed snapshot.
    pub fn read_all_registers(&self) -> Vec<(String, Result<RegisterValue>)> {
        self.registers
            .iter()
            .map(|entry| {
                let value = self.read_register_entry(entry).map(|(iv, fv, sv)| {
                    match entry.value_type {
                        RegValueType::Float => RegisterValue::Float(fv),
                        RegValueType::String => RegisterValue::Str(sv),
                        _ => RegisterValue::Int(iv),
                    }
                });
                (entry.name.clone(), value)
            })
            .collect()
    }

    pub fn is_camera_decrypted(&self) -> Result<u16> {
        Ok(u16::try_from(self.get_param_i64("IsCameraDecrypted")?)?)
    }

    /// Frame rates measured by the device.
    pub fn read_hardware_fps(&self) -> Result<HardwareFps> {
        let read = |name| -> Result<u32> { Ok(u32::try_from(self.get_param_i64(name)?)?) };
        Ok(HardwareFps {
            gray_left: read("GrayFrameRateLeft")?,
            gray_right: read("GrayFrameRateRight")?,
            color: read("ColorFrameRate")?,
        })
    }

    pub fn reset_camera(&self) -> Result<()> {
        self.set_param_i64("ResetCamera", 1)
    }

    // ---- Stream Buffers, Telemetry & Dump ----

    /// Wait for the next matched stereo pair. Temporarily starts Continue when idle.
    pub fn capture_stereo_pair(&self, timeout: Duration) -> Result<[CameraBuffer; 2]> {
        self.capture_frames([0, 1], timeout)
    }

    /// Wait for a new color frame. Raw and JPEG provide color on the tested S1; JPEG Gray does not.
    pub fn capture_color_frame(&self, timeout: Duration) -> Result<CameraBuffer> {
        let [frame] = self.capture_frames([2], timeout)?;
        Ok(frame)
    }

    /// Capture a synchronized multi-sensor bundle: matched stereo pair, optional matched RGB
    /// frame (sharing the exact same `frame_id` and `timestamp`), plus all buffered IMU samples.
    ///
    /// When `require_color` is `true`, pairs incoming stereo and color frames by `(frame_id,
    /// timestamp)` through a subscriber queue so it succeeds reliably even in Raw mode where
    /// color arrives at ~2× the stereo rate. Temporarily starts `Continue` when idle.
    pub fn capture_synchronized_bundle(
        &self,
        require_color: bool,
        timeout: Duration,
    ) -> Result<FrameBundle> {
        if !require_color {
            let [left, right] = self.capture_frames([0, 1], timeout)?;
            let color = {
                let c = self.camera_buffer(2);
                (!c.pixels.is_empty()
                    && c.frame_id == left.frame_id
                    && c.timestamp == left.timestamp)
                    .then_some(c)
            };
            let imu = self.drain_imu();
            return Ok(FrameBundle {
                left,
                right,
                color,
                imu,
            });
        }

        let _capture = lock(&self.capture_lock);
        let trigger = self.get_param_i64("TriggerEN")?;
        ensure!(
            trigger == 0 || trigger == 1,
            "Capture requires TriggerEN 0 or 1, found {trigger}"
        );
        let sub = self.subscribe_frames(32);
        if trigger == 0 {
            if let Err(error) = self.enable_streaming() {
                return match self.set_param_i64("TriggerEN", 0) {
                    Ok(()) => Err(error),
                    Err(stop) => Err(anyhow!("{error:#}; stopping capture: {stop:#}")),
                };
            }
        }

        let deadline = Instant::now() + timeout;
        let mut stereos: HashMap<(u64, u64), (CameraBuffer, CameraBuffer)> = HashMap::new();
        let mut colors: HashMap<(u64, u64), CameraBuffer> = HashMap::new();
        let matched = loop {
            let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
                break Err(anyhow!(
                    "Timed out waiting for a synchronized stereo+color bundle"
                ));
            };
            match sub.recv_timeout(rem) {
                Ok(StreamFrameEvent::StereoPair { left, right, .. }) => {
                    let key = (left.frame_id, left.timestamp);
                    if let Some(color) = colors.remove(&key) {
                        break Ok((left, right, color));
                    }
                    if stereos.len() > 16 {
                        stereos.clear();
                    }
                    stereos.insert(key, (left, right));
                }
                Ok(StreamFrameEvent::Color(color)) => {
                    let key = (color.frame_id, color.timestamp);
                    if let Some((left, right)) = stereos.remove(&key) {
                        break Ok((left, right, color));
                    }
                    if colors.len() > 32 {
                        colors.clear();
                    }
                    colors.insert(key, color);
                }
                Err(err) => break Err(err),
            }
        };
        if trigger == 0 {
            self.set_param_i64("TriggerEN", 0)?;
        }
        let (left, right, color) = matched?;
        let imu = self.drain_imu();
        Ok(FrameBundle {
            left,
            right,
            color: Some(color),
            imu,
        })
    }

    /// Subscribe to a zero-polling push stream of every decoded stereo pair (with its IMU block)
    /// and every decoded RGB frame.
    ///
    /// `capacity` bounds buffered frames (minimum 1). Dropping the returned [`FrameReceiver`]
    /// automatically unsubscribes on the next incoming frame.
    pub fn subscribe_frames(&self, capacity: usize) -> FrameReceiver {
        let (tx, rx) = mpsc::sync_channel(capacity.max(1));
        let dropped = Arc::new(AtomicU64::new(0));
        lock(&self.state.subscribers).push(FrameSubscriber {
            tx,
            dropped: dropped.clone(),
        });
        FrameReceiver { rx, dropped }
    }

    fn capture_frames<const N: usize>(
        &self,
        slots: [usize; N],
        timeout: Duration,
    ) -> Result<[CameraBuffer; N]> {
        let _capture = lock(&self.capture_lock);
        let trigger = self.get_param_i64("TriggerEN")?;
        ensure!(
            trigger == 0 || trigger == 1,
            "Capture requires TriggerEN 0 or 1, found {trigger}"
        );
        let first = {
            let cams = lock(&self.state.cams);
            slots.map(|i| cams[i].version)
        };
        if trigger == 0 {
            if let Err(error) = self.enable_streaming() {
                return match self.set_param_i64("TriggerEN", 0) {
                    Ok(()) => Err(error),
                    Err(stop) => Err(anyhow!("{error:#}; stopping capture: {stop:#}")),
                };
            }
        }
        let result = {
            let cams = lock(&self.state.cams);
            let waiting = |cams: &mut [CameraBuffer; 3]| {
                let source = &cams[slots[0]];
                slots.iter().zip(first).any(|(&i, version)| {
                    let camera = &cams[i];
                    camera.version == version
                        || camera.frame_id != source.frame_id
                        || camera.timestamp != source.timestamp
                })
            };
            let (mut cams, _) = self
                .state
                .frame_ready
                .wait_timeout_while(cams, timeout, waiting)
                .unwrap_or_else(PoisonError::into_inner);
            if waiting(&mut cams) {
                Err(anyhow!("Timed out waiting for a fresh camera frame"))
            } else {
                Ok(slots.map(|i| cams[i].clone()))
            }
        };
        if trigger == 0 {
            self.set_param_i64("TriggerEN", 0)?;
        }
        result
    }

    /// Take every buffered IMU sample, oldest first. The SDK keeps up to [`IMU_CAPACITY`]
    /// samples; older ones are counted in [`StreamStats::imu_dropped_samples`].
    pub fn drain_imu(&self) -> Vec<ImuSample> {
        lock(&self.state.imu).drain(..).collect()
    }

    pub fn read_telemetry(&self) -> Result<Telemetry> {
        let stats = lock(&self.state.stats);
        let imu = (stats.0.imu_total_samples != 0).then_some(stats.0.latest_imu);
        drop(stats);
        Ok(Telemetry {
            camera_fps: self.read_hardware_fps()?,
            imu,
        })
    }

    /// Drains the last 128 unsolicited packets, including response envelopes on control.
    pub fn poll_events(&self) -> Vec<ScannerEvent> {
        lock(&self.state.events).drain(..).collect()
    }

    /// Drains unsolicited packets and returns all decodable typed events (buttons, temperature,
    /// battery, gravity, upgrade progress, realtime telemetry, JSON-RPC).
    pub fn poll_typed_events(&self) -> Vec<(Channel, TypedScannerEvent)> {
        self.poll_events()
            .into_iter()
            .filter_map(|ev| ev.packet.decode_event().map(|typed| (ev.channel, typed)))
            .collect()
    }

    /// Set the device wall-clock time in milliseconds since UNIX epoch (opcode `0x010008`).
    pub fn set_system_time(&self, timestamp_ms: u64) -> Result<()> {
        let resp = self.send_command(
            opcode::SET_SYSTEM_TIME,
            protocol::build_set_system_time_req(timestamp_ms),
            Duration::from_secs(2),
        )?;
        ensure!(
            resp.status_code == 0,
            "SetSystemTime status={}",
            resp.status_code
        );
        Ok(())
    }

    /// Write the device last-use timestamp (opcode `0x010007`).
    pub fn set_last_use_time(&self, timestamp: u64) -> Result<()> {
        let resp = self.send_command(
            opcode::SET_LAST_USE_TIME,
            protocol::build_set_last_use_time_req(timestamp),
            Duration::from_secs(2),
        )?;
        ensure!(
            resp.status_code == 0,
            "SetLastUseTime status={}",
            resp.status_code
        );
        Ok(())
    }

    /// Send a JSON-RPC 2.0 string over opcode `0x0D0001` and return the decoded response text.
    pub fn send_json_rpc(&self, json: &str) -> Result<Option<String>> {
        let resp = self.send_command(
            opcode::JSON_RPC,
            protocol::build_json_rpc(json),
            Duration::from_secs(2),
        )?;
        ensure!(resp.status_code == 0, "JsonRpc status={}", resp.status_code);
        Ok(resp.json_rpc())
    }

    /// Upload a non-firmware file to the scanner (`StoreFileInfo 0x0B0004` + `StoreFileChunk 0x0B0005`).
    ///
    /// Refuses firmware-like extensions (`.bin`, `.rom`, `.img`, `.fw`) to prevent accidental
    /// firmware flashing through the high-level SDK.
    pub fn upload_file(
        &self,
        file_type: u16,
        file_name: &str,
        checksum_type: u8,
        checksum: &str,
        data: &[u8],
    ) -> Result<()> {
        let lower = file_name.to_ascii_lowercase();
        ensure!(
            !lower.ends_with(".bin")
                && !lower.ends_with(".rom")
                && !lower.ends_with(".img")
                && !lower.ends_with(".fw"),
            "Refusing to upload firmware image '{file_name}' via upload_file()"
        );
        let info_resp = self.send_command(
            opcode::STORE_FILE_INFO,
            protocol::build_store_file_info_req(
                file_type,
                file_name,
                data.len() as u64,
                checksum_type,
                checksum,
            ),
            Duration::from_secs(3),
        )?;
        ensure!(
            info_resp.status_code == 0,
            "StoreFileInfo({file_name}) status={}",
            info_resp.status_code
        );
        const CHUNK: usize = 32768;
        let mut offset = 0usize;
        while offset < data.len() {
            let end = (offset + CHUNK).min(data.len());
            let chunk_resp = self.send_command(
                opcode::STORE_FILE_CHUNK,
                protocol::build_store_file_chunk_req(
                    file_type,
                    file_name,
                    offset as u64,
                    &data[offset..end],
                ),
                Duration::from_secs(3),
            )?;
            ensure!(
                chunk_resp.status_code == 0,
                "StoreFileChunk({file_name}@{offset}) status={}",
                chunk_resp.status_code
            );
            offset = end;
        }
        Ok(())
    }

    /// Device-reported last-use timestamp, when present. Firmware may return an empty table.
    pub fn last_use_time_raw(&self) -> Result<Option<u64>> {
        let response = self.send_command(
            opcode::GET_LAST_USE_TIME,
            protocol::build_empty_fb(),
            Duration::from_secs(2),
        )?;
        ensure!(
            response.status_code == 0,
            "GetLastUseTime status={}",
            response.status_code
        );
        let table = flatbuf::TableReader::root(&response.payload)
            .ok_or_else(|| anyhow!("Invalid GetLastUseTime response"))?;
        Ok(table
            .get_table(4)
            .and_then(|time| time.field_pos(4).map(|_| time.get_u64(4, 0))))
    }

    /// Slot 0 = Stereo Left IR (1920x1200), Slot 1 = Stereo Right IR (1920x1200), Slot 2 = Color RGB (2048x1536)
    pub fn camera_buffer(&self, slot: usize) -> CameraBuffer {
        lock(&self.state.cams)[slot.min(2)].clone()
    }

    pub fn stream_stats(&self) -> StreamStats {
        lock(&self.state.stats).0.clone()
    }

    /// Wait for the USB stream to drain after stopping the trigger.
    pub fn wait_stream_quiet(&self, quiet: Duration, timeout: Duration) -> Result<()> {
        let expires = Instant::now() + timeout;
        let mut bytes = lock(&self.state.stats).0.total_bytes;
        loop {
            let remaining = expires.saturating_duration_since(Instant::now());
            ensure!(
                remaining >= quiet,
                "Timed out waiting for the USB stream to drain"
            );
            std::thread::sleep(quiet);
            let received = lock(&self.state.stats).0.total_bytes;
            if received == bytes {
                return Ok(());
            }
            bytes = received;
        }
    }

    /// Last 300 control packets sent and received.
    pub fn wire_log(&self) -> Vec<WireLogEntry> {
        lock(&self.state.wire_log).iter().cloned().collect()
    }

    /// Last 300 SDK log lines.
    pub fn text_log(&self) -> Vec<String> {
        lock(&self.state.text_log).iter().cloned().collect()
    }

    pub fn clear_logs(&self) {
        lock(&self.state.wire_log).clear();
        lock(&self.state.text_log).clear();
    }

    pub fn start_raw_dump(&self, path: &str) -> Result<()> {
        let f = File::create(path)?;
        *lock(&self.state.dump_file) = Some(f);
        self.state.dump_bytes.store(0, Ordering::Relaxed);
        self.state.dumping_raw.store(true, Ordering::Relaxed);
        self.state
            .log_text(format!("Recording raw EP 0x83 stream to {path}"));
        Ok(())
    }

    pub fn stop_raw_dump(&self) {
        if self.state.dumping_raw.swap(false, Ordering::Relaxed) {
            *lock(&self.state.dump_file) = None;
            let bytes = self.state.dump_bytes.load(Ordering::Relaxed);
            self.state
                .log_text(format!("Stopped raw dump ({bytes} bytes written)"));
        }
    }

    pub fn is_dumping_raw(&self) -> bool {
        self.state.dumping_raw.load(Ordering::Relaxed)
    }

    pub fn raw_dump_bytes(&self) -> u64 {
        self.state.dump_bytes.load(Ordering::Relaxed)
    }

    /// Write the latest frame of `slot` as binary PGM (Gray8) or PPM (RGB24).
    pub fn save_snapshot(&self, slot: usize, path: &str) -> Result<()> {
        let cam = self.camera_buffer(slot);
        if cam.width == 0 || cam.height == 0 || cam.pixels.is_empty() {
            bail!("No frame available in camera slot {slot}");
        }
        let magic = match cam.channels {
            1 => "P5",
            3 => "P6",
            n => bail!("Cannot save a {n}-channel frame as PNM"),
        };
        let mut f = std::io::BufWriter::new(File::create(path)?);
        write!(f, "{magic}\n{} {}\n255\n", cam.width, cam.height)?;
        f.write_all(&cam.pixels)?;
        f.flush()?;
        self.state.log_text(format!("Saved snapshot to {path}"));
        Ok(())
    }
}

impl Drop for BambuS1 {
    fn drop(&mut self) {
        // Masks off is enough to keep every light dark; stop at the first failure (device gone).
        for name in ["TriggerEN", "LaserEnableFlag", "LEDChannelEN"] {
            if self.find_register(name).is_some() && self.set_param_i64(name, 0).is_err() {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stereo_frame(id: u64, imu: usize) -> StreamFrame {
        StreamFrame {
            frame_id: id,
            image_primary: vec![1],
            image_secondary: vec![2],
            primary_channels: 1,
            secondary_channels: 1,
            imu_samples: vec![ImuSample::default(); imu],
            ..Default::default()
        }
    }

    #[test]
    fn imu_ring_keeps_every_sample_up_to_capacity() {
        let state = SharedState::new();
        state.handle_stream_frame(stereo_frame(1, 11));
        state.handle_stream_frame(stereo_frame(2, 10));
        assert_eq!(lock(&state.imu).len(), 21);
        state.handle_stream_frame(stereo_frame(3, IMU_CAPACITY));
        let stats = lock(&state.stats).0.clone();
        assert_eq!(lock(&state.imu).len(), IMU_CAPACITY);
        assert_eq!(stats.imu_total_samples, 21 + IMU_CAPACITY as u64);
        assert_eq!(stats.imu_dropped_samples, 21);
        let cams = lock(&state.cams);
        assert_eq!((cams[0].frame_id, cams[1].pixels.as_slice()), (3, &[2][..]));
    }

    #[test]
    fn garbage_stream_stays_bounded() {
        let state = SharedState::new();
        let junk = vec![0xAA; 1024 * 1024];
        for _ in 0..80 {
            state.on_raw_data(Channel::Stream, &junk);
        }
        assert!(lock(&state.stream_buf).len() <= STREAM_BUFFER_CAP);
        assert_eq!(lock(&state.stats).0.total_frames, 0);
    }

    #[test]
    fn poisoned_state_lock_is_recovered() {
        let state = Arc::new(SharedState::new());
        let poisoner = state.clone();
        let _ = std::thread::spawn(move || {
            let _guard = poisoner.text_log.lock().unwrap();
            panic!("poison");
        })
        .join();
        state.log_text("after".into());
        assert_eq!(
            lock(&state.text_log).back().map(String::as_str),
            Some("after")
        );
    }

    #[test]
    fn unsolicited_control_response_does_not_take_pending_request() {
        let state = SharedState::new();
        let waiting = (7, opcode::GET_VERSION);
        let (send, receive) = mpsc::channel();
        lock(&state.pending).insert(waiting, send);

        let mut unsolicited = ControlPacket::request(7, 0x0D0001, vec![1, 2, 3]);
        unsolicited.msg_type = MsgType::Response;
        state.handle_control_packet(Channel::Control, unsolicited);
        assert!(receive.try_recv().is_err());
        assert_eq!(lock(&state.events)[0].packet.opcode, 0x0D0001);

        let mut reply = ControlPacket::request(7, opcode::GET_VERSION, Vec::new());
        reply.msg_type = MsgType::Response;
        state.handle_control_packet(Channel::Control, reply);
        assert_eq!(receive.try_recv().unwrap().opcode, opcode::GET_VERSION);
        assert!(lock(&state.pending).is_empty());
    }

    #[test]
    fn frame_subscriber_receives_stereo_color_and_counts_drops() {
        let state = SharedState::new();
        let (tx, rx) = mpsc::sync_channel(1);
        let dropped = Arc::new(AtomicU64::new(0));
        lock(&state.subscribers).push(FrameSubscriber {
            tx,
            dropped: dropped.clone(),
        });
        let sub = FrameReceiver { rx, dropped };

        state.handle_stream_frame(stereo_frame(10, 3));
        // Second frame overflows capacity=1 -> dropped counter increments without blocking.
        state.handle_stream_frame(stereo_frame(11, 2));
        assert_eq!(sub.dropped(), 1);
        match sub.try_recv().unwrap() {
            StreamFrameEvent::StereoPair { left, right, imu } => {
                assert_eq!(left.frame_id, 10);
                assert_eq!(right.frame_id, 10);
                assert_eq!(imu.len(), 3);
            }
            other => panic!("Unexpected event: {other:?}"),
        }

        // Color frame arrives after queue drains.
        state.handle_stream_frame(StreamFrame {
            frame_id: 12,
            is_color_camera: true,
            image_primary: vec![1, 2, 3],
            primary_channels: 3,
            ..Default::default()
        });
        match sub.try_recv().unwrap() {
            StreamFrameEvent::Color(buf) => assert_eq!(buf.frame_id, 12),
            other => panic!("Unexpected event: {other:?}"),
        }

        // Dropping subscriber auto-prunes it on next frame.
        drop(sub);
        state.handle_stream_frame(stereo_frame(13, 0));
        assert!(lock(&state.subscribers).is_empty());
    }

    #[test]
    fn laser_and_led_mask_operations() {
        let mask = LaserMask::CROSS_BANK_A
            .union(LaserMask::BLUE_PARALLEL)
            .union(LaserMask::AUX_BANK);
        assert!(mask.contains(LaserMask::CROSS_BANK_A));
        assert!(mask.contains(LaserMask::BLUE_PARALLEL));
        assert!(!mask.contains(LaserMask::CROSS_BANK_B));
        assert_eq!(mask.bits(), 0x0205);
        assert_eq!(mask.without(LaserMask::AUX_BANK).bits(), 0x0005);

        let leds = LedMask::INFRARED.union(LedMask::WHITE_OR_BLUE);
        assert!(leds.contains(LedMask::INFRARED));
        assert_eq!(leds.bits(), 0x000A);
    }
}
