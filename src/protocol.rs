//! Bambu Lab S1 wire protocol codec (`SKKJ`..`JKKS` control/event + `0xAA`..`0xBB` high-speed stream).
//! Verified live against Bambu Lab S1 (USB 39ed:0004, SN TFA6A1900984).

use crate::flatbuf::{self as fb, Builder, TableReader};
use std::io::Read;

pub const PROTO_HEADER_MAGIC: [u8; 8] = [0xDD, 0x00, 0xFF, 0x55, b'S', b'K', b'K', b'J'];
pub const PROTO_TAIL_MAGIC: [u8; 4] = *b"JKKS";
pub const PROTO_MIN_PACKET_SIZE: usize = 32;
/// Largest accepted control packet. Real responses are at most a 32 KiB file chunk plus framing;
/// a tight bound keeps one corrupt length field from stalling the control channel.
pub const PROTO_MAX_PACKET_SIZE: usize = 1024 * 1024;

#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MsgType {
    Event = 0,
    Request = 1,
    Response = 2,
}

impl From<u8> for MsgType {
    fn from(v: u8) -> Self {
        match v {
            0 => MsgType::Event,
            1 => MsgType::Request,
            _ => MsgType::Response,
        }
    }
}

pub mod opcode {
    pub const EMPTY: u32 = 0x000000;
    pub const SEARCH: u32 = 0x000001;
    pub const HEARTBEAT: u32 = 0x000002;
    pub const GET_VERSION: u32 = 0x010001;
    pub const GET_DEVICE_INFO: u32 = 0x010002;
    pub const GET_LAST_USE_TIME: u32 = 0x010006;
    pub const SET_LAST_USE_TIME: u32 = 0x010007;
    pub const SET_SYSTEM_TIME: u32 = 0x010008;
    pub const EVENT_BUTTON: u32 = 0x050001;
    pub const EVENT_TEMPERATURE: u32 = 0x050002;
    pub const EVENT_BATTERY: u32 = 0x050003;
    pub const EVENT_GRAVITY: u32 = 0x050004;
    pub const EVENT_UPGRADE: u32 = 0x050005;
    pub const EVENT_REALTIME: u32 = 0x050008;
    pub const GET_FILE_LIST: u32 = 0x0B0001;
    pub const GET_FILE_INFO: u32 = 0x0B0002;
    pub const GET_FILE_CHUNK: u32 = 0x0B0003;
    pub const STORE_FILE_INFO: u32 = 0x0B0004;
    pub const STORE_FILE_CHUNK: u32 = 0x0B0005;
    pub const READ_REGISTER: u32 = 0x0C0001;
    pub const WRITE_REGISTER: u32 = 0x0C0002;
    pub const JSON_RPC: u32 = 0x0D0001;
    pub const JSON_RPC_RESP: u32 = 0x0D0002;
}

pub fn opcode_name(op: u32) -> String {
    match op {
        opcode::EMPTY => "Empty".into(),
        opcode::SEARCH => "Search".into(),
        opcode::HEARTBEAT => "Heartbeat".into(),
        opcode::GET_VERSION => "GetVersion".into(),
        opcode::GET_DEVICE_INFO => "GetDeviceInfo".into(),
        opcode::GET_LAST_USE_TIME => "GetLastUseTime".into(),
        opcode::SET_LAST_USE_TIME => "SetLastUseTime".into(),
        opcode::SET_SYSTEM_TIME => "SetSystemTime".into(),
        opcode::EVENT_BUTTON => "EventButton".into(),
        opcode::EVENT_TEMPERATURE => "EventTemperature".into(),
        opcode::EVENT_BATTERY => "EventBattery".into(),
        opcode::EVENT_GRAVITY => "EventGravity".into(),
        opcode::EVENT_UPGRADE => "EventUpgrade".into(),
        opcode::EVENT_REALTIME => "EventRealtime".into(),
        opcode::GET_FILE_LIST => "GetFileList".into(),
        opcode::GET_FILE_INFO => "GetFileInfo".into(),
        opcode::GET_FILE_CHUNK => "GetFileChunk".into(),
        opcode::STORE_FILE_INFO => "StoreFileInfo".into(),
        opcode::STORE_FILE_CHUNK => "StoreFileChunk".into(),
        opcode::READ_REGISTER => "ReadRegister".into(),
        opcode::WRITE_REGISTER => "WriteRegister".into(),
        opcode::JSON_RPC => "JsonRpc".into(),
        opcode::JSON_RPC_RESP => "JsonRpcResp".into(),
        other => format!("0x{other:06X}"),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControlPacket {
    pub version: u8,
    pub msg_type: MsgType,
    pub ext_hdr_dws: u8,
    pub ext_tail_dws: u8,
    pub msg_id: u32,
    pub opcode: u32,
    pub status_code: u32,
    pub payload: Vec<u8>,
}

impl ControlPacket {
    pub fn request(msg_id: u32, opcode: u32, payload: Vec<u8>) -> Self {
        Self {
            version: 1,
            msg_type: MsgType::Request,
            ext_hdr_dws: 0,
            ext_tail_dws: 0,
            msg_id,
            opcode,
            status_code: 0,
            payload,
        }
    }

    pub fn encode(&self) -> Vec<u8> {
        let ext_hdr = (self.ext_hdr_dws as usize) * 4;
        let ext_tail = (self.ext_tail_dws as usize) * 4;
        let total_len = (PROTO_MIN_PACKET_SIZE + ext_hdr + self.payload.len() + ext_tail) as u32;

        let mut out = Vec::with_capacity(total_len as usize);
        out.extend_from_slice(&PROTO_HEADER_MAGIC);
        out.push(self.version);
        out.push(self.msg_type as u8);
        out.push(self.ext_hdr_dws);
        out.push(self.ext_tail_dws);
        out.extend_from_slice(&total_len.to_le_bytes());
        out.extend_from_slice(&self.msg_id.to_le_bytes());
        out.extend_from_slice(&self.opcode.to_le_bytes());
        out.extend_from_slice(&self.status_code.to_le_bytes());
        out.resize(out.len() + ext_hdr, 0);
        out.extend_from_slice(&self.payload);
        out.resize(out.len() + ext_tail, 0);
        out.extend_from_slice(&PROTO_TAIL_MAGIC);
        out
    }

    /// Returns the JSON-RPC text in an opcode `0x0D0001` or `0x0D0002` FlatBuffer.
    pub fn json_rpc(&self) -> Option<String> {
        if self.opcode != opcode::JSON_RPC && self.opcode != opcode::JSON_RPC_RESP {
            return None;
        }
        TableReader::root(&self.payload)?.get_string(4)
    }

    /// Decode known S1 event opcodes (`0x050001`–`0x050008`, `0x0D0001`) using the
    /// FlatBuffer layouts verified from `sss_proto.dll`.
    pub fn decode_event(&self) -> Option<TypedScannerEvent> {
        let root = TableReader::root(&self.payload)?;
        match self.opcode {
            opcode::EVENT_BUTTON => {
                let inner = root.get_table(4).unwrap_or(root);
                let buttons = inner
                    .get_table_vec(4)
                    .into_iter()
                    .map(|t| ButtonEvent {
                        data: t.get_f32(4, 0.0),
                        button: t.get_u8(6, 0),
                        action: t.get_u8(8, 0),
                    })
                    .collect();
                Some(TypedScannerEvent::Button(buttons))
            }
            opcode::EVENT_TEMPERATURE => Some(TypedScannerEvent::Temperature(TemperatureEvent {
                sensors_c: [
                    root.get_f32(4, 0.0),
                    root.get_f32(6, 0.0),
                    root.get_f32(8, 0.0),
                ],
            })),
            opcode::EVENT_BATTERY => Some(TypedScannerEvent::Battery(BatteryEvent {
                level: root.get_u16(4, 0),
                status: root.get_u32(6, 0),
                extra: root.get_u32(8, 0),
            })),
            opcode::EVENT_GRAVITY => {
                let flag = root.get_u8(4, 0);
                let items = root
                    .get_table_vec(6)
                    .into_iter()
                    .map(|t| GravityItem {
                        a: t.get_u8(4, 0),
                        b: t.get_u8(6, 0),
                        c: t.get_u8(8, 0),
                        angle: t.get_f32(10, 0.0),
                        code: t.get_u16(12, 0),
                        extra: t.get_u32(14, 0),
                    })
                    .collect();
                Some(TypedScannerEvent::Gravity(GravityEvent { flag, items }))
            }
            opcode::EVENT_UPGRADE => {
                let items = root
                    .get_table_vec(4)
                    .into_iter()
                    .map(|t| UpgradeItem {
                        kind: t.get_u8(4, 0),
                        progress: t.get_u16(6, 0),
                        status: t.get_u8(8, 0),
                        code: t.get_u32(10, 0),
                    })
                    .collect();
                Some(TypedScannerEvent::Upgrade(UpgradeEvent { items }))
            }
            opcode::EVENT_REALTIME => root.get_string(4).map(TypedScannerEvent::Realtime),
            opcode::JSON_RPC | opcode::JSON_RPC_RESP => {
                root.get_string(4).map(TypedScannerEvent::JsonRpc)
            }
            _ => None,
        }
    }
}

/// One physical scanner button action from opcode `0x050001`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ButtonEvent {
    pub button: u8,
    pub action: u8,
    pub data: f32,
}

/// Temperature readings from opcode `0x050002`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemperatureEvent {
    pub sensors_c: [f32; 3],
}

/// Battery telemetry from opcode `0x050003`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatteryEvent {
    pub level: u16,
    pub status: u32,
    pub extra: u32,
}

/// One item in a gravity-angle event (`0x050004`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GravityItem {
    pub a: u8,
    pub b: u8,
    pub c: u8,
    pub angle: f32,
    pub code: u16,
    pub extra: u32,
}

/// Gravity event payload from opcode `0x050004`.
#[derive(Debug, Clone, PartialEq)]
pub struct GravityEvent {
    pub flag: u8,
    pub items: Vec<GravityItem>,
}

/// One item in an upgrade-progress event (`0x050005`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UpgradeItem {
    pub kind: u8,
    pub progress: u16,
    pub status: u8,
    pub code: u32,
}

/// Upgrade status event payload from opcode `0x050005`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpgradeEvent {
    pub items: Vec<UpgradeItem>,
}

/// Decoded SKKJ event envelope.
#[derive(Debug, Clone, PartialEq)]
pub enum TypedScannerEvent {
    Button(Vec<ButtonEvent>),
    Temperature(TemperatureEvent),
    Battery(BatteryEvent),
    Gravity(GravityEvent),
    Upgrade(UpgradeEvent),
    Realtime(String),
    JsonRpc(String),
}

/// Scans `buf` for a complete `SKKJ`..`JKKS` packet.
pub fn try_parse_control_packet(buf: &[u8]) -> (usize, Option<ControlPacket>) {
    if buf.len() < PROTO_MIN_PACKET_SIZE {
        return (0, None);
    }
    let mut i = 0;
    while i + PROTO_MIN_PACKET_SIZE <= buf.len() {
        if buf[i..i + 8] != PROTO_HEADER_MAGIC {
            i += 1;
            continue;
        }
        let pkg_len = fb::read_u32(buf, i + 0x0C).unwrap_or(0) as usize;
        if !(PROTO_MIN_PACKET_SIZE..=PROTO_MAX_PACKET_SIZE).contains(&pkg_len) {
            i += 1;
            continue;
        }
        if i + pkg_len > buf.len() {
            return (i, None);
        }
        if buf[i + pkg_len - 4..i + pkg_len] != PROTO_TAIL_MAGIC {
            i += 1;
            continue;
        }
        let version = buf[i + 0x08];
        let msg_type = MsgType::from(buf[i + 0x09]);
        let ext_hdr_dws = buf[i + 0x0A];
        let ext_tail_dws = buf[i + 0x0B];
        let overhead = PROTO_MIN_PACKET_SIZE + (ext_hdr_dws as usize + ext_tail_dws as usize) * 4;
        if overhead > pkg_len {
            i += 1;
            continue;
        }
        let msg_id = fb::read_u32(buf, i + 0x10).unwrap_or(0);
        let opcode = fb::read_u32(buf, i + 0x14).unwrap_or(0);
        let status_code = fb::read_u32(buf, i + 0x18).unwrap_or(0);
        let payload_off = i + 0x1C + (ext_hdr_dws as usize) * 4;
        let payload_len = pkg_len - overhead;
        let payload = buf[payload_off..payload_off + payload_len].to_vec();
        return (
            i + pkg_len,
            Some(ControlPacket {
                version,
                msg_type,
                ext_hdr_dws,
                ext_tail_dws,
                msg_id,
                opcode,
                status_code,
                payload,
            }),
        );
    }
    (buf.len().saturating_sub(7), None)
}

// ============================================================================
// FlatBuffers Payloads
// ============================================================================

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RegisterData {
    pub reg_type: u8,
    pub addr: u64,
    pub len: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FileInfo {
    pub file_type: u16,
    pub file_name: String,
    pub file_size: u64,
    pub checksum_type: u8,
    pub checksum: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VersionComponent {
    pub kind: u16,
    pub version: String,
}

pub fn build_empty_fb() -> Vec<u8> {
    let mut b = Builder::new();
    b.start_table();
    let root = b.end_table();
    b.finish(root)
}

pub fn build_read_register_req(reg_type: u8, addr: u64, len: u32) -> Vec<u8> {
    let mut b = Builder::new();
    b.start_table();
    b.add_u8(4, reg_type);
    b.add_u64(6, addr);
    b.add_u32(8, len);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_write_register_req(reg_type: u8, addr: u64, data: &[u8]) -> Vec<u8> {
    let mut b = Builder::new();
    let vec_off = b.create_byte_vector(data);
    b.start_table();
    b.add_u8(4, reg_type);
    b.add_u64(6, addr);
    b.add_u32(8, data.len() as u32);
    b.add_offset(10, vec_off);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_get_file_info_req(file_type: u16, file_name: &str) -> Vec<u8> {
    let mut b = Builder::new();
    let name_off = b.create_string(file_name);
    b.start_table();
    b.add_u16(4, file_type);
    b.add_offset(6, name_off);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_get_file_chunk_req(
    file_type: u16,
    file_name: &str,
    offset: u64,
    size: u64,
) -> Vec<u8> {
    let mut b = Builder::new();
    let name_off = b.create_string(file_name);
    b.start_table();
    b.add_u16(4, file_type);
    b.add_offset(6, name_off);
    b.add_u64(8, offset);
    b.add_u64(10, size);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_store_file_info_req(
    file_type: u16,
    file_name: &str,
    file_size: u64,
    checksum_type: u8,
    checksum: &str,
) -> Vec<u8> {
    let mut b = Builder::new();
    let name_off = b.create_string(file_name);
    let csum_off = b.create_string(checksum);
    b.start_table();
    b.add_u16(4, file_type);
    b.add_offset(6, name_off);
    b.add_u64(8, file_size);
    b.add_u8(10, checksum_type);
    b.add_offset(12, csum_off);
    let inner = b.end_table();
    b.start_table();
    b.add_offset(4, inner);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_store_file_chunk_req(
    file_type: u16,
    file_name: &str,
    offset: u64,
    data: &[u8],
) -> Vec<u8> {
    let mut b = Builder::new();
    let name_off = b.create_string(file_name);
    let data_off = b.create_byte_vector(data);
    b.start_table();
    b.add_u16(4, file_type);
    b.add_offset(6, name_off);
    b.add_u64(8, offset);
    b.add_u64(10, data.len() as u64);
    b.add_offset(12, data_off);
    let inner = b.end_table();
    b.start_table();
    b.add_offset(4, inner);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_set_system_time_req(timestamp_ms: u64) -> Vec<u8> {
    let mut b = Builder::new();
    b.start_table();
    b.add_u64(4, timestamp_ms);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_set_last_use_time_req(timestamp: u64) -> Vec<u8> {
    let mut b = Builder::new();
    b.start_table();
    b.add_u64(4, timestamp);
    let inner = b.end_table();
    b.start_table();
    b.add_offset(4, inner);
    let root = b.end_table();
    b.finish(root)
}

pub fn build_json_rpc(json: &str) -> Vec<u8> {
    let mut b = Builder::new();
    let s = b.create_string(json);
    b.start_table();
    b.add_offset(4, s);
    let root = b.end_table();
    b.finish(root)
}

pub fn parse_register_data(bytes: &[u8]) -> Option<RegisterData> {
    let root = TableReader::root(bytes)?;
    Some(RegisterData {
        reg_type: root.get_u8(4, 0),
        addr: root.get_u64(6, 0),
        len: root.get_u32(8, 0),
        data: root.get_bytes(10).unwrap_or_default(),
    })
}

fn read_file_info_table(tr: &TableReader<'_>) -> FileInfo {
    FileInfo {
        file_type: tr.get_u16(4, 0),
        file_name: tr.get_string(6).unwrap_or_default(),
        file_size: tr.get_u64(8, 0),
        checksum_type: tr.get_u8(10, 0),
        checksum: tr.get_string(12).unwrap_or_default(),
    }
}

pub fn parse_file_info_resp(bytes: &[u8]) -> Option<FileInfo> {
    let root = TableReader::root(bytes)?;
    if let Some(inner) = root.get_table(4) {
        Some(read_file_info_table(&inner))
    } else {
        Some(read_file_info_table(&root))
    }
}

pub fn parse_file_chunk_resp(bytes: &[u8]) -> Option<Vec<u8>> {
    let root = TableReader::root(bytes)?;
    if let Some(inner) = root.get_table(4) {
        if let Some(data) = inner.get_bytes(12) {
            return Some(data);
        }
    }
    root.get_bytes(12).or_else(|| root.get_bytes(4))
}

pub fn parse_file_list_resp(bytes: &[u8]) -> Option<Vec<FileInfo>> {
    let root = TableReader::root(bytes)?;
    let vec = root.get_table_vec(4);
    Some(vec.iter().map(read_file_info_table).collect())
}

pub fn parse_version_resp(bytes: &[u8]) -> Vec<VersionComponent> {
    let Some(root) = TableReader::root(bytes) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    // Version response has slot 4 = wrapper table with slot 4 = vector of VersionEntry{kind:u16, version:string}
    let list_table = root.get_table(4).unwrap_or(root);
    for t in list_table.get_table_vec(4) {
        let kind = t.get_u16(4, 0);
        let ver = t.get_string(6).unwrap_or_default();
        if !ver.is_empty() {
            out.push(VersionComponent { kind, version: ver });
        }
    }
    out
}

// ============================================================================
// High-Speed Stream Protocol (Verified Live on Bambu Lab S1 EP 0x83)
//   +0x00: 0xAA sync byte
//   +0x01: u32_le total_packet_len
//   +0x05: u16_le proto_id (0x0500, 0x0502, 0x0507, 0x050A)
//   +0x07..+0x46: 64-byte serial ("TFA6A1900984L" = Stereo IR, "...R" = RGB)
//   +0x48..+0x4B: 55 FF 00 CC header marker
//   +0x4C: u32_le pixel_format (0=Gray8, 1=RGB24, 2=BGR24)
//   +0x50: u64_le header timestamp (0 for observed raw color packets)
//   +0x66: u32_le frame ID
//   +0x7B: u8     camera_flags
//   +0x7C: u16_le width
//   +0x7E: u16_le height
//   +0x80: image pixels (+ optional synchronized 200Hz IMU block)
//   end-1: 0xBB tail byte
// ============================================================================

pub const STREAM_SYNC_BYTE: u8 = 0xAA;
/// Largest accepted stream packet. Raw color, the biggest observed, is about 9.4 MB; a tight
/// bound limits how much good data one corrupt length field can hold back.
pub const STREAM_MAX_PACKET_SIZE: usize = 16 * 1024 * 1024;
pub const STREAM_TAIL_BYTE: u8 = 0xBB;
pub const STREAM_HEADER_MARKER: [u8; 4] = [0x55, 0xFF, 0x00, 0xCC];
pub const STREAM_PROTO_500: u16 = 0x0500; // Uncompressed single-sensor frame (e.g. 2048x1536 BGR24 RGB camera)
pub const STREAM_PROTO_502: u16 = 0x0502; // Live S1 color JPEG; legacy stereo interleaved is handled separately
pub const STREAM_PROTO_507: u16 = 0x0507; // Stereo stacked raw (1920x2400 = Left 1920x1200 + Right 1920x1200) + 200Hz IMU
pub const STREAM_PROTO_50A: u16 = 0x050A; // Live S1 stacked stereo JPEG + IMU

/// One IMU sample from the block carried inside each stereo packet.
///
/// Verified directly from `sss_io.dll` (`ParseFrameStream507Protocol` / `ParseFrameStream50AProtocol`):
/// - Wire sample layout (16 bytes): `[gyro_z, gyro_y, gyro_x, accel_z, accel_y, accel_x, temp_raw, pad]` as `i16_le`
/// - `gyro_dps`: `raw / 65.5` for `imu_type == 1` (±500 °/s) or `raw / 32.8` for `imu_type == 2` (±1000 °/s)
/// - `accel_g`: `raw / 8192.0` (±4 g)
/// - `temp_c`: `temp_raw / 128.0 + 25.0` (°C)
/// - `timestamp`: per-sample timestamp `block_ts + i * (1_000_000_000 / rate_hz)` in nanoseconds
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuSample {
    /// Gyro X/Y/Z in degrees per second.
    pub gyro_dps: [f32; 3],
    /// Accelerometer X/Y/Z in g (`raw / 8192.0`).
    pub accel_g: [f32; 3],
    /// Raw 16-bit signed temperature register value.
    pub temp_raw: i16,
    /// Calibrated IMU die temperature in °C (`temp_raw / 128.0 + 25.0`).
    pub temp_c: f32,
    /// IMU sensor range selector byte (`1` = ±500 °/s @ 65.5 LSB/dps, `2` = ±1000 °/s @ 32.8 LSB/dps).
    pub imu_type: u8,
    /// Per-sample timestamp in nanoseconds (`block_ts + sample_index * (1e9 / rate_hz)`).
    pub timestamp: u64,
    /// Nominal sample rate field of the block (200 on firmware 01.01.00.00).
    pub rate_hz: u32,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct StreamFrame {
    pub proto_id: u16,
    pub serial: String,
    pub pixel_format: u32,
    pub frame_id: u64,
    /// Timestamp at header offset 0x50, distinct from the shared capture clock.
    pub header_timestamp: u64,
    /// Capture clock from the trailer when present, otherwise the header clock.
    pub timestamp: u64,
    pub camera_flags: u8,
    pub width: u16,
    pub height: u16,
    /// Primary image: Left IR (1920x1200 Gray8) or RGB Color (2048x1536 RGB24)
    pub image_primary: Vec<u8>,
    pub primary_channels: u8,
    /// Secondary image: Right IR (1920x1200 Gray8) when a stereo pair is present.
    pub image_secondary: Vec<u8>,
    pub secondary_channels: u8,
    /// True if this frame came from the RGB color sensor (serial suffix `R` takes precedence over pixel format)
    pub is_color_camera: bool,
    pub imu_samples: Vec<ImuSample>,
    pub total_packet_bytes: usize,
}

fn is_jpeg(data: &[u8]) -> bool {
    data.len() >= 3 && data[0] == 0xFF && data[1] == 0xD8 && data[2] == 0xFF
}

fn is_zstd(data: &[u8]) -> bool {
    data.len() >= 4 && data[0] == 0x28 && data[1] == 0xB5 && data[2] == 0x2F && data[3] == 0xFD
}

pub fn decode_jpeg(data: &[u8]) -> Option<(Vec<u8>, u16, u16, u8)> {
    decode_jpeg_image(data, false)
}

fn decode_jpeg_image(data: &[u8], monochrome: bool) -> Option<(Vec<u8>, u16, u16, u8)> {
    use zune_jpeg::zune_core::{colorspace::ColorSpace, options::DecoderOptions};
    let options = if monochrome {
        DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma)
    } else {
        DecoderOptions::default()
    };
    let mut decoder = zune_jpeg::JpegDecoder::new_with_options(data, options);
    let pixels = decoder.decode().ok()?;
    let info = decoder.info()?;
    let ch = match decoder.get_output_colorspace() {
        Some(zune_jpeg::zune_core::colorspace::ColorSpace::Luma) => 1u8,
        Some(zune_jpeg::zune_core::colorspace::ColorSpace::RGB) => 3u8,
        Some(zune_jpeg::zune_core::colorspace::ColorSpace::RGBA) => 4u8,
        _ => {
            let n = (info.width as usize) * (info.height as usize);
            if n > 0 && pixels.len() >= n * 3 {
                3
            } else {
                1
            }
        }
    };
    Some((pixels, info.width, info.height, ch))
}

pub fn decompress_zstd(data: &[u8]) -> Option<Vec<u8>> {
    const MAX_IMAGE_BYTES: u64 = 64 * 1024 * 1024;
    let dec = ruzstd::StreamingDecoder::new(data).ok()?;
    let mut out = Vec::new();
    dec.take(MAX_IMAGE_BYTES + 1).read_to_end(&mut out).ok()?;
    (out.len() as u64 <= MAX_IMAGE_BYTES).then_some(out)
}

/// Parses the synchronized 6-axis IMU block appended after image bytes in 0x0507 / 0x050A / 0x0502.
///
/// Verified against `sss_io.dll` (`ParseFrameStream507Protocol` & `ParseFrameStream50AProtocol`):
///   `[0x03][imu_type:u8][count:u16_le][block_ts_ns:u64_le][rate_hz:u32_le] + count * 16B`
///   each 16B sample: `[gz, gy, gx, az, ay, ax, temp_raw, pad]` as `i16_le`
///   - `accel_g = raw / 8192.0`
///   - `gyro_dps = raw / 65.5` (`imu_type == 1`) or `raw / 32.8` (`imu_type == 2`)
///   - `temp_c = temp_raw / 128.0 + 25.0`
///   - `timestamp = block_ts_ns + i * (1_000_000_000 / rate_hz)`
fn parse_imu_block(pkt: &[u8], offset: usize) -> Vec<ImuSample> {
    if offset + 16 > pkt.len() || pkt[offset] != 3 {
        return Vec::new();
    }
    let imu_type = pkt[offset + 1];
    if !matches!(imu_type, 1 | 2) {
        return Vec::new();
    }
    let count = fb::read_u16(pkt, offset + 2).unwrap_or(0) as usize;
    if count == 0 || count > 4096 || offset + 16 + count * 16 > pkt.len() {
        return Vec::new();
    }
    let block_ts = fb::read_u64(pkt, offset + 4).unwrap_or(0);
    let rate_hz = fb::read_u32(pkt, offset + 12).unwrap_or(200);
    let dt_ns = if rate_hz > 0 {
        1_000_000_000u64 / u64::from(rate_hz)
    } else {
        0
    };
    const ACCEL_SCALE: f32 = 1.0 / 8192.0; // 0.0001220703125
    const TEMP_SCALE: f32 = 1.0 / 128.0; // 0.0078125
    const TEMP_OFFSET: f32 = 25.0;
    let gyro_div: f32 = match imu_type {
        2 => 32.8,
        _ => 65.5,
    };

    let mut pos = offset + 16;
    let mut out = Vec::with_capacity(count);
    for idx in 0..count {
        // Wire order from sss_io.dll (0x1800c6ad0..0x1800c6c8f):
        // [gyro_z, gyro_y, gyro_x, accel_z, accel_y, accel_x, temp_raw, pad]
        let gz = fb::read_i16(pkt, pos).unwrap_or(0) as f32 / gyro_div;
        let gy = fb::read_i16(pkt, pos + 2).unwrap_or(0) as f32 / gyro_div;
        let gx = fb::read_i16(pkt, pos + 4).unwrap_or(0) as f32 / gyro_div;
        let az = fb::read_i16(pkt, pos + 6).unwrap_or(0) as f32 * ACCEL_SCALE;
        let ay = fb::read_i16(pkt, pos + 8).unwrap_or(0) as f32 * ACCEL_SCALE;
        let ax = fb::read_i16(pkt, pos + 10).unwrap_or(0) as f32 * ACCEL_SCALE;
        let temp_raw = fb::read_i16(pkt, pos + 12).unwrap_or(0);
        let temp_c = (temp_raw as f32) * TEMP_SCALE + TEMP_OFFSET;
        out.push(ImuSample {
            gyro_dps: [gx, gy, gz],
            accel_g: [ax, ay, az],
            temp_raw,
            temp_c,
            imu_type,
            timestamp: block_ts.saturating_add((idx as u64).saturating_mul(dt_ns)),
            rate_hz,
        });
        pos += 16;
    }
    out
}

impl StreamFrame {
    fn set_image(&mut self, mut image: Vec<u8>, channels: u8, stereo: bool) {
        if image.is_empty()
            || image.len()
                != usize::from(self.width) * usize::from(self.height) * usize::from(channels)
        {
            return;
        }
        if stereo {
            // Match sss_io.dll ParseFrameStream507Protocol (0x1800c682e):
            // width > height => side-by-side stereo (split horizontally per row);
            // height >= width => top-bottom stacked stereo (split at height / 2).
            if self.width > self.height && self.width.is_multiple_of(2) {
                let half_w = usize::from(self.width / 2);
                let row_eye_bytes = half_w * usize::from(channels);
                let h = usize::from(self.height);
                let mut left = Vec::with_capacity(row_eye_bytes * h);
                let mut right = Vec::with_capacity(row_eye_bytes * h);
                for row in image.chunks_exact(row_eye_bytes * 2) {
                    let (l, r) = row.split_at(row_eye_bytes);
                    left.extend_from_slice(l);
                    right.extend_from_slice(r);
                }
                self.width /= 2;
                self.image_primary = left;
                self.primary_channels = channels;
                self.image_secondary = right;
                self.secondary_channels = channels;
                return;
            } else if self.height >= self.width && self.height.is_multiple_of(2) {
                self.height /= 2;
                self.image_secondary = image.split_off(image.len() / 2);
                self.secondary_channels = channels;
            }
        }
        self.image_primary = image;
        self.primary_channels = channels;
    }

    fn set_jpeg(&mut self, jpeg: &[u8]) {
        if let Some((image, width, height, channels)) =
            decode_jpeg_image(jpeg, !self.is_color_camera)
        {
            self.width = width;
            self.height = height;
            self.set_image(image, channels, !self.is_color_camera);
        }
    }

    fn read_trailer(&mut self, trailer: &[u8]) {
        if !self.is_color_camera {
            self.imu_samples = parse_imu_block(trailer, 0);
        }
        let offset = if self.imu_samples.is_empty() {
            0
        } else {
            16 + self.imu_samples.len() * 16
        };
        // The first eight bytes of the S1 camera trailer are the shared capture clock.
        if trailer.len() - offset == 31 {
            self.timestamp = fb::read_u64(trailer, offset).unwrap_or(self.timestamp);
        }
    }
}

pub fn try_parse_stream_packet(buf: &[u8]) -> (usize, Option<StreamFrame>) {
    if buf.len() < 0x80 {
        return (0, None);
    }
    let mut i = 0;
    while i + 0x80 <= buf.len() {
        if buf[i] != STREAM_SYNC_BYTE || buf[i + 0x48..i + 0x4C] != STREAM_HEADER_MARKER {
            i += 1;
            continue;
        }
        let pkg_len = fb::read_u32(buf, i + 1).unwrap_or(0) as usize;
        let proto_id = fb::read_u16(buf, i + 5).unwrap_or(0);
        if !(0x81..=STREAM_MAX_PACKET_SIZE).contains(&pkg_len) {
            i += 1;
            continue;
        }
        if !matches!(
            proto_id,
            STREAM_PROTO_500 | STREAM_PROTO_502 | STREAM_PROTO_507 | STREAM_PROTO_50A
        ) {
            i += 1;
            continue;
        }
        if i + pkg_len > buf.len() {
            return (i, None);
        }
        if buf[i + pkg_len - 1] != STREAM_TAIL_BYTE {
            i += 1;
            continue;
        }

        let pkt = &buf[i..i + pkg_len];
        let sn_slice = &pkt[0x07..0x47];
        let sn_end = sn_slice.iter().position(|&b| b == 0).unwrap_or(64);
        let serial = String::from_utf8_lossy(&sn_slice[..sn_end]).into_owned();
        let pixel_format = fb::read_u32(pkt, 0x4C).unwrap_or(0);
        let frame_id = fb::read_u64(pkt, 0x66).unwrap_or(0);
        let timestamp = fb::read_u64(pkt, 0x50).unwrap_or(0);
        let camera_flags = pkt[0x7B];
        let width = fb::read_u16(pkt, 0x7C).unwrap_or(0);
        let height = fb::read_u16(pkt, 0x7E).unwrap_or(0);
        let pixels = (width as usize) * (height as usize);
        let is_color = match serial.as_bytes().last() {
            Some(b'R') => true,
            Some(b'L') => false,
            _ => matches!(pixel_format, 1..=3),
        };

        let mut frame = StreamFrame {
            proto_id,
            serial,
            pixel_format,
            frame_id,
            header_timestamp: timestamp,
            timestamp,
            camera_flags,
            width,
            height,
            is_color_camera: is_color,
            total_packet_bytes: pkg_len,
            ..Default::default()
        };

        let payload = &pkt[0x80..pkg_len - 1];
        match proto_id {
            STREAM_PROTO_500 => {
                let channels = if is_color { 3 } else { 1 };
                if let Some(raw) = payload.get(..pixels * channels) {
                    let mut image = raw.to_vec();
                    if pixel_format == 2 && is_color {
                        for pixel in image.as_chunks_mut::<3>().0 {
                            pixel.swap(0, 2);
                        }
                    }
                    frame.set_image(image, channels as u8, false);
                    frame.read_trailer(&payload[raw.len()..]);
                }
            }
            STREAM_PROTO_507 => {
                if let Some(raw) = payload.get(..pixels) {
                    frame.set_image(raw.to_vec(), 1, !is_color);
                    frame.read_trailer(&payload[pixels..]);
                }
            }
            STREAM_PROTO_502 if is_jpeg(payload) => {
                // S1 color JPEG ends 31 bytes before the packet tail.
                let jpeg_len = payload.len().saturating_sub(31);
                let (jpeg, trailer) =
                    if payload.get(jpeg_len.saturating_sub(2)..jpeg_len) == Some(&[0xff, 0xd9]) {
                        payload.split_at(jpeg_len)
                    } else {
                        (payload, &[][..])
                    };
                frame.set_jpeg(jpeg);
                frame.read_trailer(trailer);
            }
            STREAM_PROTO_502 | STREAM_PROTO_50A => {
                let blob_len = fb::read_u32(payload, 0).unwrap_or(0) as usize;
                let blob = payload.get(4..).and_then(|bytes| bytes.get(..blob_len));
                match blob {
                    Some(blob) if is_jpeg(blob) => {
                        frame.set_jpeg(blob);
                        frame.read_trailer(&payload[4 + blob.len()..]);
                    }
                    Some(blob) if is_zstd(blob) => {
                        if let Some(image) = decompress_zstd(blob) {
                            let channels = if is_color { 3 } else { 1 };
                            frame.set_image(image, channels, !is_color);
                        }
                        frame.read_trailer(&payload[4 + blob.len()..]);
                    }
                    _ if proto_id == STREAM_PROTO_502 && !is_color && pixels != 0 => {
                        if let Some(raw) = payload.get(..pixels * 2) {
                            let mut left = Vec::with_capacity(pixels);
                            let mut right = Vec::with_capacity(pixels);
                            for lines in raw.chunks_exact(usize::from(width) * 2) {
                                let (l, r) = lines.split_at(usize::from(width));
                                left.extend_from_slice(l);
                                right.extend_from_slice(r);
                            }
                            frame.set_image(left, 1, false);
                            frame.image_secondary = right;
                            frame.secondary_channels = 1;
                            frame.read_trailer(&payload[raw.len()..]);
                        } else if let Some(raw) = payload.get(..pixels) {
                            frame.set_image(raw.to_vec(), 1, false);
                            frame.read_trailer(&payload[pixels..]);
                        }
                    }
                    _ => {}
                }
            }
            _ => unreachable!(),
        }

        return (i + pkg_len, Some(frame));
    }
    (buf.len().saturating_sub(0x7F), None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_packet_resynchronizes_and_decodes_register_flatbuffer() {
        let payload = build_write_register_req(0, 0x11127, &2.5_f32.to_le_bytes());
        let mut request = ControlPacket::request(21, opcode::WRITE_REGISTER, payload.clone());
        request.ext_hdr_dws = 2;
        request.ext_tail_dws = 1;
        let mut wire = vec![0, 1, 2];
        wire.extend_from_slice(&request.encode());

        let (consumed, partial) = try_parse_control_packet(&wire[..wire.len() - 1]);
        assert_eq!(consumed, 3);
        assert!(partial.is_none());
        let (consumed, packet) = try_parse_control_packet(&wire);
        assert_eq!(consumed, wire.len());
        let packet = packet.unwrap();
        assert_eq!(packet.msg_type, MsgType::Request);
        assert_eq!(packet.opcode, opcode::WRITE_REGISTER);
        assert_eq!(packet.msg_id, 21);
        assert_eq!(packet.payload, payload);
        let fields = TableReader::root(&packet.payload).unwrap();
        assert_eq!(fields.get_u64(6, 0), 0x11127);
        assert_eq!(fields.get_u32(8, 0), 4);
        assert_eq!(fields.get_bytes(10).unwrap(), 2.5_f32.to_le_bytes());
    }

    #[test]
    fn oversized_control_length_is_skipped_not_awaited() {
        let mut bogus = ControlPacket::request(1, opcode::GET_VERSION, Vec::new()).encode();
        bogus[0x0C..0x10].copy_from_slice(&(64u32 << 20).to_le_bytes());
        let good = ControlPacket::request(2, opcode::GET_VERSION, vec![9; 4]).encode();
        bogus.extend_from_slice(&good);
        let (consumed, packet) = try_parse_control_packet(&bogus);
        assert_eq!(consumed, bogus.len());
        assert_eq!(packet.unwrap().msg_id, 2);
    }

    #[test]
    fn json_rpc_reads_flatbuffer_text() {
        let mut builder = Builder::new();
        let json = r#"{"id":7,"jsonrpc":"2.0","method":"GetProjectsCount","params":{}}"#;
        let text = builder.create_string(json);
        builder.start_table();
        builder.add_offset(4, text);
        let root = builder.end_table();
        let mut packet = ControlPacket::request(21, opcode::JSON_RPC, builder.finish(root));
        assert_eq!(packet.json_rpc().as_deref(), Some(json));
        packet.payload.truncate(8);
        assert!(packet.json_rpc().is_none());
    }

    fn image_packet(id: u16, suffix: u8, width: u16, height: u16, image: &[u8]) -> StreamFrame {
        let mut wire = vec![0; 0x80];
        wire[0] = STREAM_SYNC_BYTE;
        wire[5..7].copy_from_slice(&id.to_le_bytes());
        wire[7..9].copy_from_slice(&[b'S', suffix]);
        wire[0x48..0x4c].copy_from_slice(&STREAM_HEADER_MARKER);
        wire[0x4c] = 2;
        wire[0x50..0x58].copy_from_slice(&123u64.to_le_bytes());
        wire[0x66..0x6e].copy_from_slice(&456u64.to_le_bytes());
        wire[0x7b] = 0xe7;
        wire[0x7c..0x7e].copy_from_slice(&width.to_le_bytes());
        wire[0x7e..0x80].copy_from_slice(&height.to_le_bytes());
        wire.extend_from_slice(image);
        let mut trailer = [0; 31];
        trailer[..8].copy_from_slice(&789u64.to_le_bytes());
        wire.extend_from_slice(&trailer);
        wire.push(STREAM_TAIL_BYTE);
        let size = wire.len();
        wire[1..5].copy_from_slice(&(size as u32).to_le_bytes());
        assert!(try_parse_stream_packet(&wire[..size - 1]).1.is_none());
        let (consumed, frame) = try_parse_stream_packet(&wire);
        assert_eq!(consumed, size);
        let frame = frame.unwrap();
        assert_eq!(frame.frame_id, 456);
        assert_eq!(frame.header_timestamp, 123);
        assert_eq!(frame.timestamp, 789);
        assert_eq!(frame.camera_flags, 0xe7);
        frame
    }

    #[test]
    fn raw_color_uses_rgb_channel_order() {
        let frame = image_packet(STREAM_PROTO_500, b'R', 2, 1, &[1, 2, 3, 4, 5, 6]);
        assert!(frame.is_color_camera);
        assert_eq!(frame.primary_channels, 3);
        assert_eq!(frame.image_primary, [3, 2, 1, 6, 5, 4]);
    }

    #[test]
    fn raw_stereo_preserves_eye_order_and_imu() {
        let mut image = vec![30; 1600];
        image[800..].fill(70);
        // Two IMU samples (imu_type=1 => gyro / 65.5, wire order [gz, gy, gx, az, ay, ax, temp, pad])
        let mut imu = [0u8; 48];
        imu[..4].copy_from_slice(&[3, 1, 2, 0]);
        imu[4..12].copy_from_slice(&1_000_000u64.to_le_bytes());
        imu[12..16].copy_from_slice(&200u32.to_le_bytes());
        // Sample 0: gz=655 (10 dps), gx=-131 (-2 dps), az=8192 (+1g), ax=-8192 (-1g), temp=1280 (+35 C)
        imu[16..18].copy_from_slice(&655i16.to_le_bytes());
        imu[20..22].copy_from_slice(&(-131i16).to_le_bytes());
        imu[22..24].copy_from_slice(&8192i16.to_le_bytes());
        imu[26..28].copy_from_slice(&(-8192i16).to_le_bytes());
        imu[28..30].copy_from_slice(&1280i16.to_le_bytes());
        // Sample 1: gy=655 (10 dps), ay=4096 (+0.5g)
        imu[34..36].copy_from_slice(&655i16.to_le_bytes());
        imu[40..42].copy_from_slice(&4096i16.to_le_bytes());
        image.extend_from_slice(&imu);

        let frame = image_packet(STREAM_PROTO_507, b'L', 1, 1600, &image);
        assert!(!frame.is_color_camera);
        assert_eq!(frame.height, 800);
        assert_eq!(frame.image_primary, vec![30; 800]);
        assert_eq!(frame.image_secondary, vec![70; 800]);
        assert_eq!(frame.imu_samples.len(), 2);
        let s0 = frame.imu_samples[0];
        assert!((s0.gyro_dps[0] - (-2.0)).abs() < 1e-4);
        assert!((s0.gyro_dps[2] - 10.0).abs() < 1e-4);
        assert_eq!(s0.accel_g, [-1.0, 0.0, 1.0]);
        assert_eq!(s0.temp_raw, 1280);
        assert!((s0.temp_c - 35.0).abs() < 1e-4);
        assert_eq!(s0.imu_type, 1);
        assert_eq!(s0.rate_hz, 200);
        assert_eq!(s0.timestamp, 1_000_000);
        // Sample 1 timestamp advances by 1e9 / 200 = 5_000_000 ns
        let s1 = frame.imu_samples[1];
        assert_eq!(s1.timestamp, 6_000_000);
        assert!((s1.gyro_dps[1] - 10.0).abs() < 1e-4);
        assert_eq!(s1.accel_g, [0.0, 0.5, 0.0]);
    }

    #[test]
    fn side_by_side_stereo_splits_horizontally() {
        // 4x2 side-by-side stereo -> two 2x2 eyes
        let raw = [10, 11, 20, 21, 12, 13, 22, 23];
        let frame = image_packet(STREAM_PROTO_507, b'L', 4, 2, &raw);
        assert_eq!((frame.width, frame.height), (2, 2));
        assert_eq!(frame.image_primary, [10, 11, 12, 13]);
        assert_eq!(frame.image_secondary, [20, 21, 22, 23]);
    }

    #[test]
    fn typed_event_decoders_parse_temperature_battery_and_realtime() {
        // Temperature (0x050002): three f32 fields at slots 4, 6, 8
        let mut b = Builder::new();
        b.start_table();
        b.add_f32(4, 41.5);
        b.add_f32(6, 38.25);
        b.add_f32(8, 35.0);
        let root = b.end_table();
        let pkt = ControlPacket::request(1, opcode::EVENT_TEMPERATURE, b.finish(root));
        assert_eq!(
            pkt.decode_event(),
            Some(TypedScannerEvent::Temperature(TemperatureEvent {
                sensors_c: [41.5, 38.25, 35.0]
            }))
        );

        // Battery (0x050003): u16 @ 4, u32 @ 6, u32 @ 8
        let mut b = Builder::new();
        b.start_table();
        b.add_u16(4, 87);
        b.add_u32(6, 2);
        b.add_u32(8, 12000);
        let root = b.end_table();
        let pkt = ControlPacket::request(2, opcode::EVENT_BATTERY, b.finish(root));
        assert_eq!(
            pkt.decode_event(),
            Some(TypedScannerEvent::Battery(BatteryEvent {
                level: 87,
                status: 2,
                extra: 12000,
            }))
        );

        // Realtime (0x050008): string @ 4
        let pkt = ControlPacket::request(3, opcode::EVENT_REALTIME, build_json_rpc("{\"ok\":true}"));
        assert_eq!(
            pkt.decode_event(),
            Some(TypedScannerEvent::Realtime("{\"ok\":true}".into()))
        );
    }

    #[test]
    fn jpeg_classification_uses_serial_before_pixel_format() {
        let jpeg = include_bytes!("../tests/fixtures/stacked-stereo.jpg");
        let mut stereo_payload = (jpeg.len() as u32).to_le_bytes().to_vec();
        stereo_payload.extend_from_slice(jpeg);
        let stereo = image_packet(STREAM_PROTO_50A, b'L', 8, 1600, &stereo_payload);
        assert!(!stereo.is_color_camera);
        assert_eq!((stereo.primary_channels, stereo.secondary_channels), (1, 1));
        assert_eq!(stereo.height, 800);
        assert_eq!(stereo.image_primary, vec![48; 6400]);
        assert_eq!(stereo.image_secondary, vec![192; 6400]);

        let color = image_packet(STREAM_PROTO_502, b'R', 8, 1600, jpeg);
        assert!(color.is_color_camera);
        assert_eq!(color.primary_channels, 3);
        assert_eq!(color.image_primary.len(), 38400);
        assert!(color.image_secondary.is_empty());
    }
}
