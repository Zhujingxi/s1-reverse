//! Read-only access and pure-Rust decryption for Bambu Lab S1 factory calibration (`ModifiableSet.db`).

use crate::aes;
use crate::flatbuf::TableReader;
use crate::BambuS1;
use anyhow::{ensure, Context, Result};
use sqlite_read::{Db, Row, Value};
use std::collections::BTreeMap;
use std::{io::Write, path::Path};

/// Contents of the scanner's factory calibration database (`ModifiableSet.db`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Calibration {
    pub serial: Option<String>,
    pub schema_version: Option<String>,
    /// All key-value entries from `meta_info`.
    pub meta_info: BTreeMap<String, String>,
    /// All key-value entries from `common_config` (when present).
    pub common_config: BTreeMap<String, String>,
    pub reports: Vec<CalibrationReport>,
    pub laser_plane_reports: Vec<CalibrationReport>,
    pub imu_reports: Vec<CalibrationReport>,
    /// Factory optical configuration rows (`device_config`: intrinsics, extrinsics,
    /// undistortion maps/parameters, laser planes, temperature compensation, etc.).
    ///
    /// Use [`OpticalRecord::decrypt`] or [`Calibration::decrypted_optical_record`] to decrypt
    /// the AES-256-CBC payload (`sss::encrypt::CipherImp`).
    pub optical_records: Vec<OpticalRecord>,
    /// Optional accessory / plate / bar / scale-ruler / RGF rows if populated in the DB.
    pub extra_tables: BTreeMap<String, usize>,
}

/// One row of a report table. `json` is preserved verbatim.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CalibrationReport {
    pub timestamp: i64,
    pub json: Option<String>,
}

/// One `device_config` row.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpticalRecord {
    pub name: String,
    pub camera_index: Option<i64>,
    pub auxiliary_light: Option<i64>,
    /// Raw AES-256-CBC ciphertext as stored in `ModifiableSet.db`.
    pub bytes: Vec<u8>,
}

impl OpticalRecord {
    /// Decrypt this `device_config` BLOB using the S1 factory AES-256-CBC key and IV
    /// (`sss::encrypt::CipherImp`).
    pub fn decrypt(&self) -> Result<Vec<u8>> {
        aes::decrypt_s1_config_blob(&self.bytes)
            .with_context(|| format!("Decrypting optical record '{}'", self.name))
    }

    /// Decrypt this BLOB and interpret the plaintext as UTF-8 text (e.g. JSON or XML).
    pub fn decrypt_text(&self) -> Result<String> {
        let plain = self.decrypt()?;
        String::from_utf8(plain)
            .with_context(|| format!("Optical record '{}' is not valid UTF-8", self.name))
    }

    /// Decrypt this BLOB and reinterpret the plaintext bytes as little-endian `f64` values
    /// when the decrypted length is a multiple of 8 bytes.
    pub fn decrypt_f64_le(&self) -> Result<Vec<f64>> {
        let plain = self.decrypt()?;
        ensure!(
            plain.len().is_multiple_of(8),
            "Decrypted '{}' length {} is not a multiple of 8 bytes",
            self.name,
            plain.len()
        );
        Ok(plain
            .as_chunks::<8>()
            .0
            .iter()
            .copied()
            .map(f64::from_le_bytes)
            .collect())
    }
}

/// Decoded factory pinhole camera intrinsics from decrypted `intrinsic` / `intrinsic_ori` FlatBuffers.
///
/// Verified wire layout in the decrypted FlatBuffer:
/// - slot 4: scanner serial string
/// - slot 6: `u32` camera index (`0` = left IR, `1` = right IR, `2` = RGB color)
/// - slot 8: `[f64; 4]` in order **`[fx, cx, fy, cy]`**
#[derive(Debug, Clone, PartialEq)]
pub struct CameraIntrinsics {
    pub serial: String,
    pub camera_index: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

impl CameraIntrinsics {
    /// Standard 3×3 pinhole camera matrix `K` in row-major order.
    pub const fn matrix_3x3(&self) -> [[f64; 3]; 3] {
        [
            [self.fx, 0.0, self.cx],
            [0.0, self.fy, self.cy],
            [0.0, 0.0, 1.0],
        ]
    }
}

/// Decoded factory rigid transform (`R`, `T`) from a decrypted `extrinsic` FlatBuffer.
///
/// Verified wire layout in the decrypted FlatBuffer:
/// - slot 4: scanner serial string
/// - slot 6: `[f64; 9]` row-major 3×3 orthonormal rotation matrix `R`
/// - slot 8: `[f64; 3]` translation vector `T` in millimeters
#[derive(Debug, Clone, PartialEq)]
pub struct CameraExtrinsics {
    pub serial: String,
    pub rotation: [[f64; 3]; 3],
    pub translation_mm: [f64; 3],
}

impl CameraExtrinsics {
    /// Euclidean baseline length `||T||` in millimeters.
    pub fn baseline_mm(&self) -> f64 {
        let [tx, ty, tz] = self.translation_mm;
        (tx * tx + ty * ty + tz * tz).sqrt()
    }
}

/// Decoded factory lens distortion coefficients from a decrypted `undistortion_param` FlatBuffer.
///
/// Verified wire layout in the decrypted FlatBuffer:
/// - slot 4: scanner serial string
/// - slot 6: `u32` camera index
/// - slot 8: `Vec<f64>` (8-coefficient OpenCV rational model `[k1, k2, p1, p2, k3, k4, k5, k6]`)
#[derive(Debug, Clone, PartialEq)]
pub struct LensDistortion {
    pub serial: String,
    pub camera_index: u32,
    pub coeffs: Vec<f64>,
}

/// Parsed IMU factory calibration extracted from `imu_calib_para` JSON.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuCalibration {
    pub timestamp: i64,
    /// Optional 4-element quaternion `[w, x, y, z]` or `[x, y, z, w]` as stored in `extr_paras`.
    pub extr_quaternion: Option<[f64; 4]>,
    /// Optional 3-element translation vector from `extr_paras`.
    pub extr_translation: Option<[f64; 3]>,
    /// Numeric key-value parameters extracted from the report JSON (e.g. bias/scale arrays).
    pub arrays: BTreeMap<String, Vec<f64>>,
    /// Raw JSON preserved verbatim.
    pub raw_json: String,
}

impl Calibration {
    /// Find an optical record. `camera_index` is 0/1 for the stereo eyes, 2 for color and -1
    /// for rig-level records; `auxiliary_light` is 0 or 1.
    pub fn optical_record(
        &self,
        name: &str,
        camera_index: Option<i64>,
        auxiliary_light: Option<i64>,
    ) -> Option<&OpticalRecord> {
        self.optical_records.iter().find(|record| {
            record.name == name
                && record.camera_index == camera_index
                && record.auxiliary_light == auxiliary_light
        })
    }

    /// Find and decrypt an optical record with the factory AES-256-CBC key/IV.
    pub fn decrypted_optical_record(
        &self,
        name: &str,
        camera_index: Option<i64>,
        auxiliary_light: Option<i64>,
    ) -> Result<Option<Vec<u8>>> {
        self.optical_record(name, camera_index, auxiliary_light)
            .map(OpticalRecord::decrypt)
            .transpose()
    }

    /// Return all optical records matching `name` (across camera indices and light modes).
    pub fn optical_records_named<'a>(&'a self, name: &'a str) -> Vec<&'a OpticalRecord> {
        self.optical_records
            .iter()
            .filter(|r| r.name == name)
            .collect()
    }

    /// Decrypt and decode factory camera intrinsics (`intrinsic`, falling back to `intrinsic_ori`).
    ///
    /// `camera_index`: `0` = stereo left IR, `1` = stereo right IR, `2` = RGB color.
    /// `auxiliary_light`: `0` = standard, `1` = auxiliary light mode.
    pub fn intrinsics(
        &self,
        camera_index: i64,
        auxiliary_light: i64,
    ) -> Result<Option<CameraIntrinsics>> {
        let rec = self
            .optical_record("intrinsic", Some(camera_index), Some(auxiliary_light))
            .or_else(|| {
                self.optical_record("intrinsic_ori", Some(camera_index), Some(auxiliary_light))
            });
        rec.map(parse_intrinsics_record).transpose()
    }

    /// Decrypt and decode original factory camera intrinsics (`intrinsic_ori`).
    pub fn intrinsics_ori(
        &self,
        camera_index: i64,
        auxiliary_light: i64,
    ) -> Result<Option<CameraIntrinsics>> {
        self.optical_record("intrinsic_ori", Some(camera_index), Some(auxiliary_light))
            .map(parse_intrinsics_record)
            .transpose()
    }

    /// Decrypt and decode factory rigid extrinsics (`extrinsic`).
    ///
    /// `camera_index`: `-1` = stereo left-to-right rig transform, `2` = color-to-stereo transform.
    pub fn extrinsics(
        &self,
        camera_index: i64,
        auxiliary_light: i64,
    ) -> Result<Option<CameraExtrinsics>> {
        self.optical_record("extrinsic", Some(camera_index), Some(auxiliary_light))
            .map(parse_extrinsics_record)
            .transpose()
    }

    /// Decrypt and decode factory lens distortion coefficients (`undistortion_param`).
    pub fn distortion(
        &self,
        camera_index: i64,
        auxiliary_light: i64,
    ) -> Result<Option<LensDistortion>> {
        self.optical_record(
            "undistortion_param",
            Some(camera_index),
            Some(auxiliary_light),
        )
        .map(parse_distortion_record)
        .transpose()
    }

    /// Parse the most recent IMU calibration report (`imu_calib_para`) into numeric arrays
    /// and extrinsic parameters, if present.
    pub fn parse_imu_calibration(&self) -> Option<ImuCalibration> {
        let report = self
            .imu_reports
            .iter()
            .max_by_key(|r| r.timestamp)
            .or_else(|| self.imu_reports.last())?;
        let raw_json = report.json.as_ref()?.clone();
        let arrays = extract_json_number_arrays(&raw_json);
        let extr_quaternion = arrays
            .get("quaternion")
            .or_else(|| arrays.get("quat"))
            .or_else(|| arrays.get("q"))
            .and_then(|v| v.as_slice().try_into().ok());
        let extr_translation = arrays
            .get("translation")
            .or_else(|| arrays.get("trans"))
            .or_else(|| arrays.get("t"))
            .and_then(|v| v.as_slice().try_into().ok());
        Some(ImuCalibration {
            timestamp: report.timestamp,
            extr_quaternion,
            extr_translation,
            arrays,
            raw_json,
        })
    }

    /// Read the calibration database without modifying the input file.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self> {
        let db = Db::open(path).context("Opening calibration SQLite database")?;
        let meta_info = kv_table(&db, "meta_info", true)?;
        let common_config = kv_table(&db, "common_config", false)?;
        let optical_records = rows(&db, "device_config", |row| {
            let Value::Blob(bytes) = field(&row, "config_value")? else {
                anyhow::bail!("Missing config_value BLOB");
            };
            Ok(OpticalRecord {
                name: field(&row, "config_name")?
                    .as_str()
                    .context("Missing config_name")?
                    .to_owned(),
                camera_index: field(&row, "camera_index")?.as_i64(),
                auxiliary_light: field(&row, "auxiliary_light")?.as_i64(),
                bytes: bytes.to_vec(),
            })
        })?;
        let reports = |table| {
            if db.table(table).is_none() {
                return Ok(Vec::new());
            }
            rows(&db, table, |row| {
                Ok(CalibrationReport {
                    timestamp: field(&row, "timestamp")?
                        .as_i64()
                        .context("Missing report timestamp")?,
                    json: field(&row, "details")?.as_str().map(str::to_owned),
                })
            })
        };

        let mut extra_tables = BTreeMap::new();
        for name in ["rgf", "boards", "bars", "scale_ruler"] {
            if let Some(table) = db.table(name) {
                let mut scan = db.scan(table)?;
                let mut count = 0usize;
                while scan.next_row()?.is_some() {
                    count += 1;
                }
                extra_tables.insert(name.to_owned(), count);
            }
        }

        let calibration = Self {
            serial: meta_info.get("serial").cloned(),
            schema_version: meta_info.get("version").cloned(),
            meta_info,
            common_config,
            reports: reports("calibration_report")?,
            laser_plane_reports: reports("calibration_report_laserplane")?,
            imu_reports: reports("imu_calib_para")?,
            optical_records,
            extra_tables,
        };
        ensure!(
            !db.is_stale()?,
            "Calibration database changed while reading"
        );
        Ok(calibration)
    }
}

fn parse_intrinsics_record(rec: &OpticalRecord) -> Result<CameraIntrinsics> {
    let plain = rec.decrypt()?;
    let tr = TableReader::root(&plain)
        .with_context(|| format!("'{}' is not a valid FlatBuffer", rec.name))?;
    let serial = tr.get_string(4).unwrap_or_default();
    let camera_index = tr.get_u32(6, 0);
    let vals = tr
        .get_f64_vec(8)
        .with_context(|| format!("'{}' missing intrinsics f64 vector at slot 8", rec.name))?;
    ensure!(
        vals.len() >= 4,
        "'{}' expected at least 4 intrinsics doubles [fx, cx, fy, cy], got {}",
        rec.name,
        vals.len()
    );
    Ok(CameraIntrinsics {
        serial,
        camera_index,
        fx: vals[0],
        cx: vals[1],
        fy: vals[2],
        cy: vals[3],
    })
}

fn parse_extrinsics_record(rec: &OpticalRecord) -> Result<CameraExtrinsics> {
    let plain = rec.decrypt()?;
    let tr = TableReader::root(&plain)
        .with_context(|| format!("'{}' is not a valid FlatBuffer", rec.name))?;
    let serial = tr.get_string(4).unwrap_or_default();
    let r = tr
        .get_f64_vec(6)
        .with_context(|| format!("'{}' missing rotation f64 vector at slot 6", rec.name))?;
    let t = tr
        .get_f64_vec(8)
        .with_context(|| format!("'{}' missing translation f64 vector at slot 8", rec.name))?;
    ensure!(
        r.len() == 9,
        "'{}' expected 9 rotation doubles, got {}",
        rec.name,
        r.len()
    );
    ensure!(
        t.len() == 3,
        "'{}' expected 3 translation doubles, got {}",
        rec.name,
        t.len()
    );
    Ok(CameraExtrinsics {
        serial,
        rotation: [[r[0], r[1], r[2]], [r[3], r[4], r[5]], [r[6], r[7], r[8]]],
        translation_mm: [t[0], t[1], t[2]],
    })
}

fn parse_distortion_record(rec: &OpticalRecord) -> Result<LensDistortion> {
    let plain = rec.decrypt()?;
    let tr = TableReader::root(&plain)
        .with_context(|| format!("'{}' is not a valid FlatBuffer", rec.name))?;
    let serial = tr.get_string(4).unwrap_or_default();
    let camera_index = tr.get_u32(6, 0);
    let coeffs = tr
        .get_f64_vec(8)
        .with_context(|| format!("'{}' missing distortion f64 vector at slot 8", rec.name))?;
    Ok(LensDistortion {
        serial,
        camera_index,
        coeffs,
    })
}

fn kv_table(db: &Db, name: &str, required: bool) -> Result<BTreeMap<String, String>> {
    if db.table(name).is_none() {
        ensure!(!required, "Missing {name} table");
        return Ok(BTreeMap::new());
    }
    let pairs = rows(db, name, |row| {
        Ok((
            field(&row, "key")?.as_str().map(str::to_owned),
            field(&row, "value")?.as_str().map(str::to_owned),
        ))
    })?;
    let mut map = BTreeMap::new();
    for (k, v) in pairs {
        if let (Some(k), Some(v)) = (k, v) {
            map.insert(k, v);
        }
    }
    Ok(map)
}

fn rows<T>(db: &Db, name: &str, parse: impl Fn(Row<'_>) -> Result<T>) -> Result<Vec<T>> {
    let table = db
        .table(name)
        .with_context(|| format!("Missing {name} table"))?;
    let mut rows = db.scan(table)?;
    let mut output = Vec::new();
    while let Some(row) = rows.next_row().with_context(|| name.to_owned())? {
        output.push(parse(row).with_context(|| name.to_owned())?);
    }
    Ok(output)
}

fn field<'a>(row: &Row<'a>, name: &str) -> Result<Value<'a>> {
    Ok(row
        .get_by_name(name)
        .with_context(|| format!("Missing {name} column"))??)
}

/// Lightweight zero-dependency extractor for `"key": [num, num, ...]` arrays in calibration JSON.
fn extract_json_number_arrays(json: &str) -> BTreeMap<String, Vec<f64>> {
    let mut out = BTreeMap::new();
    let bytes = json.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] != b'"' {
            i += 1;
            continue;
        }
        let key_start = i + 1;
        i += 1;
        while i < bytes.len() && bytes[i] != b'"' {
            if bytes[i] == b'\\' && i + 1 < bytes.len() {
                i += 2;
            } else {
                i += 1;
            }
        }
        if i >= bytes.len() {
            break;
        }
        let key = &json[key_start..i];
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b':' {
            continue;
        }
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'[' {
            continue;
        }
        let arr_start = i + 1;
        if let Some(rel_end) = json[arr_start..].find(']') {
            let inner = &json[arr_start..arr_start + rel_end];
            if !inner.contains('[') && !inner.contains('{') {
                let nums: Option<Vec<f64>> = inner
                    .split(',')
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(|s| s.parse::<f64>().ok())
                    .collect();
                if let Some(nums) = nums {
                    if !nums.is_empty() {
                        out.insert(key.to_owned(), nums);
                    }
                }
            }
            i = arr_start + rel_end + 1;
        } else {
            break;
        }
    }
    out
}

impl BambuS1 {
    /// Download and read the first populated calibration database in firmware order.
    pub fn read_calibration(&self) -> Result<Calibration> {
        let files = self.list_files()?;
        for name in ["ModifiableSet.db", "ScanSet.db"] {
            if let Some(file) = files.iter().find(|file| file.file_name == name) {
                let bytes = self.download_file(name, file.file_type)?;
                if bytes.is_empty() {
                    continue;
                }
                let mut scratch = tempfile::NamedTempFile::new()?;
                scratch.write_all(&bytes)?;
                let calibration =
                    Calibration::from_file(scratch.path()).with_context(|| name.to_owned())?;
                if let Some(serial) = &calibration.serial {
                    ensure!(
                        serial == self.serial(),
                        "Calibration belongs to scanner {serial}"
                    );
                }
                return Ok(calibration);
            }
        }
        anyhow::bail!("Scanner has no populated calibration database")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn optical_record_decrypts_s1_aes256_cbc_payload() {
        let plain = b"{\"fx\":1820.25,\"fy\":1820.5,\"cx\":960.0,\"cy\":600.0}";
        let cipher =
            aes::aes_cbc_encrypt(&aes::S1_CALIB_AES256_KEY, &aes::S1_CALIB_AES256_IV, plain)
                .unwrap();
        let rec = OpticalRecord {
            name: "intrinsic_ori".into(),
            camera_index: Some(0),
            auxiliary_light: Some(0),
            bytes: cipher,
        };
        assert_eq!(rec.decrypt().unwrap(), plain);
        assert_eq!(
            rec.decrypt_text().unwrap(),
            std::str::from_utf8(plain).unwrap()
        );
    }

    #[test]
    fn imu_calibration_extracts_extrinsics_and_bias_arrays() {
        let json = r#"{
            "gyro_bias": [0.01, -0.02, 0.03],
            "extr_paras": {
                "quaternion": [1.0, 0.0, 0.0, 0.0],
                "translation": [12.5, -3.2, 4.1]
            }
        }"#;
        let cal = Calibration {
            serial: Some("TEST".into()),
            schema_version: Some("0.0.1".into()),
            meta_info: BTreeMap::new(),
            common_config: BTreeMap::new(),
            reports: Vec::new(),
            laser_plane_reports: Vec::new(),
            imu_reports: vec![CalibrationReport {
                timestamp: 42,
                json: Some(json.into()),
            }],
            optical_records: Vec::new(),
            extra_tables: BTreeMap::new(),
        };
        let imu = cal.parse_imu_calibration().unwrap();
        assert_eq!(imu.extr_quaternion, Some([1.0, 0.0, 0.0, 0.0]));
        assert_eq!(imu.extr_translation, Some([12.5, -3.2, 4.1]));
        assert_eq!(
            imu.arrays.get("gyro_bias").map(Vec::as_slice),
            Some(&[0.01, -0.02, 0.03][..])
        );
    }

    #[test]
    fn encrypted_flatbuffer_intrinsics_extrinsics_and_distortion_decode() {
        use crate::flatbuf::Builder;
        let enc = |fb: Vec<u8>| {
            aes::aes_cbc_encrypt(&aes::S1_CALIB_AES256_KEY, &aes::S1_CALIB_AES256_IV, &fb).unwrap()
        };

        let mut b = Builder::new();
        let sn = b.create_string("TESTSN");
        let vals = b.create_f64_vector(&[1559.1, 1032.4, 1558.9, 768.4]);
        b.start_table();
        b.add_offset(4, sn);
        b.add_u32(6, 2);
        b.add_offset(8, vals);
        let root = b.end_table();
        let intr_rec = OpticalRecord {
            name: "intrinsic_ori".into(),
            camera_index: Some(2),
            auxiliary_light: Some(0),
            bytes: enc(b.finish(root)),
        };

        let mut b = Builder::new();
        let sn = b.create_string("TESTSN");
        let rot = b.create_f64_vector(&[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        let trans = b.create_f64_vector(&[-120.0, 0.0, 0.0]);
        b.start_table();
        b.add_offset(4, sn);
        b.add_offset(6, rot);
        b.add_offset(8, trans);
        let root = b.end_table();
        let extr_rec = OpticalRecord {
            name: "extrinsic".into(),
            camera_index: Some(-1),
            auxiliary_light: Some(0),
            bytes: enc(b.finish(root)),
        };

        let mut b = Builder::new();
        let sn = b.create_string("TESTSN");
        let dist = b.create_f64_vector(&[-0.03, 0.14, 0.0002, 0.0001, 0.0, 0.0, 0.0, 0.0]);
        b.start_table();
        b.add_offset(4, sn);
        b.add_u32(6, 2);
        b.add_offset(8, dist);
        let root = b.end_table();
        let dist_rec = OpticalRecord {
            name: "undistortion_param".into(),
            camera_index: Some(2),
            auxiliary_light: Some(0),
            bytes: enc(b.finish(root)),
        };

        let cal = Calibration {
            serial: Some("TESTSN".into()),
            schema_version: Some("0.0.1".into()),
            meta_info: BTreeMap::new(),
            common_config: BTreeMap::new(),
            reports: Vec::new(),
            laser_plane_reports: Vec::new(),
            imu_reports: Vec::new(),
            optical_records: vec![intr_rec, extr_rec, dist_rec],
            extra_tables: BTreeMap::new(),
        };

        let k = cal.intrinsics(2, 0).unwrap().unwrap();
        assert_eq!((k.fx, k.fy, k.cx, k.cy), (1559.1, 1558.9, 1032.4, 768.4));
        assert_eq!(k.matrix_3x3()[0][2], 1032.4);

        let e = cal.extrinsics(-1, 0).unwrap().unwrap();
        assert!((e.baseline_mm() - 120.0).abs() < 1e-9);
        assert_eq!(e.rotation[0], [1.0, 0.0, 0.0]);

        let d = cal.distortion(2, 0).unwrap().unwrap();
        assert_eq!(d.coeffs.len(), 8);
        assert_eq!(d.coeffs[0], -0.03);
    }
}
