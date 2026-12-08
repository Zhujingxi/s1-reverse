# Bambu Lab S1 protocol observations

Measured over USB SuperSpeed on `TFA6A1900984`, firmware `01.01.00.00`, FPGA `V10041_261022_11:0:0`, XML `V3000`. The Windows reference was Bambu Scan `01.00.00.50`.

## USB and camera stream

| Interface | Endpoints | Framing |
| --- | --- | --- |
| 0 | `0x01` OUT, `0x81` IN | `DD 00 FF 55 SKKJ` through `JKKS`, little-endian header and FlatBuffers payload |
| 1 | `0x02` OUT, `0x82` IN | Same control envelope for the event interface |
| 2 | `0x83` IN | `AA` sync, little-endian length and protocol ID, `55 FF 00 CC` at `0x48`, `BB` tail |

All six combinations of `Scan (0)` and `Photogrammetry (1)` with the three image modes produced the following. The work modes read back as written and shared the same stream layout in these trials.

| Image mode | Stereo | Color | IMU |
| --- | --- | --- | --- |
| RawImage `0` | `0x0507`, stacked `1920×2400` Gray8 | `0x0500`, `2048×1536` BGR24 on the wire | 200 Hz on stereo |
| Jpeg `6` | `0x050A`, stacked `1920×2400` JPEG | `0x0502`, `2048×1536` JPEG | 200 Hz on stereo |
| JpegGray `7` | `0x050A`, stacked `1920×2400` JPEG | No color packets observed | 200 Hz on stereo |

Stereo JPEGs in both modes had three equal channels. The decoder requests luma and returns `1920×1200` Gray8 per eye. It returns RGB24 for both color paths. Downsampling raw and JPEG color frames to `32×24` and swapping raw red and blue reduced the per-channel mean absolute difference from `37.28 / 3.39 / 31.31` to `1.34 / 3.39 / 5.38` on the fixed scene. The codec retains length-prefixed Zstd and legacy interleaved `0x0502` parsing for earlier callers. Live captures contained neither path.

| Byte offset | Observed field |
| --- | --- |
| `0x01` | `u32` packet length including framing |
| `0x05` | `u16` protocol ID |
| `0x07` | 64-byte serial, where `L` identifies stereo and `R` identifies color |
| `0x4C` | `u32` pixel format, observed `0` for raw stereo, `2` for raw color and stereo JPEG, and `3` for color JPEG |
| `0x50` | `u64` header clock, zero in captured raw color and a separate clock in raw stereo |
| `0x66` | `u64` frame ID (8 bytes, verified in `sss_io.dll` `ParseFrameStream500/507`) |
| `0x7B` | Camera flags, observed `00`, `0F`, `1F` |
| `0x7C`, `0x7E` | `u16` width and height (`width > height` splits side-by-side per row; `height >= width` splits top/bottom) |
| `0x80` | Raw pixels, JPEG bytes (`0x0502`), or a `u32` JPEG length followed by JPEG bytes (`0x050A`) |
| 32 bytes before packet end | First byte of the 31-byte trailer. Its first `u64` is the shared capture clock. |

Stereo and color packets of one trigger carry the same frame ID and trailer clock (nanoseconds). The raw color header clock at `0x50` alternated between two fixed values, so it is not usable as a timestamp. Frame IDs restart from a small number after triggering resumes; the first packet after a resume can still carry the previous sequence's next ID.

`TriggerFrameRateSet` read back as 17 for requests of 5–17 and 25 for requests of 25–60, in raw and JPEG. Raw mode at 25 FPS delivered about 12.5 stereo and 25 color packets per second at roughly 280 MB/s. JPEG delivered the requested rate for both.

Stereo payloads place a `03 <imu_type>` IMU block between the image and trailer (`imu_type = 1` or `2`). The block contains `u16` count, `u64` block timestamp (ns), `u32` rate (`rate_hz`), then `count` 16-byte samples. Verified directly from `sss_io.dll` (`ParseFrameStream507Protocol` / `ParseFrameStream50AProtocol`), each 16-byte sample contains eight little-endian `i16` fields in order `[gyro_z, gyro_y, gyro_x, accel_z, accel_y, accel_x, temp_raw, pad]`:
- `gyro_dps = raw / 65.5` (`imu_type == 1`, ±500 °/s) or `raw / 32.8` (`imu_type == 2`, ±1000 °/s)
- `accel_g = raw / 8192.0` (±4 g)
- `temp_c = temp_raw / 128.0 + 25.0` (°C)
- Per-sample timestamp: `block_timestamp + sample_index * (1_000_000_000 / rate_hz)`

At 17 FPS each block held 10–11 samples and block clocks advanced about 59.7 ms (~185 samples/s effective rate). The first block after triggering starts held a backlog of about 394 samples. Short transitions can deliver packets from the previous mode. The probe waits for USB traffic to drain before measuring each mode.

## Projectors and fill lights

Measured with the scanner fixed, raw scan with `TriggerFrameRateSet=10` (read back as 17), `EnableInterleavedExposure=0`, `GrayGroupNum=1`, `ColorGroupNum=1`. Only the selected light had a nonzero exposure in each capture. Each cell reports the mean and 99.9th percentile of the signed per-byte delta against a dark frame. Color statistics combine all three channels.

| Light | Mask | Exposure register and pulse | Left mean / p99.9 | Right mean / p99.9 | RGB mean / p99.9 |
| --- | --- | --- | --- | --- | --- |
| Blue parallel | `LaserEnableFlag=0x04` | `BlueParallelLaserExposureUS` 300 µs | +0.15 / +9 | +0.14 / +9 | +0.43 / +56 |
| Blue cross, both banks | `LaserEnableFlag=0x03` | `BlueCrossLaserExposureUS` 300 µs | +2.87 / +57 | +2.81 / +62 | +3.12 / +181 |
| Blue single | `LaserEnableFlag=0x20` | `BlueSingleLaserExposureUS` 300 µs | +0.24 / +61 | +0.22 / +62 | +0.23 / +142 |
| NIR/VCSEL speckle | `LaserEnableFlag=0x08` | `VcselLaserExposureUS` 300 µs | +3.59 / +22 | +3.02 / +18 | +0.03 / +26 |
| White fill | `LEDChannelEN=0x08` | `WhiteLEDExposureUS` 800 µs | +0.77 / +4 | +0.82 / +4 | +6.92 / +35 |
| Blue fill | `LEDChannelEN=0x08` | `BlueLEDExposureUS` 800 µs | +0.02 / +3 | +0.01 / +3 | +6.31 / +60 |
| IR fill | `LEDChannelEN=0x02` | `InfraredLEDExposureUS` 800 µs | +0.86 / +4 | +0.81 / +4 | +0.02 / +26 |

The cross banks respond to individual bits `0x01` and `0x02`. A wider mask sweep also found a `0x0200` response resembling bank `0x02` with several exposure registers enabled. `BlueLaserExposureUS` produced visible single, parallel, and bank `0x01` cross patterns with the corresponding masks. `InfraredLaserExposureUS` had no measurable isolated illumination at the tested pulse and masks. The two `LaserGroupType` values and all eight `LaserGroupMode` values accepted writes. The observed masks and pulse widths stayed zero during those group trials, and the group commit returned status `1`. The four `Blue*ExpoScalex1000` registers accepted `950` and read it back. Their optical scaling was outside the fixed-scene tests.

### Changing registers while streaming

Tested with `TriggerEN=1`, raw 17 FPS, by writing registers and capturing consecutive stereo pairs.

| Change while streaming | Result |
| --- | --- |
| `LaserEnableFlag`, all six laser pulse registers | Status 0, no frame-ID gaps. The new pattern appeared after up to three in-flight frames with the old pattern, then one dark frame while the SDK cleared the mask. In 100 switches across all four modes, every new pattern was visible by the fifth frame. |
| `VcselLaserExposureUS` 300 → 1000 → 100 µs with mask set | Left p99.9 25 → 75 → 11 within three frames. |
| `LEDChannelEN`, LED pulse registers | Status 0, no gaps. IR fill at 800 and 2500 µs raised left mean by 0.85 and 2.7. |
| `WorkMode` | Stream continued. |
| `ImageMode` alone, `TriggerFrameRateSet` alone | Stream continued with the new encoding or rate. |
| `ImageMode` then `TriggerFrameRateSet` (raw 25 → JPEG 17) | `TriggerEN` still read 1, but no further packets arrived in three of three trials. Writing `TriggerEN` 0 then 1 restored the stream. |
| Same change with `TriggerEN` 0 → writes → 1 | Stream resumed in the new mode within about 0.6 s in every trial. |

The SDK therefore writes illumination and camera settings live, and wraps image mode, frame rate and whole presets in a pause and resume.

## Control and events

| Feature | Result on `01.01.00.00` |
| --- | --- |
| `GetVersion` `0x010001` | Returns app, FPGA and XML versions. |
| File list, info, chunks `0x0B0001`–`0x0B0003` | `camera2.xml` loads 60 registers. Both calibration DB names were queried and downloaded. The list also contains `Set.lic` and three log/archive names. |
| Register read/write `0x0C0001` / `0x0C0002` | Verified stereo and color gain, gamma, black level, color contrast/brightness/saturation/hue, `LaserLumen`, `LedColor`, group counts and blue exposure scaling. The SDK exposes `LaserLumen` as a distance-indicator setting. The trial verified read-back. |
| `Gain` `0x5020` | Setting enum `2` set both gains to `2.0`. Enum `0` set both to `1.0`. Use `GrayGain` and `ColorGain` for separate values. |
| Trigger `0x0006` | Disable `0` and Continue `1` worked. PreEnable `2` timed out in the initial test. OneFrame `3` returned status `1`. On-demand SDK capture uses temporary Continue. |
| Group and alarm commands | `LaserExposureDuration` `0x5016`, `GroupRegWrite` `0x500A` and `ScanAlarmBeepEN` `0x5002` returned status `1` on the tested writes. |
| `GetLastUseTime` `0x010006` | Status `0` with an empty FlatBuffer, returned by the SDK as `None`. |
| `GetDeviceInfo` `0x010002`, `Heartbeat` `0x000002` | No response to the tested inputs. Heartbeat variants were sent over both control and event interfaces. |
| Unsolicited control `0x0D0001` | The scanner sends request envelopes on `0x81` containing JSON-RPC 2.0 `GetProjectsCount` calls with empty `params`. FlatBuffer slot `4` contains the JSON string. The SDK exposes the string through `ControlPacket::json_rpc()` and queues the request via `poll_events()`. |
| Dedicated events | No packets observed on `0x82` during the trials, which did not include a physical button press. |

The DLL references register `EventButton (0x050001)`, `EventTemperature (0x050002)`, `EventBattery (0x050003)`, `EventGravity (0x050004)`, `EventUpgrade (0x050005)`, `EventRealtime (0x050008)`, and `SetSystemTime (0x010008)`. `sss_io.dll` includes USB heartbeat logic. `scan_device.dll` contains `DeviceProtoMQLite` and separate `tscan2` references for screen, capabilities and Wi-Fi. The bundled T1 preset advertises a 3.5-inch screen. Screen, capabilities, Wi-Fi status/scan, clock writes, and event payloads have no confirmed S1 USB mapping. The existing low-level APIs include `trigger_one_frame`, `commit_group_registers`, `set_alarm_beep`, and `reset_camera`. Release presets use the verified trigger and register paths.

## Factory calibration

`ScanSet.db` was empty. `ModifiableSet.db` was a 2,383,872-byte SQLite database with schema `0.0.1`. `read_calibration()` downloads it into a temporary file and returns the stored serial, schema version, two calibration reports, three laser plane reports, one IMU report, and 81 named optical BLOBs. `Calibration::from_file()` opens a saved database read-only. Report timestamps come from the SQLite rows. Report JSON is preserved verbatim. The IMU JSON contains axis, bias and scale fields for both sensors plus an `extr_paras` quaternion and translation.

The optical records include `intrinsic_ori`, `extrinsic`, `undistortion_param`, `laser_plane`, and `ilaser_plane`; the last two are each 1,145,344 bytes. Camera index 0 and 1 are the stereo eyes, 2 is color and -1 is rig-level; `auxiliary_light` is 0 or 1. Every `device_config.config_value` BLOB is encrypted with **AES-256-CBC (PKCS#7 padding)** by `sss::encrypt::CipherImp` (`sss_sdk_speckle.dll`) using fixed key `T0aB9TwhTZA1Zbn07X2XcItYK3tJjbkK` and IV `wUCFlJlagSCH+Zs5` (which explains why records with identical leading plaintext share the exact same first 16-byte ciphertext block). Auxiliary `MyCipher` files (`encipher_incipher.dll`) use **AES-128-ECB** with key `bfb7f87c104sa7et` and a 16-byte space-padded trailing block.

All 81/81 `ModifiableSet.db` optical records decrypt cleanly with `bambu_s1::aes::decrypt_s1_config_blob`. Binary optical records are FlatBuffers carrying:
- `intrinsic` / `intrinsic_ori`: slot 4 = serial string, slot 6 = `u32` camera index, slot 8 = `[f64; 4]` in order `[fx, cx, fy, cy]` (`Calibration::intrinsics`)
- `extrinsic`: slot 4 = serial string, slot 6 = `[f64; 9]` row-major 3×3 rotation matrix `R`, slot 8 = `[f64; 3]` translation vector `T` in mm (`Calibration::extrinsics`)
- `undistortion_param`: slot 4 = serial string, slot 6 = `u32` camera index, slot 8 = `Vec<f64>` 8-coefficient rational distortion (`Calibration::distortion`)
- `laser_plane` / `ilaser_plane`: 4-slot FlatBuffer (1,145,328 bytes decrypted) accessible via `OpticalRecord::decrypt()`

`Calibration::from_file()` also reads `meta_info`, `common_config`, and counts rows in `rgf`, `boards`, `bars`, and `scale_ruler`. Factory data stays outside the repository.
