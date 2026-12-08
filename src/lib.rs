pub mod aes;
pub mod calibration;
pub mod flatbuf;
pub mod protocol;
pub mod regmap;
pub mod scanner;
pub mod usb;

pub use calibration::{
    Calibration, CalibrationReport, CameraExtrinsics, CameraIntrinsics, ImuCalibration,
    LensDistortion, OpticalRecord,
};
pub use protocol::{
    BatteryEvent, ButtonEvent, GravityEvent, GravityItem, ImuSample, TemperatureEvent,
    TypedScannerEvent, UpgradeEvent, UpgradeItem, VersionComponent,
};
pub use regmap::{RegEnumItem, RegValueType, RegisterEntry};
pub use scanner::{
    BambuS1, BlueExpoScale, Camera, CameraBuffer, CameraSettings, ColorTuning, FrameBundle,
    FrameReceiver, HardwareFps, IlluminationConfig, ImageMode, IndicatorLedColor,
    InterleavedExposureConfig, LaserChannel, LaserGroupMode, LaserGroupType, LaserMask, LaserMode,
    LedChannel, LedMask, RegisterValue, ScanPreset, ScannerEvent, StreamFrameEvent, StreamStats,
    Telemetry, TriggerMode, WireLogEntry, WorkMode, IMU_CAPACITY,
};
pub use usb::{enumerate_s1_devices, Channel, UsbDeviceSummary, BAMBU_S1_PID, BAMBU_S1_VID};

use std::sync::{Mutex, MutexGuard, PoisonError};

/// Lock a mutex, recovering the inner value if another thread panicked while holding it.
pub(crate) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}
