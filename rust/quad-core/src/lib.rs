//! 四足機器人不依賴硬體的核心。韌體與主機端單元測試共用。
//!
//! 關節以 index 0..7 編號，GPIO 對照見 docs/01-device-recon.md。

pub mod gait;
pub mod motion;
pub mod protocol;
pub mod servo;

/// 舵機數量
pub const JOINTS: usize = 8;

/// 8 個關節的角度（度），90 為中立位置
pub type Pose = [f32; JOINTS];

/// 全部關節在 90 度的站姿
pub const HOME: Pose = [90.0; JOINTS];
