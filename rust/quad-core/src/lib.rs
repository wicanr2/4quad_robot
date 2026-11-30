//! 四足機器人不依賴硬體的核心。韌體與主機端單元測試共用。
//!
//! 關節以 index 0..7 編號，GPIO 對照見 docs/01-device-recon.md。

pub mod gait;
pub mod kinematics;
pub mod motion;
pub mod protocol;
pub mod servo;
pub mod settings;

/// 舵機數量
pub const JOINTS: usize = 8;

/// 各 index 的關節名稱。腳位依原廠接線圖（docs/01-device-recon.md「接腳對照」）：
/// hip 在機身旁做水平擺動，leg 在外側負責抬腿。
pub const JOINT_NAMES: [&str; JOINTS] = [
    "front_left_hip",
    "front_right_hip",
    "front_left_leg",
    "front_right_leg",
    "rear_left_hip",
    "rear_right_hip",
    "rear_left_leg",
    "rear_right_leg",
];

/// 8 個關節的角度（度），90 為中立位置
pub type Pose = [f32; JOINTS];

/// 全部關節在 90 度的站姿
pub const HOME: Pose = [90.0; JOINTS];
