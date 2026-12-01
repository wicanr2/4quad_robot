//! 步態：正弦振盪與關鍵影格。
//!
//! 參數取自原廠 MicroPython 程式 `quad.py`（AniPython/quad-mpy，Apache-2.0，衍生自 OttoDIY），
//! 振盪公式沿用 `oscillator.py`：角度 = 90 + O + A·sin(2π·t/T + φ)。
//! 原廠以 30 ms 取樣一次，這裡改成依時間直接計算，控制迴圈多快都可以。

use crate::kinematics::{LEGS, MEASURED};
use crate::{Pose, HOME, JOINTS};

/// 每個關節一組正弦參數，所有關節同一個週期
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Oscillation {
    pub period_ms: u32,
    pub amplitude: [f32; JOINTS],
    pub offset: [f32; JOINTS],
    pub phase_deg: [f32; JOINTS],
}

impl Oscillation {
    /// 從週期開始經過 t_ms 時的姿勢
    pub fn pose_at(&self, t_ms: u64) -> Pose {
        let x = (t_ms % self.period_ms as u64) as f32 / self.period_ms as f32;
        let mut p = HOME;
        for (i, deg) in p.iter_mut().enumerate() {
            let ph = self.phase_deg[i].to_radians();
            *deg += self.offset[i] + self.amplitude[i] * (core::f32::consts::TAU * x + ph).sin();
        }
        p
    }
}

/// 關鍵影格：在 ms 毫秒內從上一個姿勢線性移到 pose
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Keyframe {
    pub ms: u32,
    pub pose: Pose,
}

const fn kf(ms: u32, pose: Pose) -> Keyframe {
    Keyframe { ms, pose }
}

/// 原廠振盪參數：x 為水平關節（index 0、1、4、5），z 為抬腿關節（2、3、6、7）
const fn osc(period_ms: u32, amplitude: Pose, offset: Pose, phase_deg: Pose) -> Oscillation {
    Oscillation { period_ms, amplitude, offset, phase_deg }
}

// forward、backward：x_amp=15、z_amp=15、ap=10、hi=15、front_x=6、t=800
const WALK_A: Pose = [15.0; JOINTS];
const WALK_O: Pose = [4.0, -4.0, -15.0, 15.0, -16.0, 16.0, 15.0, -15.0];
pub const FORWARD: Oscillation = osc(800, WALK_A, WALK_O, [0.0, 0.0, 90.0, 90.0, 180.0, 180.0, 90.0, 90.0]);
pub const BACKWARD: Oscillation = osc(800, WALK_A, WALK_O, [180.0, 180.0, 90.0, 90.0, 0.0, 0.0, 90.0, 90.0]);

// turn_L、turn_R：ap=5、hi=23、t=1000
const TURN_O: Pose = [5.0, -5.0, -23.0, 23.0, -5.0, 5.0, 23.0, -23.0];
pub const TURN_LEFT: Oscillation = osc(1000, WALK_A, TURN_O, [180.0, 0.0, 90.0, 90.0, 0.0, 180.0, 90.0, 90.0]);
pub const TURN_RIGHT: Oscillation = osc(1000, WALK_A, TURN_O, [0.0, 180.0, 90.0, 90.0, 180.0, 0.0, 90.0, 90.0]);

// dance：z_amp=30、hi=20、t=2000
pub const DANCE: Oscillation = osc(
    2000,
    [0.0, 0.0, 30.0, 30.0, 0.0, 0.0, 30.0, 30.0],
    [0.0, 0.0, -20.0, 20.0, 0.0, 0.0, 20.0, -20.0],
    [0.0, 0.0, 0.0, 270.0, 0.0, 0.0, 90.0, 180.0],
);

// front_back：x_amp=30、z_amp=20、ap=15、hi=30、t=1000
pub const FRONT_BACK: Oscillation = osc(
    1000,
    [30.0, 30.0, 20.0, 20.0, 30.0, 30.0, 20.0, 20.0],
    [15.0, -15.0, -30.0, 30.0, -15.0, 15.0, 30.0, -30.0],
    [0.0, 180.0, 270.0, 90.0, 0.0, 180.0, 90.0, 270.0],
);

// moonwalk_L：z_amp=25、o=5、t=2000
pub const MOONWALK: Oscillation = osc(
    2000,
    [0.0, 0.0, 25.0, 25.0, 0.0, 0.0, 25.0, 25.0],
    [0.0, 0.0, -30.0, 30.0, 0.0, 0.0, 30.0, -30.0],
    [0.0, 0.0, 0.0, 80.0, 0.0, 0.0, 160.0, 290.0],
);

// up_down：z_amp=35、ap=10、hi=15、t=2000
pub const UP_DOWN: Oscillation = osc(
    2000,
    [0.0, 0.0, 35.0, 35.0, 0.0, 0.0, 35.0, 35.0],
    [10.0, -10.0, -15.0, 15.0, -10.0, 10.0, 15.0, -15.0],
    [0.0, 0.0, 90.0, 270.0, 180.0, 180.0, 270.0, 90.0],
);

// push_up：z_amp=40、x_amp=45、b=35、t=2000
pub const PUSH_UP: Oscillation = osc(
    2000,
    [0.0, 0.0, 40.0, 40.0, 0.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 0.0, 45.0, -45.0, 35.0, -35.0],
    [0.0, 0.0, 90.0, -90.0, 0.0, 0.0, 0.0, 0.0],
);

// wave_hand：t=2000
pub const WAVE_HAND: Oscillation = osc(
    2000,
    [20.0, 0.0, 0.0, 30.0, 0.0, 0.0, 0.0, 0.0],
    [-50.0, 0.0, 20.0, 60.0, 0.0, 0.0, 0.0, 0.0],
    [0.0; JOINTS],
);

// hide：a=60、b=70、t=2000，振幅為 0，只是維持蹲姿
pub const HIDE: Oscillation = osc(
    2000,
    [0.0; JOINTS],
    [-60.0, 60.0, 70.0, -70.0, 60.0, -60.0, -70.0, 70.0],
    [0.0; JOINTS],
);

// hello：a=50、b=30、c=20、d=70
const HELLO_1: Pose = [40.0, 90.0, 110.0, 70.0, 110.0, 70.0, 20.0, 160.0];
const HELLO_2: Pose = [40.0, 120.0, 110.0, 160.0, 110.0, 70.0, 20.0, 160.0];
const HELLO_3: Pose = [40.0, 60.0, 110.0, 160.0, 110.0, 70.0, 20.0, 160.0];
pub const HELLO: &[Keyframe] = &[
    kf(300, HELLO_1),
    kf(200, HELLO_2),
    kf(200, HELLO_3),
    kf(200, HELLO_2),
    kf(200, HELLO_3),
    kf(200, HELLO_2),
    kf(200, HELLO_3),
    kf(300, HELLO_3),
    kf(200, HOME),
];

// scared：ap=10、hi=40
const SCARED_SIT: Pose = [75.0, 105.0, 50.0, 130.0, 70.0, 110.0, 130.0, 50.0];
const SCARED_JUMP: Pose = [80.0, 100.0, 160.0, 20.0, 120.0, 60.0, 20.0, 160.0];
pub const SCARED: &[Keyframe] = &[kf(600, SCARED_SIT), kf(1000, SCARED_JUMP), kf(1000, SCARED_JUMP)];

pub const HOME_FRAMES: &[Keyframe] = &[kf(500, HOME)];

/// 爬行步態（creep），以逆運動學產生：一個週期分四段，每段只抬一隻腳往前跨，
/// 其餘三隻腳著地、一起往後推，機身因此往前。任何時刻都有三隻腳著地。
/// 沒有先把重心移進支撐三角形，落地行走時可能需要加。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Creep {
    pub period_ms: u32,
    /// 每一步腳尖前後移動的距離（mm）
    pub stride: f32,
    /// 抬腳高度（mm）
    pub lift: f32,
    /// 著地時腳尖的高度（mm，抬腿軸平面以下為負）
    pub z0: f32,
    /// +1 往前走，−1 往後走。往後走是往前走的時間反轉：姿勢序列相同、播放順序相反，
    /// 抬腳順序變成右前 → 右後 → 左前 → 左後。爬行夠慢可視為準靜態，穩定只取決於姿勢，
    /// 所以反轉後一樣穩。前後鏡像（抬腳順序不變、位移取負）在落地測試時原地打轉（docs/04）
    pub dir: f32,
}

/// 抬腳的順序位置：腿 0 左前、1 右前、2 左後、3 右後；順序是左後 → 左前 → 右後 → 右前
pub const CREEP_SLOT: [usize; LEGS] = [1, 3, 0, 2];

impl Creep {
    /// 週期中 t_ms 時四隻腳的（往前位移, 高度）
    pub fn feet_at(&self, t_ms: u64) -> ([f32; LEGS], [f32; LEGS]) {
        let period = self.period_ms as u64;
        let t = if self.dir < 0.0 { (period - t_ms % period) % period } else { t_ms % period };
        let p = t as f32 / self.period_ms as f32;
        let half = self.stride / 2.0;
        let mut fwd = [0.0; LEGS];
        let mut z = [self.z0; LEGS];
        for leg in 0..LEGS {
            let q = (p - CREEP_SLOT[leg] as f32 / LEGS as f32).rem_euclid(1.0);
            let swing = 1.0 / LEGS as f32;
            let x = if q < swing {
                // 抬腳往前跨：位置用餘弦平滑起落，高度走半個正弦
                let u = q / swing;
                z[leg] = self.z0 + self.lift * (core::f32::consts::PI * u).sin();
                -half + self.stride * (1.0 - (core::f32::consts::PI * u).cos()) / 2.0
            } else {
                // 著地往後推
                let v = (q - swing) / (1.0 - swing);
                half - self.stride * v
            };
            fwd[leg] = x;
        }
        (fwd, z)
    }

    /// 週期中 t_ms 時的 8 個關節角度。參數超出可達範圍時回到 HOME（單元測試保證預設參數可達）
    pub fn pose_at(&self, t_ms: u64) -> Pose {
        let (fwd, z) = self.feet_at(t_ms);
        // 抬起的下腿固定往前斜，跨步全程用同一組解（kinematics::inverse_lean）；往後走沿用同一組姿勢
        MEASURED.pose_lean(fwd, z, Some(1.0)).unwrap_or(HOME)
    }
}

/// 站好不動：振幅 0 的振盪，每個週期 4 秒。排在其他動作前面當作延遲，例如等人換接線
pub const HOLD: Oscillation = osc(4000, [0.0; JOINTS], [0.0; JOINTS], [0.0; JOINTS]);

/// 往前爬：每步 20 mm、抬腳 8 mm、4 秒一個週期（四隻腳各走一步）。
/// 著地高度 −52 mm，腿不完全伸直：完全伸直（−55 mm＝L2）是奇異點，腳尖抬 0.5 mm 下腿就要斜出 7 mm，
/// 水平舵機一格跳 10 度以上
pub const WALK: Creep = Creep { period_ms: 4000, stride: 20.0, lift: 8.0, z0: -52.0, dir: 1.0 };
pub const WALK_BACK: Creep = Creep { dir: -1.0, ..WALK };

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    #[test]
    fn forward_matches_vendor_formula() {
        // 原廠：pos = A·sin(phase + φ) + O，寫入 pos + 90
        let p = FORWARD.pose_at(0);
        assert!(close(p[0], 90.0 + 4.0)); // φ=0
        assert!(close(p[2], 90.0 - 15.0 + 15.0)); // φ=90°，sin=1
        assert!(close(p[4], 90.0 - 16.0)); // φ=180°，sin≈0
        let q = FORWARD.pose_at(200); // 四分之一週期
        assert!(close(q[0], 90.0 + 4.0 + 15.0));
        assert!(close(q[2], 90.0 - 15.0)); // sin(π)=0
    }

    #[test]
    fn oscillation_is_periodic() {
        for t in [0u64, 123, 400, 799] {
            let a = DANCE.pose_at(t);
            let b = DANCE.pose_at(t + DANCE.period_ms as u64 * 3);
            for i in 0..JOINTS {
                assert!(close(a[i], b[i]));
            }
        }
    }

    #[test]
    fn all_gaits_stay_within_servo_range() {
        let all = [FORWARD, BACKWARD, TURN_LEFT, TURN_RIGHT, DANCE, FRONT_BACK, MOONWALK, UP_DOWN, PUSH_UP, WAVE_HAND, HIDE];
        for g in all {
            for t in (0..g.period_ms as u64).step_by(10) {
                for d in g.pose_at(t) {
                    assert!((0.0..=180.0).contains(&d), "{d} out of range");
                }
            }
        }
    }

    #[test]
    fn creep_is_reachable_and_in_range() {
        for g in [WALK, WALK_BACK] {
            for t in (0..g.period_ms as u64).step_by(5) {
                let (fwd, z) = g.feet_at(t);
                let p = MEASURED.pose_lean(fwd, z, Some(1.0)).unwrap_or_else(|| panic!("t={t} fwd={fwd:?} z={z:?}"));
                for d in p {
                    assert!((0.0..=180.0).contains(&d));
                }
            }
        }
    }

    #[test]
    fn creep_is_continuous() {
        // 每 20 ms 的角度變化不超過 4.8 度（240 度/秒的轉速上限）
        for g in [WALK, WALK_BACK] {
            let mut prev = g.pose_at(0);
            for t in (20..=2 * g.period_ms as u64).step_by(20) {
                let p = g.pose_at(t);
                for i in 0..JOINTS {
                    assert!((p[i] - prev[i]).abs() <= 4.8, "dir {} t={t} joint {i}: {} → {}", g.dir, prev[i], p[i]);
                }
                prev = p;
            }
        }
    }

    #[test]
    fn creep_keeps_three_feet_down() {
        for t in (0..WALK.period_ms as u64).step_by(5) {
            let (_, z) = WALK.feet_at(t);
            let lifted = z.iter().filter(|&&h| h > WALK.z0 + 1e-3).count();
            assert!(lifted <= 1, "t={t} z={z:?}");
        }
    }

    #[test]
    fn creep_stance_pushes_back_swing_goes_forward() {
        // 左後腳（腿 2）在第一段抬腳往前，之後著地往後推
        let (f0, _) = WALK.feet_at(0);
        let (f1, z1) = WALK.feet_at(500);
        let (f2, _) = WALK.feet_at(999);
        assert!(f1[2] > f0[2] && f2[2] > f1[2] && z1[2] > WALK.z0);
        let (f3, _) = WALK.feet_at(2000);
        let (f4, _) = WALK.feet_at(3000);
        assert!(f4[2] < f3[2]);
        // 往後走是時間反轉：t 時的姿勢等於往前走 period − t 時的姿勢
        for t in [0u64, 1, 500, 750, 1999, 3000, 3999] {
            let tb = (WALK.period_ms as u64 - t) % WALK.period_ms as u64;
            assert_eq!(WALK_BACK.feet_at(t), WALK.feet_at(tb), "t={t}");
            assert_eq!(WALK_BACK.pose_at(t), WALK.pose_at(tb), "t={t}");
        }
        // 往後走時抬起的腳往後移：右前（腿 1）在往後走的第一段抬腳
        let (b1, z1) = WALK_BACK.feet_at(400);
        let (b2, _) = WALK_BACK.feet_at(600);
        assert!(z1[1] > WALK.z0 && b2[1] < b1[1], "{b1:?} {b2:?}");
        // 週期首尾連續
        let (e, _) = WALK.feet_at(WALK.period_ms as u64 - 1);
        for leg in 0..LEGS {
            assert!((e[leg] - f0[leg]).abs() < 0.2, "leg {leg}");
        }
    }

    #[test]
    fn keyframe_sequences_end_where_vendor_ends() {
        assert_eq!(HELLO.last().unwrap().pose, HOME);
        assert_eq!(HELLO.iter().map(|k| k.ms).sum::<u32>(), 2000);
        assert_eq!(SCARED.iter().map(|k| k.ms).sum::<u32>(), 2600);
    }
}
