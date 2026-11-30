//! 步態：正弦振盪與關鍵影格。
//!
//! 參數取自原廠 MicroPython 程式 `quad.py`（AniPython/quad-mpy，Apache-2.0，衍生自 OttoDIY），
//! 振盪公式沿用 `oscillator.py`：角度 = 90 + O + A·sin(2π·t/T + φ)。
//! 原廠以 30 ms 取樣一次，這裡改成依時間直接計算，控制迴圈多快都可以。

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
    fn keyframe_sequences_end_where_vendor_ends() {
        assert_eq!(HELLO.last().unwrap().pose, HOME);
        assert_eq!(HELLO.iter().map(|k| k.ms).sum::<u32>(), 2000);
        assert_eq!(SCARED.iter().map(|k| k.ms).sum::<u32>(), 2600);
    }
}
