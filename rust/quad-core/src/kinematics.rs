//! 單腳正、逆運動學。
//!
//! 模型（README「腳部尺寸」，docs/04-kinematics.md）：
//! - 水平舵機繞垂直軸轉動長 L1 的支架；90 度時支架朝機身正側面。
//! - 抬腿舵機的軸沿著支架、朝機身外側，下腿長 L2 在「前後 × 上下」的平面內擺動；90 度時下腿垂直向下。
//! - 每條腿只有兩個自由度：可以指定腳尖的前後位置與高度，側向位置隨之決定。
//!
//! 座標：機身中心為原點，x 朝前（頭），y 朝左，z 朝上，單位 mm。腳尖高度以抬腿軸所在的水平面為 0，往下為負。
//!
//! 腿的局部座標：a 沿支架朝外，b 朝前。水平舵機轉動 δ（弧度，正值讓支架尖端往前），
//! 抬腿舵機轉動 α（正值讓腳尖往前）：
//!   腳尖 a = L1·cos δ − L2·sin α·sin δ
//!   腳尖 b = L1·sin δ + L2·sin α·cos δ
//!   腳尖 z = −L2·cos α
//! 舵機角度 = 90 + 正負號 × δ（或 α），正負號是「角度變大時腳尖往前」為 +1，往後為 −1，逐顆實測。

use crate::{Pose, JOINTS};

/// 腿的編號：0 左前、1 右前、2 左後、3 右後
pub const LEGS: usize = 4;
/// 每條腿的（水平, 抬腿）舵機 index，依原廠接線圖
pub const LEG_JOINTS: [(usize, usize); LEGS] = [(0, 2), (1, 3), (4, 6), (5, 7)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometry {
    /// 水平擺動軸到抬腿軸（mm）
    pub l1: f32,
    /// 抬腿軸到腳尖（mm）
    pub l2: f32,
    /// 左前與右前水平擺動軸的距離（mm）
    pub w: f32,
    /// 左前與左後水平擺動軸的距離（mm）
    pub d: f32,
    /// 每條腿（水平, 抬腿）舵機的正負號：角度變大時腳尖往前為 +1
    pub sign: [(f32, f32); LEGS],
}

/// 2026-11-30 使用者量測與觀察（README「腳部尺寸」、docs/04）；左後水平（index 4）2026-12-01 觀察。
/// 只有右後水平（index 5）是 −1，其他水平舵機都是 +1
pub const MEASURED: Geometry = Geometry {
    l1: 40.0,
    l2: 55.0,
    w: 80.0,
    d: 70.0,
    sign: [(1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)],
};

/// 腳尖在機身座標的位置（mm）
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Foot {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Geometry {
    /// 第 leg 條腿水平擺動軸的位置，以及支架朝外的方向（+1 朝左、−1 朝右）
    fn hip(&self, leg: usize) -> (f32, f32, f32) {
        let front = if leg < 2 { 1.0 } else { -1.0 };
        let left = if leg % 2 == 0 { 1.0 } else { -1.0 };
        (front * self.d / 2.0, left * self.w / 2.0, left)
    }

    /// 正運動學：兩顆舵機的角度（度）→ 腳尖位置
    pub fn forward(&self, leg: usize, hip_deg: f32, lift_deg: f32) -> Foot {
        let (hs, ls) = self.sign[leg];
        let delta = (hs * (hip_deg - 90.0)).to_radians();
        let alpha = (ls * (lift_deg - 90.0)).to_radians();
        let s = self.l2 * alpha.sin();
        let a = self.l1 * delta.cos() - s * delta.sin();
        let b = self.l1 * delta.sin() + s * delta.cos();
        let (hx, hy, out) = self.hip(leg);
        Foot { x: hx + b, y: hy + out * a, z: -self.l2 * alpha.cos() }
    }

    /// 逆運動學：腳尖相對中立位置往前 `fwd` mm、高度 `z` mm（抬腿軸平面以下為負）→ 兩顆舵機的角度（度）。
    /// 到不了就回傳 None。兩組解裡選水平舵機轉動較小的那組。
    ///
    /// 腳抬起時下腿可以往前斜也可以往後斜；腳尖經過中立位置正下方時兩組解一樣小，
    /// 這個規則會在那裡換解、角度跳動。連續動作請用 `inverse_lean` 固定斜的方向。
    pub fn inverse(&self, leg: usize, fwd: f32, z: f32) -> Option<(f32, f32)> {
        self.solve(leg, fwd, z, None)
    }

    /// 同 `inverse`，但指定下腿斜的方向：lean > 0 往前斜（L2·sin α ≥ 0），< 0 往後斜
    pub fn inverse_lean(&self, leg: usize, fwd: f32, z: f32, lean: f32) -> Option<(f32, f32)> {
        self.solve(leg, fwd, z, Some(lean))
    }

    fn solve(&self, leg: usize, fwd: f32, z: f32, lean: Option<f32>) -> Option<(f32, f32)> {
        let h = -z;
        if !(0.0..=self.l2).contains(&h) {
            return None;
        }
        let s_abs = (self.l2 * self.l2 - h * h).max(0.0).sqrt();
        let branches: &[f32] = match lean {
            None => &[1.0, -1.0],
            Some(l) if l >= 0.0 => &[1.0],
            Some(_) => &[-1.0],
        };
        let mut best: Option<(f32, f32)> = None;
        for s in branches.iter().map(|b| b * s_abs) {
            let r = (self.l1 * self.l1 + s * s).sqrt();
            if fwd.abs() > r {
                continue;
            }
            // L1·sin δ + s·cos δ = fwd  ⇒  r·sin(δ + β) = fwd，β = atan2(s, L1)
            let delta = (fwd / r).asin() - s.atan2(self.l1);
            let alpha = s.atan2(h);
            if best.is_none_or(|(d, _)| delta.abs() < d.abs()) {
                best = Some((delta, alpha));
            }
        }
        let (delta, alpha) = best?;
        let (hs, ls) = self.sign[leg];
        Some((90.0 + hs * delta.to_degrees(), 90.0 + ls * alpha.to_degrees()))
    }

    /// 四條腿的腳尖各自往前 fwd[leg] mm、高度 z[leg] mm → 8 個關節角度。任一條腿到不了就回傳 None
    pub fn pose(&self, fwd: [f32; LEGS], z: [f32; LEGS]) -> Option<Pose> {
        self.pose_lean(fwd, z, None)
    }

    /// 同 `pose`，但所有腿的下腿都往 lean 的方向斜（見 `inverse_lean`）
    pub fn pose_lean(&self, fwd: [f32; LEGS], z: [f32; LEGS], lean: Option<f32>) -> Option<Pose> {
        let mut p = [90.0; JOINTS];
        for leg in 0..LEGS {
            let (hip, lift) = self.solve(leg, fwd[leg], z[leg], lean)?;
            let (jh, jl) = LEG_JOINTS[leg];
            p[jh] = hip;
            p[jl] = lift;
        }
        Some(p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: Geometry = MEASURED;

    fn close(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn neutral_pose() {
        // 90 度：支架朝正側面、下腿垂直向下
        let f = G.forward(0, 90.0, 90.0);
        assert!(close(f.x, 35.0, 1e-3) && close(f.y, 40.0 + 40.0, 1e-3) && close(f.z, -55.0, 1e-3), "{f:?}");
        let f = G.forward(3, 90.0, 90.0);
        assert!(close(f.x, -35.0, 1e-3) && close(f.y, -80.0, 1e-3) && close(f.z, -55.0, 1e-3), "{f:?}");
        assert_eq!(G.inverse(0, 0.0, -55.0), Some((90.0, 90.0)));
    }

    #[test]
    fn signs_match_observation() {
        // 前腳角度變大往前（x 變大），後腳角度變大往後（x 變小）
        let base = G.forward(0, 90.0, 90.0).x;
        assert!(G.forward(0, 110.0, 90.0).x > base);
        assert!(G.forward(0, 90.0, 120.0).x > base);
        let base = G.forward(3, 90.0, 90.0).x;
        assert!(G.forward(3, 110.0, 90.0).x < base);
        assert!(G.forward(3, 90.0, 120.0).x < base);
        // 左後：水平角度變大往前、抬腿角度變大往後
        let base = G.forward(2, 90.0, 90.0).x;
        assert!(G.forward(2, 110.0, 90.0).x > base);
        assert!(G.forward(2, 90.0, 120.0).x < base);
    }

    #[test]
    fn inverse_round_trip_under_1mm() {
        for leg in 0..LEGS {
            let n = G.forward(leg, 90.0, 90.0);
            for fwd in [-30.0f32, -15.0, -5.0, 0.0, 5.0, 15.0, 30.0] {
                for z in [-55.0f32, -52.0, -48.0, -40.0, -30.0] {
                    let (hip, lift) = G.inverse(leg, fwd, z).unwrap_or_else(|| panic!("leg {leg} fwd {fwd} z {z}"));
                    let f = G.forward(leg, hip, lift);
                    assert!(close(f.x - n.x, fwd, 1.0) && close(f.z, z, 1.0), "leg {leg} fwd {fwd} z {z} → {f:?}");
                    assert!((0.0..=180.0).contains(&hip) && (0.0..=180.0).contains(&lift));
                }
            }
        }
    }

    #[test]
    fn unreachable_is_none() {
        assert_eq!(G.inverse(0, 0.0, -60.0), None, "比 L2 還低");
        assert_eq!(G.inverse(0, 0.0, 5.0), None, "高於抬腿軸");
        assert_eq!(G.inverse(0, 80.0, -55.0), None, "腿伸直時前後最多 L1");
    }

    #[test]
    fn lean_keeps_swing_continuous() {
        // 腳尖抬 8 mm、從後 10 mm 掃到前 10 mm：固定往前斜時角度連續
        let mut prev = G.inverse_lean(0, -10.0, -47.0, 1.0).unwrap();
        let mut x = -10.0;
        while x <= 10.0 {
            let cur = G.inverse_lean(0, x, -47.0, 1.0).unwrap();
            assert!((cur.0 - prev.0).abs() < 3.0 && (cur.1 - prev.1).abs() < 3.0, "x={x} {prev:?} → {cur:?}");
            prev = cur;
            x += 0.5;
        }
    }

    #[test]
    fn pose_maps_legs_to_joints() {
        let p = G.pose([0.0; LEGS], [-55.0; LEGS]).unwrap();
        assert_eq!(p, [90.0; JOINTS]);
        let p = G.pose([10.0, 0.0, 0.0, 0.0], [-55.0; LEGS]).unwrap();
        assert!(p[0] > 90.0, "左前往前，水平舵機角度變大");
        assert_eq!(&p[1..], &[90.0; 7]);
    }
}
