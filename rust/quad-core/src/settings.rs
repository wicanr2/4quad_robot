//! 存在 NVS 的執行設定：mode 指令設過的值，重開機後保留。
//!
//! 編碼成固定 9 bytes：版本、停用遮罩、旗標、同時轉動上限、轉速上限（u16 LE）、總量上限（u16 LE）、速度百分比。
//! 版本不符或值超出範圍就當作沒有存過，用預設值。`dry_run` 不存：它是測試用的暫時狀態。

use crate::motion::{SPEED_MAX, SPEED_MIN};
use crate::protocol::{BUDGET_RANGE, SLEW_RANGE};
use crate::JOINTS;

pub const VERSION: u8 = 1;
pub const LEN: usize = 9;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub disabled: [bool; JOINTS],
    pub stagger: bool,
    pub max_moving: u8,
    pub slew_dps: f32,
    pub budget_dps: f32,
    pub speed: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            disabled: [false; JOINTS],
            stagger: false,
            max_moving: JOINTS as u8,
            slew_dps: 240.0,
            budget_dps: 4000.0,
            speed: 1.0,
        }
    }
}

impl Settings {
    pub fn encode(&self) -> [u8; LEN] {
        let mask = self.disabled.iter().enumerate().fold(0u8, |m, (i, d)| m | ((*d as u8) << i));
        let slew = (self.slew_dps.round() as u16).to_le_bytes();
        let budget = (self.budget_dps.round() as u16).to_le_bytes();
        [
            VERSION,
            mask,
            self.stagger as u8,
            self.max_moving,
            slew[0],
            slew[1],
            budget[0],
            budget[1],
            (self.speed * 100.0).round() as u8,
        ]
    }

    /// 解不出來（長度、版本、範圍不對）就回傳 None
    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != LEN || b[0] != VERSION || b[2] > 1 {
            return None;
        }
        let mut disabled = [false; JOINTS];
        for (i, d) in disabled.iter_mut().enumerate() {
            *d = b[1] & (1 << i) != 0;
        }
        let max_moving = b[3];
        let slew = u16::from_le_bytes([b[4], b[5]]) as f32;
        let budget = u16::from_le_bytes([b[6], b[7]]) as f32;
        let speed = b[8] as f32 / 100.0;
        let ok = (1..=JOINTS as u8).contains(&max_moving)
            && (SLEW_RANGE.0..=SLEW_RANGE.1).contains(&slew)
            && (BUDGET_RANGE.0..=BUDGET_RANGE.1).contains(&budget)
            && (SPEED_MIN..=SPEED_MAX).contains(&speed);
        ok.then_some(Self { disabled, stagger: b[2] == 1, max_moving, slew_dps: slew, budget_dps: budget, speed })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let mut s = Settings::default();
        assert_eq!(Settings::decode(&s.encode()), Some(s));
        s.disabled[4] = true;
        s.disabled[7] = true;
        s.stagger = true;
        s.max_moving = 3;
        s.slew_dps = 120.0;
        s.budget_dps = 600.0;
        s.speed = 0.5;
        assert_eq!(Settings::decode(&s.encode()), Some(s));
    }

    #[test]
    fn rejects_bad_blobs() {
        let good = Settings::default().encode();
        assert_eq!(Settings::decode(&good[..8]), None);
        let mut b = good;
        b[0] = 9;
        assert_eq!(Settings::decode(&b), None, "版本不符");
        let mut b = good;
        b[3] = 0;
        assert_eq!(Settings::decode(&b), None, "max_moving 0");
        let mut b = good;
        b[8] = 10;
        assert_eq!(Settings::decode(&b), None, "速度 0.1 低於下限");
        let mut b = good;
        b[4..6].copy_from_slice(&5u16.to_le_bytes());
        assert_eq!(Settings::decode(&b), None, "轉速上限太小");
        assert_eq!(Settings::decode(&[0xFF; LEN]), None, "沒寫過的 flash");
    }
}
