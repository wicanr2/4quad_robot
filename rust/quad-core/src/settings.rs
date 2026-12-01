//! 存在 NVS 的執行設定：mode 指令設過的值，重開機後保留。
//!
//! 版本 5 編碼成 14 bytes（最後一個 byte 是 max_driven），其餘同版本 4。
//! 版本 4 編碼成 13 bytes：版本、停用遮罩、脈衝排列（bit0 stagger、bit1 interleave）、同時轉動上限、轉速上限（u16 LE）、總量上限（u16 LE）、
//! 速度百分比、autorun、autorun 步數、PWM 週期（ms）、autorun 步態。
//! 版本 1（9 bytes）、2（10 bytes，加 autorun）、3（12 bytes，加步數與 PWM 週期）照樣讀，缺的欄位用預設值。
//! 版本不符或值超出範圍就當作沒有存過，用預設值。`dry_run` 不存：它是測試用的暫時狀態。

use crate::motion::{MAX_STEPS, SPEED_MAX, SPEED_MIN};
use crate::servo::{PWM_MS_DEFAULT, PWM_MS_RANGE};
use crate::protocol::{BUDGET_RANGE, SLEW_RANGE};
use crate::JOINTS;

pub const VERSION: u8 = 5;
pub const LEN: usize = 14;
const LEN_V4: usize = 13;
const LEN_V1: usize = 9;
const LEN_V2: usize = 10;
const LEN_V3: usize = 12;

/// autorun 每一輪用的步態
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AutorunGait {
    /// 逆運動學爬行 walk、walk_back：一個週期 4 秒，穩，慢
    Walk,
    /// 原廠振盪步態 forward、backward：一個週期 0.8 秒，快
    Forward,
}

impl AutorunGait {
    pub fn name(self) -> &'static str {
        match self {
            AutorunGait::Walk => "walk",
            AutorunGait::Forward => "forward",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        match s {
            "walk" => Some(AutorunGait::Walk),
            "forward" => Some(AutorunGait::Forward),
            _ => None,
        }
    }

    fn code(self) -> u8 {
        self as u8
    }

    fn from_code(b: u8) -> Option<Self> {
        match b {
            0 => Some(AutorunGait::Walk),
            1 => Some(AutorunGait::Forward),
            _ => None,
        }
    }
}
pub const AUTORUN_STEPS_DEFAULT: u8 = 3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub disabled: [bool; JOINTS],
    pub stagger: bool,
    /// 左右兩組脈衝錯開半個 PWM 週期，同一時間只有 4 顆收到脈衝
    pub interleave: bool,
    pub max_moving: u8,
    pub slew_dps: f32,
    pub budget_dps: f32,
    pub speed: f32,
    /// 開機後自動來回
    pub autorun: bool,
    /// autorun 每一輪 walk 與 walk_back 各幾個週期
    pub autorun_steps: u8,
    /// PWM 週期（ms）
    pub pwm_ms: u8,
    pub autorun_gait: AutorunGait,
    /// 同一時間最多幾顆有 PWM（動態輪流），8 表示不啟用
    pub max_driven: u8,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            disabled: [false; JOINTS],
            stagger: false,
            interleave: false,
            max_moving: JOINTS as u8,
            slew_dps: 240.0,
            budget_dps: 4000.0,
            speed: 1.0,
            autorun: false,
            autorun_steps: AUTORUN_STEPS_DEFAULT,
            pwm_ms: PWM_MS_DEFAULT,
            autorun_gait: AutorunGait::Walk,
            max_driven: JOINTS as u8,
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
            self.stagger as u8 | (self.interleave as u8) << 1,
            self.max_moving,
            slew[0],
            slew[1],
            budget[0],
            budget[1],
            (self.speed * 100.0).round() as u8,
            self.autorun as u8,
            self.autorun_steps,
            self.pwm_ms,
            self.autorun_gait.code(),
            self.max_driven,
        ]
    }

    /// 解不出來（長度、版本、範圍不對）就回傳 None
    pub fn decode(b: &[u8]) -> Option<Self> {
        let walk = AutorunGait::Walk;
        let all = JOINTS as u8;
        let (autorun, autorun_steps, pwm_ms, autorun_gait, max_driven) = match (b.first(), b.len()) {
            (Some(1), LEN_V1) => (false, AUTORUN_STEPS_DEFAULT, PWM_MS_DEFAULT, walk, all),
            (Some(2), LEN_V2) if b[9] <= 1 => (b[9] == 1, AUTORUN_STEPS_DEFAULT, PWM_MS_DEFAULT, walk, all),
            (Some(3), LEN_V3) if b[9] <= 1 => (b[9] == 1, b[10], b[11], walk, all),
            (Some(4), LEN_V4) if b[9] <= 1 => (b[9] == 1, b[10], b[11], AutorunGait::from_code(b[12])?, all),
            (Some(&VERSION), LEN) if b[9] <= 1 => (b[9] == 1, b[10], b[11], AutorunGait::from_code(b[12])?, b[13]),
            _ => return None,
        };
        if !(1..=all).contains(&max_driven) {
            return None;
        }
        if b[2] > 3 {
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
            && (SPEED_MIN..=SPEED_MAX).contains(&speed)
            && (1..=MAX_STEPS).contains(&autorun_steps)
            && (PWM_MS_RANGE.0..=PWM_MS_RANGE.1).contains(&pwm_ms);
        ok.then_some(Self { disabled, stagger: b[2] & 1 != 0, interleave: b[2] & 2 != 0, max_moving, slew_dps: slew, budget_dps: budget, speed, autorun, autorun_steps, pwm_ms, autorun_gait, max_driven })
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
        s.autorun = true;
        s.autorun_steps = 10;
        s.pwm_ms = 25;
        s.autorun_gait = AutorunGait::Forward;
        s.interleave = true;
        s.pwm_ms = 40;
        s.max_driven = 5;
        assert_eq!(Settings::decode(&s.encode()), Some(s));
        // 版本 4：沒有 max_driven，用 8
        let mut v4 = s.encode();
        v4[0] = 4;
        assert_eq!(Settings::decode(&v4[..LEN_V4]).unwrap().max_driven, 8);
        s.pwm_ms = 25;
        // 版本 3：沒有步態欄位，用 walk
        let mut v3 = s.encode();
        v3[0] = 3;
        let got = Settings::decode(&v3[..LEN_V3]).unwrap();
        assert!(got.autorun_steps == 10 && got.pwm_ms == 25 && got.autorun_gait == AutorunGait::Walk);
        // 版本 1 的 blob：沒有 autorun 欄位，當成關閉
        let mut v1 = s.encode();
        v1[0] = 1;
        let got = Settings::decode(&v1[..LEN_V1]).unwrap();
        assert!(!got.autorun && got.disabled == s.disabled && got.max_moving == 3 && got.pwm_ms == PWM_MS_DEFAULT);
        // 版本 2：有 autorun，步數與 PWM 週期用預設
        let mut v2 = s.encode();
        v2[0] = 2;
        let got = Settings::decode(&v2[..LEN_V2]).unwrap();
        assert!(got.autorun && got.autorun_steps == AUTORUN_STEPS_DEFAULT && got.pwm_ms == PWM_MS_DEFAULT);
    }

    #[test]
    fn rejects_bad_blobs() {
        let good = Settings::default().encode();
        assert_eq!(Settings::decode(&good[..8]), None);
        assert_eq!(Settings::decode(&good[..LEN_V4]), None, "版本 5 卻只有 13 bytes");
        let mut b = good;
        b[13] = 0;
        assert_eq!(Settings::decode(&b), None, "max_driven 0");
        let mut b = good;
        b[12] = 2;
        assert_eq!(Settings::decode(&b), None, "步態代碼只有 0、1");
        let mut b = good;
        b[9] = 2;
        assert_eq!(Settings::decode(&b), None, "autorun 只能是 0 或 1");
        let mut b = good;
        b[10] = 11;
        assert_eq!(Settings::decode(&b), None, "autorun 步數超過 10");
        let mut b = good;
        b[11] = 9;
        assert_eq!(Settings::decode(&b), None, "PWM 週期低於 10 ms");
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
