//! 舵機角度與脈寬換算、校正值。

use crate::JOINTS;

/// 0 度對應的脈寬（µs）
pub const PULSE_MIN_US: f32 = 500.0;
/// 180 度對應的脈寬（µs）
pub const PULSE_MAX_US: f32 = 2500.0;
/// 50 Hz 的 PWM 週期（µs），SG90 的標稱值
pub const PERIOD_US: u32 = 20_000;
/// mode 可設的 PWM 週期（ms）。20 以外是實驗用，沒有 SG90 在其他週期下的規格
pub const PWM_MS_RANGE: (u8, u8) = (10, 40);
pub const PWM_MS_DEFAULT: u8 = 20;

/// 每顆舵機的校正值。trim 加在指令角度上，結果再限制在 [min, max]。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    pub trim_deg: [f32; JOINTS],
    pub min_deg: [f32; JOINTS],
    pub max_deg: [f32; JOINTS],
}

impl Default for Calibration {
    fn default() -> Self {
        Self { trim_deg: [0.0; JOINTS], min_deg: [0.0; JOINTS], max_deg: [180.0; JOINTS] }
    }
}

impl Calibration {
    /// 指令角度加上 trim 並限幅後的實際角度。非有限值（NaN、無限大）一律當成 90 度。
    pub fn effective_deg(&self, joint: usize, deg: f32) -> f32 {
        let d = if deg.is_finite() { deg } else { 90.0 };
        (d + self.trim_deg[joint]).clamp(self.min_deg[joint], self.max_deg[joint])
    }

    /// 指令角度換成脈寬（µs）
    pub fn pulse_us(&self, joint: usize, deg: f32) -> u32 {
        deg_to_pulse_us(self.effective_deg(joint, deg))
    }
}

/// 0 到 180 度線性對應 500 到 2500 µs，超出範圍先限幅
pub fn deg_to_pulse_us(deg: f32) -> u32 {
    let d = if deg.is_finite() { deg.clamp(0.0, 180.0) } else { 90.0 };
    (PULSE_MIN_US + d / 180.0 * (PULSE_MAX_US - PULSE_MIN_US)).round() as u32
}

/// 脈寬換成 PWM duty（max_duty 為 duty 滿刻度），週期 20 ms
pub fn pulse_to_duty(pulse_us: u32, max_duty: u32) -> u32 {
    pulse_to_duty_at(pulse_us, max_duty, PERIOD_US)
}

/// 脈寬換成 PWM duty，指定週期（µs）
pub fn pulse_to_duty_at(pulse_us: u32, max_duty: u32, period_us: u32) -> u32 {
    let p = period_us.max(1) as u64;
    ((pulse_us as u64 * max_duty as u64 + p / 2) / p).min(max_duty as u64) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pulse_endpoints() {
        assert_eq!(deg_to_pulse_us(0.0), 500);
        assert_eq!(deg_to_pulse_us(90.0), 1500);
        assert_eq!(deg_to_pulse_us(180.0), 2500);
    }

    #[test]
    fn pulse_clamps_and_rejects_nan() {
        assert_eq!(deg_to_pulse_us(-30.0), 500);
        assert_eq!(deg_to_pulse_us(250.0), 2500);
        assert_eq!(deg_to_pulse_us(f32::NAN), 1500);
        assert_eq!(deg_to_pulse_us(f32::INFINITY), 1500);
    }

    #[test]
    fn trim_and_limits() {
        let mut c = Calibration::default();
        c.trim_deg[3] = -7.0;
        c.min_deg[3] = 30.0;
        c.max_deg[3] = 150.0;
        assert_eq!(c.effective_deg(3, 90.0), 83.0);
        assert_eq!(c.effective_deg(3, 10.0), 30.0);
        assert_eq!(c.effective_deg(3, 170.0), 150.0);
        assert_eq!(c.effective_deg(3, f32::NAN), 83.0);
        assert_eq!(c.effective_deg(0, 90.0), 90.0);
    }

    #[test]
    fn duty_14bit() {
        // 14-bit LEDC：1500 µs / 20000 µs × 16383 ≈ 1229
        assert_eq!(pulse_to_duty(1500, 16383), 1229);
        assert_eq!(pulse_to_duty(0, 16383), 0);
        assert_eq!(pulse_to_duty(20_000, 16383), 16383);
        // 10 ms 週期時同一個脈寬的 duty 加倍；超過週期的脈寬限制在滿刻度
        assert_eq!(pulse_to_duty_at(1500, 16383, 10_000), 2457);
        assert_eq!(pulse_to_duty_at(1500, 16383, 30_000), 819);
        assert_eq!(pulse_to_duty_at(40_000, 16383, 10_000), 16383);
    }
}
