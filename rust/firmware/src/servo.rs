//! 8 顆 SG90：LEDC 低速模式 timer0，50 Hz、14 位元解析度，8 個通道各接一顆。
//! LedcDriver 建立時 duty 為 0，沒有脈衝，舵機不出力；第一次寫入角度才算「接上」。

use std::time::{Duration, Instant};

use anyhow::Result;
use esp_idf_svc::hal::{
    gpio::AnyOutputPin,
    ledc::{config::Resolution, config::TimerConfig, LedcDriver, LedcTimerDriver, LEDC},
    units::FromValueType,
};
use quad_core::{servo::pulse_to_duty, JOINTS};

/// 同一通道兩次寫入的最短間隔。
/// ESP32 的 LEDC 在寫新 duty 前會在 critical section 裡空轉，等上一次更新做完
/// （ESP-IDF v5.5.5 `hal/esp32/include/hal/ledc_ll.h:486-487`，`while (conf1.duty_start)`），
/// 更新在 PWM 週期邊界生效，50 Hz 下最多約 40 ms。每 20 ms 重寫會一直空轉，CPU 0 的 IDLE 跑不到而觸發 task watchdog。
pub const MIN_WRITE_GAP: Duration = Duration::from_millis(40);

/// 錯開相位時相鄰通道的間隔（µs）。8 個 × 2.4 ms 加上最長 2.5 ms 的脈衝，仍在 20 ms 週期內
pub const STAGGER_US: u32 = 2400;

pub struct Servos {
    ch: Vec<LedcDriver<'static>>,
    max_duty: u32,
    on: [bool; JOINTS],
    last_duty: [u32; JOINTS],
    last_hp: [u32; JOINTS],
    last_write: [Option<Instant>; JOINTS],
    /// 各通道脈衝的起點（LEDC hpoint，以 duty 刻度計）
    hpoint: [u32; JOINTS],
}

impl Servos {
    /// pins 依 index 0..7 排列
    pub fn new(ledc: LEDC, pins: [AnyOutputPin<'static>; JOINTS]) -> Result<Self> {
        let timer = LedcTimerDriver::new(
            ledc.timer0,
            &TimerConfig::new().frequency(50.Hz()).resolution(Resolution::Bits14),
        )?;
        // 通道借用 timer 到程式結束
        let timer: &'static _ = Box::leak(Box::new(timer));
        let [p0, p1, p2, p3, p4, p5, p6, p7] = pins;
        let ch = vec![
            LedcDriver::new(ledc.channel0, timer, p0)?,
            LedcDriver::new(ledc.channel1, timer, p1)?,
            LedcDriver::new(ledc.channel2, timer, p2)?,
            LedcDriver::new(ledc.channel3, timer, p3)?,
            LedcDriver::new(ledc.channel4, timer, p4)?,
            LedcDriver::new(ledc.channel5, timer, p5)?,
            LedcDriver::new(ledc.channel6, timer, p6)?,
            LedcDriver::new(ledc.channel7, timer, p7)?,
        ];
        let max_duty = ch[0].get_max_duty();
        log::info!("servo: 50 Hz, max_duty {}", max_duty);
        Ok(Self {
            ch,
            max_duty,
            on: [false; JOINTS],
            last_duty: [0; JOINTS],
            last_hp: [0; JOINTS],
            last_write: [None; JOINTS],
            hpoint: [0; JOINTS],
        })
    }

    /// 錯開相位：第 j 個通道的脈衝延後 j × STAGGER_US 開始。
    /// SG90 是在收到控制脈衝後驅動馬達，8 個脈衝同時開始時電流尖峰會疊在一起。
    /// 實際寫入在下一次 write 時生效。
    pub fn set_stagger(&mut self, on: bool) {
        for j in 0..JOINTS {
            self.hpoint[j] = if on { pulse_to_duty(j as u32 * STAGGER_US, self.max_duty) } else { 0 };
        }
    }

    /// 停止輸出脈衝，舵機不再出力。距上次寫入不到 MIN_WRITE_GAP 時回傳 false，呼叫端下一格再試
    pub fn off(&mut self, joint: usize) -> Result<bool> {
        if self.last_write[joint].is_some_and(|t| t.elapsed() < MIN_WRITE_GAP) {
            return Ok(false);
        }
        self.ch[joint].set_duty_with_hpoint(0, 0)?;
        self.on[joint] = false;
        self.last_duty[joint] = 0;
        self.last_hp[joint] = 0;
        self.last_write[joint] = Some(Instant::now());
        Ok(true)
    }

    /// 輸出脈寬（µs），同時把該顆標成已接上。
    /// duty 沒變、或距上次寫入不到 MIN_WRITE_GAP 就跳過，回傳是否真的寫了。
    pub fn write(&mut self, joint: usize, pulse_us: u32) -> Result<bool> {
        let duty = pulse_to_duty(pulse_us, self.max_duty);
        let hp = self.hpoint[joint];
        if self.on[joint] && duty == self.last_duty[joint] && hp == self.last_hp[joint] {
            return Ok(false);
        }
        if self.last_write[joint].is_some_and(|t| t.elapsed() < MIN_WRITE_GAP) {
            return Ok(false);
        }
        self.ch[joint].set_duty_with_hpoint(duty, hp)?;
        self.on[joint] = true;
        self.last_duty[joint] = duty;
        self.last_hp[joint] = hp;
        self.last_write[joint] = Some(Instant::now());
        Ok(true)
    }

    pub fn is_on(&self, joint: usize) -> bool {
        self.on[joint]
    }

    pub fn attached(&self) -> usize {
        self.on.iter().filter(|x| **x).count()
    }
}
