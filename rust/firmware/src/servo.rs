//! 8 顆 SG90：LEDC 低速模式 timer0，預設 50 Hz（週期 20 ms）、14 位元解析度，8 個通道各接一顆。
//! 週期可用 `set_period_ms` 在執行中改（`ledc_set_freq`），duty 依實際週期換算。
//! LedcDriver 建立時 duty 為 0，沒有脈衝，舵機不出力；第一次寫入角度才算「接上」。

use std::time::{Duration, Instant};

use anyhow::Result;
use esp_idf_svc::hal::{
    gpio::AnyOutputPin,
    ledc::{config::Resolution, config::TimerConfig, LedcDriver, LedcTimerDriver, LEDC},
    units::FromValueType,
};
use esp_idf_svc::sys;
use quad_core::{
    servo::{pulse_to_duty_at, PWM_MS_DEFAULT, PWM_MS_RANGE},
    JOINTS,
};

/// 同一通道兩次寫入的最短間隔。
/// ESP32 的 LEDC 在寫新 duty 前會在 critical section 裡空轉，等上一次更新做完
/// （ESP-IDF v5.5.5 `hal/esp32/include/hal/ledc_ll.h:486-487`，`while (conf1.duty_start)`），
/// 更新在 PWM 週期邊界生效，最多約兩個週期（50 Hz 下 40 ms）。每 20 ms 重寫會一直空轉，CPU 0 的 IDLE 跑不到而觸發 task watchdog。
/// 所以同一通道兩次寫入至少隔兩個 PWM 週期（`Servos::min_gap`）。
pub const MIN_WRITE_GAP: Duration = Duration::from_millis(40);

/// 錯開相位時相鄰通道的間隔上限（µs）。週期較短時縮小，讓 8 個脈衝加上最長 2.5 ms 的脈寬留在同一個週期內
pub const STAGGER_US: u32 = 2400;
const PULSE_MAX_US: u32 = 2500;

pub struct Servos {
    ch: Vec<LedcDriver<'static>>,
    max_duty: u32,
    on: [bool; JOINTS],
    last_duty: [u32; JOINTS],
    last_hp: [u32; JOINTS],
    last_write: [Option<Instant>; JOINTS],
    /// 各通道脈衝的起點（LEDC hpoint，以 duty 刻度計）
    hpoint: [u32; JOINTS],
    stagger: bool,
    interleave: bool,
    /// 實際 PWM 週期（µs）與設定值（ms）
    period_us: u32,
    period_ms: u8,
    /// 同一通道兩次寫入的最短間隔：兩個 PWM 週期
    min_gap: Duration,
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
            stagger: false,
            interleave: false,
            period_us: 20_000,
            period_ms: PWM_MS_DEFAULT,
            min_gap: MIN_WRITE_GAP,
        })
    }

    pub fn period_ms(&self) -> u8 {
        self.period_ms
    }

    /// 改 PWM 週期（ms，限制在 PWM_MS_RANGE）。頻率取整數 Hz，duty 依實際週期重新換算，
    /// 已接上的通道在下一次 write 時以新週期重寫
    pub fn set_period_ms(&mut self, ms: u8) -> Result<()> {
        let ms = ms.clamp(PWM_MS_RANGE.0, PWM_MS_RANGE.1);
        let hz = (1000 + ms as u32 / 2) / ms as u32;
        sys::esp!(unsafe { sys::ledc_set_freq(sys::ledc_mode_t_LEDC_LOW_SPEED_MODE, sys::ledc_timer_t_LEDC_TIMER_0, hz) })?;
        self.period_ms = ms;
        self.period_us = 1_000_000 / hz;
        self.min_gap = Duration::from_micros(2 * self.period_us as u64);
        // 讓已接上的通道下一次一定重寫
        for j in 0..JOINTS {
            self.last_duty[j] = u32::MAX;
        }
        self.set_layout(self.stagger, self.interleave);
        log::info!("servo: PWM 週期 {} ms（{} Hz，實際 {} µs）", ms, hz, self.period_us);
        Ok(())
    }

    /// 脈衝排列。SG90 是在收到控制脈衝後驅動馬達，8 個脈衝同時開始時電流會疊在一起。
    /// - interleave：左側 4 顆（index 0、2、4、6）在週期開頭、右側 4 顆（1、3、5、7）延後半個週期，
    ///   同一時間只有一組收到脈衝（使用者觀察：電源只撐得住約 5 顆，docs/05 V19）。優先於 stagger
    /// - stagger：第 j 個通道延後 j 個間隔，8 個錯開
    /// 實際寫入在下一次 write 時生效。
    pub fn set_layout(&mut self, stagger: bool, interleave: bool) {
        self.stagger = stagger;
        self.interleave = interleave;
        let step = STAGGER_US.min(self.period_us.saturating_sub(PULSE_MAX_US) / (JOINTS as u32 - 1));
        for j in 0..JOINTS {
            let offset_us = if interleave {
                (j as u32 % 2) * self.period_us / 2
            } else if stagger {
                j as u32 * step
            } else {
                0
            };
            self.hpoint[j] = pulse_to_duty_at(offset_us, self.max_duty, self.period_us);
        }
    }

    /// 停止輸出脈衝，舵機不再出力。距上次寫入不到 MIN_WRITE_GAP 時回傳 false，呼叫端下一格再試
    pub fn off(&mut self, joint: usize) -> Result<bool> {
        if self.last_write[joint].is_some_and(|t| t.elapsed() < self.min_gap) {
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
        let duty = pulse_to_duty_at(pulse_us, self.max_duty, self.period_us);
        let hp = self.hpoint[joint];
        if self.on[joint] && duty == self.last_duty[joint] && hp == self.last_hp[joint] {
            return Ok(false);
        }
        if self.last_write[joint].is_some_and(|t| t.elapsed() < self.min_gap) {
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
