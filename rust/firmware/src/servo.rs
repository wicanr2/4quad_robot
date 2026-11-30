//! 8 顆 SG90：LEDC 低速模式 timer0，50 Hz、14 位元解析度，8 個通道各接一顆。
//! LedcDriver 建立時 duty 為 0，沒有脈衝，舵機不出力；第一次寫入角度才算「接上」。

use anyhow::Result;
use esp_idf_svc::hal::{
    gpio::AnyOutputPin,
    ledc::{config::Resolution, config::TimerConfig, LedcDriver, LedcTimerDriver, LEDC},
    units::FromValueType,
};
use quad_core::{servo::pulse_to_duty, JOINTS};

pub struct Servos {
    ch: Vec<LedcDriver<'static>>,
    max_duty: u32,
    on: [bool; JOINTS],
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
        Ok(Self { ch, max_duty, on: [false; JOINTS] })
    }

    /// 輸出脈寬（µs），同時把該顆標成已接上
    pub fn write(&mut self, joint: usize, pulse_us: u32) -> Result<()> {
        self.ch[joint].set_duty(pulse_to_duty(pulse_us, self.max_duty))?;
        self.on[joint] = true;
        Ok(())
    }

    pub fn is_on(&self, joint: usize) -> bool {
        self.on[joint]
    }

    pub fn attached(&self) -> usize {
        self.on.iter().filter(|x| **x).count()
    }
}
