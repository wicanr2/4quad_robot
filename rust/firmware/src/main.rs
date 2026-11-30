//! 四足機器人韌體。
//!
//! 執行緒：
//! - 控制：每 20 ms 推進動作排程並更新 8 顆舵機的 PWM（`control.rs`）
//! - USB 指令介面：主執行緒讀 UART0 的行（`console.rs`）
//! - 網路：背景連 Wi-Fi，連上後跑 TCP 9001 指令介面（`net.rs`）
//!
//! 指令只改共用狀態，不會卡住呼叫端，stop 在下一格控制迴圈就生效。

mod console;
mod control;
mod net;
mod servo;

mod config {
    include!(concat!(env!("OUT_DIR"), "/config.rs"));
}

use esp_idf_svc::{eventloop::EspSystemEventLoop, hal::peripherals::Peripherals, nvs::EspDefaultNvsPartition, sys};

fn reset_reason() -> &'static str {
    match unsafe { sys::esp_reset_reason() } {
        sys::esp_reset_reason_t_ESP_RST_POWERON => "poweron",
        sys::esp_reset_reason_t_ESP_RST_EXT => "ext",
        sys::esp_reset_reason_t_ESP_RST_SW => "sw",
        sys::esp_reset_reason_t_ESP_RST_PANIC => "panic",
        sys::esp_reset_reason_t_ESP_RST_INT_WDT => "int_wdt",
        sys::esp_reset_reason_t_ESP_RST_TASK_WDT => "task_wdt",
        sys::esp_reset_reason_t_ESP_RST_WDT => "wdt",
        sys::esp_reset_reason_t_ESP_RST_DEEPSLEEP => "deepsleep",
        sys::esp_reset_reason_t_ESP_RST_BROWNOUT => "brownout",
        _ => "other",
    }
}

fn main() -> anyhow::Result<()> {
    sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let reason = reset_reason();
    log::info!("quad-fw {} boot, reset_reason={}", env!("CARGO_PKG_VERSION"), reason);

    let p = Peripherals::take()?;
    let sysloop = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;

    let pins = p.pins;
    let servos = servo::Servos::new(
        p.ledc,
        [
            pins.gpio12.into(),
            pins.gpio16.into(),
            pins.gpio25.into(),
            pins.gpio18.into(),
            pins.gpio13.into(),
            pins.gpio17.into(),
            pins.gpio26.into(),
            pins.gpio19.into(),
        ],
    )?;
    // mode 指令設過的值存在 NVS（namespace quad、key mode），重開機後套用
    let store = match esp_idf_svc::nvs::EspNvs::new(nvs.clone(), control::NVS_NAMESPACE, true) {
        Ok(s) => Some(s),
        Err(e) => {
            log::warn!("settings: 開不了 NVS：{e:?}");
            None
        }
    };
    let state = control::new_state(reason, store);
    control::spawn(state.clone(), servos)?;

    if config::WIFI_SSID.is_empty() {
        log::warn!("device.env 沒有 WIFI_SSID，不啟動 Wi-Fi");
    } else {
        net::spawn(state.clone(), p.modem, sysloop, nvs)?;
    }

    console::run(state)
}
