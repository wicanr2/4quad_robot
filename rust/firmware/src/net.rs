//! Wi-Fi STA 與 TCP 9001 指令介面。
//!
//! 背景執行緒一直試到連上（手機熱點可能比機器人晚開），連上後跑 TCP 伺服器；斷線就重連。
//! TCP 同時只服務一個連線，第一行必須是 {"cmd":"auth","token":...}，閒置 120 秒斷線。
//! 連上後以 mDNS 廣播 quad.local 與服務 _quad-ctl._tcp。

use std::{
    io::{BufRead, BufReader, Read, Write},
    net::{TcpListener, TcpStream},
    thread,
    time::Duration,
};

use anyhow::{anyhow, Result};
use esp_idf_svc::{
    eventloop::EspSystemEventLoop,
    hal::modem::Modem,
    nvs::EspDefaultNvsPartition,
    wifi::{AuthMethod, BlockingWifi, ClientConfiguration, Configuration, EspWifi, ScanMethod},
};
use quad_core::protocol::{error, parse_line, Command, MAX_LINE};

use crate::{
    config,
    control::{handle_line, Shared},
};

pub const PORT: u16 = 9001;
/// mDNS 主機名稱：區網內用 quad.local 找到機器人
pub const MDNS_HOSTNAME: &str = "quad";

fn start_mdns() -> Result<esp_idf_svc::mdns::EspMdns> {
    let mut mdns = esp_idf_svc::mdns::EspMdns::take()?;
    mdns.set_hostname(MDNS_HOSTNAME)?;
    mdns.set_instance_name("quad")?;
    mdns.add_service(Some("quad"), "_quad-ctl", "_tcp", PORT, &[])?;
    log::info!("mdns: {MDNS_HOSTNAME}.local");
    Ok(mdns)
}

pub fn spawn(st: Shared, modem: Modem<'static>, sysloop: EspSystemEventLoop, nvs: EspDefaultNvsPartition) -> Result<()> {
    thread::Builder::new().name("net".into()).stack_size(8 * 1024).spawn(move || {
        if let Err(e) = run(st, modem, sysloop, nvs) {
            log::error!("net: {e:?}");
        }
    })?;
    Ok(())
}

fn connect(wifi: &mut BlockingWifi<EspWifi<'static>>) -> Result<String> {
    loop {
        let aps = wifi.scan()?;
        match aps.iter().find(|ap| ap.ssid.as_str() == config::WIFI_SSID) {
            None => log::warn!("wifi: 掃到 {} 個 AP，沒有目標，5 秒後重掃", aps.len()),
            Some(ap) => {
                log::info!("wifi: 目標 RSSI {} ch {}", ap.signal_strength, ap.channel);
                let conf = ClientConfiguration {
                    ssid: ap.ssid.clone(),
                    password: config::WIFI_PASSWORD.try_into().map_err(|_| anyhow!("密碼太長"))?,
                    auth_method: ap.auth_method.unwrap_or(AuthMethod::WPA2Personal),
                    bssid: Some(ap.bssid),
                    channel: Some(ap.channel),
                    scan_method: ScanMethod::FastScan,
                    ..Default::default()
                };
                wifi.set_configuration(&Configuration::Client(conf))?;
                for _ in 0..3 {
                    if wifi.connect().is_ok() && wifi.wait_netif_up().is_ok() {
                        return Ok(wifi.wifi().sta_netif().get_ip_info()?.ip.to_string());
                    }
                    let _ = wifi.disconnect();
                    thread::sleep(Duration::from_millis(300));
                }
            }
        }
        thread::sleep(Duration::from_secs(5));
    }
}

fn run(st: Shared, modem: Modem<'static>, sysloop: EspSystemEventLoop, nvs: EspDefaultNvsPartition) -> Result<()> {
    let mut wifi = BlockingWifi::wrap(EspWifi::new(modem, sysloop.clone(), Some(nvs))?, sysloop)?;
    wifi.set_configuration(&Configuration::Client(ClientConfiguration::default()))?;
    wifi.start()?;
    let ip = connect(&mut wifi)?;
    log::info!("wifi: connected, ip {ip}");
    st.lock().unwrap().ip = Some(ip);
    // 要一直持有，drop 就停止廣播
    let _mdns = match start_mdns() {
        Ok(m) => Some(m),
        Err(e) => {
            log::warn!("mdns: {e:?}");
            None
        }
    };

    if config::CONTROL_TOKEN.is_empty() {
        log::warn!("device.env 沒有 QUAD_CONTROL_TOKEN，不啟動 TCP 指令介面");
    } else {
        let st2 = st.clone();
        thread::Builder::new().name("tcp".into()).stack_size(8 * 1024).spawn(move || {
            if let Err(e) = serve(st2) {
                log::error!("tcp: {e:?}");
            }
        })?;
    }

    // 斷線就重連
    loop {
        thread::sleep(Duration::from_secs(2));
        if !wifi.is_connected().unwrap_or(false) {
            log::warn!("wifi: disconnected");
            st.lock().unwrap().ip = None;
            let ip = connect(&mut wifi)?;
            log::info!("wifi: reconnected, ip {ip}");
            st.lock().unwrap().ip = Some(ip);
        }
    }
}

fn serve(st: Shared) -> Result<()> {
    let listener = TcpListener::bind(("0.0.0.0", PORT))?;
    log::info!("tcp: listening on {PORT}");
    for stream in listener.incoming().flatten() {
        let peer = stream.peer_addr().map(|a| a.ip().to_string()).unwrap_or_default();
        log::info!("tcp: client {peer}");
        if let Err(e) = client(&st, stream) {
            log::info!("tcp: {peer} closed: {e}");
        }
    }
    Ok(())
}

fn send(mut w: &TcpStream, v: &serde_json::Value) -> Result<()> {
    w.write_all(format!("{v}\n").as_bytes())?;
    Ok(())
}

fn client(st: &Shared, stream: TcpStream) -> Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(120)))?;
    let mut reader = BufReader::new(&stream);
    let mut line = String::new();
    let mut authed = false;
    loop {
        line.clear();
        if (&mut reader).take(MAX_LINE as u64 + 1).read_line(&mut line)? == 0 {
            return Ok(());
        }
        if line.len() > MAX_LINE {
            send(&stream, &error("line too long"))?;
            return Ok(());
        }
        if !authed {
            match parse_line(&line).cmd {
                Ok(Command::Auth { token }) if token == config::CONTROL_TOKEN => {
                    authed = true;
                    send(&stream, &serde_json::json!({ "ok": true, "auth": true }))?;
                    continue;
                }
                _ => {
                    thread::sleep(Duration::from_secs(1));
                    send(&stream, &error("auth"))?;
                    return Ok(());
                }
            }
        }
        send(&stream, &handle_line(st, &line))?;
    }
}
