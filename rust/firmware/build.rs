//! 編譯時由 repo 根目錄的 device.env 產生 config.rs（Wi-Fi 帳密、控制 token），只存在 target/。
//! repo 根目錄由環境變數 QUAD_ROOT 指定（rust/build.sh 會設定），預設為上兩層目錄。
//! 沒有 device.env 時 Wi-Fi 與 TCP 指令介面都不啟動，USB 指令介面照常可用。

use std::{env, fs, path::PathBuf};

fn parse_env(text: &str) -> Vec<(String, String)> {
    text.lines()
        .filter_map(|line| {
            let line = line.trim_end();
            if line.trim_start().starts_with('#') || !line.contains('=') {
                return None;
            }
            let (k, v) = line.split_once('=')?;
            let v = v.trim();
            let quoted = v.len() >= 2
                && ((v.starts_with('"') && v.ends_with('"')) || (v.starts_with('\'') && v.ends_with('\'')));
            let v = if quoted { &v[1..v.len() - 1] } else { v };
            Some((k.trim().to_string(), v.to_string()))
        })
        .collect()
}

fn main() {
    embuild::espidf::sysenv::output();

    let root = PathBuf::from(env::var("QUAD_ROOT").unwrap_or_else(|_| "../..".into()));
    let env_path = root.join("device.env");
    println!("cargo:rerun-if-changed={}", env_path.display());
    println!("cargo:rerun-if-env-changed=QUAD_ROOT");

    let vars = fs::read_to_string(&env_path).map(|t| parse_env(&t)).unwrap_or_default();
    let get = |k: &str| vars.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone()).unwrap_or_default();

    let mut out = String::from("// 由 build.rs 產生，含 Wi-Fi 密碼與控制 token，勿進版控。\n");
    out += &format!("pub const WIFI_SSID: &str = {:?};\n", get("WIFI_SSID"));
    out += &format!("pub const WIFI_PASSWORD: &str = {:?};\n", get("WIFI_PASSWORD"));
    out += &format!("pub const CONTROL_TOKEN: &str = {:?};\n", get("QUAD_CONTROL_TOKEN"));
    let path = PathBuf::from(env::var("OUT_DIR").unwrap()).join("config.rs");
    fs::write(path, out).unwrap();
}
