//! USB 指令介面：UART0（經 CH340 接到主機）一行一個 JSON，回應直接印到 stdout。
//! 不需認證：能接 USB 就能直接燒錄，認證沒有意義。

use std::io::BufRead;

use esp_idf_svc::sys;

use crate::control::{handle_line, Shared};

pub fn run(st: Shared) -> ! {
    // 預設的 UART VFS 讀取不阻塞；裝上驅動並讓 VFS 改用驅動，stdin 才會阻塞等一整行
    unsafe {
        sys::uart_driver_install(0, 1024, 0, 0, core::ptr::null_mut(), 0);
        sys::uart_vfs_dev_use_driver(0);
    }
    log::info!("usb ready");
    let stdin = std::io::stdin();
    let mut line = String::new();
    loop {
        line.clear();
        match stdin.lock().read_line(&mut line) {
            Ok(n) if n > 0 && !line.trim().is_empty() => println!("{}", handle_line(&st, &line)),
            Ok(_) => std::thread::sleep(std::time::Duration::from_millis(10)),
            Err(e) => {
                log::warn!("stdin: {e}");
                std::thread::sleep(std::time::Duration::from_millis(100));
            }
        }
    }
}
