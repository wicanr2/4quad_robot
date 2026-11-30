# 四足機器人 Rust 韌體的鎖版工具鏈：ESP-IDF v5.5.5 + Rust for Xtensa（espup 安裝）
# ESP32 是 Xtensa 架構，要用 esp-rs/rust-build 的分支工具鏈，stock Rust 不支援。
FROM espressif/idf:v5.5.5
ENV RUSTUP_HOME=/opt/rustup CARGO_HOME=/opt/cargo PATH=/opt/cargo/bin:$PATH
RUN apt-get update && apt-get install -y --no-install-recommends pkg-config libudev-dev curl \
    && rm -rf /var/lib/apt/lists/*
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable \
    && curl -sSfL -o /usr/local/bin/espup https://github.com/esp-rs/espup/releases/download/v0.19.0/espup-x86_64-unknown-linux-gnu \
    && chmod +x /usr/local/bin/espup \
    && espup install --toolchain-version 1.100.0.0 --targets esp32 --std --export-file /opt/export-esp.sh \
    && cargo install --locked ldproxy@0.3.5 espflash@4.7.0 \
    && rm -rf /opt/cargo/registry /opt/cargo/git \
    && chmod -R a+rwX /opt/cargo /opt/rustup
# espup 產生的 LIBCLANG_PATH 等設定，進容器時載入
RUN echo '. /opt/export-esp.sh' >> /etc/bash.bashrc
