#!/usr/bin/env bash
# 在鎖版容器內編譯 Rust 韌體，輸出合併映像 firmware/target/quad-fw-merged.bin。
# 用法: rust/build.sh [release|debug]
# rust/ 掛在 /work（firmware 引用 ../quad-core）；repo 根目錄唯讀掛在 /repo，build.rs 從那裡讀 device.env。
set -euo pipefail
cd "$(dirname "$0")"
ROOT=$(cd .. && pwd)
PROFILE=${1:-release}
IMAGE=quad-rust:esp1.100-idf5.5.5
FLAG=$([[ "$PROFILE" == release ]] && echo --release || true)
mkdir -p firmware/target
timeout 3600 docker run --rm \
  --user "$(id -u):$(id -g)" -e HOME=/work/firmware/target/.home -e CARGO_HOME=/work/firmware/target/.cargo-home \
  -e QUAD_ROOT=/repo \
  --memory 8g --cpus 6 --pids-limit 4096 --log-opt max-size=10m --log-opt max-file=3 \
  -v "$PWD":/work -v "$ROOT":/repo:ro -w /work/firmware "$IMAGE" bash -lc "
    set -e
    . /opt/export-esp.sh
    cargo build $FLAG
    ELF=target/xtensa-esp32-espidf/$PROFILE/quad-fw
    espflash save-image --chip esp32 --merge --partition-table partitions.csv --flash-size 4mb \$ELF target/quad-fw-merged.bin
    ls -l \$ELF target/quad-fw-merged.bin"
sha256sum firmware/target/quad-fw-merged.bin
