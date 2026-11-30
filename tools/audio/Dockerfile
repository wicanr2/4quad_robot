# 端對端語音測試：透過主機 PulseAudio socket 用筆電喇叭播音，並讀兩台裝置的序列埠
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends pulseaudio-utils \
    && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir pyserial==3.5
WORKDIR /work
