#!/bin/bash
# nano_run_detector.sh -- (re)start nano_detector.py on the Jetson Nano as a background container that restarts by
# itself (crash, reboot) and keeps reconnecting to Brev. Run on the Nano:  bash ~/ji/data/nano_run_detector.sh
#   log:   docker logs -f nano_detector        stop:  docker rm -f nano_detector
# Needs ~/ji/data with nano_detector.py, nano_yolo.py and the engine (RUNBOOK.md, "Jetson Nano").
ENGINE=${1:-yolo/yolov8n_832x1280.fp16.engine}
docker rm -f nano_detector >/dev/null 2>&1
docker run -d --name nano_detector --restart unless-stopped --runtime nvidia --network host \
  -v "$HOME/ji/data:/jetson-inference/data" -w /jetson-inference/data \
  dustynv/jetson-inference:r32.7.1 python3 -u nano_detector.py "$ENGINE" 127.0.0.1 8231
sleep 8
docker logs nano_detector 2>&1 | grep -v '^\[TRT\]' | tail -5
