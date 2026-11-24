#!/bin/bash
# nano_run_kinect.sh -- (re)start nano_kinect_people.py on the Jetson Nano as a background container.
# Run on the Nano:  bash ~/ji/data/nano_run_kinect.sh [ENGINE] [extra args]
#   log:  docker logs -f nano_kinect          stop:  docker rm -f nano_kinect
#   view from the Mac:  ssh -N -L 8240:127.0.0.1:8240 a@<nano>   then  http://localhost:8240
# Needs: libfreenect built into ~/.local (RUNBOOK.md, "Kinect v1"), the udev rule, the Kinect on its 12 V adapter,
# and ~/ji/data with nano_kinect_people.py, nano_yolo.py and the engine.
ENGINE=${1:-yolo/yolov8n_416x640.fp16.engine}
shift
docker rm -f nano_kinect >/dev/null 2>&1
docker run -d --name nano_kinect --restart unless-stopped --runtime nvidia --network host --privileged \
  -v /dev/bus/usb:/dev/bus/usb \
  -v "$HOME/.local/lib:/kinect/lib:ro" \
  -e LD_LIBRARY_PATH=/kinect/lib -e PYTHONPATH=/kinect/lib/python3.6/site-packages \
  -v "$HOME/ji/data:/jetson-inference/data" -w /jetson-inference/data \
  dustynv/jetson-inference:r32.7.1 python3 -u nano_kinect_people.py "$ENGINE" "$@"
sleep 10
docker logs nano_kinect 2>&1 | grep -v '^\[TRT\]\|write_register\|Stream 70' | tail -5
