#!/bin/bash

cd "$(dirname "$0")"

camera_loop() {
    camera_pid=""
    trap 'kill "$camera_pid" 2>/dev/null; wait "$camera_pid" 2>/dev/null; exit 0' TERM HUP

    while true; do
        ffmpeg -nostdin -loglevel error \
            -f v4l2 -input_format mjpeg \
            -video_size 640x480 -framerate 15 \
            -i /dev/video0 -an -c:v copy \
            -f mpjpeg -listen 1 \
            http://0.0.0.0:8080/camera.mjpg &

        camera_pid=$!
        wait "$camera_pid"
        sleep 1
    done
}

camera_loop &
stream_pid=$!

cleanup() {
    kill "$stream_pid" 2>/dev/null
    wait "$stream_pid" 2>/dev/null
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

sleep 1
echo "Camera streaming process started"

if [ "${1:-}" = "preview" ]; then
    wait "$stream_pid"
else
    sudo python3 robot_io.py \
        --control-host 192.168.4.44 \
        --control-port 5005 \
        --torque-limit 0.3 \
        --duration 60
fi
