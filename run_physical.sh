#!/bin/bash

cd "$(dirname "$0")"

read -r control_host _ <<< "${SSH_CLIENT:-}"

if [ -z "$control_host" ]; then
    echo "Could not determine laptop IP"
    exit 1
fi

echo "Laptop IP: $control_host"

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

log_args=()
if [ "${1:-}" = "log" ]; then
    mkdir -p logs
    log_args=(--log "logs/run_$(date +%Y%m%d_%H%M%S).csv")
    echo "Logging to ${log_args[1]}"
fi

if [ "${1:-}" = "preview" ]; then
    wait "$stream_pid"
else
    # Voice is on by default with the safe profile (8 cm, 20 deg, 1 s hold).
    voice_option=(--enable-physical-voice --voice-distance 0.08 --voice-angle 20 --voice-forward-hold 1.0)
    if [ "${1:-}" = "voice" ] || [ "${1:-}" = "voice-demo" ]; then
        voice_option=(--enable-physical-voice --voice-distance "${2:-0.08}" --voice-angle "${3:-20}"
                      --voice-forward-hold "${4:-1.0}")
        if [ "$1" = "voice-demo" ]; then
            voice_option+=(--voice-demo)
        fi
    fi
    sudo python3 robot_io.py \
        --control-host "$control_host" \
        --control-port 5005 \
        --torque-limit 0.3 \
        --duration inf "${voice_option[@]}" "${log_args[@]}"
fi
