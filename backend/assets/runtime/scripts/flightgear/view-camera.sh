#!/usr/bin/env bash
# Optional GT-compatible receiver. The two senders run inside FlightGear.
set -euo pipefail
case ${1:-front} in
    front|forward) port=5606 ;;
    bottom) port=5604 ;;
    *) echo "Usage: $0 [front|bottom]" >&2; exit 2 ;;
esac
exec gst-launch-1.0 -e udpsrc address=127.0.0.1 port="$port" \
    caps='application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96' \
    ! rtpjitterbuffer latency=30 drop-on-latency=true \
    ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false
