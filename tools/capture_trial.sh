#!/bin/bash
echo "Starting radio capture and webcam recording..."

# Start video in the background
ffmpeg -f v4l2 -i /dev/video0 -t 120 -c:v libx264 -pix_fmt yuv420p "webcam_$(date +%Y%m%d_%H%M%S).mp4" &

# Start your radio capture
python /tmp/logdata.py checking 120

