#!/bin/bash

FRAME_FPS=60
FRAME_SIZE=640x480
FRAME_TIME=10

if [ -z "$1" ]; then
  echo "Usage: $0 <output_file> [w*h=640x480] [fps=60] [time=10]"
  exit 1
else
  OUTPUT_FILE="$1"
fi

if [ -n "$2" ]; then
  FRAME_SIZE="$2"
fi

if [ -n "$3" ]; then
  FRAME_FPS="$3"
fi

if [ -n "$4" ]; then
  FRAME_TIME="$4"
fi

ffmpeg -f lavfi -i testsrc=duration=$FRAME_TIME:size=$FRAME_SIZE:rate=$FRAME_FPS -vcodec libx264 -pix_fmt yuv420p -g 1 $OUTPUT_FILE
