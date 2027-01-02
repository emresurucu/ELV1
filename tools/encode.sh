#!/bin/bash
# Convert any video to a file the ESP32-S3 player can play.
#
#   tools/encode.sh movie.mp4 FILM.ELV [quality] [memory] [size]
#     quality   lower is better (default 22)
#     memory    PSRAM of the board: octal (default), quad, or its speed in MB/s as esp32s3_bench prints it
#     size      largest picture (default 800x448, with quad 640x352)
#
# Needs ffmpeg, a C++17 compiler and libopus (brew install ffmpeg opus | apt install ffmpeg libopus-dev).
# The picture is fitted into the size with sides rounded to multiples of 16. Sources above 25 fps become 24 fps.
set -euo pipefail
[ $# -ge 2 ] || { sed -n '2,10p' "$0"; exit 1; }
input=$1 output=$2 quality=${3:-22} memory=${4:-octal}
size=${5:-$([ "$memory" = quad ] && echo 640x352 || echo 800x448)}
root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

make -s -C "$root/encoder"
probe() { ffprobe -v error -select_streams "$1" -show_entries "stream=$2" -of csv=p=0 "$input" | head -1 | tr -d ','; }
rate=$(probe v:0 avg_frame_rate)
fps=""
if awk -v r="$rate" 'BEGIN { split(r, p, "/"); exit !(p[1] / (p[2] ? p[2] : 1) > 25.01) }'; then fps="fps=24,"; fi
fit="min(${size%x*}/(iw*sar)\\,${size#*x}/ih)"
scale="scale=w='max(16,round(iw*sar*$fit/16)*16)':h='max(16,round(ih*$fit/16)*16)':flags=lanczos:out_color_matrix=bt601"

audio=()
if [ -n "$(probe a:0 codec_name)" ]; then
  flags=$(pkg-config --cflags --libs opus 2>/dev/null || echo "-I/usr/include/opus -lopus")
  cc -O2 -w -o "$tmp/elvaenc" "$root/audio_enc/elvaenc.c" $flags
  ffmpeg -nostdin -v error -i "$input" -map a:0 -ac 1 -ar 48000 -c:a pcm_s16le "$tmp/a.wav"
  "$tmp/elvaenc" "$tmp/a.wav" "$tmp/a.ela" 32
  audio=(-audio "$tmp/a.ela")
fi
ffmpeg -nostdin -v error -i "$input" -map v:0 -an -vf "$fps$scale,setsar=1,format=yuv420p" -f yuv4mpegpipe - |
  "$root/encoder/elvenc" /dev/stdin -q "$quality" -mem "$memory" ${audio[@]+"${audio[@]}"} -o "$output"
