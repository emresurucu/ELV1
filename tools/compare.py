#!/usr/bin/env python3
"""Rate-distortion comparison of ELV1 with x264 and x265 on Tears of Steel.

    python3 tools/compare.py tears_of_steel_1080p.mov [work_dir]

Needs ffmpeg with libx264 and libx265, and encoder/elvenc + elvdec (cd encoder && make).
All encoders: constant QP, slowest practical preset, PSNR tuning, keyframe every 240 frames.
Bit rates are compared at equal quality: for every ELV1 encode, the bitrate the other codec needs for the same
PSNR (or SSIM) is read from its own rate-distortion curve.
ELV1 runs with its default limits, so it also has to stay decodable in real time on an ESP32-S3.
"""
import math
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ENCODER = os.environ.get("ELV_BIN", os.path.join(HERE, "..", "encoder"))
CLIPS = {"bridge": 270, "robot-arm": 390, "church": 452}  # start, seconds
FRAMES, FPS, W, H = 240, 24, 800, 448
X264 = ["-c:v", "libx264", "-preset", "veryslow", "-tune", "psnr", "-g", "240", "-threads", "2"]
X265 = ["-c:v", "libx265", "-preset", "veryslow", "-tune", "psnr", "-g", "240"]
CODECS = {
    "ELV1": (19, 22, 25),
    "H.264 Baseline": (24, 28, 32, 36),
    "H.264 High": (24, 28, 32, 36),
    "H.265 Main": (24, 28, 32, 36),
}


def ffmpeg(*args):
    r = subprocess.run(["ffmpeg", "-nostdin", "-hide_banner", "-y", *args], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr[-2000:])
    return r.stderr


def encode(job):
    codec, clip, q = job
    source = f"{clip}.y4m"
    name = f"{clip}.{codec.replace(' ', '_')}.{q}"
    if codec == "ELV1":
        run = lambda *a: subprocess.run(a, check=True, capture_output=True)
        run(os.path.join(ENCODER, "elvenc"), source, "-q", str(q), "-j", "2", "-o", name + ".elv")
        run(os.path.join(ENCODER, "elvdec"), name + ".elv", "-", name + ".y4m")
        coded, decoded = name + ".elv", name + ".y4m"
    elif codec == "H.265 Main":
        coded = decoded = name + ".hevc"
        ffmpeg("-i", source, *X265, "-x265-params", f"log-level=none:qp={q}:bframes=8:pools=2", coded)
    else:
        coded = decoded = name + ".h264"
        extra = ["-profile:v", "baseline"] if "Baseline" in codec else ["-bf", "8"]
        ffmpeg("-i", source, *X264, *extra, "-qp", str(q), coded)
    log = ffmpeg("-r", str(FPS), "-i", decoded, "-r", str(FPS), "-i", source, "-lavfi",
                 "[0:v]setpts=N,split[a][c];[1:v]setpts=N,split[b][d];[a][b]psnr;[c][d]ssim", "-f", "null", "-")
    assert re.findall(r"frame=\s*(\d+)", log)[-1] == str(FRAMES), name
    psnr = float(re.search(r"PSNR.*average:([\d.]+)", log)[1])
    ssim = float(re.search(r"SSIM.*All:([\d.]+)", log)[1])
    kbps = os.path.getsize(coded) * 8 * FPS / FRAMES / 1000
    if decoded != coded:
        os.remove(decoded)
    return codec, clip, q, kbps, psnr, -10 * math.log10(1 - ssim)


def bitrate_at(points, quality, axis):
    """Bitrate of a codec at a given quality: polynomial through its (quality, log bitrate) points."""
    return math.exp(sum(math.log(p[0]) * math.prod((quality - o[axis]) / (p[axis] - o[axis])
                                                   for o in points if o is not p) for p in points))


def extra_bits(elv, other, axis):
    """Mean extra bitrate of the other codec at the quality of each ELV1 encode, in percent.

    Encodes outside the range measured for the other codec are left out instead of extrapolated.
    """
    low, high = min(p[axis] for p in other), max(p[axis] for p in other)
    inside = [p for p in elv if low <= p[axis] <= high]
    assert inside, "quality ranges do not overlap"
    return sum(bitrate_at(other, p[axis], axis) / p[0] for p in inside) / len(inside) * 100 - 100


def main():
    film = os.path.abspath(sys.argv[1])
    work = sys.argv[2] if len(sys.argv) > 2 else "compare_out"
    os.makedirs(work, exist_ok=True)
    os.chdir(work)
    for clip, start in CLIPS.items():
        ffmpeg("-ss", str(start), "-i", film, "-an", "-frames:v", str(FRAMES), "-vf",
               f"crop=1428:800,scale={W}:{H}:flags=lanczos,format=yuv420p", clip + ".y4m")
    jobs = [(codec, clip, q) for codec, qs in CODECS.items() for q in qs for clip in CLIPS]
    results = {}
    with ThreadPoolExecutor(max(1, (os.cpu_count() or 4) // 3)) as pool:
        for codec, clip, q, kbps, psnr, ssim in pool.map(encode, jobs):
            print(f"{codec:15} {clip:10} q{q}  {kbps:7.1f} kbps  PSNR {psnr:.2f}  SSIM {ssim:.2f} dB", flush=True)
            results.setdefault((codec, clip), []).append((kbps, psnr, ssim))
    print("\nBits needed relative to ELV1 at equal quality:")
    for codec in list(CODECS)[1:]:
        for axis, metric in ((1, "PSNR"), (2, "SSIM")):
            values = [extra_bits(results["ELV1", c], results[codec, c], axis) for c in CLIPS]
            print(f"{codec:15} {metric}  " + "  ".join(f"{c} {v:+.1f}%" for c, v in zip(CLIPS, values)) +
                  f"  | mean {sum(values) / len(values):+.1f}%")


main()
