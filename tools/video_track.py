#!/usr/bin/env python3
"""Height of the robot from a 240 fps video, compared with a robot log.

    python -m tools.video_track clip.mov log.csv --fps 240 \\
        --marker-hue 100 130 --led 1210,340,30,30 --ruler 220,900,224,180,0.60 \\
        --marker-offset 0.010,0.030 [--save]

1. The marker is found in every frame by its colour, with sub-pixel accuracy.
2. The ruler (two image points and their distance in metres) gives the scale and
   the vertical direction.
3. The LED blinks in a pseudo-random pattern that is also in the log. The
   correlation of both gives the time offset; many edges make it finer than one
   frame. The offset is refined by correlating the vertical speed of the marker
   with that of the boom encoders. The estimate under test is never used for the
   alignment, otherwise part of its error would disappear in the time shift.
4. The estimated and the boom height are compared with the video.

Phones store slow motion with a play-back rate of 30 fps: --fps is the rate the
video was recorded with. Without --marker-offset the constant height difference
between marker and hip is unknown and removed, which the result says.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from tools import logs, params

RESULTS = params.ROOT / "bench" / "results" / "robot"


@dataclass
class Track:
    t: np.ndarray  # s, first frame = 0
    height: np.ndarray  # m along the ruler, NaN where the marker was not found
    led: np.ndarray  # mean brightness of the LED region


def ruler_scale(ruler: tuple[float, ...]) -> tuple[np.ndarray, float]:
    """Unit vector pointing up in the image and metres per pixel."""
    x0, y0, x1, y1, length = ruler
    d = np.array([x1 - x0, y1 - y0])
    if d[1] > 0:  # image y points down
        d = -d
    pixels = float(np.hypot(*d))
    return d / pixels, length / pixels


def find_marker(hsv: np.ndarray, hue: tuple[int, int], min_area: int) -> tuple[float, float] | None:
    """Centroid of the largest saturated blob, weighted with the saturation."""
    lo, hi = hue
    if lo <= hi:
        mask = cv2.inRange(hsv, (lo, 90, 60), (hi, 255, 255))
    else:  # red wraps around
        mask = cv2.inRange(hsv, (lo, 90, 60), (179, 255, 255)) | cv2.inRange(hsv, (0, 90, 60), (hi, 255, 255))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count < 2:
        return None
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, w, h, area = stats[best]
    if area < min_area:
        return None
    # Two pixels of margin include the blurred rim, which carries the sub-pixel position.
    x0, y0 = max(x - 2, 0), max(y - 2, 0)
    patch = hsv[y0 : y + h + 2, x0 : x + w + 2, 1].astype(float)
    weight = np.clip(patch - np.percentile(patch, 5), 0, None)
    ys, xs = np.mgrid[0 : patch.shape[0], 0 : patch.shape[1]]
    total = weight.sum()
    return x0 + float((weight * xs).sum() / total), y0 + float((weight * ys).sum() / total)


def track(
    video: Path, fps: float, hue: tuple[int, int], led: tuple[int, ...], ruler: tuple[float, ...], min_area: int = 20
) -> Track:
    up, scale = ruler_scale(ruler)
    lx, ly, lw, lh = led
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {video}")
    heights, brightness = [], []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        brightness.append(float(frame[ly : ly + lh, lx : lx + lw].mean()))
        c = find_marker(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), hue, min_area)
        heights.append(np.nan if c is None else scale * float(up @ (np.array(c) - np.array(ruler[:2]))))
    cap.release()
    return Track(np.arange(len(heights)) / fps, np.array(heights), np.array(brightness))


def _correlation(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a - a.mean(), b - b.mean()
    n = np.sqrt((a @ a) * (b @ b))
    return float(a @ b / n) if n > 0 else 0.0


def _best_shift(
    t: np.ndarray, x: np.ndarray, t_ref: np.ndarray, ref: np.ndarray, shifts: np.ndarray, window: float = 0.0
) -> tuple[float, float]:
    """Shift s that maximises corr(x(t), ref(t + s)), with parabolic interpolation."""
    if window > 0:  # exposure time: average the reference over it
        n = max(1, int(round(window / np.median(np.diff(t_ref)))))
        ref = np.convolve(ref, np.ones(n) / n, mode="same")
    score = []
    for s in shifts:
        inside = (t + s >= t_ref[0]) & (t + s <= t_ref[-1])
        score.append(_correlation(x[inside], np.interp(t[inside] + s, t_ref, ref)) if inside.sum() > 50 else -1.0)
    score = np.array(score)
    k = int(np.argmax(score))
    if 0 < k < len(shifts) - 1:
        a, b, c = score[k - 1 : k + 2]
        curvature = a - 2 * b + c
        if curvature < 0:
            return shifts[k] + 0.5 * (a - c) / curvature * (shifts[1] - shifts[0]), score[k]
    return float(shifts[k]), score[k]


def align(tr: Track, log: logs.Log) -> dict[str, float]:
    """Offset t_log = t_video + offset."""
    t = log["t"]
    if np.ptp(log["led"]) == 0:
        raise SystemExit("the log has no LED pattern: start hopstan_hw with --led")
    frame = tr.t[1] - tr.t[0]
    coarse, _ = _best_shift(tr.t, tr.led, t, log["led"], np.arange(t[0] - tr.t[-1], t[-1], frame / 2))
    fine, led_score = _best_shift(
        tr.t, tr.led, t, log["led"], np.arange(coarse - 2 * frame, coarse + 2 * frame, frame / 20), window=frame
    )
    good = np.isfinite(tr.height)
    speed = np.gradient(np.interp(tr.t, tr.t[good], tr.height[good]), tr.t)
    speed = np.convolve(speed, np.ones(3) / 3, mode="same")
    refined, speed_score = _best_shift(
        tr.t, speed, t, np.gradient(log["z_true"], t), np.arange(fine - 2 * frame, fine + 2 * frame, frame / 20)
    )
    return {
        "offset_led_s": float(fine),
        "offset_s": float(refined),
        "led_correlation": float(led_score),
        "speed_correlation": float(speed_score),
    }


def compare(tr: Track, log: logs.Log, offset: float, marker: tuple[float, float] | None) -> dict:
    """RMSE of the UKF and of the boom height against the video."""
    t = tr.t + offset
    ok = np.isfinite(tr.height) & (t >= log["t"][0]) & (t <= log["t"][-1])
    if ok.sum() < 100:
        raise SystemExit("video and log hardly overlap")
    t = t[ok]
    at = lambda name: np.interp(t, log["t"], log[name])  # noqa: E731
    video = tr.height[ok]
    if marker is not None:  # marker to hip axis, using the pitch
        mx, mz = marker
        pitch = at("pitch_true")
        video = video - (mx * np.sin(pitch) + mz * np.cos(pitch))
    out: dict = {"frames": int(ok.sum()), "frames_without_marker": int(np.sum(~np.isfinite(tr.height)))}
    for name, column in (("ukf", "z"), ("boom", "z_true")):
        error = at(column) - video
        out[f"{name}_bias_cm"] = 100 * float(np.mean(error)) if marker is not None else None
        out[f"{name}_rmse_without_bias_cm"] = 100 * float(np.std(error))
        if marker is not None:
            out[f"{name}_rmse_cm"] = 100 * logs.rms(error)
    return out


def numbers(kind, count: int):
    def parse(text: str):
        values = tuple(kind(x) for x in text.split(","))
        if len(values) != count:
            raise argparse.ArgumentTypeError(f"expected {count} numbers")
        return values

    return parse


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("video", type=Path)
    ap.add_argument("log", type=Path)
    ap.add_argument("--fps", type=float, default=240.0)
    ap.add_argument("--marker-hue", type=int, nargs=2, required=True, metavar=("LOW", "HIGH"), help="OpenCV hue 0-179")
    ap.add_argument("--led", type=numbers(int, 4), required=True, metavar="X,Y,W,H")
    ap.add_argument(
        "--ruler", type=numbers(float, 5), required=True, metavar="X0,Y0,X1,Y1,METRES", help="first point: ground level"
    )
    ap.add_argument("--marker-offset", type=numbers(float, 2), metavar="X,Z", help="m, marker relative to the hip axis")
    ap.add_argument("--save", action="store_true")
    args = ap.parse_args()
    log = logs.load(args.log)
    tr = track(args.video, args.fps, tuple(args.marker_hue), args.led, args.ruler)
    timing = align(tr, log)
    result = {
        "video": args.video.name,
        "log": args.log.name,
        "fps": args.fps,
        **timing,
        **compare(tr, log, timing["offset_s"], args.marker_offset),
    }
    print(json.dumps(result, indent=2))
    if args.save:
        RESULTS.mkdir(parents=True, exist_ok=True)
        (RESULTS / "video_height.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
