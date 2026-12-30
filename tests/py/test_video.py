"""Marker tracking on a rendered clip of a simulated run."""

import numpy as np
import pytest

from tools import logs, video_track

cv2 = pytest.importorskip("cv2")

FPS, SCALE, OFFSET = 240.0, 0.001, 2.3417  # m per pixel, video start on the log clock
GROUND, LED = 460, (20, 20, 24, 24)
MARKER = (0.010, 0.030)


def led_pattern(t: np.ndarray) -> np.ndarray:
    states = np.random.default_rng(5).integers(0, 2, 2000)
    return states[(t / 0.05).astype(int)]


@pytest.fixture(scope="module")
def clip(simulate, tmp_path_factory):
    _, log = simulate("--height", "0.15", "--hops", "22")
    log.data["led"] = led_pattern(log["t"]).astype(float)
    path = tmp_path_factory.mktemp("video") / "clip.avi"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 30, (320, 480))
    rng = np.random.default_rng(2)
    shift = 4  # fixed-point bits of the circle position
    for k in range(int(5 * FPS)):
        t = OFFSET + k / FPS
        # The exposure lasts the whole frame.
        z = np.interp(t, log["t"], log["z_true"])
        pitch = np.interp(t, log["t"], log["pitch_true"])
        marker = z + MARKER[0] * np.sin(pitch) + MARKER[1] * np.cos(pitch)
        light = led_pattern(np.linspace(t - 0.5 / FPS, t + 0.5 / FPS, 20)).mean()
        frame = np.full((480, 320, 3), 70, np.uint8)
        x, y, w, h = LED
        frame[y : y + h, x : x + w] = int(60 + 180 * light)
        centre = (160 * 2**shift, int(round((GROUND - marker / SCALE) * 2**shift)))
        cv2.circle(frame, centre, 9 * 2**shift, (220, 60, 20), -1, cv2.LINE_AA, shift)
        frame = np.clip(frame + rng.normal(0, 3, frame.shape), 0, 255).astype(np.uint8)
        writer.write(frame)
    writer.release()
    return path, log


def test_time_offset_and_height(clip):
    path, log = clip
    ruler = (300, GROUND, 300, GROUND - 400, 0.4)
    tr = video_track.track(path, FPS, (100, 130), LED, ruler)
    assert np.isfinite(tr.height).all()
    timing = video_track.align(tr, log)
    frame = 1 / FPS
    assert timing["offset_led_s"] == pytest.approx(OFFSET, abs=0.3 * frame)
    assert timing["offset_s"] == pytest.approx(OFFSET, abs=0.2 * frame)
    result = video_track.compare(tr, log, timing["offset_s"], MARKER)
    assert result["boom_rmse_cm"] < 0.15
    truth = 100 * logs.rms(log["z"] - log["z_true"])
    assert result["ukf_rmse_cm"] == pytest.approx(truth, abs=0.2)


def test_ruler_direction_and_scale():
    up, scale = video_track.ruler_scale((10, 400, 10, 100, 0.6))
    assert scale == pytest.approx(0.002)
    assert up == pytest.approx([0, -1])
