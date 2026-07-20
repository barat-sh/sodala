"""Vision tests on synthetic images: colour detection, ArUco, Kalman, robustness."""

import cv2
import numpy as np
import pytest

from config import CONFIG, VisionConfig, DetectionMode
from vision.camera import CameraModel
from vision.detector_color import ColorDetector
from vision.kalman import CentroidKalman
from vision.vision_pipeline import VisionPipeline


# --------------------------------------------------------------------------- #
# Synthetic-image helpers
# --------------------------------------------------------------------------- #
def make_red_square(cx, cy, size=60, shape=(480, 640), noise=0.0):
    """BGR image with a red square centred at (cx, cy)."""
    img = np.full((shape[0], shape[1], 3), 30, dtype=np.uint8)   # dark background
    h = size // 2
    cv2.rectangle(img, (cx - h, cy - h), (cx + h, cy + h), (30, 30, 220), -1)  # BGR red
    if noise > 0:
        img = np.clip(img.astype(float) + np.random.normal(0, noise, img.shape),
                      0, 255).astype(np.uint8)
    return img


# --------------------------------------------------------------------------- #
# Camera model
# --------------------------------------------------------------------------- #
def test_camera_intrinsics_and_projection_roundtrip():
    cam = CameraModel()
    assert cam.cx == cam.width / 2 and cam.cy == cam.height / 2
    pt = np.array([0.1, -0.05, 0.8])
    uv = cam.project(pt)
    back = cam.backproject(uv, depth=0.8)
    assert np.allclose(back, pt, atol=1e-6)


def test_depth_from_apparent_size_monotonic():
    cam = CameraModel()
    near = cam.depth_from_apparent_size(200, 0.05)
    far = cam.depth_from_apparent_size(50, 0.05)
    assert far > near      # smaller apparent size => farther away


# --------------------------------------------------------------------------- #
# Colour detector
# --------------------------------------------------------------------------- #
def test_color_detects_centroid():
    det = ColorDetector()
    img = make_red_square(320, 240, size=80)
    d = det.detect(img)
    assert d.found
    assert abs(d.centroid_px[0] - 320) < 3
    assert abs(d.centroid_px[1] - 240) < 3


def test_color_no_false_positive_on_empty():
    det = ColorDetector()
    empty = np.full((480, 640, 3), 30, dtype=np.uint8)
    assert not det.detect(empty).found


def test_color_robust_to_moderate_noise():
    det = ColorDetector()
    np.random.seed(0)
    img = make_red_square(300, 200, size=80, noise=15.0)
    d = det.detect(img)
    assert d.found
    assert abs(d.centroid_px[0] - 300) < 8 and abs(d.centroid_px[1] - 200) < 8


def test_color_handles_partial_occlusion():
    det = ColorDetector()
    img = make_red_square(320, 240, size=100)
    img[:, 320:] = 30            # occlude right half
    d = det.detect(img)
    assert d.found               # left half still detected
    assert d.centroid_px[0] < 320


# --------------------------------------------------------------------------- #
# Kalman filter
# --------------------------------------------------------------------------- #
def test_kalman_tracks_constant_velocity():
    kf = CentroidKalman(dt=0.1)
    true = np.array([100.0, 100.0])
    vel = np.array([5.0, 2.0])
    est = None
    for k in range(30):
        meas = true + k * vel
        est = kf.update(meas)
    # After convergence the estimate should track the measurement closely.
    assert np.linalg.norm(est - (true + 29 * vel)) < 5.0


def test_kalman_dead_reckons_on_dropout():
    kf = CentroidKalman(dt=0.1)
    for k in range(15):
        kf.update(np.array([100.0 + 5 * k, 100.0]))
    before = kf.x[:2].copy()
    pred = kf.update(None)               # missed detection -> predict only
    assert pred[0] > before[0]           # continues moving in +u direction


# --------------------------------------------------------------------------- #
# Full pipeline
# --------------------------------------------------------------------------- #
def test_pipeline_color_feature_error_sign():
    pipe = VisionPipeline(dt=0.1)
    # Object left of centre => normalised ex < 0.
    img = make_red_square(200, 240, size=80)
    res = pipe.process(img, 0.0)
    assert res.detection.found
    assert res.feature_error[0] < 0


def test_pipeline_survives_occlusion_frame():
    pipe = VisionPipeline(dt=0.1)
    pipe.process(make_red_square(320, 240, 80), 0.0)
    res = pipe.process(np.full((480, 640, 3), 30, dtype=np.uint8), 0.1)
    # Kalman provides a filtered centroid even though detection failed this frame.
    assert res.filtered_centroid_px is not None


# --------------------------------------------------------------------------- #
# ArUco (skipped if unavailable)
# --------------------------------------------------------------------------- #
@pytest.mark.skipif(not hasattr(cv2, "aruco"), reason="cv2.aruco not available")
def test_aruco_detects_marker():
    from vision.detector_aruco import ArucoDetector
    cam = CameraModel()
    det = ArucoDetector(cam)
    # Render marker 0 into a white image.
    dict_id = getattr(cv2.aruco, CONFIG.obj.aruco_dictionary)
    adict = cv2.aruco.getPredefinedDictionary(dict_id)
    marker = cv2.aruco.generateImageMarker(adict, CONFIG.obj.aruco_id, 200)
    img = np.full((480, 640), 255, dtype=np.uint8)
    img[140:340, 220:420] = marker
    bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    d = det.detect(bgr)
    assert d.found
    assert d.pose is not None
    assert abs(d.centroid_px[0] - 320) < 5 and abs(d.centroid_px[1] - 240) < 5
