"""Stress and failure tests: noise, occlusion, disappearance, lighting.

These exercise the robustness knobs in :class:`~config.RobustnessConfig` through the
synthetic renderer + vision pipeline, and verify graceful degradation (no crash,
sensible detection behaviour, clean tracking-loss handling).
"""

import numpy as np
import pytest

from config import CONFIG, RobustnessConfig
from utilities.transforms import make_transform, homogeneous
from utilities.synthetic_renderer import SyntheticRenderer
from vision.camera import CameraModel
from vision.vision_pipeline import VisionPipeline


def _camera_looking_at(obj, standoff=0.8):
    """World camera pose looking at ``obj`` from ``standoff`` along -x."""
    eye = np.asarray(obj) + np.array([standoff, 0.0, 0.0])
    fwd = np.asarray(obj) - eye
    fwd = fwd / np.linalg.norm(fwd)
    right = np.cross([0, 0, 1.0], fwd)
    right /= np.linalg.norm(right)
    down = np.cross(fwd, right)
    return homogeneous(np.column_stack([right, down, fwd]), eye)


@pytest.fixture
def setup():
    cam = CameraModel()
    obj = np.array([0.0, 0.0, 0.0])
    T = _camera_looking_at(obj)
    return cam, obj, T


def test_detects_under_clean_conditions(setup):
    cam, obj, T = setup
    rob = RobustnessConfig()
    img = SyntheticRenderer(cam, rob).render(T, obj)
    res = VisionPipeline(dt=0.05).process(img)
    assert res.detection.found


def test_survives_heavy_gaussian_noise(setup):
    cam, obj, T = setup
    rob = RobustnessConfig(image_gaussian_noise_std=25.0)
    np.random.seed(0)
    img = SyntheticRenderer(cam, rob).render(T, obj)
    res = VisionPipeline(dt=0.05).process(img)
    assert res.detection.found          # colour segmentation tolerates the noise


def test_partial_occlusion_still_detects(setup):
    cam, obj, T = setup
    rob = RobustnessConfig(occlusion_fraction=0.4)
    img = SyntheticRenderer(cam, rob).render(T, obj)
    res = VisionPipeline(dt=0.05).process(img)
    assert res.detection.found


def test_object_disappears_is_handled(setup):
    cam, obj, T = setup
    rob = RobustnessConfig(inject_object_disappear_at_s=0.0)
    img = SyntheticRenderer(cam, rob).render(T, obj, t=1.0)
    pipe = VisionPipeline(dt=0.05)
    res = pipe.process(img, timestamp=1.0)
    # No prior track + no detection => truly lost (no fabricated centroid).
    assert not res.detection.found and res.filtered_centroid_px is None


def test_lighting_variation(setup):
    cam, obj, T = setup
    for gain in (0.5, 1.5):
        rob = RobustnessConfig(lighting_gain=gain)
        img = SyntheticRenderer(cam, rob).render(T, obj)
        res = VisionPipeline(dt=0.05).process(img)
        assert res.detection.found


def test_kalman_bridges_short_dropout(setup):
    """After a track exists, a dropped frame yields a predicted centroid."""
    cam, obj, T = setup
    pipe = VisionPipeline(dt=0.05)
    pipe.process(SyntheticRenderer(cam).render(T, obj))          # establish track
    blank = np.full((cam.height, cam.width, 3), 25, dtype=np.uint8)
    res = pipe.process(blank, timestamp=0.05)
    assert res.filtered_centroid_px is not None                 # dead-reckoned
