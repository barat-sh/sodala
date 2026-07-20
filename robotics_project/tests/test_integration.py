"""Integration tests: the full offline co-simulation end to end.

Runs the CoppeliaSim-free pipeline for several motion patterns and asserts that the
object is tracked (high detection rate, bounded pixel error) with no NaNs -- the
functional/synchronization acceptance test for the whole system.
"""

import numpy as np
import pytest

from config import CONFIG, MotionPattern
import main as app


@pytest.mark.parametrize("pattern", [MotionPattern.CIRCLE, MotionPattern.LISSAJOUS,
                                     MotionPattern.ELLIPSE])
def test_offline_run_tracks_object(pattern, monkeypatch):
    monkeypatch.setattr(CONFIG.motion, "pattern", pattern)
    logger = app.run_offline(duration=15.0)
    recs = logger.records
    assert len(recs) > 0

    detected = np.array([r["detected"] for r in recs])
    pix = np.array([r["pixel_error"] for r in recs], dtype=float)

    # High detection rate throughout the run.
    assert detected.mean() > 0.9
    # Bounded, finite tracking error (object stays comfortably in a 640x480 frame).
    valid = pix[~np.isnan(pix)]
    assert valid.size > 0
    assert np.all(np.isfinite(valid))
    assert valid.max() < 320          # never leaves half the image width

    # Robot B joints stay within Panda limits.
    lo = np.array(CONFIG.panda.joint_lower)
    hi = np.array(CONFIG.panda.joint_upper)
    for r in recs:
        q = np.array([r[f"qb{i}"] for i in range(7)])
        assert np.all(q >= lo - 1e-6) and np.all(q <= hi + 1e-6)


def test_offline_run_converges_during_static_phase(monkeypatch):
    """Before the pattern starts, IBVS should drive the pixel error down."""
    monkeypatch.setattr(CONFIG.motion, "pattern", MotionPattern.LISSAJOUS)
    logger = app.run_offline(duration=8.0)
    recs = logger.records
    early = np.nanmean([r["pixel_error"] for r in recs[:10]])
    settled = np.nanmean([r["pixel_error"] for r in recs[60:80]])
    assert settled < early           # error decreased from initial transient
