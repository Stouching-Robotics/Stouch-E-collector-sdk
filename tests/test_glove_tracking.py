import numpy as np
import pytest

pytest.importorskip("cv2")
from collector.devices.glove.tracking import RoiTracker, TrackingLost


def test_tracks_board_texture_independently_of_rgb_flashing():
    rng = np.random.default_rng(32018)
    marker = rng.integers(40, 220, (44, 44, 3), dtype=np.uint8)
    tracker = RoiTracker((64, 24, 12, 12))
    for i in range(120):
        dx, dy = i // 10, i // 15
        image = np.full((160, 320, 3), 20, dtype=np.uint8)
        image[80+dy:124+dy, 52+dx:96+dx] = marker
        image[24+dy:36+dy, 64+dx:76+dx] = [(i*83)%256, (i*41)%256, (i*137)%256]
        if i < 2:
            image = np.clip(image.astype(float) * 1.4, 0, 255).astype(np.uint8)
        x, y, w, h = tracker.update(image)
        assert abs(x - (64+dx)) <= 2
        assert abs(y - (24+dy)) <= 2
    assert tracker.summary()["minimum_correlation"] >= 0.6


def test_missing_board_texture_is_a_tracking_failure():
    tracker = RoiTracker((64, 24, 12, 12))
    with pytest.raises(TrackingLost, match="insufficient texture"):
        tracker.update(np.zeros((160, 320, 3), dtype=np.uint8))
