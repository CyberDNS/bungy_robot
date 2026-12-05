"""Box rotation in camera_node: a box must cover the same pixels after rotating the image."""
import numpy as np
import pytest

from bungy_bringup.camera_node import rotate_box

W, H = 8, 6
BOX = (1, 2, 3, 2)  # x, y, w, h


def mask(width, height, box):
    m = np.zeros((height, width), dtype=bool)
    x, y, w, h = box
    m[y:y + h, x:x + w] = True
    return m


@pytest.mark.parametrize('rotation', [0, 90, 180, 270])
def test_box_follows_image_rotation(rotation):
    rotated_image = np.rot90(mask(W, H, BOX), k=-rotation // 90)  # same call as camera_node
    rh, rw = rotated_image.shape
    assert (rw, rh) == ((W, H) if rotation in (0, 180) else (H, W))
    assert np.array_equal(mask(rw, rh, rotate_box(BOX, rotation, W, H)), rotated_image)
