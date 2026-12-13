"""Overlay mask helpers. No rendering; the rendered check is `python -m vaucanson.perception.check_overlay`."""

import numpy as np

from vaucanson.perception.overlay import draw, iou, outline


def square(lo, hi, n=40):
    m = np.zeros((n, n), dtype=bool)
    m[lo:hi, lo:hi] = True
    return m


def test_iou():
    a = square(10, 30)
    assert iou(a, a) == 1.0
    assert iou(a, square(0, 5)) == 0.0
    assert iou(np.zeros((4, 4), bool), np.zeros((4, 4), bool)) == 1.0
    shifted = np.roll(a, 10, axis=1)                    # half the square still overlaps
    assert abs(iou(a, shifted) - 1 / 3) < 1e-9


def test_outline_is_a_ring_on_the_edge():
    a = square(10, 30)
    ring = outline(a, thickness=1)
    assert ring[10, 20] and ring[29, 20] and not ring[20, 20] and not ring[2, 2]


def test_draw_tints_inside_and_leaves_outside():
    img = np.full((40, 40, 3), 100, np.uint8)
    out = draw(img, square(10, 30), colour=(0, 255, 0), fill=0.5, thickness=1)
    assert out.dtype == np.uint8 and (out[2, 2] == 100).all()
    assert tuple(out[20, 20]) == (50, 178, 50) and tuple(out[10, 20]) == (0, 255, 0)
    assert (img == 100).all()                           # the input is not modified
