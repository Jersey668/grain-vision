from types import SimpleNamespace

import numpy as np
import pytest

from grain_vision.ros.convert import image_to_depth, stamp_seconds


def msg(array, encoding, pad=0):
    h, w = array.shape
    row = array.astype(array.dtype.newbyteorder('<')).tobytes()
    step = w * array.itemsize + pad
    data = b''.join(row[i * w * array.itemsize:(i + 1) * w * array.itemsize] + b'\0' * pad for i in range(h))
    return SimpleNamespace(encoding=encoding, is_bigendian=0, height=h, width=w, step=step, data=data)


def test_16uc1_with_row_padding():
    raw = np.array([[1000, 0], [1500, 2000]], np.uint16)
    depth = image_to_depth(msg(raw, '16UC1', pad=4))
    assert depth[0, 0] == pytest.approx(1.0) and np.isnan(depth[0, 1]) and depth[1, 1] == pytest.approx(2.0)


def test_32fc1_and_bad_encoding():
    depth = image_to_depth(msg(np.array([[0.5, np.nan]], np.float32), '32FC1'))
    assert depth[0, 0] == pytest.approx(0.5) and np.isnan(depth[0, 1])
    with pytest.raises(ValueError):
        image_to_depth(msg(np.zeros((1, 1), np.uint8), 'rgb8'))


def test_stamp_seconds():
    assert stamp_seconds(SimpleNamespace(sec=3, nanosec=500_000_000)) == pytest.approx(3.5)
