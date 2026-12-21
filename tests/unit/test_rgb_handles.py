import unittest

import numpy as np

from rlbench.backend.utils import rgb_handles_to_mask


class TestRGBHandles(unittest.TestCase):

    def test_stored_masks_preserve_all_three_bytes(self):
        pixels = np.array([[[1, 2, 3], [255, 255, 255]]], dtype=np.uint8)
        mask = rgb_handles_to_mask(pixels)
        np.testing.assert_array_equal(mask, [[0x030201, 0xffffff]])

    def test_sensor_mask_can_be_decoded_twice(self):
        pixels = np.array([[[0, 1, 0], [254, 2, 1]]], dtype=np.float32) / 255
        original = pixels.copy()
        for _ in range(2):
            mask = rgb_handles_to_mask(pixels)
            np.testing.assert_array_equal(mask, [[256, 0x0102fe]])
            np.testing.assert_array_equal(pixels, original)
