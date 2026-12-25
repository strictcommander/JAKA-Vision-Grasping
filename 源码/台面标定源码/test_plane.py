"""无需相机的几何回归测试。"""

import unittest

import cv2 as cv
import numpy as np

from plane import BoardError, calibrate, fit


class PlaneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        grid = np.mgrid[0:9, 0:6].T.astype(float)
        x, y = grid[:, :, 0], grid[:, :, 1]
        cls.grid = np.dstack((220 + x * 55 + y * 4, 480 + x * 3 - y * 55))

    def test_order(self):
        for index, points in enumerate((self.grid, self.grid[:, ::-1],
                                        self.grid[::-1], self.grid[::-1, ::-1])):
            result = fit(points)
            self.assertEqual(result.origin, index)
            np.testing.assert_allclose(result.at(*self.grid[0, 0]), (0, 0), atol=1e-4)
            np.testing.assert_allclose(result.at(*self.grid[5, 8]), (200, 125), atol=1e-4)

    def test_board(self):
        frame = np.full((720, 1280, 3), 255, np.uint8)
        for row in range(7):
            for col in range(10):
                if (row + col) % 2 == 0:
                    x, y = 180 + col * 60, 100 + row * 60
                    cv.rectangle(frame, (x, y), (x + 59, y + 59), (0, 0, 0), -1)
        result = calibrate(frame)
        np.testing.assert_allclose(result.at(239.5, 459.5), (0, 0), atol=0.2)
        np.testing.assert_allclose(result.at(479.5, 279.5), (100, 75), atol=0.2)

    def test_extrapolation(self):
        p = fit(self.grid)
        pos = p.at(216, 535)
        np.testing.assert_allclose(pos, (0, -25), atol=1e-4)
        self.assertFalse(p.inside(*pos))
        self.assertIsNone(p.at(-3, 140))

    def test_empty(self):
        with self.assertRaises(BoardError):
            calibrate(np.full((720, 1280, 3), 255, np.uint8))

    def test_bad_point(self):
        points = self.grid.copy()
        points[2, 3] += (12, 7)
        with self.assertRaises(BoardError):
            fit(points)


if __name__ == "__main__":
    unittest.main()
