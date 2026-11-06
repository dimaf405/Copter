#!/usr/bin/env python3
"""Regression checks for complete-window CAN command timing measurements.

AP_FLAKE8_CLEAN
"""

import unittest

from can1_servo_sitl import measure_timing


class ServoTimingTest(unittest.TestCase):
    def test_continuous_stream(self):
        rate, gap = measure_timing([index / 50 for index in range(600)], 2, 12, 1)
        self.assertAlmostEqual(rate, 50)
        self.assertAlmostEqual(gap, 0.02)

    def test_trailing_silence(self):
        rate, gap = measure_timing([index / 50 for index in range(150)], 2, 12, 1)
        self.assertAlmostEqual(rate, 5)
        self.assertAlmostEqual(gap, 9.02)

    def test_slow_simulation(self):
        rate, gap = measure_timing([index / 12.5 for index in range(150)], 2, 12, 0.25)
        self.assertAlmostEqual(rate, 50)
        self.assertAlmostEqual(gap, 0.02)


if __name__ == '__main__':
    unittest.main()
