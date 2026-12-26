"""Offline checks for independent direction and range measurements."""

import math
import unittest

from calibrate import endpoint, ids, measure


class Calibration(unittest.TestCase):
    def test_directions_and_ends(self):
        self.assertEqual(
            ids, [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 15, 16, 17, 18, 19]
        )
        for j, sid in enumerate(ids):
            for sign in (-1, 1):
                zero = 2052
                r = measure(j, 1700, 1700 + sign * 80, zero, {})
                self.assertEqual((r["id"], r["sign"], r["offset"]), (sid, sign, 4))
                self.assertNotIn("span", r)
                if sid != 24:
                    r = endpoint(j, "negative", zero - sign * 400, r)
                    self.assertNotIn("span", r)
                r = endpoint(j, "positive", zero + sign * 380, r)
                self.assertTrue(r["home_ok"])
                self.assertAlmostEqual(
                    r["limit_rad"][0], 0 if sid == 24 else -400 * math.tau / 4096
                )
                self.assertAlmostEqual(r["limit_rad"][1], 380 * math.tau / 4096)
                again = endpoint(j, "positive", zero + sign * 390, r)
                self.assertEqual(again["negative"], r["negative"])
                same = measure(j, 1700, 1700 + sign * 60, zero, again)
                self.assertEqual(same["span"], again["span"])
                self.assertNotIn("span", measure(j, 1700, 1700 - sign * 60, zero, same))

    def test_short_travel_and_bad_input(self):
        r = measure(2, 2000, 1940, 2048, {})
        with self.assertRaises(ValueError):
            endpoint(2, "positive", 2160, r)
        r = endpoint(2, "positive", 1930, r)
        r = endpoint(2, "negative", 2160, r)
        self.assertFalse(r["home_ok"])
        self.assertEqual(r["span"], [1930, 2160])
        for a, b in [(10, 4090), (2000, 2002)]:
            with self.assertRaises(ValueError):
                measure(2, a, b, 2048, r)


if __name__ == "__main__":
    unittest.main()
