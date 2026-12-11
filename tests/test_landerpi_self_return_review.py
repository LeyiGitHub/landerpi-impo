"""Verify offline geometry review cannot silently discard nearby obstacles."""
import copy
import math
import unittest
from scripts.landerpi_self_return_review import hypothesize_exclusion, load_segments, nearest_surface, distance_decisions


def scan(angle, distance):
    return {"header": {"frame_id": "lidar_frame", "stamp": {"sec": 1, "nanosec": 0}},
            "angle_min": angle, "angle_increment": 0., "range_min": .02,
            "range_max": 25., "ranges": [distance]*40}


class SelfReturnReviewTests(unittest.TestCase):
    def test_external_obstacle_just_outside_band_is_retained_and_blocks(self):
        segments = [[[.03, -.1], [.03, .1]]]
        m = scan(0., .033)
        altered, evidence = hypothesize_exclusion(m, segments, .001)
        self.assertEqual(evidence, [])
        self.assertEqual(altered, m)
        self.assertFalse(distance_decisions(altered)["advance"])
        self.assertFalse(distance_decisions(altered)["turn"])

    def test_widening_band_can_erase_external_obstacle(self):
        # Deliberately expose the failure; a high removal rate is not acceptance.
        m = scan(0., .033)
        altered, evidence = hypothesize_exclusion(m, [[[.03, -.1], [.03, .1]]], .005)
        self.assertEqual(len(evidence), 40)
        self.assertEqual(altered["ranges"], [None]*40)
        # Losing every return remains a blocked scan, never proof of clearance.
        self.assertFalse(distance_decisions(altered)["turn"])

    def test_points_farther_along_same_bearing_remain(self):
        segments = [[[.03, -.1], [.03, .1]]]
        for r in (.15, .20, .30, .50):
            with self.subTest(distance=r):
                result, evidence = hypothesize_exclusion(scan(0., r), segments, .001)
                self.assertEqual(evidence, [])
                self.assertEqual(result["ranges"], [r]*40)

    def test_input_scan_is_preserved_and_evidence_is_not_verified(self):
        m = scan(0., .03);before = copy.deepcopy(m)
        result, evidence = hypothesize_exclusion(m, [[[.03, -.1], [.03, .1]]], .001)
        self.assertEqual(m, before)
        self.assertIsNot(result, m)
        self.assertTrue(evidence)
        self.assertTrue(all(e["source_verified"] is False for e in evidence))

    def test_coordinate_frame_mismatch_is_rejected(self):
        m = scan(0., .03);m["header"]["frame_id"] = "base_link"
        with self.assertRaisesRegex(ValueError, "unregistered"):
            hypothesize_exclusion(m, [[[.03, 0.], [.03, .1]]], .001)

    def test_missing_and_nonfinite_geometry_is_rejected(self):
        for model in ({}, {"body_segments": [[[math.nan, 0.], [1., 1.]]]}):
            with self.assertRaises(ValueError):load_segments(model)

    def test_negative_or_oversized_bands_are_rejected(self):
        for band in (-.001, .02, math.nan):
            with self.assertRaises(ValueError):
                hypothesize_exclusion(scan(0., .03), [[[0., 0.], [1., 0.]]], band)

    def test_segment_endpoints_are_not_extended_as_infinite_lines(self):
        gap, x, y = nearest_surface(.04, .02, [[[0., 0.], [.03, 0.]]])
        self.assertAlmostEqual(gap, math.hypot(.01, .02))
        self.assertEqual((x, y), (.03, 0.))


if __name__ == "__main__":
    unittest.main()
