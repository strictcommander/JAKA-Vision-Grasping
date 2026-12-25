"""纯数值测试，不读取标定文件，也不连接设备。"""

import json
import unittest

import numpy as np

from geometry import ErrorLimitExceeded, orientation_difference_deg, solve, table_points, validate_poses


CORNERS = [[25, 85], [95, 85], [25, 20], [95, 20]]


def pose(x, y, z=80.0, rpy=(179, 2, 90)):
    return dict(actual_position=[float(x), float(y), z, *rpy], current_tool_id=7,
                current_user_id=0, z_mm=z, recorded_at="2026-12-24T20:10:00+08:00")


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.points = table_points(CORNERS)
        self.poses = [pose(320 - y, x - 180) for x, y in self.points]

    def test_center_and_order(self):
        self.assertEqual(self.points, [[60, 52.5], *CORNERS])

    def test_diagonal_intersection_of_skewed_quadrilateral(self):
        corners = np.array([[0, 60], [100, 60], [0, 0], [80, 0]], dtype=float)
        angle = np.deg2rad(16)
        rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        grid = corners @ rot.T + [50, 10]
        pts = table_points(grid)
        np.testing.assert_allclose(pts[0], rot @ [400 / 9, 80 / 3] + [50, 10])
        np.testing.assert_allclose(pts[1:], grid)

    def test_invalid_table(self):
        for grid in ([], CORNERS[:3], CORNERS[::-1], [CORNERS[i] for i in (0, 2, 1, 3)],
                     [[0, 100], [50, 100], [0, 0], [20, 89]],
                     [[0, 0], [2, 0], [0, -1], [2, -1]], [[2, 3]] * 4,
                     [[float("inf"), 3], *CORNERS[1:]], [[True, 3], *CORNERS[1:]]):
            with self.subTest(grid=grid), self.assertRaises(ValueError):
                table_points(grid)

    def test_exact_rotation(self):
        result = solve(self.points, self.poses)
        json.dumps(result, allow_nan=False)
        np.testing.assert_allclose(result["matrix_mm"], [[0, -1, 320], [1, 0, -180], [0, 0, 1]], atol=1e-9)
        self.assertLess(max(result["errors_mm"]), 1e-9)
        self.assertEqual(result["handedness"], "same")
        self.assertEqual(result["current_user_id"], 0)
        self.assertEqual(result["current_tool_id"], 7)

    def test_reversed_handedness(self):
        result = solve(self.points, [pose(80 - x, 60 + y) for x, y in self.points])
        self.assertAlmostEqual(result["determinant"], -1)
        self.assertEqual(result["handedness"], "opposite")
        np.testing.assert_allclose(result["matrix_mm"], [[-1, 0, 80], [0, 1, 60], [0, 0, 1]], atol=1e-9)

    def test_noisy_all_four_used(self):
        self.poses[1]["actual_position"][1] += 1
        result = solve(self.points, self.poses)
        rms = np.sqrt(np.mean(np.square(result["errors_mm"][:4])))
        self.assertGreater(rms, 0)
        self.assertAlmostEqual(result["rms_mm"], rms)
        self.assertAlmostEqual(result["max_mm"], max(result["errors_mm"][:4]))
        r = np.array(result["matrix_mm"])[:2, :2]
        np.testing.assert_allclose(r.T @ r, np.eye(2), atol=1e-12)

    def test_holdout_not_used_for_fit(self):
        original = solve(self.points, self.poses)
        self.poses[-1]["actual_position"][0] += 3
        checked = solve(self.points, self.poses)
        self.assertEqual(original["matrix_mm"], checked["matrix_mm"])
        self.assertAlmostEqual(checked["check_mm"], 3)
        self.poses[-1]["actual_position"][0] += 2
        self.assertAlmostEqual(solve(self.points, self.poses)["check_mm"], 5)
        self.poses[-1]["actual_position"][0] += .001
        with self.assertRaisesRegex(ErrorLimitExceeded, "右下验证偏差 5.001"):
            solve(self.points, self.poses)

    def test_scale_error_rejected(self):
        with self.assertRaisesRegex(ValueError, "拟合偏差"):
            solve(self.points, [pose(x * 1.2, y * 1.2) for x, y in self.points])

    def test_incomplete_or_degenerate(self):
        for points, poses in ((self.points[:4], self.poses), (self.points, self.poses[:4]),
                              (self.points, [pose(x, 3) for x in range(5)]),
                              ([[5, 25], *CORNERS], self.poses)):
            with self.subTest(points=points), self.assertRaises(ValueError):
                solve(points, poses)

    def test_pose_validation(self):
        for count in range(1, 6):
            validate_poses(self.poses[:count])
        for invalid in ([], self.poses * 2, [None], [dict()], [pose(1, float("nan"))],
                        [dict(pose(1, 2), z_mm=3)], [dict(pose(1, 2), current_user_id=True)],
                        [dict(pose(1, 2), current_tool_id=-1)], [dict(pose(1, 2), recorded_at="")]):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                validate_poses(invalid)

    def test_mixed_frames(self):
        for key in ("current_tool_id", "current_user_id"):
            with self.assertRaisesRegex(ValueError, "不一致"):
                validate_poses([self.poses[0], dict(self.poses[1], **{key: 2})])

    def test_pairwise_spans(self):
        validate_poses([pose(0, 0), pose(1, 2, 83, (-178, 2, 90))])
        with self.assertRaisesRegex(ValueError, "高度差"):
            validate_poses([pose(0, 0), pose(1, 2, 78), pose(2, 0, 82)])
        validate_poses([pose(0, 0), pose(1, 2, rpy=(177, 2, 90)), pose(3, 4, rpy=(-179, 2, 90))])

    def test_yaw_only(self):
        # 姿态差为 7.02°，绕固定竖直轴转动时轴向偏移不影响平面坐标。
        angles = (0, 7.02, 2, 6, 4)
        for p, yaw in zip(self.poses, angles):
            t = np.deg2rad(yaw)
            p["actual_position"][3:] = [0, 0, yaw]
            p["actual_position"][0] += 70*(1-np.cos(t))
            p["actual_position"][1] -= 70*np.sin(t)
        result = solve(self.points, self.poses)
        self.assertAlmostEqual(result["orientation_span_deg"], 7.02)
        self.assertEqual(result["offset_rank"], 2)
        self.assertIsNone(result["tcp_to_center_tool_mm"])
        np.testing.assert_allclose(result["matrix_mm"], [[0,-1,320],[1,0,-180],[0,0,1]], atol=1e-8)

    def test_pitched_center_offset_and_holdout(self):
        # 独立构造已知的中心偏移，模拟工具点高度和 XY 同时受手腕倾斜影响。
        offset = np.array([35., -26., 110.])
        angles = [(0, 0, 0), (12, 0, 0), (0, -9, 0), (0, 0, 18), (0, 14, 0)]
        for mirrored in (False, True):
            samples = []
            for (x, y), (rx, ry, rz) in zip(self.points, angles):
                a, b, c = np.deg2rad([rx, ry, rz])
                u, v, w = offset
                v, w = v*np.cos(a)-w*np.sin(a), v*np.sin(a)+w*np.cos(a)
                u, w = u*np.cos(b)+w*np.sin(b), w*np.cos(b)-u*np.sin(b)
                u, v = u*np.cos(c)-v*np.sin(c), u*np.sin(c)+v*np.cos(c)
                ref = np.array([320-y, (-x if mirrored else x)-180, 80])
                samples.append(pose(*(ref + offset - [u, v, w]), rpy=(rx, ry, rz)))
            result = solve(self.points, samples)
            self.assertEqual(result["offset_rank"], 3)
            self.assertGreater(result["raw_z_span_mm"], 3)
            self.assertLess(result["z_span_mm"], 1e-8)
            self.assertLess(max(result["errors_mm"]), 1e-8)
            self.assertEqual(result["handedness"], "opposite" if mirrored else "same")
            np.testing.assert_allclose(result["tcp_to_center_tool_mm"], offset, atol=1e-8)
            np.testing.assert_allclose(result["matrix_mm"],
                [[0,-1,320],[-1 if mirrored else 1,0,-180],[0,0,1]], atol=1e-8)
            samples[-1]["actual_position"][0] += 2.5
            check = solve(self.points, samples)
            self.assertAlmostEqual(check["check_mm"], 2.5)
            self.assertEqual(check["matrix_mm"], result["matrix_mm"])
            self.assertEqual(check["tcp_to_center_tool_mm"], result["tcp_to_center_tool_mm"])
            samples[-1]["actual_position"][0] += 3
            with self.assertRaisesRegex(ValueError, "右下验证偏差"):
                solve(self.points, samples)
            samples[-1]["actual_position"][0] -= 5.5
            samples[-1]["actual_position"][2] += 4
            samples[-1]["z_mm"] += 4
            with self.assertRaisesRegex(ValueError, "高度差"):
                solve(self.points, samples)

    def test_unobservable_holdout_rejected(self):
        self.poses[-1]["actual_position"][3] += 7.02
        validate_poses(self.poses)
        with self.assertRaisesRegex(ValueError, "前四点"):
            solve(self.points, self.poses)

    def test_orientation(self):
        self.assertAlmostEqual(orientation_difference_deg([179, 0, 0], [-179, 0, 0]), 2)
        self.assertAlmostEqual(orientation_difference_deg([0, 0, 0], [180, 0, 0]), 180)
        self.assertAlmostEqual(orientation_difference_deg([180, 180, 180], [0, 0, 0]), 0)
        self.assertGreater(orientation_difference_deg([0, 0, 0], [2, 2, 2]), 3)


if __name__ == "__main__":
    unittest.main()
