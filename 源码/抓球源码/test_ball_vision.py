"""离线三球定位测试。相机和推理器均为内存中的测试对象。"""

from unittest import TestCase
from unittest.mock import patch

import numpy as np

from ball_vision import Ball, BallVision, CLASSES
from plane import Plane
from registration import Session


class VisionTest(TestCase):
    def setUp(self):
        p1 = patch("ball_vision.Session")
        p2 = patch("ball_vision.Detector")
        self.addCleanup(p1.stop)
        self.addCleanup(p2.stop)
        self.s = p1.start().return_value
        self.detector = p2.start().return_value
        # 机械臂坐标系相对台面旋转 90° 后平移，避免两坐标系混用时仍然通过。
        self.s.result = {"model": "three_finger_center",
                         "matrix_mm": [[0., -1., 5.], [1., 0., 60.], [0., 0., 1.]]}
        self.s.table.return_value = [(50, 75), (20, 105), (80, 105), (20, 45), (80, 45)]
        self.s.plane = Plane(np.array([[.00025, 0, -.05], [0, -.00025, .165], [0, 0, 1]]),
                             np.empty((0, 2)), 0, 0, 0)
        self.s.project.side_effect = lambda u, v: Session.project(self.s, u, v)
        self.meta = {"names": repr(dict(enumerate(CLASSES))), "task": "detect",
                     "args": "{'nms': True}"}
        self.detector.net.get_modelmeta.return_value.custom_metadata_map = self.meta
        self.detector.overlay.side_effect = lambda image, boxes: image.copy()
        self.vision = BallVision("标定结果", "balls.onnx")
        self.frame = np.zeros((720, 1280, 3), np.uint8)
        self.row = [360., 320., 440., 400., 0.83, 0.]

    def scene(self, at, *rows):
        self.detector.predict.return_value = np.asarray(rows, float).reshape((-1, 6))
        return self.vision.process(self.frame, at=at)

    def test_project(self):
        r = self.scene(1., self.row, [800, 20, 900, 100, .81, 1.], [200, 400, 400, 600, .91, 2.])
        self.assertEqual(set(r.balls), set(CLASSES))
        ball = r.balls["tennis"]
        self.assertTrue(ball.inside)
        self.assertFalse(r.balls["pingpong"].inside)
        self.assertEqual(ball.cell, 5)
        self.assertIsNone(r.balls["pingpong"].cell)
        np.testing.assert_allclose(ball.table_xy, (50. + 60.*30/530, 75.))
        np.testing.assert_allclose(ball.arm_xy, (-70., 110. + 60.*30/530))
        self.assertEqual(ball.pixel, (400., 360.))
        self.assertEqual(ball.box, tuple(self.row[:4]))
        self.assertEqual(ball.confidence, .83)
        self.assertFalse(ball.stable)
        self.assertEqual(r.at, 1.)
        self.assertFalse(self.frame.any())
        self.assertTrue(r.frame.any())

    def test_height_correction_all_directions_and_optical_center(self):
        # 画面中心对应台面 (110, 75) mm。横向 424 像素为 106 mm，纵向 212 像素为 53 mm。
        # 三种球修正后的距离按实物直径独立计算，中心处两方向都应为零。
        for cls, name, dx, dy in ((0, "tennis", 100., 50.), (1, "pingpong", 102., 51.),
                                  (2, "baseball", 99., 49.5)):
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    with self.subTest(ball=name, horizontal=i, vertical=j):
                        u, v = 640 + 424*i, 360 + 212*j
                        box = [u-34.5, v-31.25, u+34.5, v+31.25, .94, cls]
                        result = self.scene(1., box)
                        ball = result.balls[name]
                        np.testing.assert_allclose(ball.table_xy, (110 + dx*i, 75 - dy*j), atol=1e-10)
                        np.testing.assert_allclose(ball.arm_xy, (-70 + dy*j, 170 + dx*i), atol=1e-10)
                        self.assertEqual(ball.pixel, (u, v))
                        self.assertEqual(ball.box, tuple(box[:4]))
                        np.testing.assert_array_equal(self.detector.overlay.call_args.args[1], [box])
                        self.assertTrue(result.frame[v, u].any())

    def test_project_before_correcting_perspective(self):
        # 透视分母随像素位置变化，不能先在像素坐标里缩短距离。
        h = np.array([[.00025, -.00001, -.05], [.00002, -.00025, .165], [.0003, .0002, 1.]])
        self.s.plane.h = h
        self.vision = BallVision("标定结果", "balls.onnx")
        def project(pixel):
            q = h @ [*pixel, 1.]
            return 1000. * q[:2] / q[2]
        center = np.array([640., 360.])
        pixel = np.array([235.5, 148.25])
        for cls, name, radius in ((0, "tennis", 30.), (1, "pingpong", 20.), (2, "baseball", 35.)):
            with self.subTest(ball=name):
                ball = self.scene(1., [205., 118., 266., 178.5, .93, cls]).balls[name]
                xy = ((530-radius)*project(pixel) + radius*project(center)) / 530
                incorrect = project(((530-radius)*pixel + radius*center) / 530)
                self.assertGreater(np.linalg.norm(xy - incorrect), .1)
                np.testing.assert_allclose(ball.table_xy, xy, atol=1e-10)
                np.testing.assert_allclose(ball.arm_xy, (5.-xy[1], 60.+xy[0]), atol=1e-10)
                self.assertEqual(ball.pixel, tuple(pixel))

    def test_stability(self):
        for i in range(4):
            self.assertFalse(self.scene(.1*i, self.row).balls["tennis"].stable)
        latest = [364., 320., 444., 400., .82, 0.]
        ball = self.scene(.4, latest).balls["tennis"]
        self.assertTrue(ball.stable)
        np.testing.assert_allclose(ball.table_xy, (51. + 59.*30/530, 75.))
        np.testing.assert_allclose(ball.arm_xy, (-70., 111. + 59.*30/530))
        self.assertFalse(self.scene(1., latest).balls["tennis"].stable)

    def test_stability_uses_corrected_displacement(self):
        # 网球位移从 3.125 mm 修正为 2.948 mm，下一帧从 3.25 mm 修正为 3.066 mm。
        for i in range(4):
            self.scene(.1*i, self.row)
        current = self.scene(.4, [372.5, 320., 452.5, 400., .82, 0.]).balls["tennis"]
        self.assertTrue(current.stable)
        self.assertEqual(current.pixel, (412.5, 360.))
        np.testing.assert_allclose(current.table_xy, (110. - 56.875*50/53, 75.))
        self.assertFalse(self.scene(.5, [373., 320., 453., 400., .82, 0.]).balls["tennis"].stable)

    def test_drift(self):
        for i in range(6):
            row = [160+3*i, 260, 240+3*i, 340, .85, 0]
            result = self.scene(.1*i, row)
            if i == 4:
                self.assertTrue(result.balls["tennis"].stable)
        self.assertFalse(result.balls["tennis"].stable)

    def test_missing_and_duplicate(self):
        for i in range(5):
            self.scene(.1*i, self.row)
        self.assertFalse(self.scene(.5).balls)
        self.assertFalse(self.scene(.6, self.row).balls["tennis"].stable)
        result = self.scene(.7, self.row, self.row)
        self.assertFalse(result.balls)
        self.assertTrue(result.issues)

    def test_edge(self):
        for row in ([0, 10, 100, 200, .99, 0], [10, 20, 200, 720, .9, 2]):
            result = self.scene(1., row)
            self.assertTrue(result.issues)
            self.assertFalse(result.balls)

    def test_auto_ignores_only_boxes_clearly_outside_board(self):
        outside = [1120.,400.,1280.,640.,.9,2.]
        inside = [0.,200.,360.,500.,.9,2.]
        r = self.scene(1., self.row, outside)
        self.assertTrue(r.issues)
        self.assertFalse(r.grid_issues)
        self.assertTrue(self.scene(2.,inside).grid_issues)
        self.assertTrue(self.scene(3.,self.row,self.row).grid_issues)
        self.assertFalse(self.scene(4.,outside,outside).grid_issues)

    def test_outside_box_enters_grid_after_correction(self):
        # 左边线在 u=40。框整体在左边线外，球心修正后棒球与网球进入第 4 格。
        self.assertIsNone(self.vision.cell_at_pixel(10, 360))
        for cls, name, cell in ((0, "tennis", 4), (1, "pingpong", None), (2, "baseball", 4)):
            with self.subTest(ball=name):
                near = [4., 350., 16., 370., .95, cls]
                far = [1020., 350., 1040., 370., .92, cls]
                ball = self.scene(1., near).balls[name]
                self.assertEqual(ball.cell, cell)
                self.assertEqual(ball.inside, cell is not None)
                self.assertEqual(ball.pixel, (10., 360.))
                for rows in ((far, near), (near, far)):
                    duplicate = self.scene(2., *rows)
                    self.assertFalse(duplicate.balls)
                    self.assertTrue(duplicate.issues)
                    self.assertEqual(duplicate.grid_issues, duplicate.issues if cell else ())
        clipped = self.scene(3., [0., 350., 20., 370., .95, 2])
        self.assertFalse(clipped.balls)
        self.assertTrue(clipped.grid_issues)

    def test_corrected_center_changes_cell_and_detects_conflict(self):
        # 原像素在第一格。网球修正后跨过横纵两条分界线，乒乓球仍在第一格。
        self.assertEqual(self.vision.cell_at_pixel(260., 235.), 1)
        box = [230., 205., 290., 265., .93]
        self.assertEqual(self.scene(1., [*box, 1]).balls["pingpong"].cell, 1)
        conflict = self.scene(2., [*box, 0], [370., 330., 430., 390., .92, 1])
        self.assertEqual({k: b.cell for k, b in conflict.balls.items()}, {"tennis": 5, "pingpong": 5})
        self.assertTrue(conflict.issues)
        self.assertEqual(conflict.grid_issues, conflict.issues)
        self.assertEqual(self.vision.cell_at_pixel(260., 235.), 1)

    def test_model_validation(self):
        self.meta["names"] = "{0: 'baseball', 1:'pingpong', 2:'tennis'}"
        with self.assertRaises(ValueError):
            BallVision("标定结果", "balls.onnx")

    def test_invalid_calibration(self):
        for value in (None, {"model": "legacy"}):
            self.s.result = value
            with self.assertRaises(ValueError):
                BallVision("标定结果", "balls.onnx")

    def test_invalid_center_or_ball_projection_is_rejected(self):
        for point in ((640., 360.), (400., 360.)):
            for invalid in ((None, None), ((10., 20.), None),
                            ((np.nan, 20.), (30., 40.)), ((10., 20.), (30., np.inf))):
                with self.subTest(point=point, invalid=invalid):
                    def project(u, v):
                        return invalid if (u, v) == point else Session.project(self.s, u, v)
                    self.s.project.side_effect = project
                    label = "画面中心" if point == (640., 360.) else "网球"
                    with self.assertRaisesRegex(ValueError, label):
                        self.vision = BallVision("标定结果", "balls.onnx")
                        self.scene(1., self.row)

    def test_invalid_rows(self):
        for row in ([50, 0, 40, 80, .9, 0], [1, 1, 8, 9, .9, 3], [1, 2, 4, 6, np.nan, 1]):
            with self.assertRaises(ValueError):
                self.scene(1., row)

    def test_stream_close(self):
        released = []
        def frames():
            try:
                yield self.frame
            finally:
                released.append(True)
        for i in range(5):
            self.scene(.1*i, self.row)
        with patch("ball_vision.camera_frames", frames), patch("ball_vision.monotonic", return_value=.5):
            live = self.vision.frames()
            self.assertFalse(next(live).balls["tennis"].stable)
            live.close()
        self.assertEqual(released, [True])

    def test_transfer_freezes_positions_then_rebuilds_history(self):
        for i in range(5):
            view = self.scene(.1*i, self.row)
        self.assertTrue(view.balls["tennis"].stable)
        fixed = view.balls
        self.detector.predict.reset_mock()
        with patch("ball_vision.camera_frames",lambda: (self.frame for _ in range(3))), \
                patch("ball_vision.monotonic", side_effect=[.5,.6,.7]):
            stream = self.vision.frames(lambda: fixed)
            for at in (.5,.6):
                locked = next(stream)
                self.assertEqual(locked.at,at)
                self.assertTrue(locked.locked)
                self.assertEqual(locked.balls, view.balls)
                self.assertIs(locked.frame,self.frame)
            self.detector.predict.assert_not_called()
            fixed = None
            fresh = next(stream)
            self.assertFalse(fresh.locked)
            self.assertFalse(fresh.balls["tennis"].stable)
            self.detector.predict.assert_called_once()
            stream.close()

    def test_grid_extents(self):
        v = self.vision
        np.testing.assert_allclose(v.outer_mm, [[-40, 165], [140, 165], [140, -15], [-40, -15]])
        np.testing.assert_allclose(v.outer_px, [[40, 0], [760, 0], [760, 720], [40, 720]], atol=1e-9)
        np.testing.assert_allclose(v.inner_px, [[[280, 0], [280, 720]], [[520, 0], [520, 720]],
                                                [[40, 240], [760, 240]], [[40, 480], [760, 480]]],
                                   atol=1e-9)
        self.assertEqual([v.cell_at(*p) for p in v.outer_mm], [1, 3, 9, 7])
        self.assertIsNone(v.cell_at(-40.001, 165))
        self.assertIsNone(v.cell_at_pixel(999, 360))
        self.assertIsNone(v.cell_at_pixel(-1, 360))

    def test_single_ball_every_cell(self):
        for cls, name in enumerate(CLASSES):
            for cell in range(1, 10):
                row, col = divmod(cell-1, 3)
                x, y = 160+240*col, 120+240*row
                scene = self.scene(cell, [x-40, y-40, x+40, y+40, .98, cls])
                self.assertFalse(scene.issues)
                self.assertTrue(scene.balls[name].inside)
                self.assertEqual(scene.balls[name].cell, cell)
                self.assertEqual(self.vision.cell_at_pixel(x, y), cell)
        self.assertFalse(Plane.inside(*self.s.plane.at(160, 120)))
        self.assertIsNone(Ball((0, 1), (), (0, 1), (0, 1), .8, True, True).cell)

    def test_unique_cells(self):
        three = self.scene(1., self.row, [100, 100, 180, 180, .9, 1], [600, 530, 710, 650, .92, 2])
        self.assertEqual({b.cell for b in three.balls.values()}, {1, 5, 9})
        self.assertFalse(three.issues)
        conflict = self.scene(2., self.row, [300, 270, 350, 300, .9, 1])
        self.assertTrue(conflict.issues)
        self.assertEqual(len(conflict.balls), 2)

    def test_perspective_rotation(self):
        self.s.plane.h = np.array([[.00025, -.00001, -.05], [0, -.00025, .165], [.0001, .0002, 1]])
        self.s.table.return_value = [(50, 75), (10, 95), (70, 115), (30, 35), (90, 55)]
        v = BallVision("标定结果", "balls.onnx")
        np.testing.assert_allclose(v.outer_mm, [[-70, 135], [110, 195], [170, 15], [-10, -45]])
        for a, b in zip(v.grid_px.reshape(-1, 2), v.grid_mm.reshape(-1, 2)):
            q = self.s.plane.h @ [*a, 1.]
            np.testing.assert_allclose(q[:2] * 1000 / q[2], b)
        self.assertEqual(v.cell_at(20, 75), 5)
        self.assertIsNone(v.cell_at(160, 160))

    def test_invalid_grid(self):
        self.s.table.return_value = [(50, 75), (20, 105), (80, 105), (20, 45), (60, 45)]
        with self.assertRaises(ValueError):
            BallVision("标定结果", "balls.onnx")

    def test_grid_tolerance_stays_three_mm_after_registration_confirmation(self):
        self.s.result.update(max_mm=6., check_mm=5., error_confirmed=True)
        # 右下角单独偏移 12 mm，拟合四个交点后的最大残差正好是 3 mm。
        self.s.table.return_value[-1] = (68., 45.)
        BallVision("标定结果", "balls.onnx")
        self.s.table.return_value[-1] = (67., 45.)
        with self.assertRaisesRegex(ValueError, "九宫格"):
            BallVision("标定结果", "balls.onnx")
