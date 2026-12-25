"""用合成九宫格检查点选和规划。模拟工作空间的结果不能用作真机可达性证明。"""

from itertools import permutations
from math import cos, dist, isfinite, radians, sin
from types import SimpleNamespace as Item
import unittest

from arm_motion import HORIZONTAL
from pick_offsets import DEFAULTS, Offset
import pick_task as p


NAMES = ("baseball", "tennis", "pingpong")
PITCH = 65.5
OFFSET = 12.
HEIGHTS = {"baseball": 80., "tennis": 72., "pingpong": 55.}
PICK_HEIGHTS = {"baseball": 75., "tennis": 67., "pingpong": 55.}


def scene(cells, shifts=None):
    """格号只用来生成球心，模拟的台面和机械臂坐标相差四分之一圈。"""
    balls = {}
    for name, cell in zip(NAMES, cells):
        row, col = divmod(cell-1, 3)
        dx, dy = (shifts or {}).get(name, (0., 0.))
        x, y = (col-1)*PITCH+dx, (1-row)*PITCH+dy
        balls[name] = Item(cell=cell, table_xy=(x, y), arm_xy=(y, -x), stable=True,
                           inside=max(abs(x), abs(y)) < 1.5*PITCH)
    return Item(at=1., issues=(), balls=balls)


def center(pose):
    # 模拟工具偏移只有局部 X 分量，所有使用的姿态俯仰角均为零。
    a = radians(pose[5])
    return pose[0]+OFFSET*cos(a), pose[1]+OFFSET*sin(a)


class SimArm:
    """只检验圆柱形工作区。圆柱为凸集，各端点在内即可覆盖直线段。"""

    def __init__(self, home, radius=7*PITCH):
        self.home = tuple(home["actual_position"])
        self.radius = radius
        self.checked = None

    def can_reach(self, pose):
        return dist(pose[:2], self.home[:2]) <= self.radius and 0 < pose[2] and isfinite(pose[2])

    def preflight(self, poses, *, home_end):
        if not all(self.can_reach(q) for q in poses):
            raise p.Unreachable("超出模拟工作区")
        if not home_end or poses[-1] != self.home:
            raise AssertionError("回程未包含记录的初始位姿")
        self.checked = tuple(poses)


class LayoutTests(unittest.TestCase):
    def setUp(self):
        frame = dict(current_tool_id=2, current_user_id=1)
        self.home = dict(frame, actual_position=(-4.5*PITCH, 0., 190., 172., 0., 0.))
        self.profiles = {name: Item(**frame, z_mm=HEIGHTS[name])
                         for name in NAMES}
        h = PITCH / 2
        self.session = Item(table=lambda: [(0.,0.),(-h,h),(h,h),(-h,-h),(h,-h)], result=dict(
            frame, model="three_finger_center", offset_rank=3, max_mm=0., check_mm=0.,
            matrix_mm=((0.,1.,0.),(-1.,0.,0.),(0.,0.,1.)),
            reference_pose=(0., 0., 0., 180., 0., 0.), tcp_to_center_tool_mm=(OFFSET, 0., 0.)))

    def plan(self, view, name):
        target = p.visible(view, name, now=view.at)
        self.assertIs(target, view.balls[name])
        original = target.cell, target.table_xy, target.arm_xy
        arm = SimArm(self.home)
        plan = p.plan_route(arm, self.session, self.home, self.profiles, name, target, view, speed=p.MotionSpeed(HORIZONTAL))
        home = self.home["actual_position"]
        self.assertEqual(arm.checked, (*plan.outbound(), plan.pick, *reversed(plan.outbound()), home))
        self.assertNotEqual(plan.outbound()[0][:2], home[:2])
        self.assertEqual(plan.pick[2], PICK_HEIGHTS[name])
        self.assertEqual(plan.hover[:2], plan.pick[:2])
        self.assertEqual(plan.hover[3:], plan.pick[3:])
        self.assertGreaterEqual(plan.hover[2], plan.pick[2]+p.GAP)
        for q in arm.checked[:-1]:
            self.assertEqual(q[3:5], (180., 0.))
        self.assertEqual((target.cell, target.table_xy, target.arm_xy), original)
        x, y = target.table_xy
        right = 5.
        if name == "baseball":
            right = 20. if target.cell in (3, 6, 9) else 10.
        self.assertLess(dist(center(plan.pick), (y+OFFSET, -x-right)), 1e-8)
        self.assertEqual(plan.home, home)
        self.assertGreater(dist(center(plan.pick), center(plan.home)), 100.)
        return plan

    def test_all_distinct_cells_each_selected_ball(self):
        # 故意留足模拟工作区和高度，单独验证每一种排列的目标和往返逻辑。
        count = 0
        for cells in permutations(range(1, 10), 3):
            view = scene(cells)
            for name in NAMES:
                with self.subTest(cells=cells, selected=name):
                    self.plan(view, name)
                    count += 1
        self.assertEqual(count, 504*3)

    def test_continuous_position_not_snapped_to_cell_center(self):
        cells = (1, 5, 9)
        for name in NAMES:
            original = center(self.plan(scene(cells), name).pick)
            for step in (-3.25, -.5, .125, 1.75, 4.):
                with self.subTest(selected=name, shift=step):
                    view = scene(cells, {name: (step, -step/2)})
                    shifted = center(self.plan(view, name).pick)
                    self.assertAlmostEqual(shifted[0]-original[0], -step/2)
                    self.assertAlmostEqual(shifted[1]-original[1], -step)

    def test_baseball_shift_uses_original_cell_on_both_sides_of_boundary(self):
        # 中列球心右移后可能跨线，仍按原格号补偿一次。分界线本身属于右列。
        for middle in (2, 5, 8):
            for dx, cell, right in ((-.01, middle, 10.), (0., middle+1, 20.), (.01, middle+1, 20.)):
                with self.subTest(cell=cell, dx=dx):
                    x = PITCH / 2 + dx
                    view = scene((cell, 1, 7), {"baseball": (x - (cell-middle)*PITCH, 0.)})
                    plan = self.plan(view, "baseball")
                    self.assertAlmostEqual(center(plan.pick)[1], -x - right)
                    self.assertAlmostEqual(view.balls["baseball"].table_xy[0], x)

    def test_custom_tennis_shift_and_height_match_preview_and_route(self):
        offsets = dict(DEFAULTS, tennis=Offset((0., 0., 0., 0., -3., 2., 0., 0., 0.), -2.))
        for cell, right in ((5, -3.), (6, 2.)):
            with self.subTest(cell=cell):
                view = scene((1, cell, 7))
                target = view.balls["tennis"]
                x, y = target.table_xy
                arm = SimArm(self.home)
                params = (self.session, self.home, self.profiles, "tennis", target)
                preview = p.plan_for(*params, offsets=offsets)
                route = p.plan_route(arm, *params, view, offsets=offsets)
                self.assertEqual(arm.checked, route.points())
                for plan in (preview, route):
                    self.assertLess(dist(center(plan.pick), (y+OFFSET, -x-right)), 1e-8)
                    self.assertEqual(plan.pick[2], 74.)
                    self.assertEqual(plan.hover[:2], plan.pick[:2])
                    self.assertEqual(plan.hover[2], 74. + p.DIAMETER["tennis"])
                    self.assertEqual(plan.home, self.home["actual_position"])
                self.assertEqual((target.cell, target.table_xy, target.arm_xy), (cell, (x,y), (y,-x)))
                self.assertEqual(self.profiles["tennis"].z_mm, HEIGHTS["tennis"])

    def test_individual_offsets_for_all_27_ball_and_cell_combinations(self):
        # 三种球共 27 个不重复的偏移量，在同一纸张上逐格核对预览、路径和原始坐标。
        down = (1.5, -2., 0.)
        offsets = {key: Offset(tuple(range(9*i-13, 9*i-4)), down[i]) for i,key in enumerate(NAMES)}
        for i, name in enumerate(NAMES):
            for cell in range(1, 10):
                with self.subTest(name=name, cell=cell):
                    cells = tuple((cell-1+j-i) % 9 + 1 for j in range(3))
                    view = scene(cells)
                    target = view.balls[name]
                    x, y = target.table_xy
                    right = 9*i + cell - 14
                    z = HEIGHTS[name] - down[i]
                    arm = SimArm(self.home)
                    args = self.session, self.home, self.profiles, name, target
                    preview = p.plan_for(*args, offsets=offsets)
                    route = p.plan_route(arm, *args, view, offsets=offsets)
                    self.assertEqual(arm.checked, route.points())
                    for plan in (preview, route):
                        self.assertLess(dist(center(plan.pick), (y+OFFSET, -x-right)), 1e-8)
                        self.assertEqual(plan.pick[2], z)
                        self.assertEqual(plan.hover[:2], plan.pick[:2])
                        self.assertEqual(plan.hover[2], max(z, HEIGHTS[name]) + p.DIAMETER[name])
                    self.assertEqual((target.cell, target.table_xy, target.arm_xy), (cell, (x,y), (y,-x)))
                    self.assertEqual(self.profiles[name].z_mm, HEIGHTS[name])

    def test_right_uses_tilted_grid_without_applying_translation_twice(self):
        # 纸上向右为 (4,3)，经过标定旋转后为 (3,-4)。换手腕方向不改变偏移。
        self.session.table = lambda: [(-75,22),(-110,27),(-70,57),(-80,-13),(-40,17)]
        self.session.result["matrix_mm"] = ((0.,1.,10.),(-1.,0.,100.),(0.,0.,1.))
        for cell, xy, arm_xy, delta in ((5, (-75.,22.), (32.,175.), (6.,-8.)),
                                        (6, (-35.,52.), (62.,135.), (12.,-16.))):
            target = Item(cell=cell, table_xy=xy, arm_xy=arm_xy)
            for name in NAMES:
                dx, dy = delta if name == "baseball" else (3.,-4.)
                expected = (arm_xy[0]+OFFSET+dx, arm_xy[1]+dy)
                for yaw in (-140.,0.,25.,90.):
                    with self.subTest(cell=cell, name=name, yaw=yaw):
                        plan = p.plan_for(self.session,self.home,self.profiles,name,target,yaw=yaw)
                        self.assertLess(dist(center(plan.pick), expected), 1e-8)
                        self.assertEqual(plan.hover[:2], plan.pick[:2])
                        self.assertEqual(plan.pick[2], PICK_HEIGHTS[name])
                        self.assertEqual((target.cell,target.table_xy,target.arm_xy), (cell,xy,arm_xy))

    def test_different_neighbor_positions_do_not_impose_a_fixed_height(self):
        self.home["actual_position"] = (-4.5*PITCH,0.,75.,172.,0.,0.)
        cells = (2,1,9)
        near = self.plan(scene(cells, {"baseball":(0.,-PITCH/10)}), "pingpong")
        far = self.plan(scene(cells, {"baseball":(0.,.4*PITCH)}), "pingpong")
        self.assertEqual(near,far)
        self.assertGreater(near.hover[2],self.home["actual_position"][2])

    def test_initial_position_cannot_straighten_in_place(self):
        class LimitArm(SimArm):
            def can_reach(self, pose):
                return not (pose[:3] == self.home[:3] and pose[3:5] == (180.,0.))
        view = scene((5,9,7))
        arm = LimitArm(self.home)
        plan = p.plan_route(arm,self.session,self.home,self.profiles,'baseball',
                            view.balls['baseball'],view)
        self.assertEqual(arm.checked,(plan.hover,plan.pick,plan.hover,plan.home))
        self.assertLess(plan.hover[2],plan.home[2])
        self.assertEqual(plan.hover[3:5],(180.,0.))

    def test_mid_travel_limit_checked_before_preflight(self):
        class PartialArm(SimArm):
            def can_reach(self, pose):
                if self.home[0]+5. < pose[0] < -PITCH and abs(pose[5]) < .01:
                    return False
                return super().can_reach(pose)
        view = scene((5,9,7))
        arm = PartialArm(self.home)
        plan = p.plan_route(arm,self.session,self.home,self.profiles,'baseball',
                            view.balls['baseball'],view)
        self.assertNotEqual(plan.hover[5],0.)
        self.assertEqual(arm.checked,plan.points())

    def test_no_plan_if_pick_outside_simulated_workspace(self):
        view = scene((1, 5, 9))
        arm = SimArm(self.home, radius=PITCH/2)
        with self.assertRaises(p.Unreachable):
            p.plan_route(arm, self.session, self.home, self.profiles, "baseball",
                         view.balls["baseball"], view)
        self.assertIsNone(arm.checked)


if __name__ == "__main__":
    unittest.main()
