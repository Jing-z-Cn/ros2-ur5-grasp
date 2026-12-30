"""Learning checks: stage order, vertical clearance, varied inputs, and input preservation."""
import unittest
from ur5_grasp.learner import plan_waypoints


class TestGraspLesson(unittest.TestCase):
    def check_path(self, pick, place, clearance):
        original_pick, original_place = list(pick), list(place)
        path = plan_waypoints(pick, place, clearance)
        self.assertEqual(len(path), 6, "需要接近、下降、抬起、搬运、放下、撤离六个阶段")
        expected = [
            [pick[0], pick[1], pick[2] + clearance], list(pick),
            [pick[0], pick[1], pick[2] + clearance],
            [place[0], place[1], place[2] + clearance], list(place),
            [place[0], place[1], place[2] + clearance],
        ]
        stages = ["接近", "下降", "抬起", "搬运", "放下", "撤离"]
        for stage, actual, target in zip(stages, path, expected):
            self.assertEqual(len(actual), 3, stage + "必须是 [x, y, z]")
            for axis, value, wanted in zip("xyz", actual, target):
                self.assertAlmostEqual(value, wanted, places=7,
                    msg=f"{stage}阶段 {axis} 坐标不正确；检查抬升方向和阶段顺序")
        self.assertEqual(list(pick), original_pick, "不能修改输入 pick")
        self.assertEqual(list(place), original_place, "不能修改输入 place")

    def test_scene_path(self):
        self.check_path([.45, .20, .281], [.45, -.20, .285], .16)

    def test_different_coordinates_and_height(self):
        self.check_path([.3, -.12, .25], [.52, .08, .31], .09)

    def test_accepts_immutable_positions(self):
        self.check_path((.4, .1, .28), (.4, -.1, .28), .22)
