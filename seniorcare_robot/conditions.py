import py_trees
from rclpy.node import Node

class IsTalkRequested(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="IsTalkRequested")
        self.node = node

    def update(self):
        if self.node.talk_requested:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE


class IsPoseRecogRequested(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="IsPoseRecogRequested")
        self.node = node

    def update(self):
        if self.node.pose_recog_requested:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE


class FollowingMode(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="FollowingMode")
        self.node = node

    def update(self):
        if self.node.mode == RobotMode.FOLLOWING_MODE:#visible and nearby
            print("Mode 1 selected: User Tracking")
            return py_trees.common.Status.SUCCESS #next step(=leaf node)
        return py_trees.common.Status.FAILURE #go to first


class IsMode2Selected(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="IsMode2Selected")
        self.node = node

    def update(self):
        if self.node.mode == RobotMode.PATROL_MODE:  # not visible and not talk requested or dontfollow
            print("Mode 1 selected: Don't follow me") #go to patrol mode
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE #go to first
