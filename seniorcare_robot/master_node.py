import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)
from std_msgs.msg import Float64MultiArray
from math import pi

import py_trees

import argparse
import sys


from senior_msg.msg import ImuMsg, Vison2Master, Master2llm, Master2Base, Follow2Master, LLM2Master

try:
    from seniorcare_robot.base_commander import BaseCommander
    _HAS_BASE_COMMANDER = True
except ImportError:
    BaseCommander = None
    _HAS_BASE_COMMANDER = False

from seniorcare_robot.conditions import (
    IsTalkRequested,
    IsPoseRecogRequested,
    FollowingMode,
    PatrolMode,
    RobotMode,
)

from seniorcare_robot.actions import (
    TryTalk,
    RunActionRecognition,
    MoveToTarget,
    MoveToLidarpos,
)



class MasterNode(Node):
    def __init__(self):
        super().__init__('master_node')

        qos_profile = QoSProfile(depth=10)
        qos_realiable = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST,
                                   depth=10,
                                   reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                   durability=QoSDurabilityPolicy.VOLATILE)

        self.jointstate_publisher = self.create_publisher(
            Master2Base, "base_command", qos_realiable
        )

        # Subscribers
        self.imu_subscriber = self.create_subscription(
            ImuMsg, 'Imu', self.imu_callback, qos_realiable)

        self.follow_subscriber = self.create_subscription(
            Follow2Master, "follow2master", self.follow_callback, qos_realiable
        )
        self.llm_subscriber = self.create_subscription(
            LLM2Master, "llm2master", self.llm_callback, qos_realiable
        )

        self.mode = RobotMode.PATROL_MODE
        self.follow_detected = False
        self.follow_angle = 0.0
        self.follow_distance = 0.0
        self.last_follow_time = None
        self.follow_detected = False
        self.follow_angle = 0.0
        self.follow_distance = 0.0
        self.last_follow_time = None
        self.pose_recog_requested = False
        self.talk_requested = False
        self.is_talk_requested = False
        self.followme = False

        # Vision parameter
        self.detect_fall = False
        self.person_dist = 999.0
        self.person_visible = False
        self.detected = False
        self.angle = 999.0
        self.distance = 999.0

        # LiDAR Parameter
        self.person_x = 0.0
        self.person_y = 0.0
        self.robot_x = 0.0
        self.robot_y = 0.0

        # IMU 상태 (care_robot_control → Imu 토픽)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0



        # 목 모터 상태 (care_robot_control → neck_yaw_state / neck_yaw_target 토픽)
        self.neck_yaw_state = 0.0
        self.neck_yaw_target = 0.0

        if _HAS_BASE_COMMANDER:
            self.commander = BaseCommander(self.jointstate_publisher)
        else:
            self.commander = None

        self.create_timer(0.01, self.tick_tree)
        self.tree = self.create_behavior_tree()


    def slam_callback(self, msg):
        self.person_x = msg.x
        self.person_y = msg.y
        self.home_x = msg.home_x
        self.home_y = msg.home_y
        self.robot_x = msg.robot_x
        self.robot_y = msg.robot_y

    def imu_callback(self, msg):
        self.roll = msg.roll
        self.pitch = msg.pitch
        self.yaw = msg.yaw


    def follow_callback(self, msg):
        self.follow_detected = msg.detected
        self.follow_angle = msg.angle
        self.follow_distance = msg.distance
        self.last_follow_time = self.get_clock().now()

    def llm_callback(self, msg):
        self.is_talk_requested = msg.is_speak
        self.followme = msg.followme_flag

    def tick_tree(self):

        self.tree.tick()

        if self.followme is False:
            if self.detect_fall is True:
                self.mode = RobotMode.EMERGENCY_MODE
            else:
                self.mode = RobotMode.PATROL_MODE
        elif self.followme is True:
            self.mode = RobotMode.FOLLOWING_MODE
        else:#stop, init
            pass

        self.get_logger().info(
            f"is_speak={self.is_talk_requested}, "
            f"followme={self.followme},"
            f"action={self.pose_recog_requested}, "
            f"angle={self.follow_angle}, "
        )

        # self.jointstate_publisher.publish(dxl)

    def create_behavior_tree(self):

        # Mode 1: User Tracking
        mode1_branch = py_trees.composites.Sequence(
            name="MODE1_TRACKING_BRANCH", memory=False
        )
        mode1_branch.add_children([
                FollowingMode(self),
                MoveToTarget(self, ),

        ])
        # Mode 2: Home monitoring
        mode2_branch = py_trees.composites.Sequence(
            name="MODE2_HOMEPATROL_BRANCH", memory=False
        )
        mode2_branch.add_children(
            [
                PatrolMode(self),
                MoveToLidarpos(self),
            ]
        )

        root = py_trees.composites.Selector(name="ROOT", memory=False)
        root.add_children(
            [
                mode1_branch,
                mode2_branch,
            ]
        )

        tree = py_trees.trees.BehaviourTree(root=root)
        tree.setup(timeout=15)
        return tree


def main(args=None):
    rclpy.init(args=args)
    node = MasterNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n killed with ctrl-c ")
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    if not main():
        sys.exit(1)
