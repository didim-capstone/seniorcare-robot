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
    IsMode1Selected,
    IsMode2Selected,
)

from seniorcare_robot.actions import (
    TryTalk,
    RunActionRecognition,
    MoveToTarget,
)

class StatePublisher(Node):
    def __init__(self):
        super().__init__('state_publisher')

        qos_profile = QoSProfile(depth=10)
        qos_realiable = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST,
                                   depth=10,
                                   reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                   durability=QoSDurabilityPolicy.VOLATILE)

        self.state_publisher_ = self.create_publisher(Float64MultiArray, "state", qos_profile)
        self.jointstate_publisher = self.create_publisher(
            Master2llm, "master2llm", qos_profile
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

        self.tracking_mode = 1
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

        # IMU 상태 (care_robot_control → Imu 토픽)
        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        self.imu_yaw = 0.0

        # 목 모터 상태 (care_robot_control → neck_yaw_state / neck_yaw_target 토픽)
        self.neck_yaw_state = 0.0
        self.neck_yaw_target = 0.0

        if _HAS_BASE_COMMANDER:
            self.commander = BaseCommander(self.motor_pub)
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
        roll = msg.roll
        pitch = msg.pitch
        yaw = msg.yaw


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
        # mode setting(transition)

        # Event 2: Talk
        talk_branch = py_trees.composites.Sequence(name="TALK_BRANCH", memory=False)
        talk_branch.add_children(
            [
                IsTalkRequested(self),
                TryTalk(self),
            ]
        )
        # Event 1: Action Recognition
        action_recog_branch = py_trees.composites.Sequence(
            name="ACTION_RECOG_BRANCH", memory=False
        )
        action_recog_branch.add_children(
            [
                FollowingMode(self),#, self.mode),
                TrackingPerson(self, self.commander),
            ]
        )
        # Mode 1: User Tracking
        mode1_branch = py_trees.composites.Sequence(
            name="MODE1_TRACKING_BRANCH", memory=False
        )
        mode1_branch.add_children([
                IsMode1Selected(self),
                MoveToTarget(self),

        ])
        # Mode 2: Home monitoring
        mode2_branch = py_trees.composites.Sequence(
            name="MODE2_MONITORING_BRANCH", memory=False
        )
        mode2_branch.add_children(
            [
                IsMode2Selected(self),

            ]
        )

        root = py_trees.composites.Selector(name="ROOT", memory=False)
        root.add_children(
            [
                talk_branch,
                action_recog_branch,
                mode1_branch,
                mode2_branch,
            ]
        )

        tree = py_trees.trees.BehaviourTree(root=root)
        tree.setup(timeout=15)
        return tree


def main(args=None):
    rclpy.init(args=args)
    node = StatePublisher()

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
