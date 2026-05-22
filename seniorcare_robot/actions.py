import py_trees
from rclpy.node import Node

class TryTalk(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="TryTalk")
        self.node = node

    def initialise(self):
        self.node.get_logger().info("[BT] TryTalk initialise")

    def update(self):
        self.node.get_logger().info("[BT] TryTalk running")

        return py_trees.common.Status.RUNNING

#바로 llm으로 보내는거면 이동과 대화 동시에 이루어짐.
#llm에서 "따라오지마" 사용자 입력 받을 시 tracking mode=0 반대도 동일

class RunActionRecognition(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="RunActionRecognition")
        self.node = node

    def initialise(self):
        self.node.get_logger().info("[BT] RunActionRecognition initialise")

    def update(self):
        self.node.get_logger().info("[BT] RunActionRecognition running")
        pass
        return py_trees.common.Status.RUNNING


class MovingRobot(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node):
        super().__init__(name="MovingRobot")
        self.node = node

    def initialise(self):
        self.node.get_logger().info("[BT] MovingRobot initialise")

    def update(self):
        if self.node.tracking_mode == 1:
            motor_command = [1.0, 1.0, 1.0]
            print("Running motors for tracking")
        else:
            motor_command = [0.0, 0.0, 0.0]
            print("Stopping motors")

        self.node.jointstate_publisher.publish(dxl(data=motor_command))
        return py_trees.common.Status.SUCCESS

import math
import py_trees
from std_msgs.msg import Float64MultiArray


class MoveToTarget(py_trees.behaviour.Behaviour):
    def __init__(self, node):
        super().__init__(name="MoveToTarget")
        self.node = node
        self.target_x = 0.0  # LiDAR 콜백에서 업데이트
        self.target_y = 0.0
        self.current_x = 0.0  # IMU/LiDAR에서 가져옴
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.desired_distance = 0.8
        self.follow_timeout_sec = 0.5
        self.desired_distance = 0.8
        self.follow_timeout_sec = 0.5
        # PID 등 초기화 (필요 시 라이브러리 추가)
        # Follow control parameters
        self.target_distance = 1.0          # 사용자와 유지할 목표 거리 [m]
        self.distance_deadband = 0.10       # 1.0m 근처에서는 움직이지 않는 허용 오차
        self.min_safe_distance = 0.45       # 너무 가까우면 정지

        self.backup_start_distance = 0.85   # 이 거리보다 가까워지면 저속 후진
        self.hard_stop_distance = 0.60      # 이 거리보다 가까우면 안전 정지
        self.max_backward_speed = 20.0      # 후진은 느리게 제한

        #self.angle_deadband = 4.0           # 이 안에서는 로봇 본체 회전 안 함
        self.neck_only_angle = 25.0         # 목 모터만으로 대응할 각도 범위
        self.turn_in_place_angle = 25.0     # 이 이상이면 전진하지 않고 먼저 회전

        self.kp_linear = 80.0
        self.kp_angular = 1.0

        self.max_forward_speed = 70.0
        self.max_turn_speed = 50.0
        self.search_turn_speed = 20.0

        # 실제 로봇 방향 보고 조정할 값
        self.turn_sign = -1.0
        self.drive_sign = -1.0
        self.swap_left_right = False

    def initialise(self):
        self.node.get_logger().info("initialise")
        self.commander.reset_encoders()

    def update(self):
        print("\n\n\n\n\n\n TrackingPerson running!!!!!!!!!!!!!!\n\n\n\n\n\n")

        print("[DEBUG] detected:", self.node.follow_detected,
          "angle:", self.node.follow_angle,
          "distance:", self.node.follow_distance,
          "followme:", self.node.followme)

        self.node.get_logger().info(
            "[BT] TrackingPerson running",
            throttle_duration_sec=1.0
        )

        if self.commander is None:
            self.node.get_logger().error(
                "[BT] BaseCommander is None. Cannot control base.",
                throttle_duration_sec=1.0
            )
            return py_trees.common.Status.FAILURE

        # 1. follow 데이터 timeout
        if self.is_follow_stale():
            self.commander.stop()
            return py_trees.common.Status.RUNNING

        # 2. 사람 감지 안 됨
        if not self.node.follow_detected:
            self.search_for_person()
            return py_trees.common.Status.RUNNING

        angle = float(self.node.follow_angle)
        distance = float(self.node.follow_distance)

        # 3. 값 이상 방어
        if not math.isfinite(angle) or not math.isfinite(distance):
            self.commander.stop()
            return py_trees.common.Status.RUNNING

        if distance <= 0.0:
            self.commander.stop()
            return py_trees.common.Status.RUNNING

        # 4. 너무 가까우면 정지
        if distance < self.hard_stop_distance:
            self.commander.stop()
            return py_trees.common.Status.RUNNING

        # 5. angle/distance 기반 좌우 바퀴 속도 계산
        left_speed, right_speed, forward_speed, turn_speed = self.compute_wheel_speeds(
            angle_deg=angle,
            distance_m=distance
        )

        # 6. 실제 모터 명령
        self.commander.set_speed(left_speed, right_speed)

        self.node.get_logger().info(
            f"[BT] follow angle={angle:.1f}deg, distance={distance:.2f}m, "
            f"forward={forward_speed:.1f}, turn={turn_speed:.1f}, "
            f"L={left_speed:.1f}, R={right_speed:.1f}",
            throttle_duration_sec=0.5
        )

        return py_trees.common.Status.RUNNING

    def is_follow_stale(self):
        if self.node.last_follow_time is None:
            return True

        age = (self.node.get_clock().now() - self.node.last_follow_time).nanoseconds * 1e-9
        return age > self.follow_timeout_sec

    def is_follow_stale(self):
        if self.node.last_follow_time is None:
            return True

        age = (self.node.get_clock().now() - self.node.last_follow_time).nanoseconds * 1e-9
        return age > self.follow_timeout_sec

    def is_arrived(self, cx, cy, tx, ty):
        distance = math.sqrt((tx - cx) ** 2 + (ty - cy) ** 2)
        return distance < 0.1  # 도착 임계값

    def calc_target_angle(self, tx, ty, cx, cy, yaw):
        # 목표 각도 계산 (C++ calcTargetAngle 비슷)
        angle = math.atan2(ty - cy, tx - cx) - yaw
        return math.degrees(angle)  # 라디안 to 도

    def calc_x_speed(self, cx, cy, tx, ty):
        # X 속도 계산 (C++ x 계산 비슷)
        distance = math.sqrt((tx - cx) ** 2 + (ty - cy) ** 2)
        speed = min(max(distance * 50, 10), 100)  # 예시 범위
        return speed

    def calc_follow_x_speed(self, distance_error):
        if abs(distance_error) < 0.1:
            return 0.0

        speed = distance_error * 50.0
        return max(min(speed, 100.0), -50.0)

    def calc_follow_x_speed(self, distance_error):
        if abs(distance_error) < 0.1:
            return 0.0

        speed = distance_error * 50.0
        return max(min(speed, 100.0), -50.0)

    def calc_yaw_speed(self, target_angle):
        # Yaw 속도 (PID 적용, C++ yawControl 비슷)
        # 간단 PID 구현 또는 라이브러리 사용
        error = target_angle
        yaw = max(min(error * 0.5, 30), -30)  # 예시
        return yaw

    # def search_for_person(self):
    #     motor_command = [0.0, 0.0, 20.0]
    #     self.node.state_publisher_.publish(Float64MultiArray(data=motor_command))

    def compute_wheel_speeds(self, angle_deg: float, distance_m: float):
        # 1. 거리 제어
        # 목표 거리보다 멀면 전진, 가까우면 정지
        distance_error = distance_m - self.target_distance

        if distance_error > self.distance_deadband:
            # 사람이 목표 거리보다 멀면 전진
            forward = self.kp_linear * distance_error
            forward = self.clamp(forward, 0.0, self.max_forward_speed)

        elif distance_m < self.backup_start_distance:
            # 사람이 꽤 가까워졌으면 저속 후진
            backward_error = self.backup_start_distance - distance_m
            forward = -self.kp_linear * backward_error
            forward = self.clamp(forward, -self.max_backward_speed, 0.0)

        else:
            # 목표 거리 근처면 정지
            forward = 0.0

        # 2. 각도 제어
        # 목 모터만으로 커버 가능한 작은 각도에서는 몸체 회전 안 함
        if abs(angle_deg) <= self.neck_only_angle:
            turn = 0.0
        else:
            turn = self.kp_angular * angle_deg * self.turn_sign
            turn = self.clamp(turn, -self.max_turn_speed, self.max_turn_speed)

        # 3. 사람이 크게 옆에 있으면 전진하지 않고 먼저 방향 맞춤
        if abs(angle_deg) >= self.turn_in_place_angle and forward > 0.0:
            forward = 0.0

        # 4. 차동구동 mixing
        left = forward - turn
        right = forward + turn

        # 5. 실제 로봇 방향 보정
        left *= self.drive_sign
        right *= self.drive_sign

        if self.swap_left_right:
            left, right = right, left

        # 6. 최종 제한
        left = self.clamp(left, -self.max_forward_speed, self.max_forward_speed)
        right = self.clamp(right, -self.max_forward_speed, self.max_forward_speed)

        return left, right, forward, turn

    @staticmethod
    def clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def search_for_person(self):
        self.commander.stop()
        # turn_speed = self.search_turn_speed

        # left_speed = -turn_speed
        # right_speed = turn_speed

        # left_speed *= self.drive_sign
        # right_speed *= self.drive_sign

        # if self.swap_left_right:
        #     left_speed, right_speed = right_speed, left_speed

        # self.commander.set_speed(left_speed, right_speed)


class MoveToHomeTarget(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node, commander: BaseCommander):
        super().__init__(name="MoveToHomeTarget")
        self.node = node
        self.commander = commander


    def initialise(self):
        self.node.get_logger().info("[BT] MoveToHomeTarget initialise")

    def update(self):
        self.node.get_logger().info("[BT] MoveToHomeTarget running")
        pass
        return py_trees.common.Status.RUNNING


def MoveToLidarpos(py_trees.behaviour.Behaviour):
    def __init__(self, node: Node, commander: BaseCommander):
        super().__init__(name="MoveToLidarpos")
        self.node = node

    def update(self):
        arrived = self.move_to_target(
            current_x=self.node.current_x,
            current_y=self.node.current_y,
            current_yaw=self.node.current_yaw,
            target_x=self.node.home_x,
            target_y=self.node.home_y,
            angle_mode="ABSOLUTE",
            target_angle=0.0,
            arrive_threshold=0.10,
        )

        if arrived:
            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.RUNNING

    def move_to_target(self, current_x: float,
        current_y: float,
        current_yaw: float,
        target_x: float,
        target_y: float,
        angle_mode: str = "RELATIVE",
        target_angle: float = 0.0,
        dont_stop: bool = False,)->bool:
        arrive_threshold = 0.10
        """
        C++ Player::moveToTarget()를 rclpy/py_trees용으로 변환한 함수.

        angle_mode:
            "ABSOLUTE" : target_angle을 절대 yaw 목표로 사용
            "RELATIVE" : 이동 시작 yaw 기준 상대각 사용
            "OPPONENT" : opponent_goal 방향으로 정렬
        return:
            True  = 도착 및 정렬 완료
            False = 아직 이동/정렬 중
        """

        self._ensure_move_to_target_state()

        arrived = self._is_arrive(
            current_x, current_y,
            target_x, target_y,
            arrive_threshold
        )

        if arrived:
            self.node.get_logger().info("[MoveToHomeTarget] ARRIVE", throttle_duration_sec=1.0)

            if not self._move_stop_once:
                self.commander.stop()
                self._move_stop_once = True

            if angle_mode == "ABSOLUTE":
                target_angle = target_angle - current_yaw

            elif angle_mode == "RELATIVE":
                target_angle = target_angle + self._ref_angle - current_yaw

            elif angle_mode == "OPPONENT":
                # 필요하면 self.opponent_goal = (x, y) 형태로 지정해두면 됨
                opponent_goal = getattr(self, "opponent_goal", None)

                if opponent_goal is None:
                    self.commander.stop()
                    return True

                target_angle = self._calc_target_angle(
                    opponent_goal[0],
                    opponent_goal[1],
                    current_x,
                    current_y,
                    current_yaw
                )

            target_angle = self._normalize_angle(target_angle)

            if self._align_robot(current_yaw, target_angle):
                if dont_stop:
                    return True

                self.commander.stop()
                return True

            return False

        # 아직 도착하지 않았으면 이동
        self._move_stop_once = False
        self._ref_angle = current_yaw

        target_angle = self._calc_target_angle(
            target_x,
            target_y,
            current_x,
            current_y,
            current_yaw
        )

        distance = self._calc_distance(current_x, current_y, target_x, target_y)

        front_max = getattr(self, "front_max", 70.0)
        x_min = getattr(self, "x_min", 10.0)
        yaw_max = getattr(self, "yaw_max", 50.0)

        x_speed = front_max * distance / 1.0

        if x_speed < x_min:
            x_speed = x_min
        elif x_speed > front_max:
            x_speed = front_max

        max_angle = 30.0
        min_angle = -30.0

        if abs(target_angle) > max_angle:
            yaw_speed = yaw_max if target_angle > 0 else -yaw_max
            x_speed = 0.0
        else:
            reg_err = (target_angle - min_angle) / (max_angle - min_angle) * 2.0 - 1.0
            yaw_speed = self._pid_controller(reg_err)

        self._walk_start(x_speed, 0.0, yaw_speed)

        self.node.get_logger().info(
            f"[MoveToHomeTarget] target_angle={target_angle:.2f}, "
            f"x={x_speed:.2f}, yaw={yaw_speed:.2f}",
            throttle_duration_sec=0.5
        )

        return False

    def _ensure_move_to_target_state(self):
        if not hasattr(self, "_ref_angle"):
            self._ref_angle = 0.0

        if not hasattr(self, "_move_stop_once"):
            self._move_stop_once = False

        if not hasattr(self, "_pid_error"):
            self._pid_error = [0.0, 0.0, 0.0]

        if not hasattr(self, "_pid_output"):
            self._pid_output = 0.0

        if not hasattr(self, "kp"):
            self.kp = 25.0

        if not hasattr(self, "ki"):
            self.ki = 0.0

        if not hasattr(self, "kd"):
            self.kd = 2.0

        if not hasattr(self, "yaw_limit"):
            self.yaw_limit = 50.0

    def _calc_distance(self, cx: float, cy: float, tx: float, ty: float) -> float:
        dx = tx - cx
        dy = -ty + cy
        return math.hypot(dx, dy)

    def _is_arrive(
        self,
        cx: float,
        cy: float,
        tx: float,
        ty: float,
        threshold: float
    ) -> bool:
        return self._calc_distance(cx, cy, tx, ty) < threshold

    def _calc_target_angle(
        self,
        tx: float,
        ty: float,
        cx: float,
        cy: float,
        current_yaw: float
    ) -> float:
        dx = tx - cx
        dy = -ty + cy

        abs_target_angle = -math.atan2(dx, dy)
        abs_target_angle = math.degrees(abs_target_angle)

        target_angle = abs_target_angle - current_yaw
        return self._normalize_angle(target_angle)

    def _align_robot(
        self,
        current_yaw: float,
        target_angle: float,
        align_threshold: float = 10.0
    ) -> bool:
        self._ensure_move_to_target_state()

        if not hasattr(self, "_align_off_course"):
            self._align_off_course = False

        if abs(target_angle) < align_threshold / 2.0:
            self._align_off_course = False

        if abs(target_angle) < align_threshold and not self._align_off_course:
            return True

        self._align_off_course = True

        max_angle = 30.0
        min_angle = -30.0

        target_angle = self._clamp(target_angle, min_angle, max_angle)
        yaw_speed = 6.0 * ((target_angle - min_angle) / (max_angle - min_angle) * 2.0 - 1.0)

        self._walk_start(0.0, 0.0, yaw_speed)
        return False

    def _pid_controller(self, current_error: float) -> float:
        self._ensure_move_to_target_state()

        kp = self.kp
        ki = self.ki
        kd = self.kd

        k0 = kp + ki + kd
        k1 = -kp - 2.0 * kd
        k2 = kd

        self._pid_error[2] = self._pid_error[1]
        self._pid_error[1] = self._pid_error[0]
        self._pid_error[0] = current_error

        self._pid_output = (
            self._pid_output
            + self._pid_error[0] * k0
            + self._pid_error[1] * k1
            + self._pid_error[2] * k2
        )

        self._pid_output = self._clamp(
            self._pid_output,
            -self.yaw_limit,
            self.yaw_limit
        )

        return self._pid_output

    def _walk_start(self, x_speed: float, y_speed: float, yaw_speed: float):
        """
        C++ walkStart(x, y, yaw) 대응.
        현재 BaseCommander는 좌우 바퀴 속도 방식이므로 x + yaw를 차동구동으로 변환.
        y_speed는 차동구동에서는 사용하지 않음.
        """

        drive_sign = getattr(self, "drive_sign", -1.0)
        turn_sign = getattr(self, "turn_sign", -1.0)
        swap_left_right = getattr(self, "swap_left_right", False)

        forward = x_speed * drive_sign
        turn = yaw_speed * turn_sign

        left_speed = forward - turn
        right_speed = forward + turn

        max_speed = getattr(self, "max_speed", 70.0)

        left_speed = self._clamp(left_speed, -max_speed, max_speed)
        right_speed = self._clamp(right_speed, -max_speed, max_speed)

        if swap_left_right:
            left_speed, right_speed = right_speed, left_speed

        self.commander.set_speed(left_speed, right_speed)

    def _normalize_angle(self, angle: float) -> float:
        while angle > 180.0:
            angle -= 360.0

        while angle < -180.0:
            angle += 360.0

        return angle

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))
