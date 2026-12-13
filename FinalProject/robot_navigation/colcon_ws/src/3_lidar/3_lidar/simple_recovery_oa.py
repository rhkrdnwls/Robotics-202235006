import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

# 전방 장애물 판단
THRESHOLD = 0.35          # 전방(±30°) 이 거리 이하이면 회전 시작
CLEAR_MARGIN = 0.15       # 회전 종료 조건: 전방 > THRESHOLD + CLEAR_MARGIN (히스테리시스)
FORWARD_SPEED = 0.15

# 회전
TURN_SPEED = 0.4          # 0.6 → 0.4: 빠른 제자리 회전은 SLAM 스캔 매칭을 망가뜨림
TURN_TIMEOUT = 10.0       # 10초 돌아도 앞이 안 열리면 갇힌 것으로 보고 후진
TOLERANCE = 0.05          # ESCAPE_TURN 목표 각도 도착 판정 (rad)
TURN_GAIN = 1.5           # ESCAPE_TURN P 제어 게인
MIN_TURN_SPEED = 0.15     # P 제어 최소 속도 (너무 느려서 멈추는 것 방지)

# 옆면 긁힘 방지
SIDE_THRESHOLD = 0.25     # 옆(30°~90°)이 이 거리보다 가까우면
SIDE_TURN = 0.3           # 직진하면서 반대쪽으로 살짝 꺾기

# 갇힘 판단
STUCK_TURN_COUNT = 3
STUCK_WINDOW = 10.0
STUCK_DISTANCE = 0.3

# 후진 + 탈출 회전
BACKUP_SPEED = 0.1
BACKUP_DISTANCE = 0.25
BACKUP_TIMEOUT = 4.0
REAR_THRESHOLD = 0.2
ESCAPE_ANGLE = math.radians(120)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clean(values, range_max):
    result = []
    for v in values:
        if math.isinf(v):
            result.append(range_max)
        elif math.isnan(v) or v <= 0.0:
            continue
        else:
            result.append(v)
    return result if result else [range_max]


def avg(values):
    return sum(values) / len(values)


class EscapeObstacleAvoider(Node):
    def __init__(self):
        super().__init__('escape_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.state = 'MOVE'          # MOVE, TURN, BACKUP, ESCAPE_TURN
        self.turn_dir = 1
        self.target_yaw = 0.0
        self.turn_start_time = 0.0

        self.turn_history = []

        self.backup_start_x = 0.0
        self.backup_start_y = 0.0
        self.backup_start_time = 0.0

        self.get_logger().info('Escape obstacle avoider started. state=MOVE')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def scan_callback(self, msg):
        r = msg.ranges
        rmax = msg.range_max

        # TurtleBot3: 360개, 0번 = 정면, 반시계 방향(왼쪽)으로 증가
        left = clean(r[0:30], rmax)            # 정면 ~ 왼쪽 30°
        right = clean(r[-30:], rmax)           # 정면 ~ 오른쪽 30°
        front_min = min(left + right)

        left_side = clean(r[30:90], rmax)      # 왼쪽 30° ~ 90°
        right_side = clean(r[-90:-30], rmax)   # 오른쪽 30° ~ 90°

        rear_min = min(clean(r[150:210], rmax))

        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        if self.state == 'MOVE':
            self.handle_move(ts, front_min, left, right, left_side, right_side)
        elif self.state == 'TURN':
            self.handle_turn(ts, front_min)
        elif self.state == 'BACKUP':
            self.handle_backup(ts, rear_min, left + left_side, right + right_side)
        elif self.state == 'ESCAPE_TURN':
            self.handle_escape_turn(ts)

        self.cmd_pub.publish(ts)

    # ---------------- MOVE ----------------
    def handle_move(self, ts, front_min, left, right, left_side, right_side):
        if front_min > THRESHOLD:
            ts.twist.linear.x = FORWARD_SPEED
            ts.twist.angular.z = 0.0

            # 옆면 긁힘 방지: 가까운 쪽 반대로 살짝 꺾으며 직진
            l_min = min(left_side)
            r_min = min(right_side)
            if min(l_min, r_min) < SIDE_THRESHOLD:
                ts.twist.angular.z = SIDE_TURN if l_min > r_min else -SIDE_TURN
            return

        if self.is_stuck():
            self.start_backup('stuck detected '
                              f'({len(self.turn_history)} turns in {STUCK_WINDOW:.0f} s)')
            return

        self.record_turn()
        self.turn_dir = 1 if avg(left + left_side) > avg(right + right_side) else -1
        self.turn_start_time = time.time()
        self.change_state('TURN', f'obstacle {front_min:.2f} m, turn '
                                  f'{"left" if self.turn_dir > 0 else "right"}')

    # ---------------- TURN ----------------
    def handle_turn(self, ts, front_min):
        # 앞이 충분히 열릴 때까지 같은 방향으로 회전 (고정 30°가 아님)
        if front_min > THRESHOLD + CLEAR_MARGIN:
            self.change_state('MOVE', f'front clear {front_min:.2f} m')
            return

        if time.time() - self.turn_start_time > TURN_TIMEOUT:
            self.start_backup(f'turn timeout ({TURN_TIMEOUT:.0f} s)')
            return

        ts.twist.linear.x = 0.0
        ts.twist.angular.z = self.turn_dir * TURN_SPEED

    # ---------------- BACKUP ----------------
    def handle_backup(self, ts, rear_min, left_all, right_all):
        moved = math.hypot(self.x - self.backup_start_x, self.y - self.backup_start_y)
        elapsed = time.time() - self.backup_start_time

        if moved < BACKUP_DISTANCE and elapsed < BACKUP_TIMEOUT and rear_min > REAR_THRESHOLD:
            ts.twist.linear.x = -BACKUP_SPEED
            ts.twist.angular.z = 0.0
            return

        self.turn_dir = 1 if avg(left_all) > avg(right_all) else -1
        self.target_yaw = normalize_angle(self.yaw + self.turn_dir * ESCAPE_ANGLE)
        self.change_state('ESCAPE_TURN', f'backed up {moved:.2f} m, turn 120 deg '
                                         f'{"left" if self.turn_dir > 0 else "right"}')

    # ---------------- ESCAPE_TURN ----------------
    def handle_escape_turn(self, ts):
        diff = normalize_angle(self.target_yaw - self.yaw)
        if abs(diff) > TOLERANCE:
            # P 제어: 남은 각도에 비례해 감속 → 목표 범위를 건너뛰지 않음
            w = TURN_GAIN * diff
            w = max(-TURN_SPEED, min(TURN_SPEED, w))
            if abs(w) < MIN_TURN_SPEED:
                w = MIN_TURN_SPEED if w > 0 else -MIN_TURN_SPEED
            ts.twist.linear.x = 0.0
            ts.twist.angular.z = w
        else:
            self.turn_history.clear()   # 탈출 완료 → 갇힘 기록 초기화
            self.change_state('MOVE', 'escape finished')

    # ---------------- 갇힘 판단 ----------------
    def record_turn(self):
        now = time.time()
        self.turn_history.append((now, self.x, self.y))
        self.turn_history = [h for h in self.turn_history if now - h[0] < STUCK_WINDOW]

    def is_stuck(self):
        now = time.time()
        recent = [h for h in self.turn_history if now - h[0] < STUCK_WINDOW]
        if len(recent) < STUCK_TURN_COUNT:
            return False
        _, first_x, first_y = recent[0]
        return math.hypot(self.x - first_x, self.y - first_y) < STUCK_DISTANCE

    def start_backup(self, reason):
        self.backup_start_x = self.x
        self.backup_start_y = self.y
        self.backup_start_time = time.time()
        self.change_state('BACKUP', reason)

    def change_state(self, new_state, reason):
        self.get_logger().info(f'[{self.state} -> {new_state}] {reason}')
        self.state = new_state


def main():
    rclpy.init()
    node = EscapeObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = TwistStamped()
        node.cmd_pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
