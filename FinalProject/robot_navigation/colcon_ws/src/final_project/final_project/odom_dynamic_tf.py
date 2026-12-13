"""/odom 토픽을 받아 odom -> base_footprint 동적 TF로 방송하는 노드.

Gazebo에서는 DiffDrive 플러그인이 /odom 토픽과 odom -> base_footprint TF를 둘 다 만들었다.
실제 로봇에서는 ESP32가 엔코더로 계산한 /odom 토픽만 보내므로,
같은 위치/자세를 PC에서 TF로 다시 방송해야 AMCL, Costmap, MPPI가 로봇 위치를 찾을 수 있다.
(4_transform 패키지의 tf_dynamic.py와 같은 TransformBroadcaster 구조 + /odom 구독)
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomDynamicTF(Node):

    def __init__(self):
        super().__init__('odom_dynamic_tf')

        # True면 ESP32가 찍은 시간 대신 PC 현재 시간으로 TF를 방송한다.
        # (ESP32와 PC 시간 동기화가 안 되어 TF 경고가 날 때 사용)
        self.declare_parameter('use_current_time', False)
        self.use_current_time = self.get_parameter('use_current_time').value

        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.get_logger().info('/odom -> TF (odom -> base_footprint) started')

    def odom_callback(self, msg):
        t = TransformStamped()

        if self.use_current_time:
            t.header.stamp = self.get_clock().now().to_msg()
        else:
            t.header.stamp = msg.header.stamp

        t.header.frame_id = msg.header.frame_id or 'odom'          # 부모: odom
        t.child_frame_id = msg.child_frame_id or 'base_footprint'  # 자식: base_footprint

        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation = msg.pose.pose.orientation

        self.broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = OdomDynamicTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
