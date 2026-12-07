#!/usr/bin/env python3
"""Relay for the two flight-controller topics that ros_gz_bridge cannot convert (gz.msgs.Double_V).

  ROS  /car_drone/fc/command  std_msgs/Float64MultiArray  [roll rad, pitch rad, yaw_rate rad/s, climb m/s]
       -> Gazebo /car_drone/fc/command (Double_V)
  Gazebo /car_drone/fc/state (Double_V, 20 values, see INTERFACE.md)
       -> ROS  /car_drone/fc/state  std_msgs/Float64MultiArray
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.double_v_pb2 import Double_V
except ImportError:  # older Gazebo
    from gz.transport12 import Node as GzNode
    from gz.msgs9.double_v_pb2 import Double_V

TOPIC_CMD = "/car_drone/fc/command"
TOPIC_STATE = "/car_drone/fc/state"


class FcBridge(Node):
    def __init__(self):
        super().__init__("car_drone_fc_bridge")
        self.gz = GzNode()
        self.gz_cmd = self.gz.advertise(TOPIC_CMD, Double_V)
        self.ros_state = self.create_publisher(Float64MultiArray, TOPIC_STATE, 10)
        self.create_subscription(Float64MultiArray, TOPIC_CMD, self.on_cmd, 10)
        if not self.gz.subscribe(Double_V, TOPIC_STATE, self.on_state):
            self.get_logger().warn(f"could not subscribe to Gazebo {TOPIC_STATE}")
        self.get_logger().info(f"relaying {TOPIC_CMD} (ROS->gz) and {TOPIC_STATE} (gz->ROS)")

    def on_cmd(self, msg):
        out = Double_V()
        out.data.extend(msg.data)
        self.gz_cmd.publish(out)

    def on_state(self, msg):
        self.ros_state.publish(Float64MultiArray(data=list(msg.data)))


def main():
    rclpy.init()
    node = FcBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
