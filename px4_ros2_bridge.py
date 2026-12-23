import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from cv_bridge import CvBridge
import numpy as np

from guidance_pipeline.pipeline import GuidancePipeline


class PX4InterceptorNode(Node):
    def __init__(self):
        super().__init__('px4_interceptor_node')
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.bridge = CvBridge()
        self.pipeline = GuidancePipeline()

        self.img_sub = self.create_subscription(Image, '/camera', self.image_callback, 10)
        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.counter = 0
        self.latest_vel_cmd = np.array([0.0, 0.0, -5.0])

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        result = self.pipeline.process_frame(frame)
        if result is not None and "vel_cmd" in result:
            self.latest_vel_cmd = result["vel_cmd"]

    def control_loop(self):
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = now_us
        offboard_msg.position = False
        offboard_msg.velocity = True
        offboard_msg.acceleration = False
        self.offboard_pub.publish(offboard_msg)

        sp = TrajectorySetpoint()
        sp.timestamp = now_us
        sp.position = [float('nan'), float('nan'), float('nan')]
        sp.velocity = [
            float(self.latest_vel_cmd[0]),
            float(self.latest_vel_cmd[1]),
            float(self.latest_vel_cmd[2]),
        ]
        self.setpoint_pub.publish(sp)

        if self.counter == 40:
            self.send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            self.send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            self.get_logger().info("PX4 Offboard 모드 전환 및 시동(Arming) 완료!")
        self.counter += 1

    def send_vehicle_cmd(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = PX4InterceptorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
