"""ROS 2 node for the ESP32-C3 USB servo."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int32

from servo_serial import DEFAULT_LINUX_PORT, ServoError, ServoSerial


def main():
    rclpy.init()
    node = None
    servo = None
    try:
        node = Node("esp32_servo")
        port = node.declare_parameter("port", DEFAULT_LINUX_PORT).value
        servo = ServoSerial(port)
        try:
            servo.open()
        except ServoError as error:
            node.get_logger().fatal(str(error))
            return 1

        accepted = node.create_publisher(Int32, "servo/accepted_angle", 1)

        def on_angle(message):
            try:
                servo.set_angle(message.data)
            except ServoError as error:
                node.get_logger().warning(str(error))
            else:
                accepted.publish(Int32(data=message.data))

        node.create_subscription(Int32, "servo/angle", on_angle, 1)
        node.get_logger().info(f"ESP32 servo connected on {port}")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if servo is not None:
            servo.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
