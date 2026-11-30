"""ROS 1 Noetic node for the ESP32-C3 USB servo."""

from threading import Lock

import rospy
from std_msgs.msg import Int32

from servo_serial import DEFAULT_LINUX_PORT, ServoError, ServoSerial


def main():
    rospy.init_node("esp32_servo")
    port = rospy.get_param("~port", DEFAULT_LINUX_PORT)
    servo = ServoSerial(port)
    try:
        servo.open()
    except ServoError as error:
        rospy.logfatal("%s", error)
        return 1

    accepted = rospy.Publisher("servo/accepted_angle", Int32, queue_size=1)
    serial_lock = Lock()

    def on_angle(message):
        with serial_lock:
            if rospy.is_shutdown():
                return
            try:
                servo.set_angle(message.data)
            except ServoError as error:
                rospy.logwarn("%s", error)
            else:
                accepted.publish(Int32(data=message.data))

    subscriber = rospy.Subscriber("servo/angle", Int32, on_angle, queue_size=1)
    rospy.loginfo("ESP32 servo connected on %s", port)
    try:
        rospy.spin()
    finally:
        subscriber.unregister()
        with serial_lock:
            servo.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
