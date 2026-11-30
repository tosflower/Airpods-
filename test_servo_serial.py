import unittest
from unittest.mock import MagicMock, patch

from servo_serial import ServoError, ServoSerial


class ServoSerialTests(unittest.TestCase):
    def setUp(self):
        self.serial_factory = patch("servo_serial.serial.Serial")
        self.addCleanup(self.serial_factory.stop)
        self.port = MagicMock()
        self.serial_factory.start().return_value = self.port
        self.port.is_open = False
        self.port.in_waiting = 64
        self.port.open.side_effect = lambda: setattr(self.port, "is_open", True)
        self.port.close.side_effect = lambda: setattr(self.port, "is_open", False)
        self.port.write.side_effect = len
        self.servo = ServoSerial("COM3", reply_timeout=0.02)

    def test_waits_for_complete_matching_reply_amid_logs(self):
        self.port.read.side_effect = [
            b"I gnss: startup\r\nSERVO OK 44\nI gnss: partial log SER",
            b"VO OK 45\r",
            b"\n",
        ]
        self.servo.set_angle(45)
        self.port.open.assert_called_once()
        self.port.reset_input_buffer.assert_called_once()
        self.port.write.assert_called_once_with(b"servo 45\n")

    def test_invalid_angles_do_not_touch_the_port(self):
        for angle in (-1, 181, 45.0, True):
            with self.subTest(angle=angle), self.assertRaises(ServoError):
                self.servo.set_angle(angle)
        self.port.open.assert_not_called()
        self.port.write.assert_not_called()

    def test_reports_firmware_rejection(self):
        self.port.read.return_value = b"I gnss: partial logSERVO ERROR ESP_FAIL\n"
        with self.assertRaisesRegex(ServoError, "ESP_FAIL"):
            self.servo.set_angle(180)
        self.assertTrue(self.servo.is_open)

    def test_timeout_does_not_resend_or_accept_a_partial_line(self):
        def partial_reply(_size):
            self.port.read.side_effect = None
            self.port.read.return_value = b""
            return b"SERVO OK 0"

        self.port.read.side_effect = partial_reply
        with self.assertRaisesRegex(ServoError, "超时"):
            self.servo.set_angle(0)
        self.port.write.assert_called_once_with(b"servo 0\n")

    def test_disconnect_closes_session_and_next_command_can_reopen(self):
        self.port.read.side_effect = OSError("USB unplugged")
        with self.assertRaisesRegex(ServoError, "USB unplugged"):
            self.servo.set_angle(90)
        self.assertFalse(self.servo.is_open)
        self.port.read.side_effect = None
        self.port.read.return_value = b"SERVO OK 180\n"
        self.servo.set_angle(180)
        self.assertEqual(self.port.open.call_count, 2)


if __name__ == "__main__":
    unittest.main()
