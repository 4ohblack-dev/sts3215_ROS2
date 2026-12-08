import rclpy
import math
import sys
import time
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from sensor_msgs.msg import JointState
from serial import SerialException
from pathlib import Path

SRC_DIR = Path(__file__).resolve().parents[3] / "src"
SDK_ROOT = SRC_DIR / "FTServo_Python"

if str(SDK_ROOT) not in sys.path:
    sys.path.insert(0, str(SDK_ROOT))

from scservo_sdk import COMM_SUCCESS, PortHandler
from scservo_sdk.sms_sts import sms_sts as SmsStsPacketHandler


class JointCommandPublisher(Node):
    def __init__(self):
        super().__init__('joint_commands')
        self.port = self.declare_parameter('port','/dev/ttyACM0').get_parameter_value().string_value
        self.baudrate = self.declare_parameter('baudrate',1000000).get_parameter_value().integer_value
        self.poll_hz = self.declare_parameter('poll_hz',10.0).get_parameter_value().double_value
        self.declare_parameter('enabled',False)
        self.declare_parameter('target_rad',0.0)
        self.declare_parameter('servo_id',1)
        
        if not math.isfinite(self.poll_hz) or self.poll_hz <= 0:
            raise ValueError("poll_hz must be finite and positive")

        self.portHandler = PortHandler(self.port)
        self.packetHandler = SmsStsPacketHandler(self.portHandler)

        try:
            if not self.portHandler.openPort():
                raise RuntimeError("Failed to open the port")
            if not self.portHandler.setBaudRate(self.baudrate):
                raise RuntimeError("Failed to set the baudrate")
            
            self.publisher = self.create_publisher(JointState,'/joint_commands',10)
            self.timer = self.create_timer((1.0/self.poll_hz),self.send_comannd)

        except Exception:
            if self.portHandler.is_open:
                self.portHandler.closePort()
            super().destroy_node()
            raise
            

    def send_comannd(self):
        if not self.get_parameter('enabled').value:
            return
        servo_id = self.get_parameter('servo_id').value
        target_rad = self.get_parameter('target_rad').value
        if not math.isfinite(target_rad):
            return
        
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [f'servo_{servo_id}']
        msg.position = [target_rad]
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = JointCommandPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except SerialException as error:
        get_logger('joint_commands').error(f"シリアル通信に失敗しました: {error}")
        return 1
    finally:
        if node is not None:
            try:
                if node.portHandler.is_open:
                    node.portHandler.closePort()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()