import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from sensor_msgs.msg import JointState
from serial import SerialException

SRC_DIR = Path(__file__).resolve().parents[3] / "src"
SDK_ROOT = SRC_DIR / "FTServo_Python"

if str(SDK_ROOT) not in sys.path:
    sys.path.insert(0, str(SDK_ROOT))

from scservo_sdk import COMM_SUCCESS, PortHandler
from scservo_sdk.sms_sts import sms_sts as SmsStsPacketHandler


class ServoController(Node):
    def __init__(self):
        super().__init__('servo_single')

        self.port = self.declare_parameter('port','/dev/ttyACM0').get_parameter_value().string_value
        self.baudrate = self.declare_parameter('baudrate',1000000).get_parameter_value().integer_value
        self.servo_id = self.declare_parameter('servo_id', 1).value
        if not 0 <= self.servo_id <= 253:
            raise ValueError("servo_id must be between 0 and 253")
        self.joint_name = f"servo_{self.servo_id}"
        self.min_ticks = self.declare_parameter('min_ticks',0).get_parameter_value().integer_value
        self.max_ticks = self.declare_parameter('max_ticks',4095).get_parameter_value().integer_value
        self.zero_ticks = self.declare_parameter('zero_ticks',2048).get_parameter_value().integer_value
        self.speed = self.declare_parameter('speed',100).get_parameter_value().integer_value
        self.acc = self.declare_parameter('acc',30).get_parameter_value().integer_value
        self.poll_hz = self.declare_parameter('poll_hz',10.0).get_parameter_value().double_value
        if not math.isfinite(self.poll_hz) or self.poll_hz <= 0:
            raise ValueError("poll_hz must be finite and positive")
        feedback_timeout = self.declare_parameter('feedback_timeout', 0.5)
        self.timeout: float = feedback_timeout.get_parameter_value().double_value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("feedback_timeout must be finite and positive")
        self.last_feedback: float | None = None
        self.disable_on_exit = self.declare_parameter('disable_torque_on_exit',False).get_parameter_value().integer_value

        self.portHandler = PortHandler(self.port)
        self.packetHandler = SmsStsPacketHandler(self.portHandler)
        try:
            if not self.portHandler.openPort():
                raise RuntimeError("Failed to open the port")
            if not self.portHandler.setBaudRate(self.baudrate):
                raise RuntimeError("Failed to set the baudrate")

            self.publisher = self.create_publisher(JointState,'/joint_state',10)
            self.subscriber = self.create_subscription(JointState,'/joint_commands',self.command_callback,10)
            self.timer = self.create_timer((1.0/self.poll_hz),self.read_state)


        except Exception:
            if self.portHandler.is_open:
                self.portHandler.closePort()
            super().destroy_node()
            raise

    def command_callback(self, msg: JointState):
        if len(msg.name) != len(msg.position):
            self.get_logger().warning("コマンドの関節名と目標角度の要素数が一致しません")
            return

        if self.joint_name not in msg.name:
            return
        if msg.name.count(self.joint_name) > 1:
            self.get_logger().warning(f"{self.joint_name} の目標角度が重複しています")
            return

        target_rad = msg.position[msg.name.index(self.joint_name)]
        target_tick = self.zero_ticks + target_rad * (4096.0 / math.tau)
        if not math.isfinite(target_tick):
            self.get_logger().warning(f"{self.joint_name} の目標角度を tick に変換できません")
            return
        target_tick = round(target_tick)
        if not self.min_ticks <= target_tick <= self.max_ticks:
            self.get_logger().warning(
                f"{self.joint_name} の目標位置が設定範囲外です ({target_tick} tick)"
            )
            return

        if self.last_feedback is None or time.monotonic() - self.last_feedback > self.timeout:
            self.get_logger().warning(f"{self.joint_name} の有効な位置フィードバックがありません")
            return

        result, error = self.packetHandler.WritePosEx(
            self.servo_id, target_tick, self.speed, self.acc
        )
        if result != COMM_SUCCESS or error:
            self.get_logger().error(
                f"{self.joint_name} の目標位置送信に失敗しました "
                f"(通信結果={result}, サーボエラー={error})"
            )

    def read_state(self):
        position, result, error = self.packetHandler.ReadPos(self.servo_id)
        if result != COMM_SUCCESS or error:
            self.get_logger().warning(
                f"{self.joint_name} の位置取得に失敗しました "
                f"(通信結果={result}, サーボエラー={error})"
            )
            return

        self.last_feedback = time.monotonic()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [self.joint_name]
        msg.position = [(position - self.zero_ticks) * (math.tau / 4096.0)]
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = ServoController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except SerialException as error:
        get_logger('servo_single').error(f"シリアル通信に失敗しました: {error}")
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
    sys.exit(main())
