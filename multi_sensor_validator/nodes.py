import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String


class UltrasonicSensor:
    def __init__(self):
        self.min_range = 10
        self.max_range = 200

    def get_reading(self) -> int:
        return random.randint(self.min_range, self.max_range)


class InfraredSensor:
    def __init__(self):
        self.min_range = 10
        self.max_range = 200

    def get_reading(self) -> int:
        return random.randint(self.min_range, self.max_range)


class DataValidator:
    def __init__(self, threshold: int = 20):
        self.threshold = threshold

    def validate(self, ultrasonic_val: int, ir_val: int) -> tuple[bool, str]:
        diff = abs(ultrasonic_val - ir_val)
        if diff <= self.threshold:
            return True, "Sensor readings consistent"
        return False, "Sensor readings inconsistent"


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')
        self.sensor = UltrasonicSensor()
        self.publisher_ = self.create_publisher(Int32, '/ultrasonic_range', 10)
        self.timer = self.create_timer(1.0, self.publish_reading)

    def publish_reading(self):
        msg = Int32()
        msg.data = self.sensor.get_reading()
        self.publisher_.publish(msg)


class InfraredNode(Node):
    def __init__(self):
        super().__init__('infrared_node')
        self.sensor = InfraredSensor()
        self.publisher_ = self.create_publisher(Int32, '/infrared_range', 10)
        self.timer = self.create_timer(1.0, self.publish_reading)

    def publish_reading(self):
        msg = Int32()
        msg.data = self.sensor.get_reading()
        self.publisher_.publish(msg)


class ValidatorNode(Node):
    def __init__(self):
        super().__init__('validator_node')
        self.validator = DataValidator(threshold=20)
        self.latest_ultrasonic = None
        self.latest_ir = None

        self.sub_ultrasonic = self.create_subscription(
            Int32, '/ultrasonic_range', self.ultrasonic_callback, 10
        )
        self.sub_ir = self.create_subscription(
            Int32, '/infrared_range', self.ir_callback, 10
        )
        self.publisher_ = self.create_publisher(String, '/validation_result', 10)

    def ultrasonic_callback(self, msg):
        self.latest_ultrasonic = msg.data
        self.process_validation()

    def ir_callback(self, msg):
        self.latest_ir = msg.data
        self.process_validation()

    def process_validation(self):
        if self.latest_ultrasonic is not None and self.latest_ir is not None:
            _, status_msg = self.validator.validate(
                self.latest_ultrasonic, self.latest_ir
            )
            output = f"Ultrasonic: {self.latest_ultrasonic} cm, Infrared: {self.latest_ir} cm -> {status_msg}"
            
            msg = String()
            msg.data = output
            self.publisher_.publish(msg)
            
            self.latest_ultrasonic = None
            self.latest_ir = None


class LoggerNode(Node):
    def __init__(self):
        super().__init__('logger_node')
        self.sub = self.create_subscription(
            String, '/validation_result', self.logger_callback, 10
        )

    def logger_callback(self, msg):
        self.get_logger().info(msg.data)


def main(args=None):
    rclpy.init(args=args)
    
    ultrasonic_node = UltrasonicNode()
    ir_node = InfraredNode()
    validator_node = ValidatorNode()
    logger_node = LoggerNode()

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(ultrasonic_node)
    executor.add_node(ir_node)
    executor.add_node(validator_node)
    executor.add_node(logger_node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()