import time
import random
from abc import ABC, abstractmethod
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray


class SmoothingStrategy(ABC):
    @abstractmethod
    def smooth(self, current: float, target: float, step_size: float = 5.0) -> float:
        pass


class LinearSmoothing(SmoothingStrategy):
    def smooth(self, current: float, target: float, step_size: float = 5.0) -> float:
        if abs(target - current) <= step_size:
            return target
        return current + step_size if target > current else current - step_size


class ExponentialSmoothing(SmoothingStrategy):
    def __init__(self, alpha: float = 0.2):
        self.alpha = alpha

    def smooth(self, current: float, target: float, step_size: float = 0.0) -> float:
        return current + self.alpha * (target - current)


class JoystickSimulator:
    def __init__(self):
        self.is_pressed = False
        self.axis_x = 0.0
        self.axis_y = 0.0

    def read_values(self) -> dict:
        self.is_pressed = random.choice([True, False])
        self.axis_x = round(random.uniform(-1.0, 1.0), 2)
        self.axis_y = round(random.uniform(-1.0, 1.0), 2)
        return {
            "is_pressed": self.is_pressed,
            "axis_x": self.axis_x,
            "axis_y": self.axis_y
        }


class PWMMapper:
    @staticmethod
    def map_axis_to_pwm(axis_value: float) -> int:
        return int(1500 + (axis_value * 500))


class JoystickPublisherNode(Node):
    def __init__(self):
        super().__init__('joystick_publisher_node')
        self.joystick = JoystickSimulator()
        self.publisher_ = self.create_publisher(String, '/joystick_data', 10)
        self.timer = self.create_timer(0.5, self.publish_joystick_data)

    def publish_joystick_data(self):
        data = self.joystick.read_values()
        msg = String()
        msg.data = f"{data['is_pressed']},{data['axis_x']},{data['axis_y']}"
        self.publisher_.publish(msg)


class NavigationNode(Node):
    def __init__(self, strategy: SmoothingStrategy):
        super().__init__('navigation_node')
        self.strategy = strategy
        self.current_pwm_x = 1500.0
        self.current_pwm_y = 1500.0
        
        self.sub = self.create_subscription(
            String, '/joystick_data', self.joystick_callback, 10
        )
        self.thruster_pub = self.create_publisher(Float32MultiArray, '/thruster_pwm', 10)

    def joystick_callback(self, msg):
        parts = msg.data.split(',')
        is_pressed = parts[0] == 'True'
        axis_x = float(parts[1])
        axis_y = float(parts[2])

        target_pwm_x = PWMMapper.map_axis_to_pwm(axis_x)
        target_pwm_y = PWMMapper.map_axis_to_pwm(axis_y)

        self.current_pwm_x = self.strategy.smooth(self.current_pwm_x, target_pwm_x)
        self.current_pwm_y = self.strategy.smooth(self.current_pwm_y, target_pwm_y)

        pwm_msg = Float32MultiArray()
        pwm_msg.data = [self.current_pwm_x, self.current_pwm_y]
        self.thruster_pub.publish(pwm_msg)
        
        self.get_logger().info(
            f"Joystick: [{axis_x}, {axis_y}] -> Target PWM: [{target_pwm_x}, {target_pwm_y}] -> Smoothed PWM Output: [{self.current_pwm_x:.1f}, {self.current_pwm_y:.1f}]"
        )


def main(args=None):
    rclpy.init(args=args)

    smoothing_algo = LinearSmoothing()

    joy_node = JoystickPublisherNode()
    nav_node = NavigationNode(strategy=smoothing_algo)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(joy_node)
    executor.add_node(nav_node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()