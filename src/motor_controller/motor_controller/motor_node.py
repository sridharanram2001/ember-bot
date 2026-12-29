#!/usr/bin/env python3
 
import time
 
import rclpy
from rclpy.node import Node
 
from geometry_msgs.msg import Twist
 
import lgpio
 
 
class MotorController(Node):
 
    # ---------------- MOTOR GPIO PINS ----------------
 
    ENA = 13
    ENB = 12
 
    IN1 = 23
    IN2 = 22
 
    IN3 = 25
    IN4 = 24
 
    # ---------------- ROBOT PARAMETERS ----------------
 
    DRIVE_SPROCKET_RADIUS = 0.050
    TRACK_WIDTH = 0.090
 
    MAX_PWM = 100
    MAX_SPROCKET_ANGULAR_SPEED = 15.0
 
    PWM_FREQUENCY = 1000
    COMMAND_TIMEOUT = 0.5
 
    def __init__(self):
 
        super().__init__('motor_controller')
 
        self.get_logger().info("Starting motor controller...")
 
        # ---------------- GPIO INITIALIZATION ----------------
 
        self.chip = lgpio.gpiochip_open(0)
 
        self.setup_motor_gpio()
 
        # ---------------- ROS 2 INTERFACES ----------------
 
        self.cmd_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
 
        # ---------------- TIMERS ----------------
 
        self.last_command_time = time.monotonic()
 
        self.watchdog_timer = self.create_timer(
            0.1,
            self.motor_watchdog
        )
 
        self.get_logger().info(
            "Motor controller initialized successfully."
        )
 
    # =====================================================
    # MOTOR GPIO SETUP
    # =====================================================
 
    def setup_motor_gpio(self):
 
        motor_output_pins = [
            self.ENA,
            self.ENB,
            self.IN1,
            self.IN2,
            self.IN3,
            self.IN4
        ]
 
        for pin in motor_output_pins:
 
            lgpio.gpio_claim_output(self.chip, pin, 0)
 
            self.get_logger().info(
                f"GPIO {pin} configured as OUTPUT"
            )
 
        self.stop_motors()
 
        self.get_logger().info("Motor GPIO initialized.")
 
    # =====================================================
    # CMD_VEL CALLBACK
    # =====================================================
 
    def cmd_vel_callback(self, msg):
 
        linear_velocity = msg.linear.x
        angular_velocity = msg.angular.z
 
        self.last_command_time = time.monotonic()
 
        left_velocity = (
            linear_velocity
            - (angular_velocity * self.TRACK_WIDTH / 2.0)
        )
 
        right_velocity = (
            linear_velocity
            + (angular_velocity * self.TRACK_WIDTH / 2.0)
        )
 
        self.set_motor(
            left_velocity / self.DRIVE_SPROCKET_RADIUS,
            self.ENA,
            self.IN1,
            self.IN2
        )
 
        self.set_motor(
            right_velocity / self.DRIVE_SPROCKET_RADIUS,
            self.ENB,
            self.IN3,
            self.IN4
        )
 
    # =====================================================
    # MOTOR CONTROL
    # =====================================================
 
    def set_motor(self, angular_speed, enable_pin, in1, in2):
 
        angular_speed = max(
            -self.MAX_SPROCKET_ANGULAR_SPEED,
            min(angular_speed, self.MAX_SPROCKET_ANGULAR_SPEED)
        )
 
        pwm = (
            abs(angular_speed)
            / self.MAX_SPROCKET_ANGULAR_SPEED
        ) * self.MAX_PWM
 
        if angular_speed > 0:
 
            lgpio.gpio_write(self.chip, in1, 0)
            lgpio.gpio_write(self.chip, in2, 1)
 
        elif angular_speed < 0:
 
            lgpio.gpio_write(self.chip, in1, 1)
            lgpio.gpio_write(self.chip, in2, 0)
 
        else:
 
            lgpio.gpio_write(self.chip, in1, 0)
            lgpio.gpio_write(self.chip, in2, 0)
 
            pwm = 0
 
        lgpio.tx_pwm(
            self.chip,
            enable_pin,
            self.PWM_FREQUENCY,
            pwm
        )
 
    # =====================================================
    # STOP MOTORS
    # =====================================================
 
    def stop_motors(self):
 
        for pin in [self.ENA, self.ENB]:
            lgpio.tx_pwm(self.chip, pin, self.PWM_FREQUENCY, 0)
 
        for pin in [self.IN1, self.IN2, self.IN3, self.IN4]:
            lgpio.gpio_write(self.chip, pin, 0)
 
    # =====================================================
    # MOTOR WATCHDOG
    # =====================================================
 
    def motor_watchdog(self):
 
        elapsed_time = time.monotonic() - self.last_command_time
 
        if elapsed_time > self.COMMAND_TIMEOUT:
            self.stop_motors()
 
    # =====================================================
    # CLEANUP
    # =====================================================
 
    def cleanup(self):
 
        self.get_logger().info(
            "Stopping motors and cleaning up GPIO."
        )
 
        self.stop_motors()
 
        lgpio.gpiochip_close(self.chip)
 
 
# =========================================================
# MAIN
# =========================================================
 
def main(args=None):
 
    rclpy.init(args=args)
 
    motor_controller = MotorController()
 
    try:
 
        rclpy.spin(motor_controller)
 
    except KeyboardInterrupt:
        pass
 
    finally:
 
        motor_controller.cleanup()
        motor_controller.destroy_node()
 
        if rclpy.ok():
            rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 