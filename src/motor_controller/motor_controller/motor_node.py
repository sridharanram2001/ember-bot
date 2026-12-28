#!/usr/bin/env python3

import time
import threading

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray

import lgpio


class MotorController(Node):

    # ---------------- MOTOR GPIO PINS ----------------

    ENA = 13
    ENB = 12

    IN1 = 23
    IN2 = 22

    IN3 = 25
    IN4 = 24

    # ---------------- ENCODER GPIO PINS ----------------

    LEFT_ENCODER_A = 17
    LEFT_ENCODER_B = 27

    RIGHT_ENCODER_A = 16
    RIGHT_ENCODER_B = 20

    # ---------------- ROBOT PARAMETERS ----------------

    DRIVE_SPROCKET_RADIUS = 0.050  # 50 mm, in meters
    TRACK_WIDTH = 0.090             # 90 mm, in meters

    MAX_PWM = 100
    MAX_SPROCKET_ANGULAR_SPEED = 15.0  # rad/s

    PWM_FREQUENCY = 1000
    COMMAND_TIMEOUT = 0.5

    # Quadrature transition lookup table
    QUAD_TABLE = [
        0, -1, 1, 0,
        1, 0, 0, -1,
        -1, 0, 0, 1,
        0, 1, -1, 0
    ]

    def __init__(self):
        super().__init__('motor_controller')

        # ---------------- GPIO INITIALIZATION ----------------

        self.chip = lgpio.gpiochip_open(0)

        self.setup_motor_gpio()
        self.setup_encoder()

        # ---------------- ENCODER COUNTERS ----------------

        self.encoder1_count = 0
        self.encoder2_count = 0

        self.encoder1_invalid = 0
        self.encoder2_invalid = 0

        self.encoder_lock = threading.Lock()

        # ---------------- ROS 2 INTERFACES ----------------

        self.cmd_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.encoder_publisher = self.create_publisher(
            Int32MultiArray,
            '/encoder_ticks',
            10
        )

        # ---------------- TIMERS ----------------

        self.last_command_time = time.monotonic()

        self.encoder_timer = self.create_timer(
            0.05,
            self.publish_encoder_ticks
        )

        self.watchdog_timer = self.create_timer(
            0.1,
            self.motor_watchdog
        )

        self.get_logger().info('Motor controller initialized.')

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

        self.stop_motors()

        self.get_logger().info('Motor GPIO initialized.')

    # =====================================================
    # ENCODER SETUP
    # =====================================================

    def setup_encoder(self):

        encoder_pins = [
            self.LEFT_ENCODER_A,
            self.LEFT_ENCODER_B,
            self.RIGHT_ENCODER_A,
            self.RIGHT_ENCODER_B
        ]

        for pin in encoder_pins:
            lgpio.gpio_claim_input(
                self.chip,
                pin,
                lgpio.SET_PULL_UP
            )

        # Read initial quadrature states BEFORE registering callbacks.

        self.encoder1_state = (
            (lgpio.gpio_read(self.chip, self.LEFT_ENCODER_A) << 1)
            | lgpio.gpio_read(self.chip, self.LEFT_ENCODER_B)
        )

        self.encoder2_state = (
            (lgpio.gpio_read(self.chip, self.RIGHT_ENCODER_A) << 1)
            | lgpio.gpio_read(self.chip, self.RIGHT_ENCODER_B)
        )

        # Register callbacks on BOTH channels of each encoder.

        self.encoder_callbacks = []

        for pin in [
            self.LEFT_ENCODER_A,
            self.LEFT_ENCODER_B
        ]:
            callback = lgpio.callback(
                self.chip,
                pin,
                lgpio.BOTH_EDGES,
                self.left_encoder_callback
            )
            self.encoder_callbacks.append(callback)

        for pin in [
            self.RIGHT_ENCODER_A,
            self.RIGHT_ENCODER_B
        ]:
            callback = lgpio.callback(
                self.chip,
                pin,
                lgpio.BOTH_EDGES,
                self.right_encoder_callback
            )
            self.encoder_callbacks.append(callback)

        self.get_logger().info('Quadrature encoders initialized.')

    # =====================================================
    # LEFT ENCODER CALLBACK
    # =====================================================

    def left_encoder_callback(self, chip, gpio, level, tick):

        a = lgpio.gpio_read(
            self.chip,
            self.LEFT_ENCODER_A
        )

        b = lgpio.gpio_read(
            self.chip,
            self.LEFT_ENCODER_B
        )

        new_state = (a << 1) | b

        with self.encoder_lock:

            old_state = self.encoder1_state

            index = (old_state << 2) | new_state

            delta = self.QUAD_TABLE[index]

            if old_state != new_state:

                if delta == 0:
                    self.encoder1_invalid += 1
                else:
                    self.encoder1_count += delta

            self.encoder1_state = new_state

    # =====================================================
    # RIGHT ENCODER CALLBACK
    # =====================================================

    def right_encoder_callback(self, chip, gpio, level, tick):

        a = lgpio.gpio_read(
            self.chip,
            self.RIGHT_ENCODER_A
        )

        b = lgpio.gpio_read(
            self.chip,
            self.RIGHT_ENCODER_B
        )

        new_state = (a << 1) | b

        with self.encoder_lock:

            old_state = self.encoder2_state

            index = (old_state << 2) | new_state

            delta = self.QUAD_TABLE[index]

            if old_state != new_state:

                if delta == 0:
                    self.encoder2_invalid += 1
                else:
                    self.encoder2_count += delta

            self.encoder2_state = new_state

    # =====================================================
    # CMD_VEL CALLBACK
    # =====================================================

    def cmd_vel_callback(self, msg):

        linear_velocity = msg.linear.x
        angular_velocity = msg.angular.z

        self.last_command_time = time.monotonic()

        # Differential drive / tracked robot kinematics

        left_velocity = (
            linear_velocity
            - (angular_velocity * self.TRACK_WIDTH / 2.0)
        )

        right_velocity = (
            linear_velocity
            + (angular_velocity * self.TRACK_WIDTH / 2.0)
        )

        # Convert linear velocity to sprocket angular velocity

        left_angular_speed = (
            left_velocity / self.DRIVE_SPROCKET_RADIUS
        )

        right_angular_speed = (
            right_velocity / self.DRIVE_SPROCKET_RADIUS
        )

        self.set_motor(
            left_angular_speed,
            self.ENA,
            self.IN1,
            self.IN2
        )

        self.set_motor(
            right_angular_speed,
            self.ENB,
            self.IN3,
            self.IN4
        )

    # =====================================================
    # MOTOR CONTROL
    # =====================================================

    def set_motor(self, angular_speed, enable_pin, in1, in2):

        # Limit requested angular speed

        angular_speed = max(
            -self.MAX_SPROCKET_ANGULAR_SPEED,
            min(
                angular_speed,
                self.MAX_SPROCKET_ANGULAR_SPEED
            )
        )

        # Convert angular speed into PWM percentage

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

        lgpio.tx_pwm(
            self.chip,
            self.ENA,
            self.PWM_FREQUENCY,
            0
        )

        lgpio.tx_pwm(
            self.chip,
            self.ENB,
            self.PWM_FREQUENCY,
            0
        )

        for pin in [
            self.IN1,
            self.IN2,
            self.IN3,
            self.IN4
        ]:
            lgpio.gpio_write(self.chip, pin, 0)

    # =====================================================
    # MOTOR WATCHDOG
    # =====================================================

    def motor_watchdog(self):

        elapsed_time = (
            time.monotonic() - self.last_command_time
        )

        if elapsed_time > self.COMMAND_TIMEOUT:
            self.stop_motors()

    # =====================================================
    # PUBLISH ENCODER TICKS
    # =====================================================

    def publish_encoder_ticks(self):

        with self.encoder_lock:

            left_ticks = self.encoder1_count
            right_ticks = self.encoder2_count

        msg = Int32MultiArray()

        msg.data = [
            left_ticks,
            right_ticks
        ]
        self.encoder_publisher.publish(msg)
	self.get_logger().info( f"Left: {left_ticks}, Right: {right_ticks}, " f"Invalid: {self.encoder1_invalid}, {self.encoder2_invalid}")
    # =====================================================
    # CLEANUP
    # =====================================================

    def cleanup(self):

        self.get_logger().info('Stopping motors and cleaning up GPIO.')

        self.stop_motors()

        # Cancel encoder callbacks

        for callback in self.encoder_callbacks:
            callback.cancel()

        # Close GPIO chip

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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
