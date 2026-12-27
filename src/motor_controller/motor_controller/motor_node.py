#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray

import lgpio
import threading


class MotorController(Node):

    def __init__(self):
        super().__init__('motor_controller')

        # ==================================
        # MOTOR DRIVER GPIO (BCM)
        # ==================================

        self.ENA = 13    # Inverted the pins to fix the robot moving direction , actulal pins are flipped.   
        self.ENB = 12

        self.IN1 = 22
        self.IN2 = 23

        self.IN3 = 24
        self.IN4 = 25

        # ==================================
        # ENCODER GPIO (BCM)
        # ==================================

        # Left track motor encoder
        self.ENC1_A = 17
        self.ENC1_B = 27

        # Right track motor encoder
        self.ENC2_A = 16
        self.ENC2_B = 20

        # ==================================
        # TRACKED ROBOT PARAMETERS
        # ==================================
        # Differential/skid-steer model:
        # one motor + encoder drives the left track, and one drives
        # the right track. These are effective dimensions and should
        # be measured/calibrated on the actual robot.
        #
        # DRIVE_SPROCKET_RADIUS: effective radius at the track drive sprocket (m)
        # TRACK_WIDTH: distance between the centerlines of the two tracks (m)
        self.DRIVE_SPROCKET_RADIUS = 0.050   # 50 mm sprocket radius
        self.TRACK_WIDTH = 0.090            # 90 mm: center-to-center distance between tracks (m)
                                               # The 40 mm track belt width is a separate dimension.

        self.MAX_PWM = 100.0

        # Maximum drive-sprocket angular velocity (rad/s).
        # Tune this so 100% PWM corresponds to a safe measured speed.
        self.MAX_SPROCKET_ANGULAR_SPEED = 15.0

        self.PWM_FREQUENCY = 1000

        # Stop if no command received for 0.5 sec
        self.COMMAND_TIMEOUT = 0.5

        # ==================================
        # ENCODER VARIABLES
        # ==================================

        self.encoder1_count = 0
        self.encoder2_count = 0

        self.encoder1_state = 0
        self.encoder2_state = 0

        self.encoder_lock = threading.Lock()

        self.quad_table = [
             0, -1,  1,  0,
             1,  0,  0, -1,
            -1,  0,  0,  1,
             0,  1, -1,  0
        ]

        self.encoder_callbacks = []

        # ==================================
        # GPIO INITIALIZATION
        # ==================================

        self.chip = lgpio.gpiochip_open(0)

        self.motor_pins = [
            self.ENA, self.ENB,
            self.IN1, self.IN2,
            self.IN3, self.IN4
        ]

        for pin in self.motor_pins:
            lgpio.gpio_claim_output(
                self.chip, pin, 0
            )

        # ==================================
        # PWM INITIALIZATION
        # ==================================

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

        # ==================================
        # ENCODER INITIALIZATION
        # ==================================

        self.setup_encoder(
            self.ENC1_A,
            self.ENC1_B,
            1
        )

        self.setup_encoder(
            self.ENC2_A,
            self.ENC2_B,
            2
        )

        # ==================================
        # ROS 2 SUBSCRIBER
        # ==================================

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # ==================================
        # ROS 2 ENCODER PUBLISHER
        # ==================================

        self.encoder_pub = self.create_publisher(
            Int32MultiArray,
            '/encoder_ticks',
            10
        )

        # Publish encoder counts at 20 Hz
        self.encoder_timer = self.create_timer(
            0.05,
            self.publish_encoders
        )

        # ==================================
        # WATCHDOG
        # ==================================

        self.last_cmd_time = self.get_clock().now()

        self.watchdog = self.create_timer(
            0.1,
            self.check_watchdog
        )

        self.get_logger().info(
            'ROS 2 Two-Track Skid-Steer Controller Started'
        )

        self.get_logger().info(
            'Encoder 1: GPIO17, GPIO27'
        )

        self.get_logger().info(
            'Encoder 2: GPIO16, GPIO20'
        )

    # ======================================
    # ENCODER SETUP
    # ======================================

    def setup_encoder(self, pin_a, pin_b, motor):

        lgpio.gpio_claim_input(
            self.chip, pin_a, lgpio.SET_PULL_UP
        )

        lgpio.gpio_claim_input(
            self.chip, pin_b, lgpio.SET_PULL_UP
        )

        initial_state = (
            (lgpio.gpio_read(self.chip, pin_a) << 1)
            | lgpio.gpio_read(self.chip, pin_b)
        )

        with self.encoder_lock:

            if motor == 1:
                self.encoder1_state = initial_state
            else:
                self.encoder2_state = initial_state

        # Separate callback functions for each motor
        def callback_a(chip, gpio, level, timestamp):
            self.encoder_callback(
                pin_a, pin_b, motor
            )

        def callback_b(chip, gpio, level, timestamp):
            self.encoder_callback(
                pin_a, pin_b, motor
            )

        cb_a = lgpio.callback(
            self.chip,
            pin_a,
            lgpio.BOTH_EDGES,
            callback_a
        )

        cb_b = lgpio.callback(
            self.chip,
            pin_b,
            lgpio.BOTH_EDGES,
            callback_b
        )

        self.encoder_callbacks.extend([cb_a, cb_b])

    # ======================================
    # QUADRATURE ENCODER CALLBACK
    # ======================================

    def encoder_callback(self, pin_a, pin_b, motor):

        state = (
            (lgpio.gpio_read(self.chip, pin_a) << 1)
            | lgpio.gpio_read(self.chip, pin_b)
        )

        with self.encoder_lock:

            if motor == 1:

                old_state = self.encoder1_state

                index = (old_state << 2) | state

                self.encoder1_count += self.quad_table[index]

                self.encoder1_state = state

            else:

                old_state = self.encoder2_state

                index = (old_state << 2) | state

                self.encoder2_count += self.quad_table[index]

                self.encoder2_state = state

    # ======================================
    # MOTOR CONTROL
    # ======================================

    def set_motor(self, pwm_pin, in1, in2, speed):

        speed = max(-100.0, min(100.0, speed))

        # Stop before changing direction
        if speed == 0:

            lgpio.tx_pwm(
                self.chip,
                pwm_pin,
                self.PWM_FREQUENCY,
                0
            )

            lgpio.gpio_write(self.chip, in1, 0)
            lgpio.gpio_write(self.chip, in2, 0)

            return

        # Forward (reversed direction)
        if speed > 0:
            lgpio.gpio_write(self.chip, in1, 0)
            lgpio.gpio_write(self.chip, in2, 1)

            # Reverse (reversed direction)
        else:
            lgpio.gpio_write(self.chip, in1, 1)
            lgpio.gpio_write(self.chip, in2, 0)

        duty = abs(speed)

        lgpio.tx_pwm(
            self.chip,
            pwm_pin,
            self.PWM_FREQUENCY,
            duty
        )

    # ======================================
    # ROS 2 CMD_VEL CALLBACK
    # ======================================

    def cmd_vel_callback(self, msg):

        self.last_cmd_time = self.get_clock().now()

        linear = msg.linear.x
        angular = msg.angular.z

        # Differential/skid-steer track velocity equations

        left_velocity = (
            linear - angular * self.TRACK_WIDTH / 2.0
        )

        right_velocity = (
            linear + angular * self.TRACK_WIDTH / 2.0
        )

        # Convert track linear velocity to drive-sprocket angular velocity

        left_speed = left_velocity / self.DRIVE_SPROCKET_RADIUS

        right_speed = right_velocity / self.DRIVE_SPROCKET_RADIUS

        # Convert to PWM

        left_pwm = (
            left_speed / self.MAX_SPROCKET_ANGULAR_SPEED
        ) * self.MAX_PWM

        right_pwm = (
            right_speed / self.MAX_SPROCKET_ANGULAR_SPEED
        ) * self.MAX_PWM

        # Preserve the left/right speed ratio
        max_pwm = max(
            abs(left_pwm),
            abs(right_pwm)
        )

        if max_pwm > self.MAX_PWM:

            scale = self.MAX_PWM / max_pwm

            left_pwm *= scale
            right_pwm *= scale

        # Left track motor

        self.set_motor(
            self.ENA,
            self.IN1,
            self.IN2,
            left_pwm
        )

        # Right track motor

        self.set_motor(
            self.ENB,
            self.IN3,
            self.IN4,
            right_pwm
        )

    # ======================================
    # PUBLISH ENCODER COUNTS
    # ======================================

    def publish_encoders(self):

        msg = Int32MultiArray()

        with self.encoder_lock:

            msg.data = [
                self.encoder1_count,
                self.encoder2_count
            ]

        self.encoder_pub.publish(msg)

    # ======================================
    # MOTOR SAFETY WATCHDOG
    # ======================================

    def check_watchdog(self):

        elapsed = (
            self.get_clock().now()
            - self.last_cmd_time
        ).nanoseconds / 1e9

        if elapsed > self.COMMAND_TIMEOUT:

            self.set_motor(
                self.ENA,
                self.IN1,
                self.IN2,
                0
            )

            self.set_motor(
                self.ENB,
                self.IN3,
                self.IN4,
                0
            )

    # ======================================
    # CLEANUP
    # ======================================

    def destroy_node(self):

        try:

            self.set_motor(
                self.ENA,
                self.IN1,
                self.IN2,
                0
            )

            self.set_motor(
                self.ENB,
                self.IN3,
                self.IN4,
                0
            )

            for callback in self.encoder_callbacks:
                callback.cancel()

            lgpio.gpiochip_close(self.chip)

        finally:

            super().destroy_node()


# ==========================================
# MAIN
# ==========================================

def main(args=None):

    rclpy.init(args=args)

    node = MotorController()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
