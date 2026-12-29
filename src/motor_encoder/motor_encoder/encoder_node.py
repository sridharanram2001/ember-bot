#!/usr/bin/env python3
 
import threading
 
import rclpy
from rclpy.node import Node
 
from std_msgs.msg import Int32MultiArray
 
import lgpio
 
 
class EncoderNode(Node):
 
    # ---------------- ENCODER GPIO PINS ----------------
 
    LEFT_ENCODER_A = 17
    LEFT_ENCODER_B = 27
 
    RIGHT_ENCODER_A = 20
    RIGHT_ENCODER_B = 16
 
    # Quadrature transition lookup table
 
    QUAD_TABLE = [
        0, -1, 1, 0,
        1, 0, 0, -1,
        -1, 0, 0, 1,
        0, 1, -1, 0
    ]
 
    def __init__(self):
 
        super().__init__('encoder_node')
 
        self.get_logger().info("Starting encoder node...")
 
        # ---------------- GPIO INITIALIZATION ----------------
 
        self.chip = lgpio.gpiochip_open(0)
 
        # Encoder counters and lock BEFORE callbacks
 
        self.encoder1_count = 0
        self.encoder2_count = 0
 
        self.encoder1_invalid = 0
        self.encoder2_invalid = 0
 
        self.encoder_lock = threading.Lock()
 
        self.setup_encoder()
 
        # ---------------- ROS 2 INTERFACES ----------------
 
        self.encoder_publisher = self.create_publisher(
            Int32MultiArray,
            '/encoder_ticks',
            10
        )
 
        # ---------------- TIMERS ----------------
 
        self.encoder_timer = self.create_timer(
            0.05,
            self.publish_encoder_ticks
        )
 
        self.get_logger().info(
            "Encoder node initialized successfully."
        )
 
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
 
        # Claim for ALERTS so that callbacks receive edges
 
        for pin in encoder_pins:
 
            lgpio.gpio_claim_alert(
                self.chip,
                pin,
                lgpio.BOTH_EDGES,
                lgpio.SET_PULL_UP
            )
 
            self.get_logger().info(
                f"GPIO {pin} configured for ALERTS"
            )
 
        # Read initial GPIO values
 
        left_a = lgpio.gpio_read(self.chip, self.LEFT_ENCODER_A)
        left_b = lgpio.gpio_read(self.chip, self.LEFT_ENCODER_B)
 
        right_a = lgpio.gpio_read(self.chip, self.RIGHT_ENCODER_A)
        right_b = lgpio.gpio_read(self.chip, self.RIGHT_ENCODER_B)
 
        # Initialize quadrature states
 
        self.encoder1_state = (left_a << 1) | left_b
        self.encoder2_state = (right_a << 1) | right_b
 
        self.get_logger().info(
            f"Initial LEFT state: {self.encoder1_state:02b}"
        )
 
        self.get_logger().info(
            f"Initial RIGHT state: {self.encoder2_state:02b}"
        )
 
        # Register callbacks
 
        self.encoder_callbacks = []
 
        for pin in [self.LEFT_ENCODER_A, self.LEFT_ENCODER_B]:
 
            self.encoder_callbacks.append(
                lgpio.callback(
                    self.chip,
                    pin,
                    lgpio.BOTH_EDGES,
                    self.left_encoder_callback
                )
            )
 
        for pin in [self.RIGHT_ENCODER_A, self.RIGHT_ENCODER_B]:
 
            self.encoder_callbacks.append(
                lgpio.callback(
                    self.chip,
                    pin,
                    lgpio.BOTH_EDGES,
                    self.right_encoder_callback
                )
            )
 
        self.get_logger().info(
            "Quadrature encoder callbacks registered."
        )
 
    # =====================================================
    # LEFT ENCODER CALLBACK
    # =====================================================
 
    def left_encoder_callback(self, chip, gpio, level, tick):
 
        if level not in (0, 1):
            return
 
        with self.encoder_lock:
 
            old_state = self.encoder1_state
 
            if gpio == self.LEFT_ENCODER_A:
                new_state = (level << 1) | (old_state & 0b01)
            else:
                new_state = (old_state & 0b10) | level
 
            if new_state == old_state:
                # Same level reported twice: an edge was missed
                self.encoder1_invalid += 1
                return
 
            self.encoder1_count += self.QUAD_TABLE[
                (old_state << 2) | new_state
            ]
 
            self.encoder1_state = new_state
 
    # =====================================================
    # RIGHT ENCODER CALLBACK
    # =====================================================
 
    def right_encoder_callback(self, chip, gpio, level, tick):
 
        if level not in (0, 1):
            return
 
        with self.encoder_lock:
 
            old_state = self.encoder2_state
 
            if gpio == self.RIGHT_ENCODER_A:
                new_state = (level << 1) | (old_state & 0b01)
            else:
                new_state = (old_state & 0b10) | level
 
            if new_state == old_state:
                # Same level reported twice: an edge was missed
                self.encoder2_invalid += 1
                return
 
            self.encoder2_count += self.QUAD_TABLE[
                (old_state << 2) | new_state
            ]
 
            self.encoder2_state = new_state
 
    # =====================================================
    # PUBLISH ENCODER TICKS
    # =====================================================
 
    def publish_encoder_ticks(self):
 
        with self.encoder_lock:
 
            left_ticks = self.encoder1_count
            right_ticks = self.encoder2_count
 
            left_invalid = self.encoder1_invalid
            right_invalid = self.encoder2_invalid
 
        msg = Int32MultiArray()
        msg.data = [left_ticks, right_ticks]
 
        self.encoder_publisher.publish(msg)
 
    
 
    # =====================================================
    # CLEANUP
    # =====================================================
 
    def cleanup(self):
 
        self.get_logger().info(
            "Cleaning up encoder GPIO."
        )
 
        for callback in self.encoder_callbacks:
            callback.cancel()
 
        lgpio.gpiochip_close(self.chip)
 
 
# =========================================================
# MAIN
# =========================================================
 
def main(args=None):
 
    rclpy.init(args=args)
 
    encoder_node = EncoderNode()
 
    try:
 
        rclpy.spin(encoder_node)
 
    except KeyboardInterrupt:
        pass
 
    finally:
 
        encoder_node.cleanup()
        encoder_node.destroy_node()
 
        if rclpy.ok():
            rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 