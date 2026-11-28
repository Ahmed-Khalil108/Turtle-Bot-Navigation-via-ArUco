#!/usr/bin/env python3
"""Optional UDP hardware bridge translating /cmd_vel TwistStamped commands for an ESP32 robot."""

import socket
import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from tf2_ros import TransformBroadcaster


class ESP32Robot(Node):

    def __init__(self):

        super().__init__('esp32_robot')

        # =====================================================
        # UDP SETTINGS
        # =====================================================

        self.ESP32_IP = "192.168.4.1"
        self.ESP32_PORT = 5005
        self.LOCAL_PORT = 5005

        # =====================================================
        # ROBOT PARAMETERS
        # =====================================================

        self.WHEEL_RADIUS = 0.05
        self.WHEEL_BASE = 0.30

        # =====================================================
        # PWM LIMITS
        # =====================================================

        self.MIN_PWM = 150.0
        self.MAX_PWM = 200.0

        # Wheel velocity corresponding to PWM = 250
        # Adjust this experimentally
        self.MAX_WHEEL_VELOCITY = 0.50

        # =====================================================
        # IMU
        # =====================================================

        # ESP32 sends roll/pitch/yaw in degrees
        self.IMU_IN_DEGREES = True

        # =====================================================
        # UDP SOCKET
        # =====================================================

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.sock.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        try:

            self.sock.bind(
                ("0.0.0.0", self.LOCAL_PORT)
            )

        except Exception as e:

            self.get_logger().error(
                f"Cannot bind UDP port "
                f"{self.LOCAL_PORT}: {e}"
            )

            raise

        self.sock.setblocking(False)

        # =====================================================
        # COMMAND PWM
        # =====================================================

        self.left_cmd_pwm = 0.0
        self.right_cmd_pwm = 0.0

        # =====================================================
        # FEEDBACK
        # =====================================================

        self.left_pwm = 0.0
        self.right_pwm = 0.0

        self.left_speed = 0.0
        self.right_speed = 0.0

        self.roll = 0.0
        self.pitch = 0.0
        self.imu_yaw = 0.0

        # =====================================================
        # ODOMETRY
        # =====================================================

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_time = (
            self.get_clock().now()
        )

        # =====================================================
        # COMMUNICATION STATUS
        # =====================================================

        self.tx_count = 0
        self.rx_count = 0

        self.feedback_received = False

        self.last_feedback_time = (
            time.monotonic()
        )

        # =====================================================
        # ROS PUBLISHERS
        # =====================================================

        self.odom_pub = self.create_publisher(
            Odometry,
            "/odom",
            10
        )

        self.imu_pub = self.create_publisher(
            Imu,
            "/imu/data",
            10
        )

        # =====================================================
        # ROS SUBSCRIBER
        # =====================================================

        self.cmd_sub = self.create_subscription(
            TwistStamped,
            "/cmd_vel",
            self.cmd_vel_callback,
            10
        )

        # =====================================================
        # TF
        # =====================================================

        self.tf_broadcaster = (
            TransformBroadcaster(self)
        )

        # =====================================================
        # MAIN TIMER
        # =====================================================

        self.timer = self.create_timer(
            0.05,
            self.update
        )

        # =====================================================
        # STATUS TIMER
        # =====================================================

        self.status_timer = self.create_timer(
            1.0,
            self.print_status
        )

        # =====================================================
        # STARTUP
        # =====================================================

        self.get_logger().info(
            "=========================================="
        )

        self.get_logger().info(
            "      ESP32 ROS2 JAZZY ROBOT"
        )

        self.get_logger().info(
            "=========================================="
        )

        self.get_logger().info(
            f"ESP32 IP       : {self.ESP32_IP}"
        )

        self.get_logger().info(
            f"ESP32 PORT     : {self.ESP32_PORT}"
        )

        self.get_logger().info(
            f"LOCAL UDP PORT : {self.LOCAL_PORT}"
        )

        self.get_logger().info(
            f"PWM RANGE      : "
            f"{self.MIN_PWM:.0f} - "
            f"{self.MAX_PWM:.0f}"
        )

        self.get_logger().info(
            f"WHEEL RADIUS   : "
            f"{self.WHEEL_RADIUS:.3f} m"
        )

        self.get_logger().info(
            f"WHEEL BASE     : "
            f"{self.WHEEL_BASE:.3f} m"
        )

        self.get_logger().info(
            "TX: PWM_LEFT,PWM_RIGHT"
        )

        self.get_logger().info(
            "RX: PWM_L,PWM_R,SPEED_L,"
            "SPEED_R,ROLL,PITCH,YAW"
        )

        self.get_logger().info(
            "=========================================="
        )

        # Stop motors
        self.send_motor_pwm(
            0,
            0
        )

    # =========================================================
    # VELOCITY -> PWM
    # =========================================================

    def velocity_to_pwm(self, velocity):

        # Robot stopped
        if abs(velocity) < 0.001:

            return 0.0

        # Direction
        if velocity > 0.0:
            sign = 1.0
        else:
            sign = -1.0

        magnitude = abs(velocity)

        # Limit velocity
        magnitude = min(
            magnitude,
            self.MAX_WHEEL_VELOCITY
        )

        # Map velocity:
        #
        # 0 -> MIN_PWM
        # MAX_VELOCITY -> MAX_PWM

        pwm = (
            self.MIN_PWM
            +
            (
                magnitude /
                self.MAX_WHEEL_VELOCITY
            )
            *
            (
                self.MAX_PWM -
                self.MIN_PWM
            )
        )

        return sign * pwm

    # =========================================================
    # CMD_VEL CALLBACK
    # =========================================================

    def cmd_vel_callback(self, msg):

        # TurtleBot3 Jazzy:
        # geometry_msgs/msg/TwistStamped

        v = msg.twist.linear.x
        w = msg.twist.angular.z

        # =====================================================
        # DIFFERENTIAL DRIVE
        # =====================================================

        left_velocity = (
            v -
            (
                w *
                self.WHEEL_BASE /
                2.0
            )
        )

        right_velocity = (
            v +
            (
                w *
                self.WHEEL_BASE /
                2.0
            )
        )

        # =====================================================
        # VELOCITY -> PWM
        # =====================================================

        self.left_cmd_pwm = (
            self.velocity_to_pwm(
                left_velocity
            )
        )

        self.right_cmd_pwm = (
            self.velocity_to_pwm(
                right_velocity
            )
        )

    # =========================================================
    # SEND PWM
    # =========================================================

    def send_motor_pwm(
        self,
        left_pwm,
        right_pwm
    ):

        left_pwm = int(
            round(left_pwm)
        )

        right_pwm = int(
            round(right_pwm)
        )

        # Safety limit

        left_pwm = max(
            -250,
            min(250, left_pwm)
        )

        right_pwm = max(
            -250,
            min(250, right_pwm)
        )

        # =====================================================
        # UDP MESSAGE
        # =====================================================

        message = (
            f"{left_pwm},"
            f"{right_pwm}"
        )

        try:

            self.sock.sendto(
                message.encode(),
                (
                    self.ESP32_IP,
                    self.ESP32_PORT
                )
            )

            self.tx_count += 1

        except Exception as e:

            self.get_logger().error(
                f"UDP TX ERROR: {e}"
            )

    # =========================================================
    # RECEIVE ESP32 FEEDBACK
    # =========================================================

    def read_feedback(self):

        while True:

            try:

                data, address = (
                    self.sock.recvfrom(2048)
                )

            except BlockingIOError:

                break

            except Exception as e:

                self.get_logger().error(
                    f"UDP RX ERROR: {e}"
                )

                break

            # =================================================
            # RAW FEEDBACK
            # =================================================

            feedback = data.decode(
                "utf-8",
                errors="ignore"
            ).strip()

            self.rx_count += 1

            self.last_feedback_time = (
                time.monotonic()
            )

            # =================================================
            # PARSE
            # =================================================

            values = feedback.split(",")

            if len(values) != 7:

                self.get_logger().warning(
                    f"Invalid feedback: "
                    f"{len(values)} values"
                )

                continue

            try:

                # =================================================
                # PWM
                # =================================================

                self.left_pwm = float(
                    values[0]
                )

                self.right_pwm = float(
                    values[1]
                )

                # =================================================
                # MOTOR SPEED
                # =================================================

                self.left_speed = float(
                    values[2]
                )

                self.right_speed = float(
                    values[3]
                )

                # =================================================
                # IMU
                # =================================================

                roll = float(
                    values[4]
                )

                pitch = float(
                    values[5]
                )

                yaw = float(
                    values[6]
                )

                # =================================================
                # DEG -> RAD
                # =================================================

                if self.IMU_IN_DEGREES:

                    self.roll = math.radians(
                        roll
                    )

                    self.pitch = math.radians(
                        pitch
                    )

                    self.imu_yaw = math.radians(
                        yaw
                    )

                else:

                    self.roll = roll
                    self.pitch = pitch
                    self.imu_yaw = yaw

                self.feedback_received = True

            except ValueError:

                self.get_logger().warning(
                    f"Invalid numerical feedback: "
                    f"{feedback}"
                )

    # =========================================================
    # ODOMETRY
    # =========================================================

    def update_odometry(self):

        if not self.feedback_received:

            return

        now = self.get_clock().now()

        dt = (
            now - self.last_time
        ).nanoseconds / 1e9

        self.last_time = now

        if dt <= 0.0:

            return

        # =====================================================
        # RPM -> m/s
        # =====================================================

        left_velocity = (
            self.left_speed *
            2.0 *
            math.pi *
            self.WHEEL_RADIUS /
            60.0
        )

        right_velocity = (
            self.right_speed *
            2.0 *
            math.pi *
            self.WHEEL_RADIUS /
            60.0
        )

        # =====================================================
        # ROBOT VELOCITY
        # =====================================================

        linear_velocity = (
            left_velocity +
            right_velocity
        ) / 2.0

        angular_velocity = (
            right_velocity -
            left_velocity
        ) / self.WHEEL_BASE

        # =====================================================
        # IMU YAW
        # =====================================================

        self.yaw = self.imu_yaw

        # =====================================================
        # POSITION
        # =====================================================

        self.x += (
            linear_velocity *
            math.cos(self.yaw) *
            dt
        )

        self.y += (
            linear_velocity *
            math.sin(self.yaw) *
            dt
        )

        # =====================================================
        # PUBLISH
        # =====================================================

        self.publish_odom(
            linear_velocity,
            angular_velocity
        )

    # =========================================================
    # PUBLISH ODOM
    # =========================================================

    def publish_odom(
        self,
        linear_velocity,
        angular_velocity
    ):

        now = self.get_clock().now()

        qz = math.sin(
            self.yaw / 2.0
        )

        qw = math.cos(
            self.yaw / 2.0
        )

        odom = Odometry()

        odom.header.stamp = (
            now.to_msg()
        )

        odom.header.frame_id = "odom"

        odom.child_frame_id = "base_link"

        # Position

        odom.pose.pose.position.x = (
            self.x
        )

        odom.pose.pose.position.y = (
            self.y
        )

        odom.pose.pose.position.z = 0.0

        # Orientation

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0

        odom.pose.pose.orientation.z = (
            qz
        )

        odom.pose.pose.orientation.w = (
            qw
        )

        # Velocity

        odom.twist.twist.linear.x = (
            linear_velocity
        )

        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0

        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0

        odom.twist.twist.angular.z = (
            angular_velocity
        )

        self.odom_pub.publish(
            odom
        )

        # =====================================================
        # TF
        # =====================================================

        tf = TransformStamped()

        tf.header.stamp = (
            now.to_msg()
        )

        tf.header.frame_id = "odom"

        tf.child_frame_id = "base_link"

        tf.transform.translation.x = (
            self.x
        )

        tf.transform.translation.y = (
            self.y
        )

        tf.transform.translation.z = 0.0

        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0

        tf.transform.rotation.z = (
            qz
        )

        tf.transform.rotation.w = (
            qw
        )

        self.tf_broadcaster.sendTransform(
            tf
        )

    # =========================================================
    # PUBLISH IMU
    # =========================================================

    def publish_imu(self):

        imu = Imu()

        imu.header.stamp = (
            self.get_clock().now().to_msg()
        )

        imu.header.frame_id = "imu_link"

        roll = self.roll
        pitch = self.pitch
        yaw = self.imu_yaw

        # =====================================================
        # EULER -> QUATERNION
        # =====================================================

        cr = math.cos(
            roll / 2.0
        )

        sr = math.sin(
            roll / 2.0
        )

        cp = math.cos(
            pitch / 2.0
        )

        sp = math.sin(
            pitch / 2.0
        )

        cy = math.cos(
            yaw / 2.0
        )

        sy = math.sin(
            yaw / 2.0
        )

        imu.orientation.w = (
            cr * cp * cy +
            sr * sp * sy
        )

        imu.orientation.x = (
            sr * cp * cy -
            cr * sp * sy
        )

        imu.orientation.y = (
            cr * sp * cy +
            sr * cp * sy
        )

        imu.orientation.z = (
            cr * cp * sy -
            sr * sp * cy
        )

        self.imu_pub.publish(
            imu
        )

    # =========================================================
    # TABLE STATUS
    # =========================================================

    def print_status(self):

        feedback_age = (
            time.monotonic()
            -
            self.last_feedback_time
        )

        # Clear visual table

        self.get_logger().info(
            ""
        )

        self.get_logger().info(
            "+------------------------------------------------------+"
        )

        self.get_logger().info(
            "|              ESP32 ROBOT STATUS                     |"
        )

        self.get_logger().info(
            "+----------------+------------+------------+"
        )

        self.get_logger().info(
            "|                | LEFT       | RIGHT      |"
        )

        self.get_logger().info(
            "+----------------+------------+------------+"
        )

        self.get_logger().info(
            f"| CMD PWM        | "
            f"{self.left_cmd_pwm:10.0f} | "
            f"{self.right_cmd_pwm:10.0f} |"
        )

        self.get_logger().info(
            f"| FB PWM         | "
            f"{self.left_pwm:10.0f} | "
            f"{self.right_pwm:10.0f} |"
        )

        self.get_logger().info(
            f"| SPEED RPM      | "
            f"{self.left_speed:10.2f} | "
            f"{self.right_speed:10.2f} |"
        )

        self.get_logger().info(
            "+----------------+------------+------------+"
        )

        self.get_logger().info(
            f"| ROLL           | "
            f"{math.degrees(self.roll):10.2f} |"
        )

        self.get_logger().info(
            f"| PITCH          | "
            f"{math.degrees(self.pitch):10.2f} |"
        )

        self.get_logger().info(
            f"| YAW            | "
            f"{math.degrees(self.imu_yaw):10.2f} |"
        )

        self.get_logger().info(
            "+----------------+------------+------------+"
        )

        self.get_logger().info(
            f"| ODOM X         | "
            f"{self.x:10.3f} |"
        )

        self.get_logger().info(
            f"| ODOM Y         | "
            f"{self.y:10.3f} |"
        )

        self.get_logger().info(
            f"| ODOM YAW       | "
            f"{math.degrees(self.yaw):10.2f} |"
        )

        self.get_logger().info(
            "+----------------+------------+------------+"
        )

        self.get_logger().info(
            f"| TX PACKETS     | "
            f"{self.tx_count:10d} |"
        )

        self.get_logger().info(
            f"| RX PACKETS     | "
            f"{self.rx_count:10d} |"
        )

        self.get_logger().info(
            f"| FEEDBACK AGE   | "
            f"{feedback_age:10.2f} s |"
        )

        self.get_logger().info(
            "+------------------------------------------------------+"
        )

    # =========================================================
    # MAIN UPDATE
    # =========================================================

    def update(self):

        # Send PWM command

        self.send_motor_pwm(
            self.left_cmd_pwm,
            self.right_cmd_pwm
        )

        # Receive feedback

        self.read_feedback()

        # Update odometry

        self.update_odometry()

        # Publish IMU

        self.publish_imu()

    # =========================================================
    # SHUTDOWN
    # =========================================================

    def destroy_node(self):

        self.get_logger().info(
            "Stopping motors..."
        )

        self.send_motor_pwm(
            0,
            0
        )

        time.sleep(0.1)

        self.sock.close()

        super().destroy_node()


# =============================================================
# MAIN
# =============================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    node = ESP32Robot()

    try:

        rclpy.spin(
            node
        )

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":

    main()
