#!/usr/bin/env python3
"""Waypoint-following go-to-goal controller for TurtleBot in Gazebo simulation."""

import math
import json

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import TwistStamped


class GoToGoal(Node):

    def __init__(self):

        super().__init__('go_to_goal')

        # =====================================================
        # GOAL
        # =====================================================

        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)

        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value

        # =====================================================
        # WAYPOINT LOGIC
        # =====================================================
        self.waypoints_list = []
        self.wp_index = 1
        self.cam_x0 = 0.0
        self.cam_y0 = 0.0
        self.waypoints_loaded = False  # Added flag to prevent premature triggering

        # Subscribe to final_waypoints
        self.wp_sub = self.create_subscription(
            String,
            'final_waypoints',
            self.waypoints_callback,
            10
        )

        # 5-second timer to loop through the waypoints
        self.waypoint_timer = self.create_timer(5.0, self.timer_5s_callback)

        # =====================================================
        # CONTROLLER PARAMETERS
        # =====================================================

        self.K_LINEAR = 1.0
        self.K_ANGULAR = 0.5

        self.MAX_LINEAR = 0.5
        self.MAX_ANGULAR = 0.5
        self.GOAL_TOLERANCE = 0.1
        # Don't move forward when robot is pointing
        # too far away from the goal
        self.MAX_HEADING_ERROR = math.radians(45.0)

        # =====================================================
        # ROBOT STATE
        # =====================================================
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False
        self.goal_reached = False

        # =====================================================
        # ROS
        # =====================================================
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/cmd_vel',
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )
        self.get_logger().info('========================================')
        self.get_logger().info('        GO-TO-GOAL CONTROLLER (GAZEBO)')
        self.get_logger().info('========================================')
        self.get_logger().info('Waiting for /odom and /final_waypoints...')

    # =========================================================
    # WAYPOINTS CALLBACK
    # =========================================================
    def waypoints_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if len(data) >= 2:
                self.cam_x0 = data[0]['x']
                self.cam_y0 = data[0]['y']

                self.waypoints_list = data
                self.wp_index = 1
                self.waypoints_loaded = True  # Waypoints are now active

                self.get_logger().info(f"Received {len(data)} waypoints. Starting sequence.")
        except Exception as e:
            self.get_logger().error(f"Parse error: {e}")

    # =========================================================
    # 5-SECOND TIMER LOOP
    # =========================================================
    def timer_5s_callback(self):
        if self.waypoints_list and self.wp_index < len(self.waypoints_list):

            target_wp = self.waypoints_list[self.wp_index]

            calc_x = target_wp['x'] - self.cam_x0
            calc_y = target_wp['y'] - self.cam_y0

            self.goal_x = calc_x
            self.goal_y = calc_y

            new_param_x = rclpy.parameter.Parameter('goal_x', rclpy.Parameter.Type.DOUBLE, self.goal_x)
            new_param_y = rclpy.parameter.Parameter('goal_y', rclpy.Parameter.Type.DOUBLE, self.goal_y)
            self.set_parameters([new_param_x, new_param_y])

            self.goal_reached = False

            self.get_logger().info(f"--- 5 SECONDS PASSED: NEW WAYPOINT LOADED ---")
            self.get_logger().info(f"Goal updated to: X={self.goal_x:.2f}, Y={self.goal_y:.2f}")

            self.wp_index += 1

    # =========================================================
    # ODOM CALLBACK
    # =========================================================
    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    # =========================================================
    # NORMALIZE ANGLE
    # =========================================================
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    # =========================================================
    # PUBLISH CMD_VEL
    # =========================================================
    def publish_cmd(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = 0.0
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    # =========================================================
    # STOP
    # =========================================================
    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    # =========================================================
    # CONTROL LOOP
    # =========================================================
    def control_loop(self):
        # Do not run control loop until both odom and waypoints are active
        if not self.odom_received or not self.waypoints_loaded:
            return

        if self.goal_reached:
            self.stop_robot()
            return

        # =====================================================
        # POSITION ERROR
        # =====================================================
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        distance = math.sqrt(dx * dx + dy * dy)

        # =====================================================
        # CHECK GOAL (WITH DEBUG INPUT PRINTS)
        # =====================================================
        if distance <= self.GOAL_TOLERANCE:
            self.get_logger().info(
                f"[DEBUG GOAL CHECK] TRIGGERED! "
                f"Distance: {distance:.3f} <= Tolerance: {self.GOAL_TOLERANCE} | "
                f"Goal(X={self.goal_x:.3f}, Y={self.goal_y:.3f}) | "
                f"Robot(X={self.x:.3f}, Y={self.y:.3f})"
            )
            self.goal_reached = True
            self.stop_robot()
            self.get_logger().info('========================================')
            self.get_logger().info('           GOAL REACHED')
            self.get_logger().info(f'Position: X={self.x:.3f} Y={self.y:.3f}')
            self.get_logger().info('Waiting for next 5-second timer cycle...')
            self.get_logger().info('========================================')
            return

        # ====================================================
        # DESIRED HEADING
        # =====================================================
        target_yaw = math.atan2(dy, dx)

        # =====================================================
        # HEADING ERROR
        # =====================================================
        heading_error = self.normalize_angle(target_yaw - self.yaw)

        # =====================================================
        # ANGULAR CONTROL
        # =====================================================
        angular_velocity = self.K_ANGULAR * heading_error
        angular_velocity = max(-self.MAX_ANGULAR, min(self.MAX_ANGULAR, angular_velocity))

        # =====================================================
        # LINEAR CONTROL
        # =====================================================
        if abs(heading_error) > self.MAX_HEADING_ERROR:
            linear_velocity = 0.0
        else:
            linear_velocity = self.K_LINEAR * distance
            linear_velocity = max(0.0, min(self.MAX_LINEAR, linear_velocity))

        # =====================================================
        # PUBLISH
        # =====================================================
        self.publish_cmd(linear_velocity, angular_velocity)

        # =====================================================
        # STATUS
        # =====================================================
        self.get_logger().info(
            f'GOAL X={self.goal_x:.2f} Y={self.goal_y:.2f} | '
            f'POSE X={self.x:.2f} Y={self.y:.2f} YAW={math.degrees(self.yaw):.1f}° | '
            f'D={distance:.2f} ERR={math.degrees(heading_error):.1f}° | '
            f'CMD V={linear_velocity:.2f} W={angular_velocity:.2f}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = GoToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
