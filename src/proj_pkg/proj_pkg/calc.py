#!/usr/bin/env python3
"""Aggregate ArUco marker detections and publish averaged start, goal, and obstacle positions.

Requires an external camera/ArUco detection node publishing JSON marker payloads on `/aruco/detections`.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray
import json

class ArucoAverager(Node):
    def __init__(self, target_samples=5):
        super().__init__('aruco_averager')
        self.subscription = self.create_subscription(
            String,
            '/aruco/detections',
            self.listener_callback,
            10
        )

        self.target_samples = target_samples
        # IDs mapping: 0: Start (will accept ID 5), 1: End, 2: Obs1, 3: Obs2, 4: Obs3
        self.target_ids = [0, 1, 2, 3, 4]

        # Initialize state tracking dictionaries
        self.counts = {marker_id: 0 for marker_id in self.target_ids}
        self.sums = {marker_id: {'x': 0.0, 'y': 0.0} for marker_id in self.target_ids}
        self.averages = {}

    def listener_callback(self, msg):
        # Stop processing if all samples are collected
        if self.is_finished():
            return

        try:
            # Parse the JSON string payload
            data = json.loads(msg.data)

            # Ensure the payload has the required 'markers' key
            if not isinstance(data, dict) or 'markers' not in data:
                return

            # Iterate through all detected markers in the current frame
            for marker in data['markers']:
                if 'id' not in marker:
                    continue

                marker_id = marker['id']

                # Map the new start ID (5) to the internal start ID (0)
                if marker_id == 5:
                    marker_id = 0

                # Process only targeted IDs that haven't reached the sample limit
                if marker_id in self.target_ids and self.counts[marker_id] < self.target_samples:
                    x = float(marker.get('x', 0.0))
                    y = float(marker.get('y', 0.0))

                    self.sums[marker_id]['x'] += x
                    self.sums[marker_id]['y'] += y
                    self.counts[marker_id] += 1

                    self.get_logger().info(
                        f"Sample {self.counts[marker_id]}/{self.target_samples} collected for Internal ID {marker_id}"
                    )

        except json.JSONDecodeError as e:
            self.get_logger().error(f"Failed to parse incoming JSON data: {e}")

    def is_finished(self):
        # Returns True only when all targeted IDs have reached the required sample count
        return all(count >= self.target_samples for count in self.counts.values())

    def compute_averages(self):
        # Divide the accumulating sums by the target sample size
        for marker_id in self.target_ids:
            self.averages[marker_id] = {
                'x': self.sums[marker_id]['x'] / self.target_samples,
                'y': self.sums[marker_id]['y'] / self.target_samples
            }

def get_averaged_coordinates():
    """
    Initializes a ROS 2 node, blocks until target_samples (5) are collected for all IDs,
    computes the averages, and returns them directly.
    """
    # Initialize the ROS 2 context if it is not already running
    context_initialized = False
    if not rclpy.ok():
        rclpy.init()
        context_initialized = True

    node = ArucoAverager(target_samples=5)

    # Block and spin the node to process callbacks until data collection completes
    while rclpy.ok() and not node.is_finished():
        rclpy.spin_once(node)

    # Process the accumulated data
    node.compute_averages()

    # Extract the final variables
    start_x = node.averages[0]['x']
    start_y = node.averages[0]['y']

    end_x = node.averages[1]['x']
    end_y = node.averages[1]['y']

    obs1_x = node.averages[2]['x']
    obs1_y = node.averages[2]['y']

    obs2_x = node.averages[3]['x']
    obs2_y = node.averages[3]['y']

    obs3_x = node.averages[4]['x']
    obs3_y = node.averages[4]['y']

    # Cleanup
    node.destroy_node()

    # Only shut down rclpy if this function initialized it
    if context_initialized:
        rclpy.shutdown()

    return start_x, start_y, end_x, end_y, obs1_x, obs1_y, obs2_x, obs2_y, obs3_x, obs3_y

class PositionsPublisher(Node):
    def __init__(self, coordinates):
        super().__init__('positions_publisher')
        # Using Float64MultiArray to publish the 10 coordinates as a list
        self.publisher_ = self.create_publisher(Float64MultiArray, 'positions', 10)
        self.coordinates = coordinates
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        msg = Float64MultiArray()
        # Pack the tuple returned by get_averaged_coordinates into a list for standard transmission
        msg.data = list(self.coordinates)
        self.publisher_.publish(msg)
        self.get_logger().info(f'Published positions array: {msg.data}')

# Example Execution
def main(args=None):
    # Initialize context here so get_averaged_coordinates does not shut it down prematurely
    rclpy.init(args=args)

    # 1. Block and retrieve the 10 values
    results = get_averaged_coordinates()
    print(f"Coordinates returned: {results}")

    # 2. Pass the results to the new publisher node
    pub_node = PositionsPublisher(results)

    # 3. Spin to execute the timer callbacks continuously
    try:
        rclpy.spin(pub_node)
    except KeyboardInterrupt:
        pass
    finally:
        pub_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
