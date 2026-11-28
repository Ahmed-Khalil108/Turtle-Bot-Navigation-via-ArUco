#!/usr/bin/env python3
"""Plan an obstacle-free A* path from averaged ArUco positions and publish waypoints."""

import heapq
import numpy as np
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray
import matplotlib.pyplot as plt
import warnings

warnings.filterwarnings("ignore", category=UserWarning, module="matplotlib")

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def astar_with_steps(grid, start, goal):
    rows, cols = grid.shape
    visited = set()
    g_score = {start: 0}
    f_start = heuristic(start, goal)
    pq = [(f_start, start)]
    parent = {}

    # FIX 1: Standard 8-way movement with a uniform step size of 40
    directions = [
        (0, 40), (0, -40), (40, 0), (-40, 0),       # Up, Down, Right, Left
        (40, 40), (40, -40), (-40, 40), (-40, -40)  # Diagonals
    ]

    reached = False

    while pq:
        current_f, current = heapq.heappop(pq)

        if current in visited:
            continue

        visited.add(current)

        if heuristic(current, goal) <= 80:
            reached = True
            goal = current
            break

        current_g = g_score[current]

        for d in directions:
            nr = current[0] + d[0]
            nc = current[1] + d[1]
            neighbor = (nr, nc)

            if 0 <= nr < rows and 0 <= nc < cols:
                if grid[nr, nc] == 0 and neighbor not in visited:
                    tentative_g = current_g + 40  # Adjusted cost to match step size

                    if tentative_g < g_score.get(neighbor, float('inf')):
                        g_score[neighbor] = tentative_g
                        f_score = tentative_g + heuristic(neighbor, goal)
                        heapq.heappush(pq, (f_score, neighbor))
                        parent[neighbor] = current

    path = []
    if reached:
        node = goal
        while node in parent:
            path.append(node)
            node = parent[node]
        path.append(start)
        path.reverse()

    return path

class AStarPlanner(Node):
    def __init__(self):
        super().__init__('astar_planner')
        self.grid_size = 6000
        self.subscription = self.create_subscription(
            Float64MultiArray, 'positions', self.listener_callback, 10)
        self.publisher = self.create_publisher(String, 'final_waypoints', 10)

        # FIX 2: Flag to ensure we only calculate and block once
        self.path_published = False

    def listener_callback(self, msg):
        # Ignore incoming messages if we already generated the path
        if self.path_published:
            return

        if len(msg.data) < 10:
            self.get_logger().warning("Received coordinate array does not contain 10 elements.")
            return

        coords = msg.data
        grid_offset = self.grid_size // 2

        def to_grid(idx):
            val = int(round(coords[idx] * 1000.0)) + grid_offset
            return max(0, min(self.grid_size - 1, val))

        start = (to_grid(0), to_grid(1))
        goal = (to_grid(2), to_grid(3))

        grid = np.zeros((self.grid_size, self.grid_size))
        obs_indices = [(4, 5), (6, 7), (8, 9)]
        for x_idx, y_idx in obs_indices:
            ox = to_grid(x_idx)
            oy = to_grid(y_idx)
            half_step = 80
            r_min = max(0, ox - half_step)
            r_max = min(self.grid_size, ox + half_step)
            c_min = max(0, oy - half_step)
            c_max = min(self.grid_size, oy + half_step)
            grid[r_min:r_max, c_min:c_max] = 1

        grid[start] = 0
        grid[goal] = 0

        self.get_logger().info("Calculating A* Path...")
        full_path = astar_with_steps(grid, start, goal)

        if not full_path:
            self.get_logger().warning("No valid path found to goal.")
            return

        max_waypoints = 5
        if len(full_path) > max_waypoints:
            indices = np.linspace(0, len(full_path) - 1, max_waypoints, dtype=int)
            waypoint_nodes = [full_path[i] for i in indices]
        else:
            waypoint_nodes = full_path

        waypoints = [{"x": (node[0] - grid_offset) / 1000.0, "y": (node[1] - grid_offset) / 1000.0} for node in waypoint_nodes]

        self.get_logger().info(f"Generated Waypoints: {waypoints}")
        pub_msg = String()
        pub_msg.data = json.dumps(waypoints)
        self.publisher.publish(pub_msg)

        # Mark as published so it doesn't trigger again
        self.path_published = True

        # Render Plot
        self.get_logger().info("Rendering Plot. Close the Matplotlib window to resume.")
        fig, ax = plt.subplots(figsize=(8, 8))
        ax.imshow(grid, cmap='gray_r', origin='upper')

        if full_path:
            fy, fx = zip(*full_path)
            ax.plot(fx, fy, color='crimson', linewidth=2, label='A* Path Line')

        if waypoint_nodes:
            wy, wx = zip(*waypoint_nodes)
            ax.scatter(wx, wy, color='gold', edgecolor='black', s=80, zorder=5, label='Published Waypoints')

        ax.scatter(start[1], start[0], color='green', marker='o', s=150, zorder=6, label='Start')
        ax.scatter(goal[1], goal[0], color='red', marker='X', s=150, zorder=6, label='Goal')

        ax.set_xlim(0, self.grid_size)
        ax.set_ylim(self.grid_size, 0)
        ax.set_title("A* Exploration - Final Path & Waypoints")
        ax.legend(loc='upper right', bbox_to_anchor=(1.35, 1.0))
        plt.tight_layout()
        plt.show()

def main(args=None):
    rclpy.init(args=args)
    node = AStarPlanner()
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
