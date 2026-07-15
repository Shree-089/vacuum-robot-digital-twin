#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float32, String
import numpy as np
import math

class CoveragePlanner(Node):

    def __init__(self):
        super().__init__('coverage_planner')

        # Action client to send goals to Nav2
        self._nav_client = ActionClient(
           self, NavigateToPose, 'navigate_to_pose')

        # QoS profiles
        map_qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE
       )
        sensor_qos = QoSProfile(
        depth=10,
        durability=DurabilityPolicy.VOLATILE,
        reliability=ReliabilityPolicy.RELIABLE
      )

        # Subscribe to map with transient local
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos)

        # Publishers
        self.coverage_pub = self.create_publisher(
            Float32, '/coverage_percent', 10)
        self.status_pub = self.create_publisher(
            String, '/robot_status', 10)
        self.coverage_map_pub = self.create_publisher(
            OccupancyGrid, '/coverage_map', map_qos)

        # ── State ──
        self.map_data      = None
        self.map_info      = None
        self.waypoints     = []
        self.current_wp    = 0
        self.is_running    = False
        self.cells_total   = 0
        self.cells_cleaned = 0
        self.coverage_grid = None

        # ── Parameters ──
        self.grid_spacing  = 0.35  # metres between rows (robot diameter)

        self.get_logger().info('Coverage planner ready — waiting for map...')

    # ════════════════════════════════════════
    # MAP CALLBACK
    # ════════════════════════════════════════
    def map_callback(self, msg):
        if self.map_data is not None:
            return  # only process map once

        self.map_data = np.array(msg.data).reshape(
            msg.info.height, msg.info.width)
        self.map_info = msg.info

        # Init coverage grid (same size as map, all unknown)
        self.coverage_grid = np.full(
            (msg.info.height, msg.info.width), -1, dtype=np.int8)

        self.get_logger().info(
            f'Map received: {msg.info.width}x{msg.info.height} '
            f'@ {msg.info.resolution}m/cell')

        # Generate waypoints and start
        self.generate_boustrophedon_path()
        self.start_coverage()

    # ════════════════════════════════════════
    # BOUSTROPHEDON PATH GENERATION
    # ════════════════════════════════════════
    def generate_boustrophedon_path(self):
        """
        Boustrophedon = Greek for 'ox turning'
        Generates a zigzag path covering the entire free space:

        → → → → → → →
                      ↓
        ← ← ← ← ← ← ←
        ↓
        → → → → → → →
        """
        info    = self.map_info
        res     = info.resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y

        step    = self.grid_spacing  # row spacing in metres
        waypoints = []

        # Get map bounds in world coordinates
        map_width_m  = info.width  * res
        map_height_m = info.height * res

        x_min = origin_x + 0.5
        x_max = origin_x + map_width_m  - 0.5
        y_min = origin_y + 0.5
        y_max = origin_y + map_height_m - 0.5

        self.get_logger().info(
            f'Map bounds: x[{x_min:.1f},{x_max:.1f}] '
            f'y[{y_min:.1f},{y_max:.1f}]')

        # Generate rows
        y = y_min
        row = 0
        while y <= y_max:
            if row % 2 == 0:
                # Even row: left to right
                x = x_min
                while x <= x_max:
                    if self.is_free(x, y):
                        waypoints.append((x, y))
                    x += step
            else:
                # Odd row: right to left
                x = x_max
                while x >= x_min:
                    if self.is_free(x, y):
                        waypoints.append((x, y))
                    x -= step
            y += step
            row += 1

        self.waypoints = waypoints
        self.cells_total = len(waypoints)
        self.get_logger().info(
            f'Generated {len(waypoints)} waypoints for coverage')

    # ════════════════════════════════════════
    # CHECK IF WORLD POSITION IS FREE
    # ════════════════════════════════════════
    def is_free(self, world_x, world_y):
        """Convert world coords to map grid and check if free."""
        info = self.map_info
        gx = int((world_x - info.origin.position.x) / info.resolution)
        gy = int((world_y - info.origin.position.y) / info.resolution)

        # Bounds check
        if gx < 0 or gx >= info.width or gy < 0 or gy >= info.height:
            return False

        cell_value = self.map_data[gy, gx]
        return cell_value == 0  # 0 = free space

    # ════════════════════════════════════════
    # START COVERAGE
    # ════════════════════════════════════════
    def start_coverage(self):
        if not self.waypoints:
            self.get_logger().warn('No waypoints generated!')
            return

        self.is_running   = True
        self.current_wp   = 0
        self.cells_cleaned = 0

        self.publish_status('CLEANING')
        self.get_logger().info('Starting coverage path...')
        self.send_next_waypoint()

    # ════════════════════════════════════════
    # SEND NEXT WAYPOINT TO NAV2
    # ════════════════════════════════════════
    def send_next_waypoint(self):
        if self.current_wp >= len(self.waypoints):
            self.coverage_complete()
            return

        x, y = self.waypoints[self.current_wp]

        # Build goal message
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(
            f'Waypoint {self.current_wp + 1}/{len(self.waypoints)}: '
            f'({x:.2f}, {y:.2f})')

        # Wait for Nav2 action server
        self._nav_client.wait_for_server()

        # Send goal
        send_goal_future = self._nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

    # ════════════════════════════════════════
    # CALLBACKS
    # ════════════════════════════════════════
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected — skipping waypoint')
            self.current_wp += 1
            self.send_next_waypoint()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        """Called when robot reaches (or fails to reach) a waypoint."""
        result = future.result()

        # Mark cell as cleaned
        x, y = self.waypoints[self.current_wp]
        self.mark_cleaned(x, y)
        self.cells_cleaned += 1

        # Update coverage percentage
        coverage = (self.cells_cleaned / self.cells_total) * 100
        self.get_logger().info(f'Coverage: {coverage:.1f}%')

        # Publish coverage
        msg = Float32()
        msg.data = coverage
        self.coverage_pub.publish(msg)

        # Publish coverage map
        self.publish_coverage_map()

        # Move to next waypoint
        self.current_wp += 1
        self.send_next_waypoint()

    def feedback_callback(self, feedback_msg):
        """Called periodically while navigating to waypoint."""
        pass  # can add real-time position tracking here

    # ════════════════════════════════════════
    # COVERAGE GRID MANAGEMENT
    # ════════════════════════════════════════
    def mark_cleaned(self, world_x, world_y):
        """Mark a world position as cleaned in the coverage grid."""
        info = self.map_info
        gx = int((world_x - info.origin.position.x) / info.resolution)
        gy = int((world_y - info.origin.position.y) / info.resolution)

        if 0 <= gx < info.width and 0 <= gy < info.height:
            # Mark a small area around the robot as cleaned
            radius = int(0.17 / info.resolution)  # robot radius
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    nx, ny = gx + dx, gy + dy
                    if 0 <= nx < info.width and 0 <= ny < info.height:
                        self.coverage_grid[ny, nx] = 0  # 0 = cleaned

    def publish_coverage_map(self):
        """Publish coverage grid as OccupancyGrid for RViz2 visualization."""
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = self.map_info

        # Convert coverage grid to occupancy grid
        # -1 = unknown (grey), 0 = cleaned (will show as free)
        # 100 = wall (black)
        display_grid = np.copy(self.map_data)

        # Overlay cleaned areas
        cleaned_mask = self.coverage_grid == 0
        display_grid[cleaned_mask] = 50  # grey-ish = cleaned

        msg.data = display_grid.flatten().tolist()
        self.coverage_map_pub.publish(msg)

    # ════════════════════════════════════════
    # UTILITIES
    # ════════════════════════════════════════
    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

    def coverage_complete(self):
        self.is_running = False
        self.publish_status('COMPLETE')
        coverage = (self.cells_cleaned / self.cells_total) * 100
        self.get_logger().info(
            f'Coverage complete! Final coverage: {coverage:.1f}%')


# ════════════════════════════════════════
# MAIN
# ════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()