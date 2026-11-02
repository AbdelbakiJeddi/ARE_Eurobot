#!/usr/bin/env python3
"""
Waypoint Follower — Stage 4: sequential waypoint mission manager.

Acts as an Action Client to simple_navigator's /navigate_to_pose Action Server.
Loads an array of waypoints from ROS parameters:
  waypoints: [x1, y1, yaw1, hold1, x2, y2, yaw2, hold2, ...]
Dispatches each point sequentially, monitors feedback, holds on arrival,
and advances to the next point until mission completion.
"""

import math
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose2D
from myrobot_interfaces.action import NavigateToPose


class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')

        # ── Parameters ──────────────────────────────────────────────────
        # Waypoints stored as flattened array: [x, y, yaw_rad, hold_time_sec, ...]
        default_waypoints = [
            0.5, 0.0, 0.0, 1.0,        # WP 1: 0.5m forward, hold 1s
            0.5, 0.5, 1.5708, 1.0,     # WP 2: corner, face +Y, hold 1s
            0.0, 0.5, 3.1415, 1.0,     # WP 3: face -X, hold 1s
            0.0, 0.0, 0.0, 0.0,        # WP 4: return home, face 0
        ]
        self.declare_parameter("waypoints", default_waypoints)
        self.declare_parameter("loop", False)
        self.declare_parameter("server_timeout", 20.0)

        raw_wps = self.get_parameter("waypoints").value
        self.loop = bool(self.get_parameter("loop").value)
        self.server_timeout = float(self.get_parameter("server_timeout").value)

        self.waypoints = self._parse_waypoints(raw_wps)
        self.current_idx = 0
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info(
            f"Waypoint Follower initialized with {len(self.waypoints)} waypoints (loop={self.loop})."
        )

        # Trigger execution after ROS graph settles
        self._start_timer = self.create_timer(1.0, self._start_mission)

    def _parse_waypoints(self, raw):
        """Parse flattened list [x, y, yaw, hold, ...] into list of tuples."""
        if not raw or len(raw) % 4 != 0:
            self.get_logger().error(
                f"Waypoints parameter must have length multiple of 4 (x, y, yaw, hold). Got {len(raw)} items."
            )
            return []
        
        parsed = []
        for i in range(0, len(raw), 4):
            x = float(raw[i])
            y = float(raw[i + 1])
            yaw = float(raw[i + 2])
            hold = float(raw[i + 3])
            parsed.append((x, y, yaw, hold))
        return parsed

    def _start_mission(self):
        self._start_timer.cancel()
        if not self.waypoints:
            self.get_logger().error("No waypoints loaded. Shutting down.")
            return

        self.get_logger().info("Connecting to /navigate_to_pose action server...")
        if not self._action_client.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(
                f"Action server /navigate_to_pose not available after {self.server_timeout}s. Aborting."
            )
            return

        self.get_logger().info("Action server connected. Starting waypoint mission.")
        self._send_next_waypoint()

    def _send_next_waypoint(self):
        if self.current_idx >= len(self.waypoints):
            if self.loop:
                self.get_logger().info("Loop enabled. Restarting waypoint mission from beginning.")
                self.current_idx = 0
            else:
                self.get_logger().info(
                    "====================================================\n"
                    "   MISSION COMPLETE! All waypoints reached.         \n"
                    "===================================================="
                )
                return

        x, y, yaw, hold = self.waypoints[self.current_idx]
        total = len(self.waypoints)
        self.get_logger().info(
            f"-> Sending Waypoint [{self.current_idx + 1}/{total}]: "
            f"X={x:.2f}m, Y={y:.2f}m, Yaw={math.degrees(yaw):.1f}°, Hold={hold:.1f}s"
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.target_pose = Pose2D(x=x, y=y, theta=yaw)

        send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_callback
        )
        send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Waypoint [{self.current_idx + 1}] was rejected by server!")
            return

        self.get_logger().info(f"Waypoint [{self.current_idx + 1}] accepted. Driving...")
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self._result_callback)

    def _feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f"[{fb.current_state}] Dist: {fb.distance_remaining:.2f}m | "
            f"Heading Err: {math.degrees(fb.heading_error):.1f}°",
            throttle_duration_sec=1.5
        )

    def _result_callback(self, future):
        result = future.result().result
        x, y, yaw, hold = self.waypoints[self.current_idx]

        if result.success:
            self.get_logger().info(
                f"✓ Waypoint [{self.current_idx + 1}/{len(self.waypoints)}] REACHED. ({result.message})"
            )
            if hold > 0.0:
                self.get_logger().info(f"Holding at waypoint for {hold:.1f}s...")
                time.sleep(hold)

            self.current_idx += 1
            self._send_next_waypoint()
        else:
            self.get_logger().error(
                f"✗ Waypoint [{self.current_idx + 1}] FAILED: {result.message}. Mission halted."
            )


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
