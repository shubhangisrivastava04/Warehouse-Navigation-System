#!/usr/bin/env python3
"""
Warehouse Navigation - Robot Navigator Node
============================================
Implements A* pathfinding on an occupancy grid and publishes velocity commands.
Subscribes to the /map topic (nav_msgs/OccupancyGrid) and a goal pose,
then drives the robot to the goal using a simple proportional controller.

Topics Published:
  /cmd_vel  (geometry_msgs/Twist)
  /planned_path (nav_msgs/Path)
  /navigator_status (std_msgs/String)

Topics Subscribed:
  /map            (nav_msgs/OccupancyGrid)
  /odom           (nav_msgs/Odometry)
  /goal_pose      (geometry_msgs/PoseStamped)
  /warehouse_task (std_msgs/String)  -- JSON task commands
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import json
import math
import heapq
import numpy as np

from geometry_msgs.msg import Twist, PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

# A* Planner

class AStarPlanner:
    """Grid-based A* pathfinder."""

    def __init__(self, grid: np.ndarray, resolution: float, origin_x: float, origin_y: float):
        self.grid = grid          
        self.res = resolution
        self.ox = origin_x
        self.oy = origin_y
        self.rows, self.cols = grid.shape

    # coordinate helpers

    def world_to_grid(self, wx, wy):
        col = int((wx - self.ox) / self.res)
        row = int((wy - self.oy) / self.res)
        return row, col

    def grid_to_world(self, row, col):
        wx = col * self.res + self.ox + self.res / 2
        wy = row * self.res + self.oy + self.res / 2
        return wx, wy

    def in_bounds(self, r, c):
        return 0 <= r < self.rows and 0 <= c < self.cols

    def is_free(self, r, c):
        return self.in_bounds(r, c) and self.grid[r, c] == 0

    # --- A* 

    @staticmethod
    def heuristic(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def plan(self, start_w, goal_w):
        """
        Returns list of (wx, wy) waypoints from start to goal,
        or empty list if no path found.
        """
        start = self.world_to_grid(*start_w)
        goal  = self.world_to_grid(*goal_w)

        if not self.is_free(*start):
            # Snap start to nearest free cell
            start = self._nearest_free(start)
        if not self.is_free(*goal):
            goal = self._nearest_free(goal)

        if start is None or goal is None:
            return []

        # Priority queue: (f, g, node, parent)
        open_heap = []
        heapq.heappush(open_heap, (0, 0, start, None))
        came_from = {}
        g_score = {start: 0}

        neighbors_8 = [(-1,-1),(-1,0),(-1,1),(0,-1),(0,1),(1,-1),(1,0),(1,1)]

        while open_heap:
            _, g, current, parent = heapq.heappop(open_heap)

            if current in came_from:
                continue
            came_from[current] = parent

            if current == goal:
                return self._reconstruct(came_from, goal)

            for dr, dc in neighbors_8:
                nb = (current[0]+dr, current[1]+dc)
                if not self.is_free(*nb):
                    continue
                step = math.hypot(dr, dc)
                ng = g + step
                if nb not in g_score or ng < g_score[nb]:
                    g_score[nb] = ng
                    f = ng + self.heuristic(nb, goal)
                    heapq.heappush(open_heap, (f, ng, nb, current))

        return []   # no path

    def _reconstruct(self, came_from, goal):
        path = []
        node = goal
        while node is not None:
            path.append(self.grid_to_world(*node))
            node = came_from[node]
        path.reverse()
        return path

    def _nearest_free(self, cell, radius=5):
        r0, c0 = cell
        for d in range(1, radius+1):
            for dr in range(-d, d+1):
                for dc in range(-d, d+1):
                    nb = (r0+dr, c0+dc)
                    if self.is_free(*nb):
                        return nb
        return None


# Navigator Node

class RobotNavigator(Node):

    # Controller gains
    LINEAR_KP  = 0.4
    ANGULAR_KP = 0.8
    GOAL_TOL   = 0.25   # metres
    WP_TOL     = 0.25   # waypoint switch tolerance

    MAX_LINEAR  = 0.4   # m/s
    MAX_ANGULAR = 1.0   # rad/s

    def __init__(self):
        super().__init__('robot_navigator')

        # State
        self.map_data: OccupancyGrid | None = None
        self.planner:  AStarPlanner  | None = None
        self.robot_x   = 0.0
        self.robot_y   = 0.0
        self.robot_yaw = 0.0
        self.path_waypoints = []   # list of (wx, wy)
        self.wp_index       = 0
        self.navigating     = False
        self.current_task   = "IDLE"

        # Warehouse task queue
        self.task_queue = []

        # QoS for map (latched)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publishers
        self.cmd_pub    = self.create_publisher(Twist,       '/cmd_vel',        10)
        self.path_pub   = self.create_publisher(Path,        '/planned_path',   10)
        self.status_pub = self.create_publisher(String,      '/navigator_status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/waypoint_markers', 10)

        # Subscribers
        self.create_subscription(OccupancyGrid, '/map',           self.map_cb,  map_qos)
        self.create_subscription(Odometry,      '/odom',          self.odom_cb, 10)
        self.create_subscription(PoseStamped,   '/goal_pose',     self.goal_cb, 10)
        self.create_subscription(String,        '/warehouse_task', self.task_cb, 10)

        # Control timer at 10 Hz
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('🏭 Warehouse Navigator ready. Waiting for map...')

    # Callbacks

    def map_cb(self, msg: OccupancyGrid):
        if self.planner is not None:
            return   # already initialised
        self.map_data = msg
        w, h = msg.info.width, msg.info.height
        res  = msg.info.resolution
        ox   = msg.info.origin.position.x
        oy   = msg.info.origin.position.y

        raw  = np.array(msg.data, dtype=np.int8).reshape((h, w))
        # Treat unknown (-1) and occupied (>50) as obstacles
        grid = np.where((raw > 50) | (raw < 0), 1, 0).astype(np.uint8)

        self.planner = AStarPlanner(grid, res, ox, oy)
        self.get_logger().info(f'🗺  Map loaded: {w}x{h}, res={res:.3f} m/cell')
        self._publish_status('MAP_READY')

    def odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        # yaw from quaternion
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)

    def goal_cb(self, msg: PoseStamped):
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.get_logger().info(f'📍 New goal received: ({gx:.2f}, {gy:.2f})')
        self._plan_to(gx, gy)

    def task_cb(self, msg: String):
        """
        JSON task format:
        {"task": "PICK", "location": "A1", "x": 2.0, "y": 3.0}
        {"task": "DROP", "location": "DOCK", "x": 0.5, "y": 0.5}
        {"task": "PATROL", "waypoints": [[1,1],[3,2],[5,1]]}
        """
        try:
            task = json.loads(msg.data)
            self.get_logger().info(f'📦 Task received: {task}')
            self.task_queue.append(task)
            if not self.navigating:
                self._execute_next_task()
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Invalid task JSON: {e}')

    # Task execution

    def _execute_next_task(self):
        if not self.task_queue:
            self.current_task = "IDLE"
            self._publish_status('IDLE')
            return

        task = self.task_queue.pop(0)
        t = task.get('task', 'GOTO')

        if t in ('PICK', 'DROP', 'GOTO'):
            x, y = task.get('x', 0.0), task.get('y', 0.0)
            loc  = task.get('location', '')
            self.current_task = f"{t}@{loc}"
            self._publish_status(f'NAVIGATING:{self.current_task}')
            self._plan_to(x, y)

        elif t == 'PATROL':
            wps = task.get('waypoints', [])
            # Chain all waypoints into task queue
            for wp in wps:
                self.task_queue.insert(0, {'task': 'GOTO', 'x': wp[0], 'y': wp[1]})
            self._execute_next_task()

        else:
            self.get_logger().warn(f'Unknown task type: {t}')
            self._execute_next_task()

    # Path planning

    def _plan_to(self, gx, gy):
        if self.planner is None:
            self.get_logger().warn('No map yet – cannot plan.')
            return

        start = (self.robot_x, self.robot_y)
        goal  = (gx, gy)

        self.get_logger().info(f'🔍 Planning: {start} → {goal}')
        waypoints = self.planner.plan(start, goal)

        if not waypoints:
            self.get_logger().error('❌ No path found!')
            self._publish_status('NO_PATH')
            return
        
        waypoints[-1] = (gx, gy)

        self.path_waypoints = waypoints
        self.wp_index       = 0
        self.navigating     = True

        self.get_logger().info(f'✅ Path found: {len(waypoints)} waypoints')
        self._publish_path(waypoints)
        self._publish_waypoint_markers(waypoints)

    # Control loop

    def control_loop(self):
        if not self.navigating or not self.path_waypoints:
            return

        if self.wp_index >= len(self.path_waypoints):
            self._goal_reached()
            return

        tx, ty = self.path_waypoints[self.wp_index]
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        dist = math.hypot(dx, dy)

        # Check if this is the final waypoint
        is_final = (self.wp_index == len(self.path_waypoints) - 1)

        # Use tighter tolerance for final waypoint
        tol = self.GOAL_TOL if is_final else self.WP_TOL

        if dist < tol:
            self.wp_index += 1
            if self.wp_index >= len(self.path_waypoints):
                self._goal_reached()
                return
            tx, ty = self.path_waypoints[self.wp_index]
            dx = tx - self.robot_x
            dy = ty - self.robot_y
            dist = math.hypot(dx, dy)
            is_final = (self.wp_index == len(self.path_waypoints) - 1)

        desired_yaw = math.atan2(dy, dx)
        ang_err = self._angle_wrap(desired_yaw - self.robot_yaw)

        cmd = Twist()
        cmd.angular.z = max(-self.MAX_ANGULAR, min(self.MAX_ANGULAR,
                            self.ANGULAR_KP * ang_err))

        if abs(ang_err) < 0.5:
            # Slow down near final goal
            speed = self.MAX_LINEAR * min(1.0, dist / 1.0) if is_final else self.MAX_LINEAR
            cmd.linear.x = max(0.05, min(speed, self.LINEAR_KP * dist))
        else:
            cmd.linear.x = 0.0

        self.cmd_pub.publish(cmd)

    def _goal_reached(self):
        self.navigating = False
        self.path_waypoints = []
        self.cmd_pub.publish(Twist())   # stop
        self.get_logger().info(f'🏁 Goal reached! Task: {self.current_task}')
        self._publish_status(f'REACHED:{self.current_task}')
        # Execute next queued task
        self._execute_next_task()

    @staticmethod
    def _angle_wrap(a):
        while a >  math.pi: a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a

    # Publishers helpers

    def _publish_path(self, waypoints):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in waypoints:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def _publish_waypoint_markers(self, waypoints):
        arr = MarkerArray()

        # First send a DELETE_ALL to clear old markers
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.ns = 'waypoints'
        clear.id = 0
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        self.marker_pub.publish(arr)

        # Now publish fresh markers
        arr2 = MarkerArray()
        for i, (wx, wy) in enumerate(waypoints):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'waypoints'
            m.id = i + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = wx
            m.pose.position.y = wy
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.a = 0.8
            m.color.r = 0.0
            m.color.g = 0.8
            m.color.b = 1.0
            arr2.markers.append(m)
        self.marker_pub.publish(arr2)

    def _publish_status(self, status: str):
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)



def main(args=None):
    rclpy.init(args=args)
    node = RobotNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
