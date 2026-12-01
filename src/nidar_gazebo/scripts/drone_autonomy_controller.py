#!/usr/bin/env python3
"""
PX4 SITL Offboard + Dual-LiDAR Autonomous Flight Controller for NIDAR AirMouse Drone
------------------------------------------------------------------------------------
Uses PX4 SITL firmware flight control (EKF2 + mc_pos_control + mc_att_control +
mc_rate_control) over Micro-XRCE-DDS (px4_msgs):
- Pure LiDAR-Only GPS-Denied Navigation (EKF2_GPS_CTRL=0):
    1. Horizontal 360-degree 2D LiDAR (/scan):
       - Builds a live 15x15 LiDAR edge/corridor map in real time (zero hardcoded walls)
       - Drives BFS frontier exploration across all reachable corridors & 2m x 2m rooms
       - Fed into PX4 ObstacleDistance via GZBridge for Collision Prevention (CP_DIST)
       - Feeds slam_toolbox for live 2D SLAM map (/map)
       - Drives reactive corridor centering, wall deceleration, and emergency back-off
    2. Downward ToF LiDAR (/drone/tf02_pro/scan):
       - Published to PX4 /fmu/in/distance_sensor (ROTATION_DOWNWARD_FACING) for EKF2
         altitude estimation, precision takeoff/hover, 8ft (2.44m) ceiling net safety,
         and cushioned landing on the outside Launch Area (-7.0, -8.1).
- Dynamic TF Broadcaster: Publishes odom -> base_link transform for slam_toolbox & RViz
- Live Flight Trajectory Publisher (/drone/trajectory)
- Finite State Machine: IDLE -> TAKEOFF -> HOVER -> EXPLORE -> RTH -> LAND -> EMERGENCY
"""

from collections import deque
import heapq
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from px4_msgs.msg import (
    DistanceSensor,
    OffboardControlMode,
    TelemetryStatus,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)


class DroneState:
    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    HOVER = "HOVER"
    EXPLORE = "EXPLORE"
    RTH = "RTH"
    LAND = "LAND"
    EMERGENCY = "EMERGENCY"


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class PX4AutonomyController(Node):
    def __init__(self):
        super().__init__('drone_autonomy_controller')

        # Parameters for 15m x 15m arena (corridors >= 1.0m, 8ft / 2.44m clear height)
        self.declare_parameter('target_altitude', 1.22)        # 4.0 ft below 2.44m ceiling net
        self.declare_parameter('max_horizontal_speed', 0.50)   # Smooth cruise speed in 1m corridors
        self.declare_parameter('wall_safety_dist', 0.50)       # Distance to begin gentle deceleration
        self.declare_parameter('emergency_dist', 0.25)         # Critical front obstacle proximity
        self.declare_parameter('auto_start', True)             # Auto-takeoff on launch
        self.declare_parameter('stop_on_all_survivors', True)  # RTH immediately once all 6 found

        raw_alt = self.get_parameter('target_altitude').value
        try:
            self.target_alt = float(raw_alt)
        except (ValueError, TypeError):
            self.target_alt = 1.22

        self.max_speed = float(self.get_parameter('max_horizontal_speed').value)
        self.wall_safety = float(self.get_parameter('wall_safety_dist').value)
        self.emerg_dist = float(self.get_parameter('emergency_dist').value)

        raw_auto = self.get_parameter('auto_start').value
        if isinstance(raw_auto, str):
            self.auto_start = raw_auto.strip().lower() in ['true', '1', 'yes']
        else:
            self.auto_start = bool(raw_auto)

        raw_stop_sur = self.get_parameter('stop_on_all_survivors').value
        if isinstance(raw_stop_sur, str):
            self.stop_on_all_survivors = raw_stop_sur.strip().lower() in ['true', '1', 'yes']
        else:
            self.stop_on_all_survivors = bool(raw_stop_sur)

        # Outside Launch Area Pad (2ft x 2ft just outside bottom-left entry at (-7.0, -7.5))
        self.home_x = -7.0
        self.home_y = -8.1
        self.entry_cell = (0, 0)  # World (-7.0, -7.0), directly inside the entry doorway

        # High-level FSM & Position/Velocity State (Arena World ENU)
        self.state = DroneState.IDLE
        self.current_x = self.home_x
        self.current_y = self.home_y
        self.current_z = 0.12
        self.current_yaw = math.pi / 2.0  # Facing North (+Y) into entry doorway
        self.linear_vel_x = 0.0
        self.linear_vel_y = 0.0
        self.current_wz = 0.0
        self.odom_received = False

        # PX4 SITL State (Local NED)
        self.px4_armed = False
        self.px4_nav_state = 0
        self.px4_landed = True
        self.px4_xy_valid = False
        self.px4_z_valid = False
        self.px4_pos_n = 0.0
        self.px4_pos_e = 0.0
        self.px4_pos_d = 0.0
        self.px4_vel_n = 0.0
        self.px4_vel_e = 0.0
        self.px4_vel_d = 0.0
        self.px4_heading = 0.0
        self.px4_dist_bottom = 0.12
        self.px4_dist_bottom_valid = False
        self.px4_local_pos_received = False

        # Alignment offset between PX4 local NED origin and Arena World ENU
        self.origin_aligned = False
        self.ned_to_enu_x_offset = self.home_x
        self.ned_to_enu_y_offset = self.home_y
        self.ned_z_ground = 0.0

        # Offboard handshake & hold targets
        self.offboard_setpoint_counter = 0
        self.last_arm_cmd_ns = 0
        self.hover_hold_ned = [0.0, 0.0, -self.target_alt]
        self.hover_yaw_ned = 0.0  # North in PX4 NED
        self.cmd_yaw_enu = math.pi / 2.0
        self.turn_hold_pos = None
        self.turn_dir = None
        self.turn_aligned_seg = None
        self.v_cmd_smooth = 0.0
        self.takeoff_stable_count = 0
        self.wall_decay_attempts = 0

        # LiDAR 2: Downward ToF Altimeter (Benewake TF02-Pro)
        self.ground_distance = 0.12
        self.last_tf02_time = self.get_clock().now()

        # LiDAR 1: Horizontal 360 2D LiDAR Sectors
        self.front_dist = 10.0
        self.front_core_dist = 10.0
        self.left_dist = 5.0
        self.right_dist = 5.0
        self.rear_dist = 5.0
        self.front_left_dist = 5.0
        self.front_right_dist = 5.0
        self.min_dist = 10.0

        # Live LiDAR-Discovered 15x15 Grid Frontier Explorer (No Hardcoded Walls)
        self.open_votes = {}
        self.wall_votes = {}
        self.confirmed_closed_edges = set()
        self.traversed_edges = set()
        self.visited_cells = set()
        self.marked_survivor_cells = set()
        self.dead_end_look_ticks = {}
        self.cam_inspect_ticks = {}
        self.latest_scan_ranges = []
        self.latest_scan_angle_min = 0.0
        self.latest_scan_angle_inc = 0.0
        self.prev_cell = None
        self.entered_arena = False
        self.active_path = []       # list of (c, r) cells to visit next
        self.seg_origin_cell = self.entry_cell
        self.rth_waypoints = []     # list of {"x": float, "y": float, "desc": str}
        self.rth_index = 0
        self.current_sector_desc = "Launch Pad Standby"
        self.survivors_count = 0

        # Active Anti-Stuck Detection & Recovery Manager
        self.stuck_check_pos = (self.current_x, self.current_y)
        self.stuck_ticks = 0
        self.blocked_front_ticks = 0
        self.stuck_recovery_cycles = 0
        self.in_recovery = False
        self.recovery_ticks = 0

        # Standard PX4 Micro-XRCE-DDS QoS Profile
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # PX4 Offboard & Sensor Publishers
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', px4_qos
        )
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', px4_qos
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', px4_qos
        )
        self.px4_distance_pub = self.create_publisher(
            DistanceSensor, '/fmu/in/distance_sensor', px4_qos
        )
        self.px4_telemetry_pub = self.create_publisher(
            TelemetryStatus, '/fmu/in/telemetry_status', px4_qos
        )

        # GCS / SLAM / Telemetry Publishers
        self.status_pub = self.create_publisher(String, '/drone/status', 10)
        self.path_pub = self.create_publisher(Path, '/drone/trajectory', 10)
        self.marked_survivor_grids = {}
        self.marked_grid_pub = self.create_publisher(String, '/drone/marked_grid', 10)

        # Dynamic TF Broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Trajectory Path Message
        self.path_msg = Path()
        self.path_msg.header.frame_id = "map"

        # PX4 Telemetry Subscribers
        self.px4_local_pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.px4_local_pos_callback, px4_qos
        )
        self.px4_status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.px4_status_callback, px4_qos
        )
        self.px4_land_sub = self.create_subscription(
            VehicleLandDetected, '/fmu/out/vehicle_land_detected', self.px4_land_callback, px4_qos
        )
        self.px4_ack_sub = self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.px4_ack_callback, px4_qos
        )

        # Gazebo / ROS 2 Sensor & Mission Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.tf02_sub = self.create_subscription(LaserScan, '/drone/tf02_pro/scan', self.tf02_callback, 10)
        self.lidar_sub = self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.cmd_sub = self.create_subscription(String, '/drone/cmd', self.cmd_callback, 10)
        self.survivors_sub = self.create_subscription(String, '/drone/survivors', self.survivors_callback, 10)

        # Control Loop (20 Hz -> satisfies PX4 > 2 Hz Offboard heartbeat requirement)
        self.control_timer = self.create_timer(0.05, self.control_loop)
        # Status Reporting Loop (2 Hz)
        self.status_timer = self.create_timer(0.5, self.publish_status)

        self.get_logger().info("=" * 72)
        self.get_logger().info("NIDAR AirMouse PX4 SITL Offboard + Live LiDAR Frontier Explorer")
        self.get_logger().info("  * Flight Stack : PX4 SITL (EKF2 + mc_pos_control + mc_att_control)")
        self.get_logger().info("  * Launch Pad   : Outside Entry (-7.0, -8.1) -> Doorway (-7.0, -7.5)")
        self.get_logger().info("  * LiDAR 1 (360): Live 15x15 Wall/Corridor Mapping + BFS Exploration")
        self.get_logger().info("  * LiDAR 2 (ToF): PX4 EKF2 Rangefinder (/fmu/in/distance_sensor)")
        self.get_logger().info(f"  * Target Alt   : {self.target_alt:.2f} m | Max Speed: {self.max_speed:.2f} m/s")
        self.get_logger().info("=" * 72)

        if self.auto_start:
            self.get_logger().info("Auto-start enabled: Waiting for PX4 EKF2 lock, then initiating TAKEOFF...")
            self.state = DroneState.TAKEOFF

    # -------------------------------------------------------------
    # Grid & LiDAR Map Helpers
    # -------------------------------------------------------------
    @staticmethod
    def edge_key(a, b):
        return (a, b) if a < b else (b, a)

    @staticmethod
    def world_to_cell(x: float, y: float):
        c = max(0, min(14, int(math.floor(x + 7.5))))
        r = max(0, min(14, int(math.floor(y + 7.5))))
        return c, r

    @staticmethod
    def cell_to_world(cell):
        c, r = cell
        return -7.0 + c, -7.0 + r

    def is_in_arena(self, x: float, y: float) -> bool:
        return -7.5 <= x <= 7.5 and -7.5 <= y <= 7.5

    def is_edge_open(self, a, b) -> bool:
        if not (0 <= a[0] < 15 and 0 <= a[1] < 15 and 0 <= b[0] < 15 and 0 <= b[1] < 15):
            return False
        if abs(a[0] - b[0]) + abs(a[1] - b[1]) != 1:
            return False
        ek = self.edge_key(a, b)
        if ek in self.traversed_edges:
            return True
        if ek in self.confirmed_closed_edges:
            return False
        ov = self.open_votes.get(ek, 0)
        wv = self.wall_votes.get(ek, 0)
        return ov >= 2 and ov > wv * 2

    def update_lidar_grid_map(self, msg: LaserScan):
        """Updates the live 15x15 edge occupancy map from 360-degree 2D LiDAR rays."""
        if not self.odom_received:
            return
        x = self.current_x
        y = self.current_y
        if not (-7.6 <= x <= 7.6 and -8.3 <= y <= 7.6):
            return

        angle_min = msg.angle_min
        angle_inc = msg.angle_increment

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or r < msg.range_min:
                continue
            rng = msg.range_max if math.isinf(r) else min(r, msg.range_max)
            ray_ang = self.current_yaw + (angle_min + i * angle_inc)
            ca = math.cos(ray_ang)
            sa = math.sin(ray_ang)

            # Vote OPEN along clear corridor segments passing near edge midpoints
            max_open = min(rng - 0.15, 6.0)
            if abs(ca) > 0.15 and max_open > 0.05:
                for k in range(1, 15):
                    xw = -7.5 + k
                    t = (xw - x) / ca
                    if 0.05 < t < max_open:
                        yc = y + t * sa
                        if -7.4 < yc < 7.4:
                            r_cell = int(math.floor(yc + 7.5))
                            if abs(yc - (-7.0 + r_cell)) < 0.25:
                                ek = self.edge_key((k - 1, r_cell), (k, r_cell))
                                self.open_votes[ek] = self.open_votes.get(ek, 0) + 1

            if abs(sa) > 0.15 and max_open > 0.05:
                for k in range(1, 15):
                    yw = -7.5 + k
                    t = (yw - y) / sa
                    if 0.05 < t < max_open:
                        xc = x + t * ca
                        if -7.4 < xc < 7.4:
                            c_cell = int(math.floor(xc + 7.5))
                            if abs(xc - (-7.0 + c_cell)) < 0.25:
                                ek = self.edge_key((c_cell, k - 1), (c_cell, k))
                                self.open_votes[ek] = self.open_votes.get(ek, 0) + 1

            # Vote WALL where ray hits an interior grid boundary
            if rng < 6.0 and not math.isinf(r):
                hx = x + rng * ca
                hy = y + rng * sa
                if -7.4 < hy < 7.4:
                    for k in range(1, 15):
                        if abs(hx - (-7.5 + k)) < 0.11:
                            r_cell = int(math.floor(hy + 7.5))
                            if abs(hy - (-7.0 + r_cell)) < 0.28:
                                ek = self.edge_key((k - 1, r_cell), (k, r_cell))
                                self.wall_votes[ek] = self.wall_votes.get(ek, 0) + 1
                if -7.4 < hx < 7.4:
                    for k in range(1, 15):
                        if abs(hy - (-7.5 + k)) < 0.11:
                            c_cell = int(math.floor(hx + 7.5))
                            if abs(hx - (-7.0 + c_cell)) < 0.28:
                                ek = self.edge_key((c_cell, k - 1), (c_cell, k))
                                self.wall_votes[ek] = self.wall_votes.get(ek, 0) + 1

    def _is_wall_confirmed(self, cell, nb) -> bool:
        """True when edge (cell, nb) is an arena boundary or LiDAR-confirmed closed wall."""
        if not (0 <= nb[0] < 15 and 0 <= nb[1] < 15):
            return True
        ek = self.edge_key(cell, nb)
        return not self.is_edge_open(cell, nb) and (
            ek in self.confirmed_closed_edges or self.wall_votes.get(ek, 0) >= 4
        )

    def _is_lidar_confirmed_dead_end(self, cell, from_cell) -> bool:
        """Returns True when cell is open from from_cell and sealed on all other 3 sides by arena bounds or LiDAR walls."""
        c, r = cell
        if not (0 <= c < 15 and 0 <= r < 15):
            return False
        if abs(c - from_cell[0]) + abs(r - from_cell[1]) != 1 or not self.is_edge_open(from_cell, cell):
            return False
        for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            nb = (c + dc, r + dr)
            if nb != from_cell and not self._is_wall_confirmed(cell, nb):
                return False
        return True

    def _all_edges_lidar_resolved(self, cell) -> bool:
        """True only when every edge of cell is resolved (confirmed open or confirmed wall/bound)."""
        c, r = cell
        if not (0 <= c < 15 and 0 <= r < 15):
            return False
        for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            nb = (c + dc, r + dr)
            if not (self.is_edge_open(cell, nb) or self._is_wall_confirmed(cell, nb)):
                return False
        return True

    def _has_lidar_los(self, world_ang: float, target_dist: float) -> bool:
        """Checks recent 2D LiDAR rays along world_ang for unobstructed line-of-sight to target_dist."""
        n = len(self.latest_scan_ranges)
        if n == 0 or abs(self.latest_scan_angle_inc) < 1e-6:
            return False
        rel_ang = wrap_pi(world_ang - self.current_yaw)
        for offset in (-0.06, -0.03, 0.0, 0.03, 0.06):
            ang = wrap_pi(rel_ang + offset)
            idx = int(round((ang - self.latest_scan_angle_min) / self.latest_scan_angle_inc)) % n
            r = self.latest_scan_ranges[idx]
            if not math.isnan(r) and not math.isinf(r) and r < target_dist - 0.18:
                return False
        return True

    def _update_camera_inspected_cells(self, cur_cell):
        """Marks fully LiDAR-resolved cells clearly inspected straight ahead by the front camera as visited."""
        if abs(self.current_wz) >= 0.35 or self.in_recovery:
            self.cam_inspect_ticks.clear()
            return
        c0, r0 = cur_cell
        seen_now = set()
        for dc in (-1, 0, 1):
            for dr in (-1, 0, 1):
                if dc == 0 and dr == 0:
                    continue
                cell = (c0 + dc, r0 + dr)
                if not (0 <= cell[0] < 15 and 0 <= cell[1] < 15):
                    continue
                if cell in self.visited_cells or cell in self.marked_survivor_cells:
                    continue
                cx, cy = self.cell_to_world(cell)
                dist = math.hypot(cx - self.current_x, cy - self.current_y)
                if not (0.85 <= dist <= 1.65):
                    continue
                ang = math.atan2(cy - self.current_y, cx - self.current_x)
                if abs(wrap_pi(ang - self.current_yaw)) > 0.38:
                    continue
                if not self._all_edges_lidar_resolved(cell) or not self._has_lidar_los(ang, dist):
                    continue
                seen_now.add(cell)
                ticks = self.cam_inspect_ticks.get(cell, 0) + 1
                if ticks >= 12:
                    self.visited_cells.add(cell)
                    self.cam_inspect_ticks.pop(cell, None)
                    self.get_logger().info(
                        f"[CAM SWEEP] Cell {cell} inspected ahead (clear LOS, all edges resolved); skipping revisit."
                    )
                else:
                    self.cam_inspect_ticks[cell] = ticks
        for stale in list(self.cam_inspect_ticks.keys()):
            if stale not in seen_now:
                self.cam_inspect_ticks.pop(stale, None)

    def _invalidate_blocked_active_path(self, cur_cell) -> bool:
        """Clears active_path immediately if LiDAR closes any upcoming edge along it."""
        if not self.active_path:
            return False
        first = self.active_path[0]
        anchor = None
        if abs(cur_cell[0] - first[0]) + abs(cur_cell[1] - first[1]) == 1:
            anchor = cur_cell
        elif abs(self.seg_origin_cell[0] - first[0]) + abs(self.seg_origin_cell[1] - first[1]) == 1:
            anchor = self.seg_origin_cell
        if anchor is not None and not self.is_edge_open(anchor, first):
            self.active_path = []
            return True
        for k in range(len(self.active_path) - 1):
            if not self.is_edge_open(self.active_path[k], self.active_path[k + 1]):
                self.active_path = []
                return True
        return False

    def decay_uncertain_walls(self) -> bool:
        """Relaxes unverified wall votes on edges where LiDAR also observed open rays."""
        relaxed = False
        for ek in list(self.wall_votes.keys()):
            if (
                ek not in self.traversed_edges
                and ek not in self.confirmed_closed_edges
                and self.open_votes.get(ek, 0) > 0
            ):
                self.wall_votes[ek] = max(0, self.wall_votes[ek] // 4)
                relaxed = True
        return relaxed

    def bfs_to_nearest_unvisited(self, start_cell):
        """Minimum-turn frontier search over LiDAR-confirmed open edges to nearest unvisited
        reachable cell. Strongly favors straight corridors and clean room sweeps."""
        hc = round(math.cos(self.current_yaw))
        hr = round(math.sin(self.current_yaw))
        init_dir = (hc, hr) if abs(hc) + abs(hr) == 1 else (0, 1)

        # Priority queue entries: (cost, steps, cell, dir_tuple, path)
        pq = [(0.0, 0, start_cell, init_dir, [])]
        best_cost = {(start_cell, init_dir): 0.0}

        while pq:
            cost, steps, node, cur_dir, path = heapq.heappop(pq)
            if steps > 0 and node not in self.visited_cells:
                return path
            if cost > best_cost.get((node, cur_dir), float('inf')) + 1e-9:
                continue

            c, r = node
            for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                nxt = (c + dc, r + dr)
                if not self.is_edge_open(node, nxt):
                    continue
                ndir = (dc, dr)
                if ndir == cur_dir:
                    turn_penalty = 0.0
                elif ndir == (-cur_dir[0], -cur_dir[1]):
                    turn_penalty = 0.80
                else:
                    turn_penalty = 0.35
                # Strongly prefer finishing adjacent unvisited regions over traversing old corridors
                revisit_penalty = 0.55 if nxt in self.visited_cells else 0.0
                survivor_penalty = 8.0 if nxt in self.marked_survivor_cells else 0.0
                ncost = cost + 1.0 + turn_penalty + revisit_penalty + survivor_penalty
                state_key = (nxt, ndir)
                if ncost < best_cost.get(state_key, float('inf')) - 1e-9:
                    best_cost[state_key] = ncost
                    heapq.heappush(pq, (ncost, steps + 1, nxt, ndir, path + [nxt]))
        return [start_cell] if start_cell not in self.visited_cells else None

    def bfs_shortest_path(self, start_cell, goal_cell):
        """Cost-aware shortest path over LiDAR-confirmed open edges, avoiding marked survivor cells when possible."""
        if start_cell == goal_cell:
            return []
        pq = [(0.0, start_cell, [])]
        best_cost = {start_cell: 0.0}
        while pq:
            cost, node, path = heapq.heappop(pq)
            if node == goal_cell:
                return path
            if cost > best_cost.get(node, float('inf')) + 1e-9:
                continue
            c, r = node
            for dc, dr in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                nxt = (c + dc, r + dr)
                if not self.is_edge_open(node, nxt):
                    continue
                ncost = cost + 1.0 + (8.0 if nxt in self.marked_survivor_cells else 0.0)
                if ncost < best_cost.get(nxt, float('inf')) - 1e-9:
                    best_cost[nxt] = ncost
                    heapq.heappush(pq, (ncost, nxt, path + [nxt]))
        return None

    # -------------------------------------------------------------
    # PX4 Micro-XRCE-DDS Helpers & Callbacks
    # -------------------------------------------------------------
    def px4_timestamp_us(self) -> int:
        return int(self.get_clock().now().nanoseconds // 1000)

    def px4_local_pos_callback(self, msg: VehicleLocalPosition):
        self.px4_local_pos_received = True
        self.px4_xy_valid = bool(msg.xy_valid)
        self.px4_z_valid = bool(msg.z_valid)
        self.px4_pos_n = float(msg.x)
        self.px4_pos_e = float(msg.y)
        self.px4_pos_d = float(msg.z)
        self.px4_vel_n = float(msg.vx)
        self.px4_vel_e = float(msg.vy)
        self.px4_vel_d = float(msg.vz)
        self.px4_heading = float(msg.heading)
        self.px4_dist_bottom_valid = bool(msg.dist_bottom_valid)
        if msg.dist_bottom_valid and math.isfinite(msg.dist_bottom):
            self.px4_dist_bottom = float(msg.dist_bottom)

        if not self.origin_aligned and self.px4_xy_valid and self.px4_z_valid and self.odom_received:
            self.ned_to_enu_x_offset = self.current_x - self.px4_pos_e
            self.ned_to_enu_y_offset = self.current_y - self.px4_pos_n
            self.ned_z_ground = self.px4_pos_d
            self.origin_aligned = True
            self.hover_hold_ned = [self.px4_pos_n, self.px4_pos_e, self.ned_z_ground - self.target_alt]
            self.hover_yaw_ned = self.px4_heading
            self.get_logger().info(
                f"PX4 EKF2 Local Frame Aligned! Offset ENU=({self.ned_to_enu_x_offset:.2f}, "
                f"{self.ned_to_enu_y_offset:.2f}), z_ground_ned={self.ned_z_ground:.2f}"
            )

    def px4_status_callback(self, msg: VehicleStatus):
        self.px4_armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self.px4_nav_state = int(msg.nav_state)

    def px4_land_callback(self, msg: VehicleLandDetected):
        self.px4_landed = bool(msg.landed)

    def px4_ack_callback(self, msg: VehicleCommandAck):
        if msg.result != VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            self.get_logger().warn(
                f"PX4 VehicleCommand {msg.command} ack result={msg.result} (param1={msg.result_param1})",
                throttle_duration_sec=2.0,
            )

    def send_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0,
                             param3: float = 0.0, param4: float = 0.0,
                             param5: float = 0.0, param6: float = 0.0, param7: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self.px4_timestamp_us()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = float(param3)
        msg.param4 = float(param4)
        msg.param5 = float(param5)
        msg.param6 = float(param6)
        msg.param7 = float(param7)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def publish_offboard_control_mode(self, position: bool, velocity: bool):
        msg = OffboardControlMode()
        msg.timestamp = self.px4_timestamp_us()
        msg.position = bool(position)
        msg.velocity = bool(velocity)
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False
        self.offboard_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self, pos_ned, vel_ned, yaw_ned: float, yawspeed_ned: float = float('nan')):
        msg = TrajectorySetpoint()
        msg.timestamp = self.px4_timestamp_us()
        msg.position = [float(pos_ned[0]), float(pos_ned[1]), float(pos_ned[2])]
        msg.velocity = [float(vel_ned[0]), float(vel_ned[1]), float(vel_ned[2])]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.jerk = [float('nan'), float('nan'), float('nan')]
        msg.yaw = float(yaw_ned)
        msg.yawspeed = float(yawspeed_ned)
        self.trajectory_setpoint_pub.publish(msg)

    def publish_telemetry_heartbeat(self):
        msg = TelemetryStatus()
        msg.timestamp = self.px4_timestamp_us()
        msg.type = TelemetryStatus.LINK_TYPE_GENERIC
        msg.heartbeat_type_gcs = True
        msg.heartbeat_type_onboard_controller = True
        self.px4_telemetry_pub.publish(msg)

    # -------------------------------------------------------------
    # Sensor & Arena Callbacks
    # -------------------------------------------------------------
    def odom_callback(self, msg: Odometry):
        self.odom_received = True
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_z = msg.pose.pose.position.z
        self.linear_vel_x = msg.twist.twist.linear.x
        self.linear_vel_y = msg.twist.twist.linear.y
        self.current_wz = msg.twist.twist.angular.z

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

        # Broadcast Dynamic TF: odom -> base_link (for slam_toolbox & RViz)
        stamp_src = msg.header.stamp
        if stamp_src.sec == 0 and stamp_src.nanosec == 0:
            stamp_src = self.get_clock().now().to_msg()
        t = TransformStamped()
        tf_time = stamp_src
        tf_time.nanosec += 50000000
        if tf_time.nanosec >= 1000000000:
            tf_time.sec += 1
            tf_time.nanosec -= 1000000000
        t.header.stamp = tf_time
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.current_x
        t.transform.translation.y = self.current_y
        t.transform.translation.z = self.current_z
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        # Track visited cells and physically traversed edges inside the 15x15 arena
        if self.entered_arena and self.is_in_arena(self.current_x, self.current_y):
            cell = self.world_to_cell(self.current_x, self.current_y)
            cx, cy = self.cell_to_world(cell)
            if math.hypot(self.current_x - cx, self.current_y - cy) < 0.48:
                self.visited_cells.add(cell)
                if self.prev_cell is not None and self.prev_cell != cell:
                    if abs(self.prev_cell[0] - cell[0]) + abs(self.prev_cell[1] - cell[1]) == 1:
                        self.traversed_edges.add(self.edge_key(self.prev_cell, cell))
                self.prev_cell = cell

        # Append to live flight path
        if self.state in [DroneState.EXPLORE, DroneState.RTH, DroneState.TAKEOFF]:
            pose_stamped = PoseStamped()
            pose_stamped.header.stamp = self.get_clock().now().to_msg()
            pose_stamped.header.frame_id = "map"
            pose_stamped.pose = msg.pose.pose
            if len(self.path_msg.poses) == 0 or math.hypot(
                self.current_x - self.path_msg.poses[-1].pose.position.x,
                self.current_y - self.path_msg.poses[-1].pose.position.y,
            ) > 0.15:
                self.path_msg.poses.append(pose_stamped)
                if len(self.path_msg.poses) > 1500:
                    self.path_msg.poses.pop(0)
                self.path_pub.publish(self.path_msg)

    def tf02_callback(self, msg: LaserScan):
        """LiDAR 2: Downward ToF Rangefinder -> updates local altitude & publishes to PX4 EKF2."""
        if len(msg.ranges) == 0:
            return
        val = msg.ranges[0]
        if math.isnan(val):
            return

        if math.isinf(val):
            measured = max(0.05, self.current_z)
        elif msg.range_min <= val <= msg.range_max:
            measured = val if val <= 3.5 else max(0.05, self.current_z)
        elif val < msg.range_min:
            measured = max(0.04, self.current_z)
        else:
            measured = max(0.05, self.current_z)

        # Filter out downward ToF echoes off 0.76m survivor figures/room objects while airborne
        # so EKF2 height and low-altitude guard never mistake a survivor beneath the drone for floor rise.
        if (
            self.odom_received
            and self.current_z > 0.70
            and self.state in [DroneState.EXPLORE, DroneState.RTH, DroneState.HOVER]
            and measured < (self.current_z - 0.25)
        ):
            measured = max(measured, self.current_z - 0.05)

        self.ground_distance = measured
        self.last_tf02_time = self.get_clock().now()

        # Feed Downward ToF LiDAR directly into PX4 EKF2 (/fmu/in/distance_sensor)
        ds = DistanceSensor()
        ds.timestamp = self.px4_timestamp_us()
        ds.device_id = 197388
        ds.min_distance = float(msg.range_min)
        ds.max_distance = float(msg.range_max)
        ds.current_distance = float(max(msg.range_min, min(msg.range_max, measured)))
        ds.variance = 0.0025
        ds.signal_quality = 100
        ds.type = DistanceSensor.MAV_DISTANCE_SENSOR_LASER
        ds.h_fov = 0.02
        ds.v_fov = 0.02
        ds.q = [1.0, 0.0, 0.0, 0.0]
        ds.orientation = DistanceSensor.ROTATION_DOWNWARD_FACING
        ds.mode = DistanceSensor.MODE_ENABLED
        self.px4_distance_pub.publish(ds)

    def lidar_callback(self, msg: LaserScan):
        """LiDAR 1: 360-degree Horizontal 2D LiDAR Scan for sector tracking & grid mapping."""
        if len(msg.ranges) == 0:
            return

        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        self.latest_scan_ranges = list(msg.ranges)
        self.latest_scan_angle_min = float(angle_min)
        self.latest_scan_angle_inc = float(angle_inc)

        front_ranges = []
        front_core_ranges = []
        front_left_ranges = []
        front_right_ranges = []
        left_ranges = []
        right_ranges = []
        rear_ranges = []
        all_valid = []

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r < msg.range_min:
                continue
            r_clamped = min(r, msg.range_max)
            all_valid.append(r_clamped)

            angle = wrap_pi(angle_min + i * angle_inc)
            if -0.14 <= angle <= 0.14:
                front_core_ranges.append(r_clamped)
            if -0.26 <= angle <= 0.26:
                front_ranges.append(r_clamped)
            elif 0.26 < angle <= 0.85:
                front_left_ranges.append(r_clamped)
            elif -0.85 <= angle < -0.26:
                front_right_ranges.append(r_clamped)
            elif 0.85 < angle <= 2.20:
                left_ranges.append(r_clamped)
            elif -2.20 <= angle < -0.85:
                right_ranges.append(r_clamped)
            else:
                rear_ranges.append(r_clamped)

        self.front_dist = min(front_ranges) if front_ranges else msg.range_max
        self.front_core_dist = min(front_core_ranges) if front_core_ranges else msg.range_max
        self.front_left_dist = min(front_left_ranges) if front_left_ranges else msg.range_max
        self.front_right_dist = min(front_right_ranges) if front_right_ranges else msg.range_max
        self.left_dist = min(left_ranges) if left_ranges else msg.range_max
        self.right_dist = min(right_ranges) if right_ranges else msg.range_max
        self.rear_dist = min(rear_ranges) if rear_ranges else msg.range_max
        self.min_dist = min(all_valid) if all_valid else msg.range_max

        # Update live 15x15 LiDAR edge map when airborne
        effective_alt = self.ground_distance if 0.02 <= self.ground_distance <= 3.5 else self.current_z
        if effective_alt >= 0.65 and self.state in [DroneState.TAKEOFF, DroneState.EXPLORE, DroneState.RTH]:
            self.update_lidar_grid_map(msg)

    def imu_callback(self, msg: Imu):
        pass

    def initiate_rth(self, reason="Mission Completed"):
        """Initiates collision-free Return To Home via BFS shortest path back to outside Launch Pad."""
        if self.state in [DroneState.RTH, DroneState.LAND, DroneState.IDLE]:
            return
        self.get_logger().info(f"Initiating Collision-Free Return To Home (RTH): {reason}")
        self.rth_waypoints = []
        if self.entered_arena and self.is_in_arena(self.current_x, self.current_y):
            cur_cell = self.world_to_cell(self.current_x, self.current_y)
            path_cells = self.bfs_shortest_path(cur_cell, self.entry_cell)
            if path_cells:
                for cell in path_cells:
                    wx, wy = self.cell_to_world(cell)
                    self.rth_waypoints.append({
                        "x": wx,
                        "y": wy,
                        "desc": f"RTH Cell [{cell[0]}, {cell[1]}]",
                    })
            else:
                ex, ey = self.cell_to_world(self.entry_cell)
                self.rth_waypoints.append({"x": ex, "y": ey, "desc": "Entry Doorway [0, 0]"})
        self.rth_waypoints.append({"x": self.home_x, "y": self.home_y, "desc": "Outside Launch Area Pad"})
        self.rth_index = 0
        self.state = DroneState.RTH

    def survivors_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            survivors = data.get("survivors", [])
            self.survivors_count = len(survivors)

            new_marks = False
            for s in survivors:
                sid = s.get("id")
                cell = s.get("grid_cell", {})
                col = cell.get("col", max(0, min(14, int(math.floor(s.get("x", 0) + 7.5)))))
                row = cell.get("row", max(0, min(14, int(math.floor(s.get("y", 0) + 7.5)))))
                scell = (col, row)

                prev = self.marked_survivor_grids.get(sid)
                is_new = prev is None
                cell_changed = (prev is not None and (prev.get("col"), prev.get("row")) != scell)

                self.visited_cells.add(scell)

                if is_new or cell_changed:
                    self.marked_survivor_grids[sid] = {
                        "id": sid,
                        "name": s.get("name", f"Survivor S{sid}"),
                        "room": s.get("room", "Unknown"),
                        "col": col,
                        "row": row,
                        "grid_box": f"Grid [{col}, {row}] (1x1m)",
                        "center_x": -7.0 + col,
                        "center_y": -7.0 + row,
                        "bounds": [-7.5 + col, -6.5 + col, -7.5 + row, -6.5 + row],
                    }
                    new_marks = True
                    if is_new:
                        self.get_logger().info(
                            f"*** [1x1 GRID MARK CONFIRMED] Drone registered S{sid} on 2D Grid Cell "
                            f"[{col}, {row}] (Room: {s.get('room')}) ***"
                        )

            self.marked_survivor_cells = {(g["col"], g["row"]) for g in self.marked_survivor_grids.values()}
            if self.active_path and self.active_path[-1] in self.marked_survivor_cells:
                self.active_path = []

            if new_marks:
                grid_status = String()
                grid_status.data = json.dumps({
                    "count": len(self.marked_survivor_grids),
                    "marked_grid_cells": list(self.marked_survivor_grids.values()),
                })
                self.marked_grid_pub.publish(grid_status)

            if len(self.marked_survivor_grids) >= 6:
                self.get_logger().info(
                    f"All {len(self.marked_survivor_grids)}/6 survivors marked on 1x1m grid!",
                    throttle_duration_sec=15.0,
                )
                if self.stop_on_all_survivors and self.state == DroneState.EXPLORE:
                    self.initiate_rth("All 6 survivors localized")
        except Exception:
            pass

    def cmd_callback(self, msg: String):
        """Processes high-level GCS / Operator commands."""
        command = msg.data.strip().lower()
        self.get_logger().info(f"Operator Command Received: '{command}'")

        if command == "takeoff":
            if self.state in [DroneState.IDLE, DroneState.LAND]:
                self.takeoff_stable_count = 0
                self.state = DroneState.TAKEOFF
        elif command == "hover":
            self.hover_hold_ned = [self.px4_pos_n, self.px4_pos_e, self.ned_z_ground - self.target_alt]
            self.hover_yaw_ned = self.px4_heading
            self.state = DroneState.HOVER
        elif command == "explore":
            if self.state in [DroneState.IDLE, DroneState.LAND]:
                self.takeoff_stable_count = 0
                self.state = DroneState.TAKEOFF
            else:
                self.state = DroneState.EXPLORE
        elif command == "rth":
            self.initiate_rth("Operator Command")
        elif command == "land":
            self.hover_hold_ned = [self.px4_pos_n, self.px4_pos_e, self.px4_pos_d]
            self.hover_yaw_ned = self.px4_heading
            self.state = DroneState.LAND
        elif command in ["stop", "abort"]:
            self.hover_hold_ned = [self.px4_pos_n, self.px4_pos_e, self.px4_pos_d]
            self.hover_yaw_ned = self.px4_heading
            self.state = DroneState.HOVER
        else:
            self.get_logger().warn(f"Unknown command: '{command}'")

    # -------------------------------------------------------------
    # PX4 Arming & Offboard Engagement
    # -------------------------------------------------------------
    def ensure_px4_offboard_armed(self) -> bool:
        if not (self.px4_local_pos_received and self.px4_xy_valid and self.px4_z_valid and self.origin_aligned):
            self.get_logger().info(
                "Waiting for PX4 EKF2 local position lock (ToF + Odometry)...",
                throttle_duration_sec=2.0,
            )
            return False

        if self.offboard_setpoint_counter < 10:
            self.offboard_setpoint_counter += 1
            return False

        now_ns = self.get_clock().now().nanoseconds
        in_offboard = (self.px4_nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        if (not in_offboard or not self.px4_armed) and (now_ns - self.last_arm_cmd_ns > 400_000_000):
            self.last_arm_cmd_ns = now_ns
            if not in_offboard:
                self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            else:
                self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            self.get_logger().info(
                f"Requesting PX4 OFFBOARD + ARM (armed={self.px4_armed}, nav_state={self.px4_nav_state})...",
                throttle_duration_sec=2.0,
            )
        return self.px4_armed and in_offboard

    # -------------------------------------------------------------
    # LiDAR Navigation & PX4 Setpoint Generation
    # -------------------------------------------------------------
    def enu_to_ned_xy(self, x_enu: float, y_enu: float):
        n_ned = y_enu - self.ned_to_enu_y_offset
        e_ned = x_enu - self.ned_to_enu_x_offset
        return n_ned, e_ned

    def publish_lidar_nav_setpoint(self, target_x: float, target_y: float, target_z_ned: float,
                                   speed_cap: float = None, seg_start=None):
        """Commands PX4 Offboard position control along the exact 1m corridor centerline
        with smooth LiDAR deceleration & wall-clearance bias (eliminates lateral zig-zag)."""
        dx = target_x - self.current_x
        dy = target_y - self.current_y
        dist = math.hypot(dx, dy)
        target_yaw_enu = math.atan2(dy, dx)
        yaw_diff = wrap_pi(target_yaw_enu - self.current_yaw)

        # Slew yaw setpoint smoothly (max 0.90 rad/s = 0.045 rad per 50ms tick) so yaw torque never spikes Z
        yaw_err_cmd = wrap_pi(target_yaw_enu - self.cmd_yaw_enu)
        max_yaw_step = 0.045
        if abs(yaw_err_cmd) <= max_yaw_step:
            self.cmd_yaw_enu = target_yaw_enu
        else:
            step_dir = self.turn_dir if (self.turn_dir is not None and abs(yaw_err_cmd) > 2.35) else (1.0 if yaw_err_cmd >= 0.0 else -1.0)
            self.cmd_yaw_enu = wrap_pi(self.cmd_yaw_enu + step_dir * max_yaw_step)
        yaw_ned = wrap_pi(math.pi / 2.0 - self.cmd_yaw_enu)

        # Emergency front obstacle back-off
        if self.front_dist < self.emerg_dist:
            self.turn_hold_pos = None
            self.turn_dir = None
            self.turn_aligned_seg = None
            self.v_cmd_smooth = 0.0
            v_back_x = -0.16 * math.cos(self.current_yaw)
            v_back_y = -0.16 * math.sin(self.current_yaw)
            yawspeed_ned = -0.45 if self.left_dist > self.right_dist else 0.45
            self.publish_offboard_control_mode(position=True, velocity=True)
            self.publish_trajectory_setpoint(
                [float('nan'), float('nan'), target_z_ned],
                [v_back_y, v_back_x, float('nan')],
                float('nan'),
                yawspeed_ned,
            )
            return

        # Hold turn spot with hysteresis: enter at |yaw_diff| > 0.35, exit ONLY once aligned AND yaw rate damped
        seg_key = (round(target_x, 2), round(target_y, 2))
        if self.turn_aligned_seg != seg_key:
            need_turn = (abs(yaw_diff) > 0.35) if self.turn_hold_pos is None else (abs(yaw_diff) > 0.18 or abs(self.current_wz) > 0.30)
            if need_turn and dist > 0.45:
                self.v_cmd_smooth = 0.0
                if self.turn_hold_pos is None:
                    if seg_start is not None:
                        cx_ref, cy_ref = seg_start
                    else:
                        cur_c, cur_r = self.world_to_cell(self.current_x, self.current_y)
                        cx_ref, cy_ref = self.cell_to_world((cur_c, cur_r))
                    dx_ref = self.current_x - cx_ref
                    dy_ref = self.current_y - cy_ref
                    off = math.hypot(dx_ref, dy_ref)
                    if off > 0.20:
                        hx = cx_ref + 0.20 * (dx_ref / off)
                        hy = cy_ref + 0.20 * (dy_ref / off)
                    else:
                        hx, hy = self.current_x, self.current_y
                    self.turn_hold_pos = (hx, hy)
                    self.turn_dir = 1.0 if yaw_err_cmd >= 0.0 else -1.0
                hx, hy = self.turn_hold_pos
                hold_n, hold_e = self.enu_to_ned_xy(hx, hy)
                self.publish_offboard_control_mode(position=True, velocity=False)
                self.publish_trajectory_setpoint(
                    [hold_n, hold_e, target_z_ned],
                    [float('nan'), float('nan'), float('nan')],
                    yaw_ned,
                )
                return
            self.turn_aligned_seg = seg_key
        self.turn_hold_pos = None
        self.turn_dir = None

        # Project drone onto continuous segment seg_start -> (target_x, target_y) with smooth velocity ramp
        effective_max = self.max_speed if speed_cap is None else min(self.max_speed, speed_cap)
        rem = math.hypot(target_x - self.current_x, target_y - self.current_y)
        if rem < 0.90:
            effective_max = min(effective_max, max(0.22, 0.42 * rem + 0.08))
        lead_dist = min(0.38, max(0.20, 0.65 * effective_max))
        if self.front_dist < self.wall_safety:
            slow_ratio = max(0.45, (self.front_dist - 0.25) / max(0.05, self.wall_safety - 0.25))
            lead_dist *= slow_ratio

        if seg_start is not None:
            sx, sy = seg_start
            seg_dx = target_x - sx
            seg_dy = target_y - sy
            seg_len = math.hypot(seg_dx, seg_dy)
            if seg_len > 0.05:
                ux, uy = seg_dx / seg_len, seg_dy / seg_len
                proj = max(0.0, min(seg_len, (self.current_x - sx) * ux + (self.current_y - sy) * uy))
                carrot_s = min(seg_len, proj + lead_dist)
                cx_enu = sx + carrot_s * ux
                cy_enu = sy + carrot_s * uy
            else:
                ux, uy = math.cos(target_yaw_enu), math.sin(target_yaw_enu)
                cx_enu, cy_enu = target_x, target_y
        else:
            ux, uy = math.cos(target_yaw_enu), math.sin(target_yaw_enu)
            if dist > lead_dist and dist > 0.05:
                cx_enu = self.current_x + lead_dist * (dx / dist)
                cy_enu = self.current_y + lead_dist * (dy / dist)
            else:
                cx_enu, cy_enu = target_x, target_y

        # Smooth proportional LiDAR lateral bias applied perpendicular to corridor segment
        lat_bias = 0.0
        if self.left_dist < 0.38:
            lat_bias -= min(0.14, 0.7 * (0.38 - self.left_dist))
        if self.right_dist < 0.38:
            lat_bias += min(0.14, 0.7 * (0.38 - self.right_dist))
        if lat_bias != 0.0:
            cx_enu += -lat_bias * uy
            cy_enu += lat_bias * ux

        carrot_n, carrot_e = self.enu_to_ned_xy(cx_enu, cy_enu)
        desired_spd = min(effective_max, max(0.14, 0.60 * rem))
        if desired_spd > self.v_cmd_smooth:
            self.v_cmd_smooth = min(desired_spd, self.v_cmd_smooth + 0.028)
        else:
            self.v_cmd_smooth = max(desired_spd, self.v_cmd_smooth - 0.045)
        vx_ff_ned = self.v_cmd_smooth * uy
        vy_ff_ned = self.v_cmd_smooth * ux
        self.publish_offboard_control_mode(position=True, velocity=True)
        self.publish_trajectory_setpoint(
            [carrot_n, carrot_e, target_z_ned],
            [vx_ff_ned, vy_ff_ned, 0.0],
            yaw_ned,
        )

    def compute_lidar_velocity_setpoint(self, target_x: float, target_y: float, speed_cap: float = None):
        """Computes collision-aware body-frame cruise + LiDAR corridor centering velocities,
        then transforms them to PX4 Local NED velocity + yaw setpoints (altitude handled by PX4)."""
        dx = target_x - self.current_x
        dy = target_y - self.current_y
        dist = math.hypot(dx, dy)

        target_yaw_enu = math.atan2(dy, dx)
        yaw_diff = wrap_pi(target_yaw_enu - self.current_yaw)
        effective_max = self.max_speed if speed_cap is None else min(self.max_speed, speed_cap)

        # Turn in place at intersection centers before entering perpendicular 1m corridors
        if abs(yaw_diff) > 0.40:
            v_fwd = 0.0
        else:
            desired_speed = min(effective_max, max(0.14, 0.70 * dist))
            heading_factor = max(0.25, math.cos(yaw_diff))
            min_fwd_diag = min(self.front_dist, self.front_left_dist + 0.06, self.front_right_dist + 0.06)
            if min_fwd_diag < self.wall_safety:
                slowdown = max(0.18, (min_fwd_diag - 0.30) / max(0.05, (self.wall_safety - 0.30)))
                v_fwd = max(0.08, desired_speed * heading_factor * slowdown)
            else:
                v_fwd = max(0.14, desired_speed * heading_factor)

        # Lateral corridor centering strictly when BOTH sides are 1m corridor walls (< 0.65m)
        # (Prevents veering toward an open room/junction on one side!)
        v_lat = 0.0
        if self.left_dist < 0.65 and self.right_dist < 0.65:
            corridor_err = self.left_dist - self.right_dist
            v_lat = max(-0.18, min(0.18, 0.50 * corridor_err))

        # Diagonal corner-post repulsion (prevents clipping door frames & 90-deg corners)
        if self.front_left_dist < 0.42:
            v_lat -= min(0.22, 1.1 * (0.42 - self.front_left_dist))
        if self.front_right_dist < 0.42:
            v_lat += min(0.22, 1.1 * (0.42 - self.front_right_dist))

        # Strong side-wall repulsion buffer (keeps drone >= 0.38m from corridor walls)
        if self.left_dist < 0.38:
            v_lat = min(v_lat, -max(0.14, 1.3 * (0.38 - self.left_dist)))
        elif self.right_dist < 0.38:
            v_lat = max(v_lat, max(0.14, 1.3 * (0.38 - self.right_dist)))

        v_lat = max(-0.25, min(0.25, v_lat))

        # Emergency front obstacle back-off
        yawspeed_ned = float('nan')
        if self.front_dist < self.emerg_dist:
            v_fwd = -0.16
            yawspeed_ned = -0.50 if self.left_dist > self.right_dist else 0.50
            yaw_ned = float('nan')
        else:
            yaw_ned = wrap_pi(math.pi / 2.0 - target_yaw_enu)

        # Rotate body FLU (v_fwd, v_lat) -> Arena ENU -> PX4 Local NED
        vx_enu = v_fwd * math.cos(self.current_yaw) - v_lat * math.sin(self.current_yaw)
        vy_enu = v_fwd * math.sin(self.current_yaw) + v_lat * math.cos(self.current_yaw)
        vx_ned = vy_enu
        vy_ned = vx_enu

        return vx_ned, vy_ned, yaw_ned, yawspeed_ned

    # -------------------------------------------------------------
    # Main Control Loop (20 Hz)
    # -------------------------------------------------------------
    def control_loop(self):
        self.publish_telemetry_heartbeat()
        effective_alt = self.ground_distance if 0.02 <= self.ground_distance <= 3.5 else max(0.05, self.current_z)
        safe_target_alt = min(self.target_alt, 1.60)
        target_z_ned = self.ned_z_ground - safe_target_alt
        if effective_alt > 1.65:
            target_z_ned = self.ned_z_ground - 1.22

        if self.state == DroneState.IDLE:
            self.current_sector_desc = "Outside Launch Pad (IDLE)"
            self.publish_offboard_control_mode(position=True, velocity=False)
            hold_n, hold_e = self.enu_to_ned_xy(self.home_x, self.home_y)
            self.publish_trajectory_setpoint(
                [hold_n, hold_e, self.ned_z_ground],
                [float('nan'), float('nan'), float('nan')],
                self.hover_yaw_ned,
            )
            return

        if self.state == DroneState.TAKEOFF:
            self.current_sector_desc = "Takeoff from Launch Area"
            hold_n, hold_e = self.enu_to_ned_xy(self.home_x, self.home_y)
            if self.px4_armed and effective_alt < (safe_target_alt - 0.25):
                # Velocity-assisted climb cuts ground-spool lag while holding launch XY
                self.publish_offboard_control_mode(position=True, velocity=True)
                self.publish_trajectory_setpoint(
                    [hold_n, hold_e, float('nan')],
                    [float('nan'), float('nan'), -0.75],
                    self.hover_yaw_ned,
                )
            else:
                self.publish_offboard_control_mode(position=True, velocity=False)
                self.publish_trajectory_setpoint(
                    [hold_n, hold_e, target_z_ned],
                    [float('nan'), float('nan'), float('nan')],
                    self.hover_yaw_ned,
                )

            if not self.ensure_px4_offboard_armed():
                return

            self.get_logger().info(
                f"PX4 TAKEOFF in progress: ToF alt={effective_alt:.2f}m / {safe_target_alt:.2f}m",
                throttle_duration_sec=2.0,
            )

            if abs(safe_target_alt - effective_alt) < 0.18 and effective_alt >= (safe_target_alt - 0.18):
                self.takeoff_stable_count += 1
                if self.takeoff_stable_count > 8:
                    self.get_logger().info(
                        f"PX4 cruising altitude reached ({effective_alt:.2f} m). Entering arena via doorway (-7.0, -7.5)..."
                    )
                    self.entered_arena = False
                    self.active_path = []
                    self.cmd_yaw_enu = self.current_yaw
                    self.state = DroneState.EXPLORE
            else:
                self.takeoff_stable_count = 0
            return

        if self.state == DroneState.HOVER:
            self.current_sector_desc = "Position Hold (HOVER)"
            self.publish_offboard_control_mode(position=True, velocity=False)
            self.publish_trajectory_setpoint(
                [self.hover_hold_ned[0], self.hover_hold_ned[1], target_z_ned],
                [float('nan'), float('nan'), float('nan')],
                self.hover_yaw_ned,
            )
            return

        if self.state == DroneState.EXPLORE:
            if not self.ensure_px4_offboard_armed():
                self.publish_offboard_control_mode(position=True, velocity=False)
                self.publish_trajectory_setpoint(
                    [self.px4_pos_n, self.px4_pos_e, target_z_ned],
                    [float('nan'), float('nan'), float('nan')],
                    self.hover_yaw_ned,
                )
                return

            # Check true altitude (odom Z fallback prevents freezing when downward ToF crosses a 0.76m survivor)
            safety_alt = max(effective_alt, self.current_z) if self.odom_received else effective_alt
            if safety_alt < 0.65:
                self.publish_offboard_control_mode(position=True, velocity=False)
                hold_n, hold_e = self.enu_to_ned_xy(self.current_x, self.current_y)
                self.publish_trajectory_setpoint(
                    [hold_n, hold_e, target_z_ned],
                    [float('nan'), float('nan'), float('nan')],
                    wrap_pi(math.pi / 2.0 - self.current_yaw),
                )
                return

            # Step 1: Enter arena cleanly from outside Launch Area (-7.0, -8.1) through doorway (-7.0, -7.5) -> cell (0,0)
            if not self.entered_arena:
                ex, ey = self.cell_to_world(self.entry_cell)
                self.current_sector_desc = "Entering Arena Doorway [0, 0]"
                if math.hypot(ex - self.current_x, ey - self.current_y) < 0.25:
                    self.entered_arena = True
                    self.visited_cells.add(self.entry_cell)
                    self.prev_cell = self.entry_cell
                    self.seg_origin_cell = self.entry_cell
                    self.get_logger().info("Entered 15x15 arena! Starting live 360° LiDAR frontier exploration...")
                else:
                    self.publish_lidar_nav_setpoint(
                        ex, ey, target_z_ned, seg_start=(self.home_x, self.home_y)
                    )
                    return

            # Step 2: Live LiDAR Frontier Exploration via minimum-turn BFS over LiDAR-confirmed open edges
            cur_cell = self.world_to_cell(self.current_x, self.current_y)
            while self.active_path:
                nxt_wx, nxt_wy = self.cell_to_world(self.active_path[0])
                is_turn_next = True
                if len(self.active_path) >= 2:
                    c0, r0 = self.active_path[0]
                    c1, r1 = self.active_path[1]
                    d_in = (c0 - self.seg_origin_cell[0], r0 - self.seg_origin_cell[1])
                    d_out = (c1 - c0, r1 - r0)
                    if d_in == d_out or d_in == (0, 0):
                        is_turn_next = False
                arrive_thresh = 0.22 if is_turn_next else 0.32
                dist_wp = math.hypot(nxt_wx - self.current_x, nxt_wy - self.current_y)
                if dist_wp < arrive_thresh:
                    self.visited_cells.add(self.active_path[0])
                    self.seg_origin_cell = self.active_path[0]
                    self.active_path.pop(0)
                else:
                    break

            # Mark fully LiDAR-resolved cells clearly swept straight ahead by the front camera as visited
            self._update_camera_inspected_cells(cur_cell)
            if self.active_path and all(c in self.visited_cells for c in self.active_path):
                self.active_path = []
                self.blocked_front_ticks = 0

            # Immediate closed-path & front-wall checks before stepping toward blocked walls or dead ends
            if self._invalidate_blocked_active_path(cur_cell):
                self.blocked_front_ticks = 0
                self.get_logger().info("[LIDAR REPLAN] Upcoming edge closed by LiDAR; rerouting...")

            if self.active_path:
                nxt = self.active_path[0]
                if abs(cur_cell[0] - nxt[0]) + abs(cur_cell[1] - nxt[1]) == 1:
                    cx, cy = self.cell_to_world(cur_cell)
                    nx, ny = self.cell_to_world(nxt)
                    ux, uy = nx - cx, ny - cy
                    along = (self.current_x - cx) * ux + (self.current_y - cy) * uy
                    perp = -(self.current_x - cx) * uy + (self.current_y - cy) * ux
                    edge_yaw = math.atan2(uy, ux)
                    yaw_err = abs(wrap_pi(edge_yaw - self.current_yaw))
                    ek = self.edge_key(cur_cell, nxt)

                    if (
                        ek not in self.traversed_edges
                        and abs(perp) < 0.24
                        and yaw_err < 0.24
                        and self.front_core_dist < 0.78
                        and (along + self.front_core_dist) < 0.72
                    ):
                        self.blocked_front_ticks += 1
                        if self.blocked_front_ticks >= 4:
                            self.confirmed_closed_edges.add(ek)
                            self.wall_votes[ek] = max(
                                self.wall_votes.get(ek, 0) + 10,
                                self.open_votes.get(ek, 0) + 12,
                            )
                            self.active_path = []
                            self.blocked_front_ticks = 0
                            self.stuck_ticks = 0
                            self.get_logger().info(
                                f"[LIDAR WALL] Edge {ek} blocked ahead (core={self.front_core_dist:.2f}m); rerouting immediately."
                            )
                    else:
                        self.blocked_front_ticks = 0

                    if (
                        self.active_path
                        and nxt not in self.visited_cells
                        and nxt not in self.marked_survivor_cells
                    ):
                        dist_to_nxt = math.hypot(nx - self.current_x, ny - self.current_y)
                        ang_to_nxt = math.atan2(ny - self.current_y, nx - self.current_x)
                        cam_err = abs(wrap_pi(ang_to_nxt - self.current_yaw))
                        if (
                            0.55 <= dist_to_nxt <= 1.35
                            and cam_err < 0.25
                            and abs(self.current_wz) < 0.35
                            and self.front_core_dist > 0.72
                            and self._is_lidar_confirmed_dead_end(nxt, cur_cell)
                        ):
                            ticks = self.dead_end_look_ticks.get(nxt, 0) + 1
                            self.dead_end_look_ticks[nxt] = ticks
                            if ticks >= 12:
                                self.visited_cells.add(nxt)
                                self.dead_end_look_ticks.pop(nxt, None)
                                self.active_path = []
                                self.blocked_front_ticks = 0
                                self.get_logger().info(
                                    f"[DEAD-END SKIP] Cell {nxt} inspected via front camera & sealed on 3 sides; skipping entry."
                                )
                        else:
                            self.dead_end_look_ticks.pop(nxt, None)
                else:
                    self.blocked_front_ticks = 0
            else:
                self.blocked_front_ticks = 0

            if not self.active_path:
                plan = self.bfs_to_nearest_unvisited(cur_cell)
                if (plan is None or len(plan) == 0) and len(self.visited_cells) < 200 and self.wall_decay_attempts < 3:
                    if self.decay_uncertain_walls():
                        self.wall_decay_attempts += 1
                        plan = self.bfs_to_nearest_unvisited(cur_cell)
                if plan is None or len(plan) == 0:
                    self.get_logger().info(
                        f"LiDAR Exploration complete ({len(self.visited_cells)}/225 cells explored)! Returning to Launch Pad."
                    )
                    self.initiate_rth("15x15 LiDAR Exploration Complete")
                    return
                self.wall_decay_attempts = 0
                self.seg_origin_cell = cur_cell
                self.active_path = plan

            # Extend straight open corridor ahead so 1-step frontier plans don't brake at every grid cell
            while self.active_path and len(self.active_path) < 6:
                tail = self.active_path[-1]
                prev_node = self.active_path[-2] if len(self.active_path) >= 2 else self.seg_origin_cell
                dc = tail[0] - prev_node[0]
                dr = tail[1] - prev_node[1]
                if abs(dc) + abs(dr) != 1:
                    break
                nxt_straight = (tail[0] + dc, tail[1] + dr)
                if (
                    nxt_straight not in self.visited_cells
                    and nxt_straight not in self.marked_survivor_cells
                    and nxt_straight not in self.active_path
                    and self.is_edge_open(tail, nxt_straight)
                ):
                    self.active_path.append(nxt_straight)
                else:
                    break

            target_cell = self.active_path[0]
            tx, ty = self.cell_to_world(target_cell)
            self.current_sector_desc = f"LiDAR Frontier -> Grid [{target_cell[0]}, {target_cell[1]}]"

            approaching_turn = True
            if len(self.active_path) >= 2:
                c0, r0 = self.active_path[0]
                c1, r1 = self.active_path[1]
                if (c0 - self.seg_origin_cell[0], r0 - self.seg_origin_cell[1]) == (c1 - c0, r1 - r0):
                    approaching_turn = False
            speed_cap = 0.42 if approaching_turn else self.max_speed

            # Active Anti-Stuck Monitor & Dynamic Wall Re-plan (ignore intentional in-place yaw turns)
            target_yaw_enu = math.atan2(ty - self.current_y, tx - self.current_x)
            turning_in_place = (abs(wrap_pi(target_yaw_enu - self.current_yaw)) > 0.28 and math.hypot(tx - self.current_x, ty - self.current_y) > 0.45)
            dist_moved = math.hypot(self.current_x - self.stuck_check_pos[0], self.current_y - self.stuck_check_pos[1])
            if turning_in_place:
                self.stuck_ticks = 0
                self.stuck_check_pos = (self.current_x, self.current_y)
            elif dist_moved < 0.08:
                self.stuck_ticks += 1
            else:
                self.stuck_ticks = 0
                self.stuck_recovery_cycles = 0
                self.stuck_check_pos = (self.current_x, self.current_y)

            if self.in_recovery:
                self.recovery_ticks -= 1
                if self.recovery_ticks <= 0:
                    self.in_recovery = False
                    self.active_path = []  # Re-plan from current position
                else:
                    v_back_x = -0.15 * math.cos(self.current_yaw)
                    v_back_y = -0.15 * math.sin(self.current_yaw)
                    yawspeed_ned = -0.55 if self.left_dist > self.right_dist else 0.55
                    self.publish_offboard_control_mode(position=True, velocity=True)
                    self.publish_trajectory_setpoint(
                        [float('nan'), float('nan'), target_z_ned],
                        [v_back_y, v_back_x, float('nan')],
                        float('nan'),
                        yawspeed_ned,
                    )
                    return

            if self.stuck_ticks > 40:
                # If blocked while facing target_cell, force edge closed and re-plan via BFS
                if abs(wrap_pi(target_yaw_enu - self.current_yaw)) < 0.5 and self.front_dist < 0.52:
                    if abs(cur_cell[0] - target_cell[0]) + abs(cur_cell[1] - target_cell[1]) == 1:
                        ek = self.edge_key(cur_cell, target_cell)
                        self.confirmed_closed_edges.add(ek)
                        self.wall_votes[ek] = max(
                            self.wall_votes.get(ek, 0) + 10,
                            self.open_votes.get(ek, 0) + 12,
                        )
                        self.get_logger().warn(f"[LIDAR REPLAN] Edge {ek} blocked (front={self.front_dist:.2f}m), re-routing...")
                        self.active_path = []
                        self.stuck_ticks = 0
                        return
                self.stuck_recovery_cycles += 1
                self.stuck_ticks = 0
                self.in_recovery = True
                self.recovery_ticks = 14

            # Aim continuously toward the end of the straight run in active_path so carrot never stalls per cell
            straight_end_cell = self.active_path[0]
            if len(self.active_path) >= 2:
                d0 = (self.active_path[0][0] - self.seg_origin_cell[0], self.active_path[0][1] - self.seg_origin_cell[1])
                if abs(d0[0]) + abs(d0[1]) == 1:
                    for k in range(1, len(self.active_path)):
                        dk = (self.active_path[k][0] - self.active_path[k - 1][0], self.active_path[k][1] - self.active_path[k - 1][1])
                        if dk == d0:
                            straight_end_cell = self.active_path[k]
                        else:
                            break
            tx, ty = self.cell_to_world(straight_end_cell)
            seg_start = self.cell_to_world(self.seg_origin_cell)
            self.publish_lidar_nav_setpoint(tx, ty, target_z_ned, speed_cap=speed_cap, seg_start=seg_start)
            return

        if self.state == DroneState.RTH:
            dist_to_home = math.hypot(self.home_x - self.current_x, self.home_y - self.current_y)
            if dist_to_home < 0.25 or not self.rth_waypoints or self.rth_index >= len(self.rth_waypoints):
                if dist_to_home < 0.30:
                    self.get_logger().info("Arrived at Outside Launch Area! Commencing PX4 precision auto-landing...")
                    hold_n, hold_e = self.enu_to_ned_xy(self.home_x, self.home_y)
                    self.hover_hold_ned = [hold_n, hold_e, self.px4_pos_d]
                    self.hover_yaw_ned = wrap_pi(math.pi / 2.0 - self.current_yaw)
                    self.state = DroneState.LAND
                    return
                target_wp = {"x": self.home_x, "y": self.home_y, "desc": "Outside Launch Area Pad"}
            else:
                target_wp = self.rth_waypoints[self.rth_index]

            self.current_sector_desc = target_wp["desc"]
            dist = math.hypot(target_wp["x"] - self.current_x, target_wp["y"] - self.current_y)
            threshold = 0.22
            if dist < threshold:
                self.rth_index += 1
                if self.rth_index >= len(self.rth_waypoints):
                    self.get_logger().info("Arrived at Outside Launch Area! Commencing precision auto-landing...")
                    hold_n, hold_e = self.enu_to_ned_xy(self.home_x, self.home_y)
                    self.hover_hold_ned = [hold_n, hold_e, self.px4_pos_d]
                    self.hover_yaw_ned = wrap_pi(math.pi / 2.0 - self.current_yaw)
                    self.state = DroneState.LAND
                    return
                target_wp = self.rth_waypoints[self.rth_index]

            seg_start = (
                (self.rth_waypoints[self.rth_index - 1]["x"], self.rth_waypoints[self.rth_index - 1]["y"])
                if self.rth_index > 0
                else (self.cell_to_world(self.world_to_cell(self.current_x, self.current_y)) if self.is_in_arena(self.current_x, self.current_y) else None)
            )
            self.publish_lidar_nav_setpoint(target_wp["x"], target_wp["y"], target_z_ned, speed_cap=0.48, seg_start=seg_start)
            return

        if self.state == DroneState.LAND:
            self.current_sector_desc = "Precision Landing on Launch Pad"
            # PX4 MulticopterLandDetector requires finite velocity[2] >= 1.1*LNDMC_Z_VEL_MAX (~0.275 m/s) to set landed=True
            descent_vz_ned = 0.35 if effective_alt > 0.24 else 0.48
            self.publish_offboard_control_mode(position=True, velocity=True)
            self.publish_trajectory_setpoint(
                [self.hover_hold_ned[0], self.hover_hold_ned[1], float('nan')],
                [float('nan'), float('nan'), descent_vz_ned],
                self.hover_yaw_ned,
            )

            if self.px4_landed:
                if self.px4_armed:
                    now_ns = self.get_clock().now().nanoseconds
                    if now_ns - self.last_arm_cmd_ns > 400_000_000:
                        self.last_arm_cmd_ns = now_ns
                        self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
                else:
                    self.get_logger().info("Touchdown confirmed on Launch Pad. PX4 disarmed -> IDLE.")
                    self.state = DroneState.IDLE
            return

    def publish_status(self):
        effective_alt = self.ground_distance if self.ground_distance > 0.06 else self.current_z
        if self.is_in_arena(self.current_x, self.current_y):
            grid_col, grid_row = self.world_to_cell(self.current_x, self.current_y)
            grid_label = f"Grid [{grid_col}, {grid_row}] (1x1m)"
        else:
            grid_label = "Outside Launch Area"

        if self.state == DroneState.RTH and self.rth_waypoints:
            tour_info = {
                "waypoint": f"RTH {min(self.rth_index + 1, len(self.rth_waypoints))}/{len(self.rth_waypoints)}",
                "sector": self.current_sector_desc,
            }
        else:
            tour_info = {
                "waypoint": f"{len(self.visited_cells)}/225 cells",
                "sector": self.current_sector_desc,
            }

        status_data = {
            "state": self.state,
            "flight_controller": "PX4_SITL",
            "px4_armed": self.px4_armed,
            "px4_nav_state": self.px4_nav_state,
            "px4_landed": self.px4_landed,
            "altitude_tf02_m": round(effective_alt, 2),
            "target_altitude_m": self.target_alt,
            "tour": tour_info,
            "position": {
                "x": round(self.current_x, 2),
                "y": round(self.current_y, 2),
                "z": round(self.current_z, 2),
                "yaw_deg": round(math.degrees(self.current_yaw), 1),
                "grid_box": grid_label,
            },
            "speed": {
                "vx": round(self.linear_vel_x, 2),
                "vy": round(self.linear_vel_y, 2),
            },
            "marked_survivor_grid_count": len(self.marked_survivor_grids),
            "lidar_clearance": {
                "front_m": round(self.front_dist, 2),
                "left_m": round(self.left_dist, 2),
                "right_m": round(self.right_dist, 2),
                "rear_m": round(self.rear_dist, 2),
                "min_m": round(self.min_dist, 2),
            },
        }
        msg = String()
        msg.data = json.dumps(status_data)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PX4AutonomyController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as e:
        node.get_logger().error(f"Controller exception: {e}")
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
