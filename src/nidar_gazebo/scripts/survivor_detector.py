#!/usr/bin/env python3
"""
Autonomous Vision + LiDAR Survivor Detection & Localization Node for NIDAR AirMouse
-----------------------------------------------------------------------------------
Zero hardcoded survivor coordinates:
- Segments candidate survivor figures & red base rings directly from /camera/image_raw (HSV)
- Projects pixel coordinates through full 3D drone attitude (/odom quaternion + 0.45 rad mount pitch)
  to estimate real-world (x, y) coordinates on the arena floor
- Verifies unobstructed 2D LiDAR (/scan) line-of-sight (no false positives through 2.44m walls)
- Tracks multi-frame clusters across approach frames, assigns S1, S2, ... dynamically,
  computes 1m x 1m grid boxes, and publishes markers + annotated video stream
"""

import json
import math
import time
import traceback
import cv2
import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float):
    """Converts unit quaternion (x, y, z, w) to 3x3 body-to-world rotation matrix."""
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


class SurvivorDetectorNode(Node):
    def __init__(self):
        super().__init__('survivor_detector')
        self.bridge = CvBridge()

        # Live Drone 3D Pose State from /odom
        self.drone_x = -7.0
        self.drone_y = -8.1
        self.drone_z = 0.12
        self.drone_yaw = math.pi / 2.0
        self.drone_rot = quat_to_rot_matrix(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        self.odom_received = False
        self.latest_scan = None

        # Zero hardcoded survivor coordinates: dynamically discovered clusters & committed detections
        self.pending_candidates = []  # [{"x", "y", "hits", "first_ts", "last_ts", "best_dist"}]
        self.detected_survivors = {}  # key = sequential id (1, 2, ...), value = dict
        self.cluster_merge_radius = 1.35

        # Camera calibration matching px5_drone/model.sdf front_camera
        self.cam_offset_b = (0.18, 0.0, 0.02)
        self.cam_pitch_rad = 0.45
        self.cam_hfov_rad = 1.5708

        # Latched QoS Profile for Maps and Visual Markers
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publishers
        self.marker_pub = self.create_publisher(MarkerArray, '/survivor_markers', map_qos)
        self.survivors_pub = self.create_publisher(String, '/drone/survivors', 10)
        self.annotated_img_pub = self.create_publisher(Image, '/drone/camera/annotated', 10)
        self.grid_map_pub = self.create_publisher(OccupancyGrid, '/drone/survivor_grid_map', map_qos)

        # Subscribers
        self.image_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        # Periodic Map Marker & Status Publisher (1 Hz)
        self.timer = self.create_timer(1.0, self.publish_survivor_data)

        self.get_logger().info(
            "Autonomous Survivor Detector Online (Pure Vision + 3D Ray Projection + 2D LiDAR LOS, Zero Hardcoded Coords)"
        )

    def odom_callback(self, msg: Odometry):
        self.odom_received = True
        self.drone_x = float(msg.pose.pose.position.x)
        self.drone_y = float(msg.pose.pose.position.y)
        self.drone_z = float(msg.pose.pose.position.z)

        q = msg.pose.pose.orientation
        self.drone_rot = quat_to_rot_matrix(float(q.x), float(q.y), float(q.z), float(q.w))
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.drone_yaw = math.atan2(siny_cosp, cosy_cosp)

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def has_line_of_sight(self, bearing_rad: float, target_dist: float) -> bool:
        """Verifies via 2D LiDAR (/scan) that ALL rays in a +/-2.5 deg cone toward the
        estimated target position are unobstructed by 2.44m walls."""
        scan = self.latest_scan
        if scan is None or not scan.ranges or scan.angle_increment == 0.0:
            return False

        half_win = 0.044
        idx_center = int(round((bearing_rad - scan.angle_min) / scan.angle_increment))
        idx_span = max(1, int(math.ceil(half_win / abs(scan.angle_increment))))
        n = len(scan.ranges)

        checked = 0
        for offset in range(-idx_span, idx_span + 1):
            idx = (idx_center + offset) % n
            r = scan.ranges[idx]
            if math.isnan(r):
                continue
            checked += 1
            if not math.isinf(r) and r < (target_dist - 0.18):
                return False

        return checked >= 3

    def pixel_to_world_plane(self, u: float, v: float, img_w: int, img_h: int, target_z: float):
        """Projects pixel (u, v) through camera intrinsics, mount pitch, and full 3D drone pose
        onto horizontal plane z = target_z. Returns (wx, wy, cam_x, cam_y) or None if above horizon."""
        fx = (img_w / 2.0) / math.tan(self.cam_hfov_rad / 2.0)
        fy = fx
        cx = img_w / 2.0
        cy = img_h / 2.0

        # Camera un-pitched optical ray in body-aligned FLU
        vx0 = 1.0
        vy0 = -(u - cx) / fx
        vz0 = -(v - cy) / fy

        # Apply camera mount pitch (+0.45 rad nose down around +Y)
        cp = math.cos(self.cam_pitch_rad)
        sp = math.sin(self.cam_pitch_rad)
        vx_b = cp * vx0 + sp * vz0
        vy_b = vy0
        vz_b = -sp * vx0 + cp * vz0

        R = self.drone_rot
        # Camera world origin
        ox_b, oy_b, oz_b = self.cam_offset_b
        cam_wx = self.drone_x + R[0][0] * ox_b + R[0][1] * oy_b + R[0][2] * oz_b
        cam_wy = self.drone_y + R[1][0] * ox_b + R[1][1] * oy_b + R[1][2] * oz_b
        cam_wz = self.drone_z + R[2][0] * ox_b + R[2][1] * oy_b + R[2][2] * oz_b

        # World ray direction
        rx = R[0][0] * vx_b + R[0][1] * vy_b + R[0][2] * vz_b
        ry = R[1][0] * vx_b + R[1][1] * vy_b + R[1][2] * vz_b
        rz = R[2][0] * vx_b + R[2][1] * vy_b + R[2][2] * vz_b

        if rz >= -0.08:
            return None

        t = (target_z - cam_wz) / rz
        if t <= 0.15 or t > 4.5:
            return None

        wx = cam_wx + t * rx
        wy = cam_wy + t * ry
        return wx, wy, cam_wx, cam_wy

    def detect_candidates_in_frame(self, cv_image):
        """Pure computer-vision survivor segmentation & 3D floor-plane localization."""
        h, w, _ = cv_image.shape
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        hue = hsv[:, :, 0]
        sat = hsv[:, :, 1]
        val = hsv[:, :, 2]

        # Exclude grey walls/floors (S < 30), pale-green room floor (S ~ 39), and dark wall rims (S <= 95).
        # Captures all saturated survivor clothing (S >= 180) and red base marker rings (S >= 210).
        fg_mask = ((sat >= 120) & (val >= 50)).astype(np.uint8) * 255
        red_mask = ((((hue <= 14) | (hue >= 166)) & (sat >= 120) & (val >= 55))).astype(np.uint8) * 255

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        merged = cv2.morphologyEx(fg_mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(merged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detections = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 280:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            if bw < 14 or bh < 14:
                continue
            # Reject huge full-frame artifacts or ultra-thin strips along edges
            if bw > int(0.85 * w) and bh > int(0.85 * h):
                continue

            roi_red = red_mask[y:y + bh, x:x + bw]
            red_px = int(cv2.countNonZero(roi_red))
            # Every survivor target stands on a red marker ring; this eliminates green entry/room strips
            if red_px < 15:
                continue

            # Estimate world (x, y) from the red marker ring centroid on the floor (z=0.02m)
            rys, rxs = np.where(roi_red > 0)
            u_ring = float(x) + float(np.mean(rxs))
            v_ring = float(y) + float(np.mean(rys))
            proj = self.pixel_to_world_plane(u_ring, v_ring, w, h, target_z=0.02)
            if proj is None:
                continue

            wx, wy, cam_wx, cam_wy = proj
            # Torso hides the rear half of the 0.28m ring, shifting visible ring centroid ~0.12m toward camera
            dx_c = wx - cam_wx
            dy_c = wy - cam_wy
            d_c = math.hypot(dx_c, dy_c)
            if d_c > 0.1:
                wx += 0.12 * (dx_c / d_c)
                wy += 0.12 * (dy_c / d_c)

            # Must be strictly inside 15m x 15m arena & away from outside entry threshold (-7.0, -7.5)
            if not (-7.40 <= wx <= 7.40 and -7.40 <= wy <= 7.40):
                continue
            if wx < -6.30 and wy < -7.20:
                continue

            dx_lidar = wx - self.drone_x
            dy_lidar = wy - self.drone_y
            dist_lidar = math.hypot(dx_lidar, dy_lidar)
            if not (0.30 <= dist_lidar <= 2.35):
                continue

            bearing_lidar = math.atan2(
                math.sin(math.atan2(dy_lidar, dx_lidar) - self.drone_yaw),
                math.cos(math.atan2(dy_lidar, dx_lidar) - self.drone_yaw),
            )
            if not self.has_line_of_sight(bearing_lidar, dist_lidar):
                continue

            detections.append({
                "x": wx,
                "y": wy,
                "dist": dist_lidar,
                "bbox": (x, y, x + bw, y + bh),
            })

        return detections

    @staticmethod
    def get_1m_grid_cell(x: float, y: float):
        """Calculates 1m x 1m grid cell metrics for a 15m x 15m arena ([-7.5, +7.5] x [-7.5, +7.5])."""
        col = max(0, min(14, int(math.floor(x + 7.5))))
        row = max(0, min(14, int(math.floor(y + 7.5))))
        x_min = -7.5 + col
        x_max = x_min + 1.0
        y_min = -7.5 + row
        y_max = y_min + 1.0
        center_x = -7.0 + col
        center_y = -7.0 + row
        return {
            "col": col,
            "row": row,
            "center_x": round(center_x, 2),
            "center_y": round(center_y, 2),
            "x_min": round(x_min, 2),
            "x_max": round(x_max, 2),
            "y_min": round(y_min, 2),
            "y_max": round(y_max, 2),
            "size_m": 1.0,
            "grid_box": f"Grid [{col}, {row}] (1x1m)",
        }

    def image_callback(self, msg: Image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"Image conversion error: {e}")
            return

        annotated = cv_image.copy()
        now_wall = time.time()

        try:
            if self.odom_received and self.drone_z >= 0.45 and self.latest_scan is not None:
                frame_dets = self.detect_candidates_in_frame(cv_image)

                # Prune stale unconfirmed candidates older than 2.0s
                self.pending_candidates = [
                    c for c in self.pending_candidates
                    if (now_wall - c["last_ts"]) <= 2.0
                ]

                for det in frame_dets:
                    wx, wy, dist = det["x"], det["y"], det["dist"]
                    x1, y1, x2, y2 = det["bbox"]

                    # Check if matches an already-committed survivor cluster
                    matched_sid = None
                    best_d = self.cluster_merge_radius
                    for sid, sdata in self.detected_survivors.items():
                        d = math.hypot(wx - sdata["x"], wy - sdata["y"])
                        if d < best_d:
                            best_d = d
                            matched_sid = sid

                    if matched_sid is not None:
                        sdata = self.detected_survivors[matched_sid]
                        # Refine estimated world pose if observed from closer range
                        if dist < sdata["distance_m"] - 0.15 and dist >= 0.65:
                            rx = 0.6 * sdata["x"] + 0.4 * wx
                            ry = 0.6 * sdata["y"] + 0.4 * wy
                            moved = math.hypot(rx - sdata["x"], ry - sdata["y"])
                            cell_info = self.get_1m_grid_cell(rx, ry)
                            sdata["x"] = round(rx, 2)
                            sdata["y"] = round(ry, 2)
                            sdata["distance_m"] = round(dist, 2)
                            sdata["grid_box"] = cell_info["grid_box"]
                            sdata["grid_cell"] = cell_info
                            sdata["room"] = f"Sector [{cell_info['col']}, {cell_info['row']}]"
                            if moved > 0.06:
                                self.publish_survivor_data()
                        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 69, 255), 2)
                        cv2.line(annotated, (x1, y1), (x2, y2), (0, 30, 240), 2)
                        cv2.line(annotated, (x1, y2), (x2, y1), (0, 30, 240), 2)
                        label = f"S{matched_sid} X [{sdata['grid_box']}] ({dist:.1f}m)"
                        cv2.putText(annotated, label, (x1, max(20, y1 - 8)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 2)
                        continue

                    # Match against pending candidate clusters
                    cand = None
                    best_cd = self.cluster_merge_radius
                    for c in self.pending_candidates:
                        d = math.hypot(wx - c["x"], wy - c["y"])
                        if d < best_cd:
                            best_cd = d
                            cand = c

                    if cand is None:
                        cand = {
                            "x": wx,
                            "y": wy,
                            "hits": 1,
                            "first_ts": now_wall,
                            "last_ts": now_wall,
                            "best_dist": dist,
                        }
                        self.pending_candidates.append(cand)
                    else:
                        n = cand["hits"]
                        cand["x"] = (cand["x"] * n + wx) / (n + 1)
                        cand["y"] = (cand["y"] * n + wy) / (n + 1)
                        cand["hits"] += 1
                        cand["last_ts"] = now_wall
                        cand["best_dist"] = min(cand["best_dist"], dist)

                    cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 200, 255), 2)
                    cv2.putText(annotated, f"Tracking ({dist:.1f}m)", (x1, max(20, y1 - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 2)

                    # Commit survivor once confirmed across >= 3 frames
                    if cand["hits"] >= 3:
                        new_id = len(self.detected_survivors) + 1
                        ex = round(cand["x"], 2)
                        ey = round(cand["y"], 2)
                        cell_info = self.get_1m_grid_cell(ex, ey)
                        grid_box = cell_info["grid_box"]
                        sector = f"Sector [{cell_info['col']}, {cell_info['row']}]"

                        self.detected_survivors[new_id] = {
                            "id": new_id,
                            "name": f"Survivor S{new_id}",
                            "room": sector,
                            "x": ex,
                            "y": ey,
                            "z": 0.35,
                            "grid_box": grid_box,
                            "grid_cell": cell_info,
                            "marked_on_grid": True,
                            "first_detected_alt": round(self.drone_z, 2),
                            "distance_m": round(cand["best_dist"], 2),
                            "timestamp": self.get_clock().now().to_msg().sec,
                        }
                        self.pending_candidates.remove(cand)
                        self.get_logger().info(
                            f"*** [1x1 GRID MARK DETECTED] Vision localized S{new_id} at ({ex:.2f}, {ey:.2f}) in {grid_box} "
                            f"(Cell: [{cell_info['x_min']:.1f}:{cell_info['x_max']:.1f}, {cell_info['y_min']:.1f}:{cell_info['y_max']:.1f}], Dist: {cand['best_dist']:.2f}m) ***"
                        )
                        self.publish_survivor_data()
        except Exception:
            self.get_logger().error(f"Detection frame error:\n{traceback.format_exc()}")

        hud_text = f"NIDAR Vision Grid Mapping | Survivors Marked: {len(self.detected_survivors)}"
        cv2.putText(annotated, hud_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        try:
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            annotated_msg.header = msg.header
            self.annotated_img_pub.publish(annotated_msg)
        except Exception:
            pass

    def publish_survivor_data(self):
        now = self.get_clock().now().to_msg()

        data = {
            "count": len(self.detected_survivors),
            "survivors": list(self.detected_survivors.values()),
        }
        status_msg = String()
        status_msg.data = json.dumps(data)
        self.survivors_pub.publish(status_msg)

        marker_array = MarkerArray()

        grid_lines = Marker()
        grid_lines.header.frame_id = "map"
        grid_lines.header.stamp = now
        grid_lines.ns = "arena_1m_grid"
        grid_lines.id = 0
        grid_lines.type = Marker.LINE_LIST
        grid_lines.action = Marker.ADD
        grid_lines.scale.x = 0.02
        grid_lines.color.r = 0.25
        grid_lines.color.g = 0.55
        grid_lines.color.b = 0.70
        grid_lines.color.a = 0.35

        for i in range(16):
            gx = -7.5 + i * 1.0
            grid_lines.points.append(Point(x=gx, y=-7.5, z=0.005))
            grid_lines.points.append(Point(x=gx, y=7.5, z=0.005))

        for j in range(16):
            gy = -7.5 + j * 1.0
            grid_lines.points.append(Point(x=-7.5, y=gy, z=0.005))
            grid_lines.points.append(Point(x=7.5, y=gy, z=0.005))

        marker_array.markers.append(grid_lines)

        for s in self.detected_survivors.values():
            sid = s["id"]
            cell = s.get("grid_cell", self.get_1m_grid_cell(s["x"], s["y"]))
            cx = float(cell["center_x"])
            cy = float(cell["center_y"])
            xmin = float(cell["x_min"])
            xmax = float(cell["x_max"])
            ymin = float(cell["y_min"])
            ymax = float(cell["y_max"])

            box_marker = Marker()
            box_marker.header.frame_id = "map"
            box_marker.header.stamp = now
            box_marker.ns = "survivor_1m_grid_box"
            box_marker.id = sid
            box_marker.type = Marker.CUBE
            box_marker.action = Marker.ADD
            box_marker.pose.position.x = cx
            box_marker.pose.position.y = cy
            box_marker.pose.position.z = 0.012
            box_marker.pose.orientation.w = 1.0
            box_marker.scale.x = 1.0
            box_marker.scale.y = 1.0
            box_marker.scale.z = 0.02
            box_marker.color.r = 1.0
            box_marker.color.g = 0.25
            box_marker.color.b = 0.05
            box_marker.color.a = 0.45
            marker_array.markers.append(box_marker)

            border_marker = Marker()
            border_marker.header.frame_id = "map"
            border_marker.header.stamp = now
            border_marker.ns = "survivor_grid_box_border"
            border_marker.id = 1000 + sid
            border_marker.type = Marker.LINE_STRIP
            border_marker.action = Marker.ADD
            border_marker.scale.x = 0.04
            border_marker.color.r = 1.0
            border_marker.color.g = 0.85
            border_marker.color.b = 0.0
            border_marker.color.a = 0.95
            border_marker.points = [
                Point(x=xmin, y=ymin, z=0.02),
                Point(x=xmax, y=ymin, z=0.02),
                Point(x=xmax, y=ymax, z=0.02),
                Point(x=xmin, y=ymax, z=0.02),
                Point(x=xmin, y=ymin, z=0.02),
            ]
            marker_array.markers.append(border_marker)

            x_marker = Marker()
            x_marker.header.frame_id = "map"
            x_marker.header.stamp = now
            x_marker.ns = "survivor_grid_x_mark"
            x_marker.id = 2000 + sid
            x_marker.type = Marker.LINE_LIST
            x_marker.action = Marker.ADD
            x_marker.scale.x = 0.04
            x_marker.color.r = 1.0
            x_marker.color.g = 0.15
            x_marker.color.b = 0.10
            x_marker.color.a = 0.90
            x_marker.points = [
                Point(x=xmin + 0.08, y=ymin + 0.08, z=0.025),
                Point(x=xmax - 0.08, y=ymax - 0.08, z=0.025),
                Point(x=xmin + 0.08, y=ymax - 0.08, z=0.025),
                Point(x=xmax - 0.08, y=ymin + 0.08, z=0.025),
            ]
            marker_array.markers.append(x_marker)

            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = now
            marker.ns = "survivors"
            marker.id = 3000 + sid
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = float(s["x"])
            marker.pose.position.y = float(s["y"])
            marker.pose.position.z = 0.35
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.45
            marker.scale.y = 0.45
            marker.scale.z = 0.70
            marker.color.r = 1.0
            marker.color.g = 0.35
            marker.color.b = 0.05
            marker.color.a = 0.90
            marker_array.markers.append(marker)

            text_marker = Marker()
            text_marker.header.frame_id = "map"
            text_marker.header.stamp = now
            text_marker.ns = "survivor_labels"
            text_marker.id = 4000 + sid
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = cx
            text_marker.pose.position.y = cy
            text_marker.pose.position.z = 1.05
            text_marker.scale.z = 0.30
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            text_marker.text = f"S{sid}\n{cell['grid_box']}\n{s['room']}"
            marker_array.markers.append(text_marker)

        if marker_array.markers:
            self.marker_pub.publish(marker_array)

        grid_map = OccupancyGrid()
        grid_map.header.frame_id = "map"
        grid_map.header.stamp = now
        grid_map.info.resolution = 1.0
        grid_map.info.width = 15
        grid_map.info.height = 15
        grid_map.info.origin.position.x = -7.5
        grid_map.info.origin.position.y = -7.5
        grid_map.info.origin.position.z = 0.0
        grid_map.info.origin.orientation.w = 1.0

        grid_data = [0] * 225
        for s in self.detected_survivors.values():
            c = s.get("grid_cell", self.get_1m_grid_cell(s["x"], s["y"]))
            col_idx = c["col"]
            row_idx = c["row"]
            if 0 <= col_idx < 15 and 0 <= row_idx < 15:
                grid_data[row_idx * 15 + col_idx] = 100

        grid_map.data = grid_data
        self.grid_map_pub.publish(grid_map)


def main(args=None):
    rclpy.init(args=args)
    node = SurvivorDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        node.get_logger().error(f"Unhandled exception in survivor_detector:\n{traceback.format_exc()}")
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
