#!/usr/bin/env python3
"""
Warehouse Map Server
====================
Publishes a procedurally generated warehouse occupancy grid
(shelves arranged in aisles) as a nav_msgs/OccupancyGrid.

Also publishes shelf locations as a MarkerArray for visualisation.

Topics Published:
  /map              (nav_msgs/OccupancyGrid)  [latched] -- INFLATED for navigator
  /map_display      (nav_msgs/OccupancyGrid)  [latched] -- CLEAN for RViz
  /shelf_markers    (visualization_msgs/MarkerArray)
  /warehouse_layout (std_msgs/String)          [JSON layout description]
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import json
import numpy as np
from scipy.ndimage import binary_dilation

from nav_msgs.msg import OccupancyGrid, MapMetaData
from geometry_msgs.msg import Pose
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

# Warehouse layout parameters (all in metres)

class WarehouseConfig:
    WIDTH         = 20.0   # X
    HEIGHT        = 15.0   # Y
    RES           = 0.1    # m/cell

    SHELF_ROWS    = 3
    SHELF_COLS    = 6
    SHELF_W       = 0.3    # shelf depth  (X) - thinner
    SHELF_H       = 1.2    # shelf length (Y) - shorter
    SHELF_SPACING = 3.2    # X distance between shelf centres
    AISLE_W       = 3.8    # Y distance between aisle rows - wider

    DOCK_X        = 1.0
    DOCK_Y        = 1.0
    WALL_T        = 2


class WarehouseMapServer(Node):

    def __init__(self):
        super().__init__('warehouse_map_server')

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.map_pub         = self.create_publisher(OccupancyGrid, '/map',         latched_qos)
        self.map_display_pub = self.create_publisher(OccupancyGrid, '/map_display', latched_qos)
        self.marker_pub      = self.create_publisher(MarkerArray,   '/shelf_markers', 10)
        self.layout_pub      = self.create_publisher(String,        '/warehouse_layout', latched_qos)

        cfg = WarehouseConfig()
        self.cfg = cfg

        clean_grid, inflated_grid, shelf_poses = self._build_warehouse(cfg)
        self.shelf_poses = shelf_poses

        # Publish
        self._publish_grid(self.map_pub,         inflated_grid, cfg)  # navigator
        self._publish_grid(self.map_display_pub, clean_grid,    cfg)  # RViz
        self._publish_markers(shelf_poses)
        self._publish_layout(shelf_poses, cfg)

        # Re-publish markers periodically so RViz picks them up after connecting
        self.create_timer(5.0, self._republish)

        self.get_logger().info(
            f'🏭 Warehouse map server ready. '
            f'Grid: {clean_grid.shape[1]}x{clean_grid.shape[0]} cells, '
            f'{len(shelf_poses)} shelf locations. '
            f'RViz: set Map topic to /map_display for clean view.'
        )

    # Warehouse construction

    def _build_warehouse(self, c: WarehouseConfig):
        cols_n = int(c.WIDTH  / c.RES)
        rows_n = int(c.HEIGHT / c.RES)

        grid = np.zeros((rows_n, cols_n), dtype=np.int8)

        # Outer walls
        w = c.WALL_T
        grid[:w,  :]  = 100
        grid[-w:, :]  = 100
        grid[:,  :w]  = 100
        grid[:, -w:]  = 100

        shelf_poses = []
        start_x = 3.0
        start_y = 2.5
        aisle_letters = ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H']

        for row_i in range(c.SHELF_ROWS):
            cy = start_y + row_i * c.AISLE_W
            for col_i in range(c.SHELF_COLS):
                cx = start_x + col_i * c.SHELF_SPACING
                label = f'{aisle_letters[row_i]}{col_i + 1}'
                shelf_poses.append((label, cx, cy))

                r0 = int((cy - c.SHELF_H / 2) / c.RES)
                r1 = int((cy + c.SHELF_H / 2) / c.RES)
                c0 = int((cx - c.SHELF_W / 2) / c.RES)
                c1 = int((cx + c.SHELF_W / 2) / c.RES)
                r0, r1 = max(0, r0), min(rows_n - 1, r1)
                c0, c1 = max(0, c0), min(cols_n - 1, c1)
                grid[r0:r1 + 1, c0:c1 + 1] = 100

        # Save clean grid for display BEFORE inflation
        clean_grid = grid.copy()

        # Inflate obstacles by 1 cell (0.1m buffer) for safe path planning
        obstacle_mask = (grid == 100)
        inflated_mask = binary_dilation(obstacle_mask, iterations=1)
        inflated_grid = grid.copy()
        inflated_grid[inflated_mask] = 100

        return clean_grid, inflated_grid, shelf_poses

    # Publishers

    def _publish_grid(self, publisher, grid: np.ndarray, c: WarehouseConfig):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()

        meta = MapMetaData()
        meta.resolution = c.RES
        meta.width      = grid.shape[1]
        meta.height     = grid.shape[0]
        meta.origin     = Pose()
        meta.origin.orientation.w = 1.0
        msg.info = meta

        msg.data = grid.flatten().tolist()
        publisher.publish(msg)
        self.get_logger().info(f'🗺  Grid published to {publisher.topic_name}')

    def _publish_markers(self, shelf_poses):
        arr = MarkerArray()

        for i, (label, cx, cy) in enumerate(shelf_poses):
            c = self.cfg

            # Shelf box
            box = Marker()
            box.header.frame_id = 'map'
            box.header.stamp = self.get_clock().now().to_msg()
            box.ns     = 'shelves'
            box.id     = i * 2
            box.type   = Marker.CUBE
            box.action = Marker.ADD
            box.pose.position.x  = cx
            box.pose.position.y  = cy
            box.pose.position.z  = 0.75
            box.pose.orientation.w = 1.0
            box.scale.x = c.SHELF_W
            box.scale.y = c.SHELF_H
            box.scale.z = 1.5
            box.color.a = 0.85
            box.color.r = 0.55
            box.color.g = 0.35
            box.color.b = 0.10
            arr.markers.append(box)

            # Shelf label
            txt = Marker()
            txt.header = box.header
            txt.ns     = 'shelf_labels'
            txt.id     = i * 2 + 1
            txt.type   = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x  = cx
            txt.pose.position.y  = cy
            txt.pose.position.z  = 1.7
            txt.pose.orientation.w = 1.0
            txt.scale.z  = 0.25
            txt.color.a  = 1.0
            txt.color.r  = 1.0
            txt.color.g  = 1.0
            txt.color.b  = 1.0
            txt.text = label
            arr.markers.append(txt)

        # Loading dock
        dock = Marker()
        dock.header.frame_id = 'map'
        dock.header.stamp = self.get_clock().now().to_msg()
        dock.ns     = 'zones'
        dock.id     = 9000
        dock.type   = Marker.CYLINDER
        dock.action = Marker.ADD
        dock.pose.position.x  = self.cfg.DOCK_X
        dock.pose.position.y  = self.cfg.DOCK_Y
        dock.pose.position.z  = 0.02
        dock.pose.orientation.w = 1.0
        dock.scale.x = dock.scale.y = 1.2
        dock.scale.z = 0.04
        dock.color.a = 0.7
        dock.color.r = 0.0
        dock.color.g = 0.9
        dock.color.b = 0.3
        arr.markers.append(dock)

        dock_txt = Marker()
        dock_txt.header = dock.header
        dock_txt.ns     = 'zone_labels'
        dock_txt.id     = 9001
        dock_txt.type   = Marker.TEXT_VIEW_FACING
        dock_txt.action = Marker.ADD
        dock_txt.pose.position.x  = self.cfg.DOCK_X
        dock_txt.pose.position.y  = self.cfg.DOCK_Y
        dock_txt.pose.position.z  = 0.3
        dock_txt.pose.orientation.w = 1.0
        dock_txt.scale.z  = 0.3
        dock_txt.color.a  = 1.0
        dock_txt.color.g  = 1.0
        dock_txt.text = 'DOCK'
        arr.markers.append(dock_txt)

        self.marker_pub.publish(arr)

    def _publish_layout(self, shelf_poses, c: WarehouseConfig):
        layout = {
            'warehouse': {
                'width_m':  c.WIDTH,
                'height_m': c.HEIGHT,
                'resolution': c.RES,
            },
            'dock': {'x': c.DOCK_X, 'y': c.DOCK_Y},
            'shelves': [
                {'label': label, 'x': round(cx, 3), 'y': round(cy, 3)}
                for label, cx, cy in shelf_poses
            ],
        }
        msg = String()
        msg.data = json.dumps(layout, indent=2)
        self.layout_pub.publish(msg)

    def _republish(self):
        self._publish_markers(self.shelf_poses)


def main(args=None):
    rclpy.init(args=args)
    node = WarehouseMapServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
