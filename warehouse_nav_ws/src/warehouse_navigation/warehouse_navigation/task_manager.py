#!/usr/bin/env python3
"""
Warehouse Task Manager
======================
High-level task sequencer that:
  - Reads the warehouse layout from /warehouse_layout
  - Provides a simple CLI + ROS2 service to queue pick-and-drop missions
  - Publishes tasks to /warehouse_task
  - Monitors /navigator_status for completion feedback
  - Logs a task history

This node demonstrates a realistic warehouse workflow:
  IDLE → PICK(shelf) → DOCK → PICK(shelf) → DOCK → ...

Run demo sequence automatically if no tasks are provided.

Services:
  /queue_task  (std_srvs/srv/SetBool)   -- toggle demo mode

Parameters:
  demo_mode (bool, default True)   run the built-in demo sequence
  demo_delay (float, default 2.0)  seconds between demo tasks
"""

import rclpy
from rclpy.node import Node

import json
import time
import threading

from std_msgs.msg import String
from std_srvs.srv import SetBool


class WarehouseTaskManager(Node):

    DOCK = {'label': 'DOCK', 'x': 1.0, 'y': 1.0}

    def __init__(self):
        super().__init__('warehouse_task_manager')

        self.declare_parameter('demo_mode',  True)
        self.declare_parameter('demo_delay', 3.0)

        self.demo_mode  = self.get_parameter('demo_mode').value
        self.demo_delay = self.get_parameter('demo_delay').value

        self.shelves      = []
        self.layout_ready = False
        self.nav_status   = 'IDLE'
        self.task_history = []
        self.demo_running = False

        # Publishers & subscribers
        self.task_pub = self.create_publisher(String, '/warehouse_task', 10)
        self.create_subscription(String, '/warehouse_layout', self.layout_cb, 10)
        self.create_subscription(String, '/navigator_status', self.status_cb, 10)

        # Service to toggle demo mode
        self.create_service(SetBool, '/toggle_demo', self.toggle_demo_cb)

        # Status print timer
        self.create_timer(10.0, self.print_status)

        self.get_logger().info('📋 Warehouse Task Manager started.')
        if self.demo_mode:
            self.get_logger().info('▶  Demo mode ON – waiting for layout...')


    def layout_cb(self, msg: String):
        if self.layout_ready:
            return
        try:
            layout = json.loads(msg.data)
            self.shelves = layout.get('shelves', [])
            self.layout_ready = True
            self.get_logger().info(
                f'📦 Layout received: {len(self.shelves)} shelves available.'
            )
            if self.demo_mode and not self.demo_running:
                t = threading.Thread(target=self._run_demo, daemon=True)
                t.start()
        except Exception as e:
            self.get_logger().error(f'Layout parse error: {e}')

    def status_cb(self, msg: String):
        self.nav_status = msg.data
        self.get_logger().info(f'📡 Nav status: {msg.data}')

    def toggle_demo_cb(self, request, response):
        self.demo_mode = request.data
        response.success = True
        response.message = f'Demo mode: {"ON" if self.demo_mode else "OFF"}'
        self.get_logger().info(response.message)
        return response

    # Demo sequence

    def _run_demo(self):
        """
        Simulates a shift: pick from 6 shelf locations then return to dock.
        Uses a PICK → DOCK → PICK → DOCK pattern.
        """
        self.demo_running = True
        self.get_logger().info('🚀 Starting demo mission sequence...')
        time.sleep(2.0)   # let map server finish publishing

        # Pick 6 items from different aisles, return to dock each time
        demo_shelves = self.shelves[:6] if len(self.shelves) >= 6 else self.shelves

        for i, shelf in enumerate(demo_shelves):
            self.get_logger().info(
                f'📦 Mission {i+1}/{len(demo_shelves)}: '
                f'PICK from {shelf["label"]} → DOCK'
            )

            # Go pick from shelf
            self._send_task('PICK', shelf['label'], shelf['x'], shelf['y'])
            time.sleep(self.demo_delay)

            # Return to dock
            self._send_task('DROP', 'DOCK', self.DOCK['x'], self.DOCK['y'])
            time.sleep(self.demo_delay)

        # Final patrol along the first aisle
        self.get_logger().info('🔍 Starting patrol sequence...')
        patrol_wps = [[s['x'], s['y']] for s in self.shelves[:6]]
        patrol_task = json.dumps({'task': 'PATROL', 'waypoints': patrol_wps})
        msg = String()
        msg.data = patrol_task
        self.task_pub.publish(msg)
        self.task_history.append({'type': 'PATROL', 'waypoints': len(patrol_wps)})

        self.get_logger().info('✅ Demo sequence dispatched.')
        self.demo_running = False

    def _send_task(self, task_type, location, x, y):
        payload = {
            'task':     task_type,
            'location': location,
            'x':        x,
            'y':        y,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.task_pub.publish(msg)
        self.task_history.append(payload)
        self.get_logger().info(f'➡  Sent task: {task_type} @ {location} ({x:.2f},{y:.2f})')

    def print_status(self):
        self.get_logger().info(
            f'📊 Status | Nav: {self.nav_status} | '
            f'Tasks dispatched: {len(self.task_history)}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = WarehouseTaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
