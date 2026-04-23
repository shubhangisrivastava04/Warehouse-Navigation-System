#!/usr/bin/env python3
"""
warehouse_visualizer.py
========================
Standalone matplotlib visualiser for the Warehouse Navigation System.
Run this INSTEAD of RViz if you don't have a full ROS2 installation,
or to quickly demo the A* planner without any middleware.

This script:
  1. Builds the same warehouse grid as WarehouseMapServer
  2. Runs A* from a user-clicked start to a user-clicked goal
  3. Animates the robot following the path

Usage:
  python3 warehouse_visualizer.py

Controls:
  Left-click  → set START (green dot)
  Right-click → set GOAL  (red dot)
  Press SPACE → plan & animate
  Press 'r'   → reset
  Press 'd'   → run automatic demo
  Press 'q'   → quit
"""

import math
import heapq
import time
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.animation as animation
from matplotlib.colors import ListedColormap
from matplotlib.widgets import Button


# ---------------------------------------------------------------------------
# Reuse A* planner (standalone copy, no ROS dependency)
# ---------------------------------------------------------------------------

class AStarPlanner:
    def __init__(self, grid, resolution, origin_x, origin_y):
        self.grid = grid
        self.res  = resolution
        self.ox   = origin_x
        self.oy   = origin_y
        self.rows, self.cols = grid.shape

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

    @staticmethod
    def heuristic(a, b):
        return math.hypot(a[0]-b[0], a[1]-b[1])

    def plan(self, start_w, goal_w):
        start = self.world_to_grid(*start_w)
        goal  = self.world_to_grid(*goal_w)

        if not self.is_free(*start):
            start = self._nearest_free(start) or start
        if not self.is_free(*goal):
            goal  = self._nearest_free(goal) or goal

        open_heap = []
        heapq.heappush(open_heap, (0, 0, start, None))
        came_from = {}
        g_score = {start: 0}
        neighbors = [(-1,-1),(-1,0),(-1,1),(0,-1),(0,1),(1,-1),(1,0),(1,1)]

        while open_heap:
            _, g, current, parent = heapq.heappop(open_heap)
            if current in came_from:
                continue
            came_from[current] = parent
            if current == goal:
                return self._reconstruct(came_from, goal)
            for dr, dc in neighbors:
                nb = (current[0]+dr, current[1]+dc)
                if not self.is_free(*nb):
                    continue
                ng = g + math.hypot(dr, dc)
                if nb not in g_score or ng < g_score[nb]:
                    g_score[nb] = ng
                    f = ng + self.heuristic(nb, goal)
                    heapq.heappush(open_heap, (f, ng, nb, current))
        return []

    def _reconstruct(self, came_from, goal):
        path, node = [], goal
        while node is not None:
            path.append(self.grid_to_world(*node))
            node = came_from[node]
        path.reverse()
        return path

    def _nearest_free(self, cell, radius=8):
        r0, c0 = cell
        for d in range(1, radius+1):
            for dr in range(-d, d+1):
                for dc in range(-d, d+1):
                    nb = (r0+dr, c0+dc)
                    if self.is_free(*nb):
                        return nb
        return None


# ---------------------------------------------------------------------------
# Warehouse builder (mirrors WarehouseMapServer logic)
# ---------------------------------------------------------------------------

class WarehouseConfig:
    WIDTH         = 20.0
    HEIGHT        = 15.0
    RES           = 0.1
    SHELF_ROWS    = 3
    SHELF_COLS    = 6
    SHELF_W       = 0.4
    SHELF_H       = 1.8
    SHELF_SPACING = 3.0
    AISLE_W       = 2.5


def build_warehouse(c: WarehouseConfig):
    cols_n = int(c.WIDTH  / c.RES)
    rows_n = int(c.HEIGHT / c.RES)
    grid   = np.zeros((rows_n, cols_n), dtype=np.uint8)

    w = 2
    grid[:w,  :]  = 1
    grid[-w:, :]  = 1
    grid[:,  :w]  = 1
    grid[:, -w:]  = 1

    shelf_poses = []
    start_x = 3.0
    start_y = 2.5
    letters = 'ABCDEFGH'

    for row_i in range(c.SHELF_ROWS):
        cy = start_y + row_i * c.AISLE_W
        for col_i in range(c.SHELF_COLS):
            cx = start_x + col_i * c.SHELF_SPACING
            label = f'{letters[row_i]}{col_i+1}'
            shelf_poses.append((label, cx, cy))

            r0 = int((cy - c.SHELF_H/2) / c.RES)
            r1 = int((cy + c.SHELF_H/2) / c.RES)
            c0 = int((cx - c.SHELF_W/2) / c.RES)
            c1 = int((cx + c.SHELF_W/2) / c.RES)
            r0, r1 = max(0, r0), min(rows_n-1, r1)
            c0, c1 = max(0, c0), min(cols_n-1, c1)
            grid[r0:r1+1, c0:c1+1] = 1

    return grid, shelf_poses


# ---------------------------------------------------------------------------
# Interactive Visualiser
# ---------------------------------------------------------------------------

class WarehouseViz:

    DOCK = (1.0, 1.0)

    def __init__(self):
        self.cfg          = WarehouseConfig()
        self.grid, self.shelves = build_warehouse(self.cfg)
        self.planner      = AStarPlanner(self.grid, self.cfg.RES, 0, 0)

        self.start        = None
        self.goal         = None
        self.path         = []
        self.anim_robot   = None
        self.animating    = False
        self.robot_x      = self.DOCK[0]
        self.robot_y      = self.DOCK[1]
        self.robot_yaw    = 0.0

        self._setup_figure()
        self._draw_base()
        self._connect_events()

    # --- Figure setup -------------------------------------------------------

    def _setup_figure(self):
        plt.rcParams['figure.facecolor'] = '#1a1a2e'
        plt.rcParams['axes.facecolor']   = '#16213e'
        plt.rcParams['text.color']       = 'white'
        plt.rcParams['axes.labelcolor']  = 'white'
        plt.rcParams['xtick.color']      = 'white'
        plt.rcParams['ytick.color']      = 'white'

        self.fig, self.ax = plt.subplots(figsize=(14, 10))
        self.fig.canvas.manager.set_window_title('🏭 Warehouse Navigation Simulator')

        self.ax.set_xlim(0, self.cfg.WIDTH)
        self.ax.set_ylim(0, self.cfg.HEIGHT)
        self.ax.set_aspect('equal')
        self.ax.set_title('Warehouse Navigation System — A* Path Planner',
                          color='#00d4ff', fontsize=14, fontweight='bold', pad=12)
        self.ax.set_xlabel('X (metres)', labelpad=8)
        self.ax.set_ylabel('Y (metres)', labelpad=8)

        # Instructions panel
        inst = (
            "Left-click: set START  |  Right-click: set GOAL  |  "
            "SPACE: plan  |  D: demo  |  R: reset  |  Q: quit"
        )
        self.fig.text(0.5, 0.01, inst, ha='center', fontsize=9,
                      color='#aaaaaa',
                      bbox=dict(boxstyle='round', fc='#0f0f1a', ec='#333'))

        self.status_text = self.fig.text(
            0.5, 0.96, 'Click to set START and GOAL',
            ha='center', fontsize=11, color='#00ffcc',
            bbox=dict(boxstyle='round,pad=0.4', fc='#0d0d1a', ec='#00ffcc', alpha=0.9)
        )

    def _draw_base(self):
        ax = self.ax
        res = self.cfg.RES

        # Grid background (obstacles)
        rows, cols = self.grid.shape
        for r in range(rows):
            for c in range(cols):
                if self.grid[r, c] == 1:
                    rect = patches.Rectangle(
                        (c * res, r * res), res, res,
                        linewidth=0, facecolor='#8B4513', alpha=0.9
                    )
                    ax.add_patch(rect)

        # Shelf labels
        for label, cx, cy in self.shelves:
            ax.text(cx, cy, label, ha='center', va='center',
                    fontsize=7, color='white', fontweight='bold', zorder=5,
                    bbox=dict(boxstyle='round,pad=0.1', fc='#5a3000', ec='none', alpha=0.6))

        # Loading dock zone
        dock_circle = plt.Circle(self.DOCK, 0.5, color='#00ff88',
                                  alpha=0.25, zorder=2)
        ax.add_patch(dock_circle)
        ax.text(self.DOCK[0], self.DOCK[1] + 0.7, 'DOCK',
                ha='center', va='bottom', fontsize=8,
                color='#00ff88', fontweight='bold')

        # Aisle labels
        aisle_letters = 'ABCDEFGH'
        for i in range(self.cfg.SHELF_ROWS):
            cy = 2.5 + i * self.cfg.AISLE_W
            ax.text(0.4, cy, f'Aisle {aisle_letters[i]}',
                    ha='center', va='center', fontsize=7.5,
                    color='#aaddff', rotation=90)

        # Grid lines (light)
        ax.set_xticks(np.arange(0, self.cfg.WIDTH+1, 2))
        ax.set_yticks(np.arange(0, self.cfg.HEIGHT+1, 2))
        ax.grid(True, color='#ffffff10', linewidth=0.3)

        # Robot arrow
        self.robot_arrow = ax.annotate(
            '', xy=(self.robot_x + 0.3, self.robot_y),
            xytext=(self.robot_x, self.robot_y),
            arrowprops=dict(arrowstyle='->', color='#ff6600',
                            lw=2.5, mutation_scale=20),
            zorder=10
        )
        self.robot_circle = plt.Circle(
            (self.robot_x, self.robot_y), 0.2,
            color='#ff6600', alpha=0.9, zorder=10
        )
        ax.add_patch(self.robot_circle)

        # Path line placeholder
        self.path_line, = ax.plot([], [], '-', color='#00d4ff',
                                   linewidth=1.5, alpha=0.8,
                                   label='Planned path', zorder=6)
        self.path_dots, = ax.plot([], [], 'o', color='#00d4ff',
                                   markersize=3, alpha=0.6, zorder=7)

        # Start / goal markers
        self.start_dot, = ax.plot([], [], '*', color='#00ff88',
                                   markersize=16, zorder=8, label='Start')
        self.goal_dot,  = ax.plot([], [], 'X', color='#ff3366',
                                   markersize=14, zorder=8, label='Goal')

        ax.legend(loc='upper right', framealpha=0.3,
                  labelcolor='white', facecolor='#0d0d1a', edgecolor='#333')

    # --- Event handlers -----------------------------------------------------

    def _connect_events(self):
        self.fig.canvas.mpl_connect('button_press_event', self._on_click)
        self.fig.canvas.mpl_connect('key_press_event',    self._on_key)

    def _on_click(self, event):
        if event.inaxes != self.ax or self.animating:
            return
        x, y = event.xdata, event.ydata
        if x is None or y is None:
            return
        if event.button == 1:   # left → start
            self.start = (x, y)
            self.start_dot.set_data([x], [y])
            self._set_status(f'START set: ({x:.2f}, {y:.2f})  — right-click to set GOAL')
        elif event.button == 3: # right → goal
            self.goal = (x, y)
            self.goal_dot.set_data([x], [y])
            self._set_status(f'GOAL set: ({x:.2f}, {y:.2f})  — press SPACE to plan')
        self.fig.canvas.draw_idle()

    def _on_key(self, event):
        if event.key == ' ':
            self._plan_and_animate()
        elif event.key == 'd':
            self._run_demo()
        elif event.key == 'r':
            self._reset()
        elif event.key == 'q':
            plt.close('all')

    # --- Planning & animation -----------------------------------------------

    def _plan_and_animate(self):
        if self.start is None or self.goal is None:
            self._set_status('⚠  Set both START (left-click) and GOAL (right-click) first!',
                             color='#ffaa00')
            return
        self._set_status('🔍 Planning path…', color='#00d4ff')
        self.fig.canvas.draw_idle()

        path = self.planner.plan(self.start, self.goal)
        if not path:
            self._set_status('❌ No path found! Goals may be inside obstacles.', color='#ff3366')
            return

        self.path = path
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        self.path_line.set_data(xs, ys)
        self.path_dots.set_data(xs, ys)
        self._set_status(f'✅ Path found: {len(path)} waypoints — animating…')
        self.fig.canvas.draw_idle()

        self._animate_robot(path)

    def _animate_robot(self, path):
        self.animating = True
        self.robot_x, self.robot_y = path[0]
        self.robot_yaw = 0.0
        step = 0

        def frame(_):
            nonlocal step
            if step >= len(path):
                self.animating = False
                self._set_status('🏁 Goal reached!', color='#00ff88')
                return self.robot_circle, self.robot_arrow

            tx, ty = path[step]
            dx, dy = tx - self.robot_x, ty - self.robot_y
            dist = math.hypot(dx, dy)

            speed = 0.08
            if dist < speed:
                self.robot_x, self.robot_y = tx, ty
                step += 1
            else:
                self.robot_x += dx / dist * speed
                self.robot_y += dy / dist * speed

            yaw = math.atan2(dy, dx) if dist > 0.01 else self.robot_yaw
            self.robot_yaw = yaw
            head_x = self.robot_x + 0.35 * math.cos(yaw)
            head_y = self.robot_y + 0.35 * math.sin(yaw)

            self.robot_circle.center = (self.robot_x, self.robot_y)
            self.robot_arrow.xy     = (head_x, head_y)
            self.robot_arrow.xytext = (self.robot_x, self.robot_y)

            return self.robot_circle, self.robot_arrow

        total_frames = len(path) * 15 + 20
        self.anim = animation.FuncAnimation(
            self.fig, frame, frames=total_frames,
            interval=30, blit=False, repeat=False
        )
        self.fig.canvas.draw_idle()

    def _run_demo(self):
        """Auto demo: visit several shelf locations in sequence."""
        if self.animating:
            return
        self._set_status('▶  Running demo: DOCK → A1 → B3 → C5 → DOCK')

        demo_sequence = [
            self.DOCK,
            (3.0, 2.5),    # A1
            (9.0, 5.0),    # B3
            (15.0, 7.5),   # C5
            self.DOCK,
        ]

        def _visit_next(seq):
            if len(seq) < 2:
                self._set_status('✅ Demo complete!', color='#00ff88')
                self.animating = False
                return
            start_w = seq[0]
            goal_w  = seq[1]
            path = self.planner.plan(start_w, goal_w)
            if not path:
                _visit_next(seq[1:])
                return

            xs = [p[0] for p in path]
            ys = [p[1] for p in path]
            self.path_line.set_data(xs, ys)
            self.path_dots.set_data(xs, ys)

            self.start = seq[0]
            self.goal  = seq[1]
            self.start_dot.set_data([seq[0][0]], [seq[0][1]])
            self.goal_dot.set_data([seq[1][0]], [seq[1][1]])
            self.fig.canvas.draw_idle()

            # Animate then proceed to next leg
            step_holder = [0]
            self.robot_x, self.robot_y = path[0]
            self.animating = True

            def frame(_):
                s = step_holder[0]
                if s >= len(path):
                    self.robot_x, self.robot_y = path[-1]
                    self.animating = False
                    _visit_next(seq[1:])
                    return self.robot_circle, self.robot_arrow

                tx, ty = path[s]
                dx, dy = tx - self.robot_x, ty - self.robot_y
                dist = math.hypot(dx, dy)
                speed = 0.1
                if dist < speed:
                    self.robot_x, self.robot_y = tx, ty
                    step_holder[0] += 1
                else:
                    self.robot_x += dx/dist*speed
                    self.robot_y += dy/dist*speed

                yaw = math.atan2(dy, dx) if dist > 0.01 else 0.0
                head_x = self.robot_x + 0.35*math.cos(yaw)
                head_y = self.robot_y + 0.35*math.sin(yaw)
                self.robot_circle.center = (self.robot_x, self.robot_y)
                self.robot_arrow.xy     = (head_x, head_y)
                self.robot_arrow.xytext = (self.robot_x, self.robot_y)
                return self.robot_circle, self.robot_arrow

            total = len(path)*12+10
            self.anim = animation.FuncAnimation(
                self.fig, frame, frames=total,
                interval=25, blit=False, repeat=False
            )
            self.fig.canvas.draw_idle()

        _visit_next(demo_sequence)

    def _reset(self):
        if self.animating:
            return
        self.start = self.goal = None
        self.path  = []
        self.start_dot.set_data([], [])
        self.goal_dot.set_data([], [])
        self.path_line.set_data([], [])
        self.path_dots.set_data([], [])
        self.robot_x, self.robot_y = self.DOCK
        self.robot_circle.center = self.DOCK
        self.robot_arrow.xy     = (self.DOCK[0]+0.3, self.DOCK[1])
        self.robot_arrow.xytext = self.DOCK
        self._set_status('↩  Reset. Left-click to set START.')
        self.fig.canvas.draw_idle()

    def _set_status(self, text, color='#00ffcc'):
        self.status_text.set_text(text)
        self.status_text.get_bbox_patch().set_edgecolor(color)
        self.status_text.set_color(color)
        self.fig.canvas.draw_idle()

    def show(self):
        plt.tight_layout(rect=[0, 0.04, 1, 0.95])
        plt.show()


# ---------------------------------------------------------------------------

if __name__ == '__main__':
    print("=" * 60)
    print("  🏭  Warehouse Navigation Simulator (Standalone)")
    print("=" * 60)
    print("Controls:")
    print("  Left-click  → Set START")
    print("  Right-click → Set GOAL")
    print("  SPACE       → Plan & Animate")
    print("  D           → Run Demo Tour")
    print("  R           → Reset")
    print("  Q           → Quit")
    print("=" * 60)

    viz = WarehouseViz()
    viz.show()
