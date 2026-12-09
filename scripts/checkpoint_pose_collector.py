#!/usr/bin/env python3
"""
checkpoint_pose_collector.py
════════════════════════════════════════════════════════════════
Guided workflow to collect checkpoint coordinates via RViz2 (2D Pose Estimate).

Input:  JSON file containing a list of checkpoints (fields: id, name, display_name)
        Default: checkpoints_input.json in the current working directory.

Output: Standardized YAML file, formatted for deployment with navigator.py

Usage:
  python3 checkpoint_pose_collector.py --input checkpoints_input.json
  python3 checkpoint_pose_collector.py --input cp.json --output out.yaml

Workflow:
  Iterating through each checkpoint in the array sequentially:
    1. Print clear operational instructions: Target checkpoint details (ID, Name).
    2. Await a '2D Pose Estimate' trigger via RViz2 → intercepts incoming /initialpose data.
    3. Print parsed translation coordinates + yaw orientation (degrees) + clearance status.
    4. Prompt user confirmation: [y] Save / [s] Skip / [r] Retry / [n] Annotate (Append comment).
    5. Serialization loop execution → Auto-generates deployment-ready YAML configuration.
════════════════════════════════════════════════════════════════
"""

import argparse
import json
import math
import os
import sys
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import yaml


# ── Robot physical footprint configuration [m] — mirrors nav2_params_test.yaml ──
FOOTPRINT = [
    ( 0.35,  0.32),
    ( 0.35, -0.32),
    (-0.14, -0.32),
    (-0.14,  0.32),
]

SAFE_CLEARANCE = 0.40   # [m] Proximity obstacle clearance boundary warning threshold

# ── ANSI Escape Color Codes ───────────────────────────────────────────────────
R = "\033[91m"; G = "\033[92m"; Y = "\033[93m"; C = "\033[96m"
B = "\033[94m"; W = "\033[97m"; DIM = "\033[2m"; RST = "\033[0m"
BOLD = "\033[1m"

def c(color, s): return f"{color}{s}{RST}"
def ok(s):   return c(G, s)
def warn(s): return c(Y, s)
def err(s):  return c(R, s)
def info(s): return c(C, s)
def bold(s): return c(BOLD, s)
def dim(s):  return c(DIM, s)


class PoseCollectorNode(Node):
    def __init__(self):
        super().__init__('checkpoint_pose_collector')

        self._map: Optional[OccupancyGrid] = None
        self._pose_event   = threading.Event()
        self._latest_pose  = None
        self._lock         = threading.Lock()

        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose',
            self._on_pose, 10)

        self.create_subscription(
            OccupancyGrid, '/map',
            self._on_map, 1)

        self._marker_pub = self.create_publisher(
            Marker, '/checkpoint_footprint_marker', 10)

        self.get_logger().info('PoseCollectorNode initialized and ready.')

    def _on_map(self, msg: OccupancyGrid):
        with self._lock:
            self._map = msg

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        q  = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        with self._lock:
            self._latest_pose = (px, py, q.z, q.w, yaw)
        self._pose_event.set()

    def wait_for_pose(self, timeout=120.0) -> Optional[tuple]:
        self._pose_event.clear()
        with self._lock:
            self._latest_pose = None
        got = self._pose_event.wait(timeout=timeout)
        if not got:
            return None
        with self._lock:
            return self._latest_pose

    def check_clearance(self, px, py, yaw) -> float:
        with self._lock:
            m = self._map
        if m is None:
            return float('inf')

        res = m.info.resolution
        ox  = m.info.origin.position.x
        oy  = m.info.origin.position.y
        w   = m.info.width

        corners = self._transform_footprint(px, py, yaw)
        xs = [c[0] for c in corners]; ys = [c[1] for c in corners]
        x_min, x_max = min(xs) - 0.2, max(xs) + 0.2
        y_min, y_max = min(ys) - 0.2, max(ys) + 0.2
        cx0 = (corners[0][0] + corners[2][0]) / 2
        cy0 = (corners[0][1] + corners[2][1]) / 2

        min_d = float('inf')
        step = res
        x = x_min
        while x <= x_max:
            y = y_min
            while y <= y_max:
                col = int((x - ox) / res)
                row = int((y - oy) / res)
                if 0 <= col < m.info.width and 0 <= row < m.info.height:
                    cell = m.data[row * w + col]
                    if cell > 50:
                        d = math.hypot(x - cx0, y - cy0)
                        if d < min_d:
                            min_d = d
                y += step
            x += step
        return min_d

    def _transform_footprint(self, cx, cy, yaw):
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        return [(cx + cos_y*lx - sin_y*ly,
                 cy + sin_y*lx + cos_y*ly)
                for lx, ly in FOOTPRINT]

    def publish_footprint_marker(self, px, py, yaw, marker_id=0):
        corners = self._transform_footprint(px, py, yaw)
        corners_closed = corners + [corners[0]]

        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp    = self.get_clock().now().to_msg()
        m.ns              = 'checkpoint_footprint'
        m.id              = marker_id
        m.type            = Marker.LINE_STRIP
        m.action          = Marker.ADD
        m.scale.x         = 0.04
        m.color.r         = 0.0
        m.color.g         = 0.8
        m.color.b         = 1.0
        m.color.a         = 1.0
        m.lifetime.sec    = 0

        for wx, wy in corners_closed:
            p = Point()
            p.x = wx; p.y = wy; p.z = 0.05
            m.points.append(p)

        self._marker_pub.publish(m)


# ── Checkpoint YAML writer ────────────────────────────────────────────────────

def build_yaml(checkpoints_input, collected) -> str:
    lines = ['checkpoints:']
    for cp in checkpoints_input:
        r = collected.get(cp['id'])
        if r is None or r == 'skip':
            continue
        px, py, oz, ow, yaw, note = r
        lines.append(f"  - display_name: {cp['display_name']}")
        lines.append(f"    id: {cp['id']}")
        lines.append(f"    name: {cp['name']}")
        lines.append(f"    orientation:")
        lines.append(f"      w: {ow}")
        lines.append(f"      x: 0.0")
        lines.append(f"      y: 0.0")
        lines.append(f"      z: {oz}")
        lines.append(f"    position:")
        lines.append(f"      x: {px}")
        lines.append(f"      y: {py}")
        lines.append(f"      z: 0.0")
        if note:
            lines.append(f"    # {note}")
    lines.append('frame_id: map')
    return '\n'.join(lines) + '\n'


# ── Main collection loop ──────────────────────────────────────────────────────

def run_collection(node: PoseCollectorNode, checkpoints_input: list, output_path: str):
    total   = len(checkpoints_input)
    collected = {}
    skipped   = []

    print()
    print(bold("═" * 60))
    print(bold(f"  Checkpoint Pose Collector  ({total} checkpoints loaded)"))
    print(bold("═" * 60))
    print(info("  Instructions: In RViz2, use the '2D Pose Estimate' tool"))
    print(info("  to register spatial coordinates sequentially below."))
    print(bold("═" * 60))
    print()

    # Print overview
    for i, cp in enumerate(checkpoints_input):
        print(f"  {dim(str(i+1).rjust(2)+'.')} {cp['display_name']}  "
              f"{dim('id='+str(cp['id'])+'  name='+cp['name'])}")
    print()

    for i, cp in enumerate(checkpoints_input):
        cp_id   = cp['id']
        cp_name = cp['display_name']
        raw_name= cp['name']

        print(bold("─" * 60))
        print(bold(f"  [{i+1}/{total}]  Target: {cp_name}"))
        print(dim  (f"         id: {cp_id}   name: {raw_name}"))
        print(bold ("─" * 60))
        print(info ("  Required Actions:"))
        print(info ("    → Within RViz2: Click [2D Pose Estimate] interactive pointer"))
        print(info ("    → Alternatively: Execute 'ros2 topic echo /initialpose --once'"))
        print(dim  ("    Press [Enter] to skip, [q]+[Enter] to abort execution loop\n"))

        while True:
            print(info("  Awaiting incoming /initialpose message... "), end='', flush=True)

            # Non-blocking wait: spin ROS in background, check stdin
            pose = node.wait_for_pose(timeout=120.0)

            if pose is None:
                print(warn("\n  Timeout elapsed (120s). Retry operation or [s] skip?"))
                ans = input("  > ").strip().lower()
                if ans == 's':
                    break
                continue

            px, py, oz, ow, yaw = pose
            yaw_deg = math.degrees(yaw)

            print(ok("Payload intercepted!"))
            print()
            print(f"    position.x    : {bold(str(px))}")
            print(f"    position.y    : {bold(str(py))}")
            print(f"    orientation.z : {oz}")
            print(f"    orientation.w : {ow}")
            print(f"    yaw (heading) : {bold(f'{yaw_deg:.1f}°')}")

            # Clearance check
            clearance = node.check_clearance(px, py, yaw)
            if clearance == float('inf'):
                print(dim("    clearance     : (OccupancyGrid map stream unavailable)"))
            elif clearance < SAFE_CLEARANCE:
                print(warn(f"    clearance     : ⚠  {clearance:.2f}m — WARNING: CRITICAL OBSTACLE PROXIMITY! (Requires > {SAFE_CLEARANCE}m)"))
            else:
                print(ok( f"    clearance     : ✓  {clearance:.2f}m (Safe zone validated)"))

            # Publish footprint marker
            node.publish_footprint_marker(px, py, yaw, marker_id=i)
            print(dim("    (Footprint visualization node dispatched → /checkpoint_footprint_marker)"))
            print()

            # Confirm prompt
            print(info("  Operational Choices:"))
            print(info("    [y/Enter] Commit pose data & proceed to next checkpoint"))
            print(info("    [n]       Append annotations/notes before committing"))
            print(info("    [r]       Discard and retry — Reset 2D Pose Estimate hook"))
            print(info("    [s]       Skip this runtime checkpoint tracking context"))
            print(info("    [q]       Abort sequence and flush current cache to YAML"))
            ans = input(f"  [{cp_name}] > ").strip().lower()

            if ans in ('', 'y'):
                collected[cp_id] = (px, py, oz, ow, yaw, '')
                print(ok(f"  ✓ Session saved: [{cp_id}] {cp_name}"))
                break

            elif ans == 'n':
                note = input(info("  Annotation: ")).strip()
                collected[cp_id] = (px, py, oz, ow, yaw, note)
                print(ok(f"  ✓ Session saved: [{cp_id}] {cp_name} — metadata: {note}"))
                break

            elif ans == 'r':
                print(info("  Re-initializing listener. Trigger 2D Pose Estimate within RViz2..."))
                continue

            elif ans == 's':
                skipped.append(cp_id)
                print(warn(f"  ⊘ Skipped context frame: [{cp_id}] {cp_name}"))
                collected[cp_id] = 'skip'
                break

            elif ans == 'q':
                print(warn("  Early termination signal caught. Flushing session cache..."))
                _save(collected, checkpoints_input, output_path)
                return

            else:
                print(err("  Invalid input token. Option rejected, re-enter choice."))

    # Done
    print()
    print(bold("═" * 60))
    done_count = sum(1 for v in collected.values() if v != 'skip')
    skip_count = sum(1 for v in collected.values() if v == 'skip')
    print(ok(f"  ✓ Pipeline finished: {done_count} captured, {skip_count} bypassed / {total} total metrics"))
    print(bold("═" * 60))
    _save(collected, checkpoints_input, output_path)


def _save(collected, checkpoints_input, output_path):
    yaml_str = build_yaml(checkpoints_input, collected)
    with open(output_path, 'w') as f:
        f.write(yaml_str)
    print(ok(f"\n  YAML serialization complete → {output_path}"))
    print()
    print(yaml_str)


# ── ROS spin thread ───────────────────────────────────────────────────────────

def spin_thread(node):
    try:
        rclpy.spin(node)
    except Exception:
        pass


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description='Guided checkpoint pose collector for ROS 2 Nav2')
    parser.add_argument(
        '--input', '-i',
        default='checkpoints_input.json',
        help='Path to input JSON configuration file (default: checkpoints_input.json)')
    parser.add_argument(
        '--output', '-o',
        default='',
        help='Path to target serialization output YAML file (default: <input_stem>_output.yaml)')
    args = parser.parse_args()

    if not os.path.exists(args.input):
        print(err(f"Target specification file not found: {args.input}"))
        print(dim("JSON parsing blueprint sample structure:"))
        example = [
            {"id": 0,   "name": "main_lobby_hall_a", "display_name": "Main Lobby Building A"},
            {"id": 100, "name": "library_entrance",   "display_name": "Library Entrance Zone"},
        ]
        print(json.dumps(example, indent=2, ensure_ascii=False))
        sys.exit(1)

    with open(args.input, 'r') as f:
        checkpoints_input = json.load(f)

    output_path = args.output or (
        os.path.splitext(args.input)[0] + '_output.yaml')

    rclpy.init()
    node = PoseCollectorNode()

    t = threading.Thread(target=spin_thread, args=(node,), daemon=True)
    t.start()

    try:
        run_collection(node, checkpoints_input, output_path)
    except KeyboardInterrupt:
        print(warn('\n\n  KeyboardInterrupt caught (Ctrl+C) — flushing transient session buffer...'))
    finally:
        node.destroy_node()
        rclpy.shutdown()
        t.join(timeout=1.0)


if __name__ == '__main__':
    main()