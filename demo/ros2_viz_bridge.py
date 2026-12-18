#!/usr/bin/env python3
"""Lightweight UDP-to-RViz2 bridge for rt-teleop passive visualization topics.

Receives 208-byte VizTelemetryPacket frames from robot_daemon (--viz-port 9102)
and publishes the passive RViz2 displays configured in ros2-play-ground:
  - /external_teleop/workspace_bounds (visualization_msgs/msg/Marker)
  - /external_teleop/target_pose      (geometry_msgs/msg/PoseStamped)
  - /external_teleop/status_text      (visualization_msgs/msg/Marker)
"""

import argparse
import socket
import struct
import sys

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Point, PoseStamped
    from visualization_msgs.msg import Marker
except ImportError as exc:
    print(f"[ros2_viz_bridge] ROS 2 Python packages unavailable ({exc}); skipping RViz bridge.", file=sys.stderr)
    sys.exit(0)


VIZ_MAGIC = 0x56495A31
VIZ_VERSION = 1
VIZ_FMT = "<IHBBBBHIQQ3d4d3d4d3d3ddff"
VIZ_SIZE = struct.calcsize(VIZ_FMT)
assert VIZ_SIZE == 208, f"Expected 208-byte VizTelemetryPacket, got {VIZ_SIZE}"

WATCHDOG_NAMES = {
    0: "IDLE",
    1: "ACTIVE",
    2: "FAULT_STOP",
    3: "REQUIRE_RECLUTCH",
}


class TeleopVizBridge(Node):
    def __init__(self, bind_ip: str, viz_port: int) -> None:
        super().__init__("rt_teleop_viz_bridge")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, viz_port))
        self.sock.setblocking(False)

        self.bounds_pub = self.create_publisher(Marker, "/external_teleop/workspace_bounds", 10)
        self.target_pub = self.create_publisher(PoseStamped, "/external_teleop/target_pose", 10)
        self.status_pub = self.create_publisher(Marker, "/external_teleop/status_text", 10)

        self.latest = None
        self.timer = self.create_timer(1.0 / 30.0, self.on_timer)
        self.get_logger().info(f"Listening for rt-teleop viz UDP on {bind_ip}:{viz_port}")

    def on_timer(self) -> None:
        while True:
            try:
                data, _ = self.sock.recvfrom(512)
            except BlockingIOError:
                break
            if len(data) != VIZ_SIZE:
                continue
            unpacked = struct.unpack(VIZ_FMT, data)
            if unpacked[0] != VIZ_MAGIC or unpacked[1] != VIZ_VERSION:
                continue
            self.latest = unpacked

        if self.latest is None:
            return

        (
            _magic,
            _ver,
            wd_state,
            ws_clamped,
            clutch_engaged,
            sing_damped,
            _res,
            _seq,
            _rob_ns,
            _op_ns,
            ee_x, ee_y, ee_z,
            _ew, _ex, _ey, _ez,
            des_x, des_y, des_z,
            des_w, des_qx, des_qy, des_qz,
            wmin_x, wmin_y, wmin_z,
            wmax_x, wmax_y, wmax_z,
            table_z,
            jitter_us,
            _grip,
        ) = self.latest

        stamp = self.get_clock().now().to_msg()
        z_floor = max(wmin_z, table_z)

        # 1. Workspace wireframe AABB (Marker id=0)
        box = Marker()
        box.header.stamp = stamp
        box.header.frame_id = "base_link"
        box.ns = "external_workspace"
        box.id = 0
        box.type = Marker.LINE_LIST
        box.action = Marker.ADD
        box.scale.x = 0.008
        if ws_clamped:
            box.color.r, box.color.g, box.color.b, box.color.a = 1.0, 0.72, 0.10, 0.95
        else:
            box.color.r, box.color.g, box.color.b, box.color.a = 0.20, 0.75, 0.95, 0.65

        corners = [
            (wmin_x, wmin_y, z_floor), (wmax_x, wmin_y, z_floor),
            (wmax_x, wmax_y, z_floor), (wmin_x, wmax_y, z_floor),
            (wmin_x, wmin_y, wmax_z), (wmax_x, wmin_y, wmax_z),
            (wmax_x, wmax_y, wmax_z), (wmin_x, wmax_y, wmax_z),
        ]
        edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ]
        for a, b in edges:
            pa = Point(x=corners[a][0], y=corners[a][1], z=corners[a][2])
            pb = Point(x=corners[b][0], y=corners[b][1], z=corners[b][2])
            box.points.append(pa)
            box.points.append(pb)
        self.bounds_pub.publish(box)

        # 2. Virtual tabletop safety plane at z = table_z (Marker id=1)
        plane = Marker()
        plane.header.stamp = stamp
        plane.header.frame_id = "base_link"
        plane.ns = "external_workspace"
        plane.id = 1
        plane.type = Marker.CUBE
        plane.action = Marker.ADD
        plane.pose.position.x = 0.5 * (wmin_x + wmax_x)
        plane.pose.position.y = 0.5 * (wmin_y + wmax_y)
        plane.pose.position.z = z_floor - 0.002
        plane.pose.orientation.w = 1.0
        plane.scale.x = max(0.05, wmax_x - wmin_x)
        plane.scale.y = max(0.05, wmax_y - wmin_y)
        plane.scale.z = 0.004
        if ws_clamped:
            plane.color.r, plane.color.g, plane.color.b, plane.color.a = 1.0, 0.25, 0.12, 0.48
        else:
            plane.color.r, plane.color.g, plane.color.b, plane.color.a = 0.15, 0.65, 0.85, 0.18
        self.bounds_pub.publish(plane)

        # 3. Unclamped desired EE target pose (can penetrate below z_floor to visualize clamping)
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = "base_link"
        pose_msg.pose.position.x = des_x
        pose_msg.pose.position.y = des_y
        pose_msg.pose.position.z = des_z
        pose_msg.pose.orientation.w = des_w
        pose_msg.pose.orientation.x = des_qx
        pose_msg.pose.orientation.y = des_qy
        pose_msg.pose.orientation.z = des_qz
        self.target_pub.publish(pose_msg)

        # 4. Floating 3D status HUD marker
        txt = Marker()
        txt.header.stamp = stamp
        txt.header.frame_id = "base_link"
        txt.ns = "external_status"
        txt.id = 0
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = 0.40
        txt.pose.position.y = 0.0
        txt.pose.position.z = 0.96
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.055

        wd_name = WATCHDOG_NAMES.get(wd_state, "UNKNOWN")
        clutch_str = "ENGAGED" if clutch_engaged else "DISENGAGED"
        ws_str = "CLAMPED" if ws_clamped else "OK"
        extra = " | DAMPED" if sing_damped else ""
        txt.text = (
            f"WATCHDOG: {wd_name} | CLUTCH: {clutch_str}\n"
            f"WORKSPACE: {ws_str}{extra} | EE z={ee_z:.3f}m | Jitter={jitter_us:.0f}us"
        )
        if wd_state == 2:
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 0.22, 0.22, 1.0
        elif wd_state == 3 or ws_clamped:
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 0.80, 0.15, 1.0
        elif wd_state == 1:
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.20, 0.95, 0.55, 1.0
        else:
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.45, 0.85, 1.0, 0.90
        self.status_pub.publish(txt)


def main() -> int:
    parser = argparse.ArgumentParser(description="UDP-to-RViz2 marker bridge for rt-teleop.")
    parser.add_argument("--bind-ip", default="127.0.0.1")
    parser.add_argument("--viz-port", type=int, default=9102)
    args = parser.parse_args()

    rclpy.init()
    node = TeleopVizBridge(args.bind_ip, args.viz_port)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
