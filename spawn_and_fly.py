#!/usr/bin/env python3

import math
import os
import signal
import subprocess
import sys
import time
import asyncio
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


# PX4_DIR    = os.path.expanduser("~/PX4-Autopilot")
# MODELS_DIR = os.path.expanduser("~/rob_drone_ws/install/drone_pkg/share/drone_pkg/models")


# ── PX4 Spawn (unchanged from your original) ─────────────────────────────────

PX4_DIR    = os.path.expanduser("~/PX4-Autopilot")
MODELS_DIR = os.path.expanduser("~/PX4-Autopilot/Tools/simulation/gz/models")
WORLD_FILE = os.path.expanduser("~/PX4-Autopilot/Tools/simulation/gz/worlds/classroom_world.sdf")

#  px4_process = subprocess.Popen(
#         [
#             "./bin/px4",
#             "-s", "etc/init.d-posix/rcS",
#             "-d"
#         ],
#         cwd=os.path.join(PX4_DIR, "build/px4_sitl_default"),  # ← key fix
#         env=px4_env,
#         preexec_fn=os.setsid,
#     ) 


def spawn_px4_drone(x, y, z, yaw_rad):
    pose = f"{x},{y},{z},0,0,{yaw_rad}"
    print(f"[INFO] Spawning drone at pose: {pose}")

    subprocess.run(
        "pkill -9 -f px4; pkill -9 -f 'gz sim'; pkill -9 -f mavros_node; sleep 3",
        shell=True, executable="/bin/bash"
    )

    env = os.environ.copy()
    env["GZ_SIM_RESOURCE_PATH"] = MODELS_DIR + ":" + env.get("GZ_SIM_RESOURCE_PATH", "")
    env["PX4_GZ_WORLD"]         = "classroom_world"
    env["PX4_GZ_MODEL_POSE"]    = pose
    # NO PX4_GZ_STANDALONE — let make handle everything

    print("[INFO] Starting Gazebo + PX4 + drone via make...")
    px4_process = subprocess.Popen(
        ["make", "px4_sitl", "gz_x500"],
        cwd=PX4_DIR,
        env=env,
        stdout=None,   # ← show PX4 output
        stderr=None,
        preexec_fn=os.setsid,
    )

    return px4_process


# ── Drone Controller Node ────────────────────────────────────────────────────

class DroneController(Node):

    def __init__(self):
        super().__init__("drone_controller")

        # QoS for MAVROS state topics
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )

        # ── Subscribers ──────────────────────────────────────────────────
        self.state_sub = self.create_subscription(
            State, "/mavros/state", self._state_cb, state_qos)

        self.pose_sub = self.create_subscription(
            PoseStamped, "/mavros/local_position/pose", self._pose_cb, state_qos)

        # ── Publisher ────────────────────────────────────────────────────
        self.setpoint_pub = self.create_publisher(
            PoseStamped, "/mavros/setpoint_position/local", 10)

        # ── Service clients ──────────────────────────────────────────────
        self.arming_client   = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.set_mode_client = self.create_client(SetMode, "/mavros/set_mode")

        # ── Internal state ───────────────────────────────────────────────
        self.current_state = State()
        self.current_pose  = PoseStamped()
        self._lock         = threading.Lock()

        self.get_logger().info("DroneController ready.")

    def _state_cb(self, msg):
        with self._lock:
            self.current_state = msg

    def _pose_cb(self, msg):
        with self._lock:
            self.current_pose = msg

    # ── Helpers ──────────────────────────────────────────────────────────────

    def _make_setpoint(self, north, east, up):
        """NED → ENU conversion for MAVROS (x=East, y=North, z=Up)."""
        sp = PoseStamped()
        sp.header.stamp    = self.get_clock().now().to_msg()
        sp.header.frame_id = "map"
        sp.pose.position.x = east    # ENU East  = NED North? No: ENU x=East
        sp.pose.position.y = north   # ENU y=North
        sp.pose.position.z = up      # ENU z=Up  (positive = up)
        return sp

    def _spin_for(self, seconds):
        """Keep spinning ROS callbacks for given seconds."""
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _publish_setpoint_for(self, north, east, up, seconds):
        """Publish a fixed setpoint while spinning for given seconds."""
        end = time.time() + seconds
        while time.time() < end:
            self.setpoint_pub.publish(self._make_setpoint(north, east, up))
            rclpy.spin_once(self, timeout_sec=0.05)

    def _call_service(self, client, request, label):
        """Call a service and wait for result."""
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"{label}: service not available!")
            return False
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.result()

    # ── Flight API ───────────────────────────────────────────────────────────

    def wait_for_connection(self, timeout_s=120):
        self.get_logger().info("Waiting for MAVROS FCU connection...")
        end = time.time() + timeout_s
        i = 0
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.5)
            with self._lock:
                connected = self.current_state.connected
                mode = self.current_state.mode
            i += 1
            # Print status every 5 seconds
            if i % 5 == 0:
                self.get_logger().info(
                    f"  [{int(time.time()-end+timeout_s)}s left] "
                    f"connected={connected} mode='{mode}'"
                )
            if connected:
                self.get_logger().info("FCU connected!")
                return
        raise RuntimeError("Timed out waiting for FCU connection.")
    
    def wait_for_position(self, timeout_s=60):
        self.get_logger().info("Waiting for position estimate...")
        end = time.time() + timeout_s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.5)
            with self._lock:
                x = self.current_pose.pose.position.x
                y = self.current_pose.pose.position.y
                z = self.current_pose.pose.position.z
            self.get_logger().info(
                f"  Position: ({x:.2f}, {y:.2f}, {z:.2f})"
            )
            if abs(x) > 0.01 or abs(y) > 0.01 or abs(z) > 0.01:
                self.get_logger().info(f"Position estimate OK: ({x:.2f}, {y:.2f}, {z:.2f})")
                return
            time.sleep(1)
        raise RuntimeError("No position estimate received. Check EKF2 in PX4 console.")

    def wait_for_armable(self, timeout_s=150):
        """Wait until PX4 reports the drone is armable."""
        self.get_logger().info("Waiting for armable state...")
        for i in range(timeout_s):
            rclpy.spin_once(self, timeout_sec=1.0)
            with self._lock:
                mode    = self.current_state.mode
                armed   = self.current_state.armed
                # MAVROS doesn't expose health directly — rely on mode + position
                x = self.current_pose.pose.position.x
                y = self.current_pose.pose.position.y
                z = self.current_pose.pose.position.z
            self.get_logger().info(
                f"  [{i+1}/{timeout_s}] mode={mode} armed={armed} "
                f"pos=({x:.2f},{y:.2f},{z:.2f})"
            )
            # Ready when we have a non-zero pose (EKF converged)
            if abs(x) > 0.0 or abs(y) > 0.0 or abs(z) > 0.0:
                self.get_logger().info("Drone position estimate available. Ready!")
                return
            time.sleep(1)
        raise RuntimeError("Drone did not become ready. Check: ros2 topic echo /mavros/state")

    def set_offboard_mode(self):
        req = SetMode.Request()
        req.custom_mode = "OFFBOARD"
        result = self._call_service(self.set_mode_client, req, "SetMode")
        if result and result.mode_sent:
            self.get_logger().info("OFFBOARD mode set.")
        else:
            self.get_logger().error("Failed to set OFFBOARD mode!")

    def arm(self):
        from mavros_msgs.srv import CommandLong

        self.get_logger().info("Arming drone...")
        force_client = self.create_client(CommandLong, "/mavros/cmd/command")

        if not force_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Command service not available!")

        req = CommandLong.Request()
        req.command = 400
        req.param1  = 1.0
        req.param2  = 21196.0

        future = force_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() and future.result().success:
            self.get_logger().info("Drone armed!")
        else:
            raise RuntimeError("Arming failed! Check: param set COM_ARM_CHK 0 in PX4 console")

    # ── Main Flight Logic (mirrors your original exactly) ────────────────────

    def fly_distance_at_angle(self, distance_m, angle_deg, height_m, yaw_deg):

        speed_mps         = 0.4
        descend_speed_mps = 0.25
        landing_height    = 0.35

        angle_rad   = math.radians(angle_deg)
        delta_north = distance_m * math.cos(angle_rad)
        delta_east  = distance_m * math.sin(angle_rad)

        # Get current ENU position and convert to NED
        rclpy.spin_once(self, timeout_sec=1.0)
        with self._lock:
            # MAVROS local_position/pose is ENU
            # ENU: x=East, y=North, z=Up
            start_north = self.current_pose.pose.position.y
            start_east  = self.current_pose.pose.position.x
            start_up    = self.current_pose.pose.position.z

        target_north  = start_north + delta_north
        target_east   = start_east  + delta_east
        flight_up     = abs(height_m)      # positive = up in ENU
        landing_up    = abs(landing_height)

        self.get_logger().info(
            f"Start  NED: ({start_north:.2f}, {start_east:.2f}, {start_up:.2f})")
        self.get_logger().info(
            f"Target NED: ({target_north:.2f}, {target_east:.2f})")
        self.get_logger().info(
            f"Flight height: {height_m}m | Landing height: {landing_height}m")

        # ── Pre-publish setpoints (OFFBOARD requires stream before switch) ──
        self.get_logger().info("Pre-publishing setpoints...")
        self._publish_setpoint_for(start_north, start_east, flight_up, seconds=2.0)

        # ── Switch to OFFBOARD then arm ──────────────────────────────────
        self.set_offboard_mode()
        self.arm()

        # ── Takeoff: climb to flight height ──────────────────────────────
        self.get_logger().info(f"Climbing to {height_m}m...")
        self._publish_setpoint_for(start_north, start_east, flight_up, seconds=6.0)

        # ── Fly to target ─────────────────────────────────────────────────
        self.get_logger().info(f"Flying to target at {speed_mps} m/s...")
        steps    = max(1, int((abs(distance_m) / speed_mps) / 0.05))
        interval = 0.05

        for i in range(steps + 1):
            ratio = i / steps
            sp = self._make_setpoint(
                start_north + ratio * delta_north,
                start_east  + ratio * delta_east,
                flight_up,
            )
            self.setpoint_pub.publish(sp)
            rclpy.spin_once(self, timeout_sec=interval)

        # ── Hold at target ────────────────────────────────────────────────
        self.get_logger().info("Holding at target...")
        self._publish_setpoint_for(target_north, target_east, flight_up, seconds=3.0)

        # ── Descend ───────────────────────────────────────────────────────
        self.get_logger().info(f"Descending to {landing_height}m...")
        descend_steps = max(1, int(
            (abs(flight_up - landing_up) / descend_speed_mps) / 0.05
        ))

        for i in range(descend_steps + 1):
            ratio = i / descend_steps
            current_up = flight_up + ratio * (landing_up - flight_up)
            sp = self._make_setpoint(target_north, target_east, current_up)
            self.setpoint_pub.publish(sp)
            rclpy.spin_once(self, timeout_sec=0.05)

        # ── Land ──────────────────────────────────────────────────────────
        self.get_logger().info("Sending land command...")
        req = SetMode.Request()
        req.custom_mode = "AUTO.LAND"
        self._call_service(self.set_mode_client, req, "Land")
        self.get_logger().info("Landing initiated.")
    
    def disable_arming_checks(self):
        """Disable preflight checks for SITL simulation."""
        from mavros_msgs.srv import ParamSetV2
        from rcl_interfaces.msg import ParameterValue

        self.get_logger().info("Disabling arming checks for SITL...")

        client = self.create_client(ParamSetV2, "/mavros/param/set_v2")
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn("Param service not available, skipping arming check disable")
            return

        req = ParamSetV2.Request()
        req.param_id = "COM_ARM_CHK"
        req.value = ParameterValue(type=2, integer_value=0)  # type 2 = INT

        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        self.get_logger().info("Arming checks disabled.")


# ── Entry Point ───────────────────────────────────────────────────────────────

def main():
    spawn_x        = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
    spawn_y        = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    spawn_z        = float(sys.argv[3]) if len(sys.argv) > 3 else 0.2
    spawn_yaw_rad  = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
    distance_m     = float(sys.argv[5]) if len(sys.argv) > 5 else 2.0
    move_angle_deg = float(sys.argv[6]) if len(sys.argv) > 6 else 0.0
    height_m       = float(sys.argv[7]) if len(sys.argv) > 7 else 2.0
    yaw_deg        = float(sys.argv[8]) if len(sys.argv) > 8 else move_angle_deg

    px4_process    = None
    mavros_process = None

    try:
        # Start Gazebo + PX4 + drone via make (handles everything)
        px4_process = spawn_px4_drone(spawn_x, spawn_y, spawn_z, spawn_yaw_rad)

        print("[INFO] Waiting 35s for Gazebo + PX4 to fully initialize...")
        time.sleep(35)

        # Verify PX4 MAVLink port is open before starting MAVROS
        print("[INFO] Checking PX4 MAVLink port...")
        for i in range(10):
            result = subprocess.run(
                "ss -ulnp | grep 14580",
                shell=True, capture_output=True, text=True
            )
            if result.stdout.strip():
                print(f"[INFO] PX4 MAVLink port 14580 is open!")
                break
            print(f"[INFO] Waiting for port 14580... ({i+1}/10)")
            time.sleep(3)
        else:
            raise RuntimeError("PX4 MAVLink port 14580 never opened. Check PX4 console.")

        # Start MAVROS
        print("[INFO] Starting MAVROS...")
        mavros_process = subprocess.Popen([
            "ros2", "run", "mavros", "mavros_node",
            "--ros-args",
            "-p", "fcu_url:=udp://:14581@127.0.0.1:14580",
            "-p", "tgt_system:=1",
            "-p", "tgt_component:=1",
        ], preexec_fn=os.setsid)

        print("[INFO] Waiting 10s for MAVROS to connect...")
        time.sleep(5)

        # ROS 2 flight control
        rclpy.init()
        node = DroneController()

        node.wait_for_connection(timeout_s=60)
        node.wait_for_position(timeout_s=60)
        node.disable_arming_checks()   
        node.fly_distance_at_angle(distance_m, move_angle_deg, height_m, yaw_deg)

        print("[INFO] Mission complete.")

    except KeyboardInterrupt:
        print("\n[INFO] Interrupted by user.")

    except Exception as e:
        print(f"[ERROR] {e}")

    finally:
        print("[INFO] Shutting down all processes...")
        try:
            rclpy.shutdown()
        except Exception:
            pass
        for proc in [mavros_process, px4_process]:
            if proc:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    proc.wait(timeout=5)
                except Exception:
                    pass
        print("[INFO] All done.")


if __name__ == "__main__":
    main()