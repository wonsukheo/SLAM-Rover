#!/usr/bin/env python3

# --- ROS 2 Core & Message Imports ---
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, Range
from geometry_msgs.msg import Twist, TransformStamped, PoseStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Bool

# --- Nav2 & SLAM Service/Action Imports ---
from action_msgs.msg import GoalStatusArray, GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.srv import ClearEntireCostmap
from slam_toolbox.srv import Reset as SlamReset

# --- System, Serial & Math Utilities ---
import subprocess
import signal
import serial
import math
import os

class RoverMasterNode(Node):
    def __init__(self):
        super().__init__('rover_master_node')

        # ================= PARAMETERS & HARDWARE CONFIG =================
        # Robot & Serial Parameters
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_base', 0.81)      # account tire scrub 0.47(base) * 1.861(adjust)
        self.declare_parameter('wheel_radius', 0.127)
        self.declare_parameter('ticks_per_rev', 90)

        # PS5 Controller Parameters
        self.declare_parameter('axis_linear', 1)        # Left stick up/down
        self.declare_parameter('axis_angular', 0)       # Left stick left/right
        self.declare_parameter('modeSwitch_button', 0)  # button X
        self.declare_parameter('speed_linear', 0.8)     # speed limit   m/s
        self.declare_parameter('speed_angular', 3.5)    # for ps5 ctrl  rad/s

        self.manual_mode = True
        self.prev_button_state = 0
        self.port = self.get_parameter('port').value    # using ROS2 parameter for expandability
        self.baud = self.get_parameter('baudrate').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value

        # ================= SERIAL CONNECTION TO ARDUINO =================
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.02)
            self.get_logger().info(f"Connected to Arduino Due on {self.port}")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open {self.port}: {e}")
            raise e

        # ================= STATE VARIABLES =================
        # Velocity State (Multiplexer)
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.last_joy_time = self.get_clock().now() # for watchdog
        self.last_nav_time = self.get_clock().now()
        self.nav_vx = 0.0
        self.nav_wz = 0.0
        self.last_sent_vx = None
        self.last_sent_wz = None
        self.last_cmd_send_time = self.get_clock().now() # Add this line

        # Odometry Tracking State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left_ticks = None
        self.prev_right_ticks = None
        self.prev_odom_time = self.get_clock().now()

        # Explore-Lite & Guided Override State
        self.explore_proc = None
        self.guided_explore_active = False
        self.guided_goal_time = None
        self.guided_goal_uuid = None

        # ================= ROS 2 PUBS, SUBS & SERVICES =================
        # Subscribers & Publishers
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10) # arg[3] QoS queue depth
        self.nav_sub = self.create_subscription(Twist, '/cmd_vel', self.nav_callback, 10) # buffer size
        self.active_cmd_pub = self.create_publisher(Twist, '/rover/active_cmd_vel', 10)   # Visualization Pub
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)    # Twist is 3D Velocity msg
        self.range_left_pub = self.create_publisher(Range, '/ultrasonic/left', 10)
        self.range_right_pub = self.create_publisher(Range, '/ultrasonic/right', 10)
        self.tf_broadcaster = TransformBroadcaster(self)    # ROS2 coordinate-frame tracker. odom -> base_link
                                                            # align Lidar scan as you move and to plan path       
        
        # Exploration & Goal Tracking
        self.explore_sub = self.create_subscription(Bool, '/rover/toggle_explore', self.explore_callback, 10)
        self.goal_pose_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_pose_callback, 10)
        self.nav_status_sub = self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self.nav_status_callback, 10
        )
        self.explore_status_pub = self.create_publisher(Bool, '/rover/explore_status', 10)
        self.mode_status_pub = self.create_publisher(Bool, '/rover/manual_mode', 10)

        # Safety & Recovery Clients
        self.estop_sub = self.create_subscription(Bool, '/rover/estop', self.estop_callback, 10)
        self.reset_sub = self.create_subscription(Bool, '/rover/reset_recovery', self.reset_recovery_callback, 10)
        self.cancel_goal_cli = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.clear_local_cli = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.clear_global_cli = self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.slam_reset_cli = self.create_client(SlamReset, '/slam_toolbox/reset')

        # ================= TIMERS =================
        self.create_timer(0.05, self.control_and_serial_loop)  # 20 Hz main loop
        self.create_timer(1.0, self.broadcast_explore_status)  # 1 Hz explore status

    # =========================================================================
    # SAFETY & RECOVERY HANDLERS
    # =========================================================================
    def reset_recovery_callback(self, msg: Bool):
        """Stops exploration, halts rover, clears Nav2 costmaps, and resets SLAM."""
        if not msg.data:
            return

        # 1. Stop Explore-Lite and clear guided override state
        self.get_logger().warn(">>> RECOVERY: Stopping explore, clearing costmaps & resetting SLAM <<<")
        
        self.guided_explore_active = False
        self.guided_goal_uuid = None
        self._stop_explore_process()
        self.broadcast_explore_status()

         # 2. Switch to Manual mode and halt motors immediately
        self.manual_mode = True
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.nav_vx = 0.0
        self.nav_wz = 0.0
        if self.ser.is_open:
            self.ser.write(b"v 0.000 0.000\n")
        self.send_led_mode(0)

        # 3. Cancel active Nav2 goal
        if self.cancel_goal_cli.service_is_ready():
            self.cancel_goal_cli.call_async(CancelGoal.Request())
        # 4. Clear local and global costmaps
        if self.clear_local_cli.service_is_ready():
            self.clear_local_cli.call_async(ClearEntireCostmap.Request())
        if self.clear_global_cli.service_is_ready():
            self.clear_global_cli.call_async(ClearEntireCostmap.Request())

        # 5. Reset SLAM Toolbox map via service only (keeps node active)
        if self.slam_reset_cli.service_is_ready():
            req = SlamReset.Request()
            req.pause_new_measurements = False
            self.slam_reset_cli.call_async(req)
            self.get_logger().info("SLAM Toolbox map reset requested.")
        else:
            self.get_logger().warn("/slam_toolbox/reset not ready; costmaps cleared only.")

    def estop_callback(self, msg: Bool):
        """Immediately halts motors, kills exploration, and forces manual mode."""
        if not msg.data:
            return

        self.get_logger().warn(">>> EMERGENCY STOP ACTIVATED <<<")
        self.guided_explore_active = False
        self.guided_goal_uuid = None

        # 1. Terminate Explore-Lite if running
        self._stop_explore_process()
        self.broadcast_explore_status()

        # 2. Force manual mode and clear all velocity targets
        self.manual_mode = True
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.nav_vx = 0.0
        self.nav_wz = 0.0

        # 3. Command Arduino motors to stop immediately
        if self.ser.is_open:
            self.ser.write(b"v 0.000 0.000\n")

        # 4. Reset LED to Manual Mode (Red)
        self.send_led_mode(0)
    # =========================================================================
    # AUTONOMOUS EXPLORATION & GUIDED OVERRIDE
    # =========================================================================
    def _start_explore_process(self):
        """Launches explore_lite in its own process group."""
        if self.explore_proc is None or self.explore_proc.poll() is not None:
            self.get_logger().info("Starting Explore-Lite...")
            self.manual_mode = False

            self.explore_proc = subprocess.Popen(
                [
                    "ros2", "launch", "explore_lite", "explore.launch.py",
                    "params_file:=/home/lidarrover/ros2_ws/src/rover_bringup/config/explore_params.yaml"
                ],
                preexec_fn=os.setsid
            )
            self.send_led_mode(2)  # Exploration Mode (Alternating Blue)

    def _stop_explore_process(self):
        """Terminates the explore_lite process group cleanly."""
        if self.explore_proc and self.explore_proc.poll() is None:
            self.get_logger().info("Terminating Explore-Lite process group...")
            try:
                os.killpg(os.getpgid(self.explore_proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            self.explore_proc = None

    def explore_callback(self, msg: Bool):
        """Starts or stops autonomous exploration."""
        self.guided_explore_active = False
        self.guided_goal_uuid = None
        if msg.data:
            self._start_explore_process()
        else:
            self._stop_explore_process()
            self.manual_mode = True
            self.nav_vx = 0.0
            self.nav_wz = 0.0
            self.send_led_mode(0)
        self.broadcast_explore_status()
        
    def goal_pose_callback(self, msg: PoseStamped):
        """Pauses explore_lite when a manual goal is sent during exploration."""
        is_exploring = (self.explore_proc is not None and self.explore_proc.poll() is None)
        if not is_exploring and not self.guided_explore_active:
            return

        self.get_logger().info(
            f"Guided exploration override -> x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}"
        )
        self._stop_explore_process()
        self.manual_mode = False
        self.guided_explore_active = True
        self.guided_goal_time = self.get_clock().now()
        self.guided_goal_uuid = None
        self.send_led_mode(2)
        self.broadcast_explore_status()

    def nav_status_callback(self, msg: GoalStatusArray):
        """Monitors Nav2 goal completion to automatically resume explore_lite after a guided override."""
        if not self.guided_explore_active or not msg.status_list:
            return

        # Capture the UUID of the newly accepted/executing guided goal
        if self.guided_goal_uuid is None:
            latest_item = msg.status_list[-1]
            if latest_item.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                self.guided_goal_uuid = bytes(latest_item.goal_info.goal_id.uuid)

        # Resume exploration once that specific goal finishes
        if self.guided_goal_uuid is not None:
            for item in msg.status_list:
                if bytes(item.goal_info.goal_id.uuid) == self.guided_goal_uuid:
                    if item.status in (
                        GoalStatus.STATUS_SUCCEEDED,
                        GoalStatus.STATUS_ABORTED,
                        GoalStatus.STATUS_CANCELED,
                    ):
                        self.get_logger().info("Guided goal finished. Resuming exploration...")
                        
                        self.guided_explore_active = False
                        self.guided_goal_uuid = None
                        self._start_explore_process()
                        self.broadcast_explore_status()
                    return

        # Fallback check if goal finished before UUID was captured
        elapsed = (self.get_clock().now() - self.guided_goal_time).nanoseconds / 1e9
        if elapsed > 1.5 and msg.status_list[-1].status in (
            GoalStatus.STATUS_SUCCEEDED,
            GoalStatus.STATUS_ABORTED,
            GoalStatus.STATUS_CANCELED,
        ):
            self.get_logger().info("Guided goal ended. Resuming exploration...")
            
            self.guided_explore_active = False
            self._start_explore_process()
            self.broadcast_explore_status()

    def broadcast_explore_status(self):
        is_running = (
            (self.explore_proc is not None and self.explore_proc.poll() is None)
            or self.guided_explore_active
        )
        status_msg = Bool()
        status_msg.data = is_running
        self.explore_status_pub.publish(status_msg)
        mode_msg = Bool()
        mode_msg.data = self.manual_mode
        self.mode_status_pub.publish(mode_msg)

    # =========================================================================
    # VELOCITY INPUTS (PS5 JOYSTICK & NAV2)
    # =========================================================================
    def joy_callback(self, msg: Joy):
        """Handles X-button mode switching and manual analog stick driving."""
        self.last_joy_time = self.get_clock().now()
        toggle_idx = self.get_parameter('modeSwitch_button').value

        # 1. Detect X Button Press (Rising Edge: 0 -> 1)
        if len(msg.buttons) > toggle_idx:
            current_btn = msg.buttons[toggle_idx]
            if current_btn == 1 and self.prev_button_state == 0:
                self.manual_mode = not self.manual_mode
                mode_str = "MANUAL" if self.manual_mode else "NAV2 / AUTO"
                self.get_logger().info(f"Switched control mode to: {mode_str}")

                # Send 0 for manual (Red), 1 for Nav2 (Blue) if not exploring
                if self.explore_proc is None or self.explore_proc.poll() is not None:
                    self.send_led_mode(0 if self.manual_mode else 1)
            self.prev_button_state = current_btn

        # 2. In Manual Mode, map analog stick to velocity
        if self.manual_mode:
            axis_lin = self.get_parameter('axis_linear').value
            axis_ang = self.get_parameter('axis_angular').value
            speed_lin = self.get_parameter('speed_linear').value
            speed_ang = self.get_parameter('speed_angular').value

            if len(msg.axes) > max(axis_lin, axis_ang):
                self.target_vx = msg.axes[axis_lin] * speed_lin
                self.target_wz = msg.axes[axis_ang] * speed_ang

    def nav_callback(self, msg: Twist):
        """Applies deadband and skid-steer friction breakaway compensation to Nav2 commands."""
        self.last_nav_time = self.get_clock().now()
        linear_x = msg.linear.x
        angular_z = msg.angular.z

        # 1. Minimum linear speed to break static friction during BackUp / approach
        MIN_LINEAR_VEL = 0.35
        if 0.01 < abs(linear_x) < MIN_LINEAR_VEL:
            linear_x = math.copysign(MIN_LINEAR_VEL, linear_x)

        # Open-loop skid-steer scrub breakaway compensation
        MIN_SCRUB_RAD = 1.4 # Lowered from 1.4 to prevent heading overshoot
        
        is_pivoting_in_place = abs(linear_x) < 0.05
        if is_pivoting_in_place:
            if abs(angular_z) <= 0.15:
                angular_z = 0.0
            elif abs(angular_z) < MIN_SCRUB_RAD:
                angular_z = math.copysign(MIN_SCRUB_RAD, angular_z)

        self.nav_vx = linear_x
        self.nav_wz = angular_z

    # =========================================================================
    # 20 HZ SERIAL I/O, ODOMETRY & ULTRASONIC PUBLISHING
    # =========================================================================
    def send_led_mode(self, mode: int):
        """Sends 'c <mode>\n' command to the Arduino Due."""
        if hasattr(self, 'ser') and self.ser.is_open:
            cmd = f"c {mode}\n"
            self.ser.write(cmd.encode('utf-8'))

    def control_and_serial_loop(self):
        """20 Hz loop: enforces watchdogs, sends velocity to Arduino, and parses telemetry."""
        now = self.get_clock().now()

        # 1. Watchdog checks (1.5s timeout for active control source)
        if not self.manual_mode:
            if (now - self.last_nav_time).nanoseconds / 1e9 < 1.5:
                self.target_vx = self.nav_vx
                self.target_wz = self.nav_wz
            else:
                self.target_vx = 0.0
                self.target_wz = 0.0
        # Watchdog - Manual
        elif (now - self.last_joy_time).nanoseconds / 1e9 >= 1.5:
            self.target_vx = 0.0
            self.target_wz = 0.0
            
        # for Debug. encoder reading failing
        if (now - self.prev_odom_time).nanoseconds / 1e9 > 0.5:
            self.get_logger().error("No encoder data from Arduino for >0.5s!", throttle_duration_sec=2.0)

        # 2. Publish active velocity for Foxglove/visualization
        active_twist = Twist()
        active_twist.linear.x = float(self.target_vx)
        active_twist.angular.z = float(self.target_wz)
        self.active_cmd_pub.publish(active_twist)

        # 3. Transmit velocity to Arduino on change or 0.25s heartbeat
        if self.ser.is_open:
            time_since_last_cmd = (now - self.last_cmd_send_time).nanoseconds / 1e9
            
            if (self.target_vx != self.last_sent_vx or self.target_wz != self.last_sent_wz) or (time_since_last_cmd >= 0.25):
                cmd = f"v {self.target_vx:.3f} {self.target_wz:.3f}\n"
                self.ser.write(cmd.encode('utf-8'))
                self.last_sent_vx = self.target_vx
                self.last_sent_wz = self.target_wz
                self.last_cmd_send_time = now

        # 4. Read pending Arduino telemetry ('e' = encoders, 'u' = ultrasonic)
        while self.ser.is_open and self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8').strip()
                parts = line.split()
                if len(parts) == 3:
                    if parts[0] == 'e':
                        self.update_odometry(int(parts[1]), int(parts[2]))
                    elif parts[0] == 'u':
                        self.publish_ultrasonic(float(parts[1]), float(parts[2]))
            except (ValueError, UnicodeDecodeError):
                continue
        
    def update_odometry(self, left_ticks, right_ticks):
        """Wheels Encoder Ticks -> math -> calculate 1. Pose 2. Actual Speed"""
        """(measured in last 50ms) and publish /odom + TF"""
        current_time = self.get_clock().now()

        if self.prev_left_ticks is None:
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.prev_odom_time = current_time
            return

        dt = (current_time - self.prev_odom_time).nanoseconds / 1e9
        if dt <= 0:
            return
        
        # 1. Convert delta Tick to Wheel Distance(meter)
        meters_per_tick = (2.0 * math.pi * self.wheel_radius) / float(self.ticks_per_rev)
        d_left = (left_ticks - self.prev_left_ticks) * meters_per_tick
        d_right = (right_ticks - self.prev_right_ticks) * meters_per_tick

        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks
        self.prev_odom_time = current_time

        # 2. Compute Chassis Displacement and Turn Angle
        d_dist = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.wheel_base

        # 3. Update 2D MAP Coordinates (x, y, theta)
        if d_dist != 0.0:
            self.x += d_dist * math.cos(self.theta + (d_theta / 2.0))
            self.y += d_dist * math.sin(self.theta + (d_theta / 2.0))
        self.theta += d_theta

        # 4. Convert Yaw(theta) to a 3D Quadrant (qz, qw)
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # 5. Broadcast odom -> base_link Transform
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)
        # Publish /odom topic
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = d_dist / dt
        odom.twist.twist.angular.z = d_theta / dt
        self.odom_pub.publish(odom)

    def publish_ultrasonic(self, left_cm, right_cm):
        """Publishes left and right ultrasonic distances as ROS 2 Range messages."""
        now = self.prev_odom_time.to_msg()
        
        for frame_id, dist_cm, pub in (
            ('ultrasonic_left_link', left_cm, self.range_left_pub),
            ('ultrasonic_right_link', right_cm, self.range_right_pub),
        ):
            msg = Range()
            msg.header.stamp = now
            msg.header.frame_id = frame_id
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = 0.26
            msg.min_range = 0.02
            msg.max_range = 2.0
            msg.range = (dist_cm / 100.0) if dist_cm > 0 else 2.0
            pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RoverMasterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_explore_process()
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':  
    main()