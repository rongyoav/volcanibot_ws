#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
import math
from collections import deque

# State machine states
IDLE = "idle"
TURNING = "turning"
MOVING = "moving"
PAUSED = "paused"


class KeyboardControl(Node):
    def __init__(self):
        super().__init__("keyboard_control")
        
        # Publishers and subscribers
        self.cmd_vel_pub = self.create_publisher(
            TwistStamped, "/volcanibot_controller/cmd_vel", 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/volcanibot_controller/odom", self.odom_callback, 10
        )
        self.cmd_sub = self.create_subscription(
            String, "/keyboard_control/command", self.command_callback, 10
        )
        
        # State machine
        self.state = IDLE
        self.command_queue = deque()
        self.current_command = None
        self.paused_command = None  # Saved command when paused
        self.paused_state = None  # Saved state (TURNING or MOVING) when paused
        self.paused_start_pose = None  # Saved start pose when paused
        self.paused_start_yaw = None  # Saved start yaw when paused
        
        # Odometry tracking
        self.current_pose = None
        self.current_yaw = 0.0
        self.start_pose = None
        self.start_yaw = 0.0
        self.original_start_yaw = None  # Original heading when first command in queue started
        self.last_progress_time = None  # For auto-stop timeout
        self.last_progress_pose = None  # For detecting stuck condition
        self.last_progress_yaw = None
        
        # Control parameters
        self.angle_tolerance = 0.05  # rad (~2.86 degrees)
        self.distance_tolerance = 0.05  # meters
        self.angular_velocity = 0.5  # rad/s (default: 0.5 rad/s ~28.6 deg/s)
        self.linear_velocity = 0.5  # m/s (default: 0.5 m/s)
        self.max_command_time = 30.0  # seconds - auto-stop if command takes too long
        self.stuck_timeout = 5.0  # seconds - auto-stop if no progress
        
        # Timer for control loop
        self.control_timer = self.create_timer(0.1, self.control_loop)  # 10 Hz
        
        self.get_logger().info("Keyboard control node started")
        self.get_logger().info("Send commands to topic: /keyboard_control/command")
        self.get_logger().info("Format: 'angle distance' (e.g., '45 2.5')")
        self.get_logger().info("Angle in degrees, distance in meters")
        self.get_logger().info("Commands will be queued and executed sequentially")
        self.get_logger().info("")
        self.get_logger().info("Commands:")
        self.get_logger().info("  'ss' or 'stop' - Emergency stop (works during rotation/movement)")
        self.get_logger().info("  'resume' - Resume paused command")
        self.get_logger().info("  'clear' - Clear command buffer and paused command")
        self.get_logger().info("  'set' - Set angular and linear velocities (interactive)")
        self.get_logger().info("")
        self.get_logger().info("Auto-stop: Robot will auto-stop if stuck or command takes >30s")
        self.get_logger().info("")
        self.get_logger().info("To send commands, use:")
        self.get_logger().info("  ros2 topic pub /keyboard_control/command std_msgs/String \"data: '45 2.5'\"")
        self.get_logger().info("Or run: ros2 run volcanibot_controller keyboard_input")
    
    def command_callback(self, msg):
        """Callback for receiving commands via topic"""
        command_str = msg.data.strip()
        if not command_str:
            return
        
        cmd_lower = command_str.lower()
        
        # Check for emergency stop command FIRST
        if cmd_lower in ['ss', 'stop', 'emergency', 'abort', 'halt']:
            self.get_logger().warn(f"STOP command received: '{command_str}'")
            self.emergency_stop()
            return
        
        # Check for "0 0" stop command
        if command_str == '0 0':
            self.get_logger().warn(f"STOP command received: '{command_str}'")
            self.emergency_stop()
            return
        
        # Check for resume command
        if cmd_lower == 'resume':
            self.get_logger().info("RESUME command received")
            self.resume_command()
            return
        
        # Check for clear command
        if cmd_lower == 'clear':
            self.get_logger().info("CLEAR command received")
            self.clear_commands()
            return
        
        # Check for set velocity command (format: "set <angular> <linear>")
        if cmd_lower.startswith('set '):
            parts = command_str.split()
            if len(parts) == 3:
                try:
                    angular = float(parts[1])
                    linear = float(parts[2])
                    self.set_velocities(angular, linear)
                    return
                except ValueError:
                    self.get_logger().warn(f"Invalid set command format. Use: 'set <angular> <linear>' (got: '{command_str}')")
                    return
            else:
                self.get_logger().warn(f"Invalid set command format. Use: 'set <angular> <linear>' (got: '{command_str}')")
                return
        
        # Normal command
        self.get_logger().info(f"Received command: '{command_str}'")
        self.parse_and_queue_command(command_str)
    
    def parse_and_queue_command(self, line):
        """Parse command line and add to queue"""
        try:
            parts = line.split()
            if len(parts) != 2:
                self.get_logger().warn(f"Invalid command format. Use: 'angle distance' (got: '{line}')")
                return
            
            angle_deg = float(parts[0])
            distance = float(parts[1])
            
            if distance < 0:
                self.get_logger().warn("Distance must be positive")
                return
            
            # Convert angle to radians
            angle_rad = math.radians(angle_deg)
            
            # Normalize angle to [-pi, pi]
            angle_rad = math.atan2(math.sin(angle_rad), math.cos(angle_rad))
            
            command = {
                'angle': angle_rad,
                'distance': distance,
                'angle_deg': angle_deg  # Keep for logging
            }
            
            self.command_queue.append(command)
            self.get_logger().info(f"Queued command: turn {angle_deg:.1f}°, move {distance:.2f}m")
            
        except ValueError as e:
            self.get_logger().warn(f"Invalid number format: {e}")
        except Exception as e:
            self.get_logger().error(f"Error parsing command: {e}")
    
    def odom_callback(self, msg):
        """Update current pose and yaw from odometry"""
        self.current_pose = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        
        # Convert quaternion to yaw (rotation around z-axis)
        # yaw = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2))
        w = orientation.w
        x = orientation.x
        y = orientation.y
        z = orientation.z
        
        self.current_yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        
        # Debug: log first odometry received
        if not hasattr(self, '_odom_received'):
            self._odom_received = True
            self.get_logger().info(f"Odometry received! Position: ({self.current_pose.x:.3f}, {self.current_pose.y:.3f}), Yaw: {math.degrees(self.current_yaw):.1f}°")
    
    def quaternion_to_yaw(self, orientation):
        """Convert quaternion to yaw angle"""
        w = orientation.w
        x = orientation.x
        y = orientation.y
        z = orientation.z
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def control_loop(self):
        """Main control loop - called by timer"""
        if self.current_pose is None:
            self.get_logger().debug("Waiting for odometry...")
            return  # Wait for odometry
        
        # Check for auto-stop conditions (timeout or stuck)
        if self.state in [TURNING, MOVING] and self.current_command is not None:
            self.check_auto_stop()
        
        # State machine
        if self.state == IDLE:
            if self.command_queue:
                self.current_command = self.command_queue.popleft()
                self.start_pose = (self.current_pose.x, self.current_pose.y)
                self.start_yaw = self.current_yaw
                
                # If this is the first command after being idle, save original heading
                if self.original_start_yaw is None:
                    self.original_start_yaw = self.current_yaw
                
                self.state = TURNING
                self.last_progress_time = self.get_clock().now()
                self.last_progress_pose = (self.current_pose.x, self.current_pose.y)
                self.last_progress_yaw = self.current_yaw
                target_angle_deg = math.degrees(self.current_command['angle'])
                self.get_logger().info(
                    f"Starting command: turn {target_angle_deg:.1f}°, "
                    f"then move {self.current_command['distance']:.2f}m"
                )
                self.publish_zero_velocity()
        
        elif self.state == TURNING:
            self.handle_turning()
        
        elif self.state == MOVING:
            self.handle_moving()
        
        elif self.state == PAUSED:
            # Continuously publish zero velocity to ensure robot stops
            self.publish_zero_velocity()
    
    def handle_turning(self):
        """Handle turning state"""
        # Check if we've been stopped
        if self.state != TURNING:
            return
        
        if self.current_command is None:
            self.state = IDLE
            return
        
        # Calculate target yaw
        # Use original_start_yaw if available (for queued commands), otherwise use start_yaw
        reference_yaw = self.original_start_yaw if self.original_start_yaw is not None else self.start_yaw
        target_yaw = self.normalize_angle(reference_yaw + self.current_command['angle'])
        
        # Calculate angle difference
        angle_diff = self.normalize_angle(target_yaw - self.current_yaw)
        
        # Check if we've reached the target
        if abs(angle_diff) < self.angle_tolerance:
            self.get_logger().info("Turn complete, starting forward movement")
            self.start_pose = (self.current_pose.x, self.current_pose.y)
            self.state = MOVING
            self.last_progress_time = self.get_clock().now()
            self.last_progress_pose = (self.current_pose.x, self.current_pose.y)
            # Reset original_start_yaw after completing turn so next command uses new reference
            self.original_start_yaw = None
            self.publish_zero_velocity()
            return
        
        # Check for progress (update last_progress if moving)
        if abs(angle_diff) < abs(self.normalize_angle(target_yaw - self.last_progress_yaw)):
            self.last_progress_time = self.get_clock().now()
            self.last_progress_yaw = self.current_yaw
        
        # Publish angular velocity
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_footprint"
        
        # Determine direction and velocity
        if angle_diff > 0:
            cmd.twist.angular.z = min(self.angular_velocity, abs(angle_diff) * 2.0)
        else:
            cmd.twist.angular.z = -min(self.angular_velocity, abs(angle_diff) * 2.0)
        
        cmd.twist.linear.x = 0.0
        self.cmd_vel_pub.publish(cmd)
    
    def handle_moving(self):
        """Handle forward movement state"""
        # Check if we've been stopped
        if self.state != MOVING:
            return
        
        if self.current_command is None:
            self.state = IDLE
            return
        
        # Calculate distance traveled
        dx = self.current_pose.x - self.start_pose[0]
        dy = self.current_pose.y - self.start_pose[1]
        distance_traveled = math.sqrt(dx * dx + dy * dy)
        
        # Check if we've reached the target distance
        remaining_distance = self.current_command['distance'] - distance_traveled
        if remaining_distance <= self.distance_tolerance:
            self.get_logger().info(
                f"Movement complete. Traveled {distance_traveled:.2f}m "
                f"(target: {self.current_command['distance']:.2f}m)"
            )
            self.state = IDLE
            self.current_command = None
            # Reset original_start_yaw after completing movement
            self.original_start_yaw = None
            self.publish_zero_velocity()
            return
        
        # Check for progress (update last_progress if moving)
        current_pos = (self.current_pose.x, self.current_pose.y)
        if self.last_progress_pose:
            progress_dx = current_pos[0] - self.last_progress_pose[0]
            progress_dy = current_pos[1] - self.last_progress_pose[1]
            progress_dist = math.sqrt(progress_dx * progress_dx + progress_dy * progress_dy)
            if progress_dist > 0.01:  # Moved at least 1cm
                self.last_progress_time = self.get_clock().now()
                self.last_progress_pose = current_pos
        
        # Publish linear velocity
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_footprint"
        
        # Use proportional control for smooth deceleration
        velocity = min(self.linear_velocity, remaining_distance * 2.0)
        cmd.twist.linear.x = velocity
        cmd.twist.angular.z = 0.0
        
        self.cmd_vel_pub.publish(cmd)
    
    def check_auto_stop(self):
        """Check if robot should auto-stop due to timeout or being stuck"""
        if self.last_progress_time is None:
            return
        
        current_time = self.get_clock().now()
        time_since_start = (current_time - self.last_progress_time).nanoseconds / 1e9
        
        # Check for overall timeout
        if time_since_start > self.max_command_time:
            self.get_logger().warn(f"Auto-stop: Command timeout ({self.max_command_time}s)")
            self.emergency_stop(clear_queue=False)  # Don't clear queue, just pause
            return
        
        # Check for stuck condition (no progress for stuck_timeout seconds)
        if time_since_start > self.stuck_timeout:
            # Check if we're actually stuck
            if self.state == TURNING:
                # For turning, check if angle changed
                if self.last_progress_yaw is not None:
                    angle_change = abs(self.normalize_angle(self.current_yaw - self.last_progress_yaw))
                    if angle_change < 0.01:  # Less than 0.01 rad change
                        self.get_logger().warn(f"Auto-stop: Robot stuck during rotation ({self.stuck_timeout}s)")
                        self.emergency_stop(clear_queue=False)
                        return
            elif self.state == MOVING:
                # For moving, check if position changed
                if self.last_progress_pose:
                    dx = self.current_pose.x - self.last_progress_pose[0]
                    dy = self.current_pose.y - self.last_progress_pose[1]
                    dist_change = math.sqrt(dx * dx + dy * dy)
                    if dist_change < 0.01:  # Less than 1cm movement
                        self.get_logger().warn(f"Auto-stop: Robot stuck during movement ({self.stuck_timeout}s)")
                        self.emergency_stop(clear_queue=False)
                        return
    
    def emergency_stop(self, clear_queue=True):
        """Emergency stop - immediately stop robot"""
        self.get_logger().warn("=" * 50)
        self.get_logger().warn("EMERGENCY STOP ACTIVATED!")
        self.get_logger().warn(f"Current state: {self.state}")
        self.get_logger().warn("=" * 50)
        
        # Save current command if we're in the middle of one
        if self.state in [TURNING, MOVING] and self.current_command is not None:
            self.paused_command = self.current_command.copy()
            self.paused_state = self.state
            self.paused_start_pose = self.start_pose
            self.paused_start_yaw = self.start_yaw
            self.get_logger().info(f"Command paused. Use 'resume' to continue.")
        
        # Stop immediately - set state first to prevent control loop from continuing
        self.state = PAUSED
        if clear_queue:
            self.command_queue.clear()
        self.current_command = None
        self.last_progress_time = None
        self.original_start_yaw = None  # Reset original heading
        
        # Publish zero velocity immediately and multiple times to ensure it's received
        for i in range(10):
            self.publish_zero_velocity()
        
        self.get_logger().warn(f"State set to: {self.state}")
        if clear_queue:
            self.get_logger().info("Robot stopped. All commands cleared.")
        else:
            self.get_logger().info("Robot stopped. Command paused (use 'resume' to continue).")
    
    def set_velocities(self, angular, linear):
        """Set angular and linear velocities"""
        if angular <= 0 or linear <= 0:
            self.get_logger().warn("Velocities must be positive values")
            return
        
        self.angular_velocity = angular
        self.linear_velocity = linear
        self.get_logger().info(f"Velocities updated: Angular = {angular:.2f} rad/s, Linear = {linear:.2f} m/s")
    
    def clear_commands(self):
        """Clear command buffer and any paused command"""
        self.command_queue.clear()
        self.paused_command = None
        self.paused_state = None
        self.paused_start_pose = None
        self.paused_start_yaw = None
        self.original_start_yaw = None
        
        if self.state == PAUSED:
            self.state = IDLE
        
        self.get_logger().info("Command buffer and paused command cleared.")
    
    def resume_command(self):
        """Resume a paused command"""
        if self.state != PAUSED:
            self.get_logger().warn("No paused command to resume.")
            return
        
        if self.paused_command is None:
            self.get_logger().warn("No paused command to resume (may have been cleared).")
            self.state = IDLE
            return
        
        self.get_logger().info("Resuming paused command...")
        self.current_command = self.paused_command
        self.state = self.paused_state
        
        # Restore start positions
        self.start_pose = self.paused_start_pose
        self.start_yaw = self.paused_start_yaw
        
        # Reset progress tracking for resume
        self.last_progress_time = self.get_clock().now()
        self.last_progress_pose = (self.current_pose.x, self.current_pose.y)
        self.last_progress_yaw = self.current_yaw
        
        # If resuming from moving, recalculate remaining distance
        if self.state == MOVING:
            dx = self.current_pose.x - self.start_pose[0]
            dy = self.current_pose.y - self.start_pose[1]
            distance_traveled = math.sqrt(dx * dx + dy * dy)
            remaining = self.current_command['distance'] - distance_traveled
            if remaining > 0:
                # Update start_pose to current position and adjust distance
                self.start_pose = (self.current_pose.x, self.current_pose.y)
                self.current_command['distance'] = remaining
                self.get_logger().info(f"Resuming: move remaining {remaining:.2f}m")
            else:
                # Already reached target, complete the command
                self.get_logger().info("Command already complete.")
                self.state = IDLE
                self.current_command = None
        elif self.state == TURNING:
            target_angle_deg = math.degrees(self.current_command['angle'])
            self.get_logger().info(f"Resuming: turn {target_angle_deg:.1f}°")
        
        self.paused_command = None
        self.paused_state = None
        self.paused_start_pose = None
        self.paused_start_yaw = None
    
    def publish_zero_velocity(self):
        """Publish zero velocity command"""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_footprint"
        cmd.twist.linear.x = 0.0
        cmd.twist.angular.z = 0.0
        self.cmd_vel_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControl()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_zero_velocity()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
