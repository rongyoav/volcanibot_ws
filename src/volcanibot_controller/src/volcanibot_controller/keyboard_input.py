#!/usr/bin/env python3

"""
Simple keyboard input script for robot control.
Reads commands from stdin and publishes to /keyboard_control/command topic.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main(args=None):
    rclpy.init(args=args)
    
    node = Node("keyboard_input")
    pub = node.create_publisher(String, "/keyboard_control/command", 10)
    
    node.get_logger().info("Keyboard input ready!")
    node.get_logger().info("Enter commands as: 'angle distance' (e.g., '45 2.5')")
    node.get_logger().info("Commands:")
    node.get_logger().info("  'ss' or 'stop' - Emergency stop (works during rotation/movement)")
    node.get_logger().info("  'resume' - Resume paused command")
    node.get_logger().info("  'clear' - Clear command buffer and paused command")
    node.get_logger().info("  'set' - Set angular and linear velocities (interactive)")
    node.get_logger().info("Press Ctrl+C to exit")
    node.get_logger().info("")
    
    try:
        while rclpy.ok():
            try:
                line = input("Command: ").strip()
                if line:
                    cmd_lower = line.lower()
                    # Check for stop commands
                    if cmd_lower in ['ss', 'stop', 'emergency', 'abort', 'halt']:
                        node.get_logger().warn("EMERGENCY STOP!")
                        msg = String()
                        msg.data = "stop"
                        pub.publish(msg)
                    # Check for resume
                    elif cmd_lower == 'resume':
                        node.get_logger().info("Resume command sent")
                        msg = String()
                        msg.data = "resume"
                        pub.publish(msg)
                    # Check for clear
                    elif cmd_lower == 'clear':
                        node.get_logger().info("Clear command sent")
                        msg = String()
                        msg.data = "clear"
                        pub.publish(msg)
                    # Check for set command (interactive)
                    elif cmd_lower == 'set':
                        try:
                            angular_input = input("Set angular velocity (rad/s): ").strip()
                            linear_input = input("Set linear velocity (m/s): ").strip()
                            
                            angular = float(angular_input)
                            linear = float(linear_input)
                            
                            if angular <= 0 or linear <= 0:
                                node.get_logger().warn("Velocities must be positive values")
                            else:
                                set_cmd = f"set {angular} {linear}"
                                msg = String()
                                msg.data = set_cmd
                                pub.publish(msg)
                                node.get_logger().info(f"Sent: '{set_cmd}'")
                        except ValueError:
                            node.get_logger().warn("Invalid number format. Velocities not changed.")
                        except EOFError:
                            break
                    else:
                        msg = String()
                        msg.data = line
                        pub.publish(msg)
                        node.get_logger().info(f"Sent: '{line}'")
            except EOFError:
                break
            except KeyboardInterrupt:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
