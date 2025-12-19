#!/usr/bin/env python3
"""
Simple Franka gripper control script.
Only controls the gripper - no arm movement.
UPDATED: Uses correct action names for real hardware
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from franka_msgs.action import Grasp, Move
from franka_msgs.msg import GraspEpsilon
import numpy as np
import time

class FrankaGripperControl(Node):
    def __init__(self):
        super().__init__('franka_gripper_control')
        self.get_logger().info("Franka Gripper Control Node Started")
        
        # Create action clients for gripper control - USING CORRECT NAMES
        self.cli_gripper_move = ActionClient(self, Move, '/panda_gripper/move')
        self.cli_gripper_grasp = ActionClient(self, Grasp, '/panda_gripper/grasp')
        
        # Gripper parameters
        self.gripper_speed = float(0.05)  # [m/s]
        self.gripper_width = float(0.08)  # [m] - fully open width
        self.gripper_force = float(1.0)   # [N] - grasping force
        
        self.get_logger().info("Gripper control initialized - waiting for servers...")
        
        # Wait for action servers to be available
        self.wait_for_servers()

    def wait_for_servers(self):
        """Wait for action servers to become available"""
        self.get_logger().info("Waiting for move action server...")
        self.cli_gripper_move.wait_for_server(timeout_sec=5.0)
        self.get_logger().info("Move action server available!")
        
        self.get_logger().info("Waiting for grasp action server...")
        self.cli_gripper_grasp.wait_for_server(timeout_sec=5.0)
        self.get_logger().info("Grasp action server available!")

    def _spin_action_complete(self, goal_future):
        """Helper method to wait for action completion"""
        self.executor.spin_until_future_complete(goal_future)
        goal_handle = goal_future.result()
        if goal_handle is None:
            self.get_logger().error("Goal was rejected!")
            return None
            
        result_future = goal_handle.get_result_async()
        self.executor.spin_until_future_complete(result_future)
        return result_future.result().result

    def _action_send(self, action, goal):
        """Helper method to send action goals"""
        goal_future = action.send_goal_async(goal)
        result = self._spin_action_complete(goal_future)
        return result

    def open_gripper(self):
        """Open the gripper to the configured width"""
        self.get_logger().info("Opening gripper...")
        
        if not self.cli_gripper_move.server_is_ready():
            self.get_logger().error("No 'move' action server available")
            return False
        
        # Create move goal to open gripper
        goal = Move.Goal(
            width=self.gripper_width,    # target width [m]
            speed=self.gripper_speed,    # movement speed [m/s]
        )
        
        result = self._action_send(self.cli_gripper_move, goal)
        if result:
            success = result.success
            self.get_logger().info(f"Gripper open command completed: {success}")
            return success
        else:
            self.get_logger().error("Gripper open command failed!")
            return False

    def close_gripper(self):
        """Close the gripper with specified force"""
        self.get_logger().info("Closing gripper...")
        
        if not self.cli_gripper_grasp.server_is_ready():
            self.get_logger().error("No 'grasp' action server available")
            return False
        
        # Create grasp goal to close gripper
        goal = Grasp.Goal(
            width=float(0),              # fully closed [m]
            speed=self.gripper_speed,    # closing speed [m/s]
            force=self.gripper_force,    # grasping force [N]
            epsilon=GraspEpsilon(inner=np.inf, outer=np.inf),  # tolerance
        )
        
        result = self._action_send(self.cli_gripper_grasp, goal)
        if result:
            success = result.success
            self.get_logger().info(f"Gripper close command completed: {success}")
            return success
        else:
            self.get_logger().error("Gripper close command failed!")
            return False

def main(args=None):
    rclpy.init(args=args)
    
    # Create the node
    node = FrankaGripperControl()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    
    try:
        # Wait a moment for everything to initialize
        time.sleep(1.0)
        
        # Example sequence: Open, close
        node.get_logger().info("Starting gripper test sequence...")
        
        # Open gripper fully
        if node.open_gripper():
            node.get_logger().info("Gripper opened successfully")
            time.sleep(1.0)  # Small pause
            
            # Close gripper
            if node.close_gripper():
                node.get_logger().info("Gripper closed successfully")
        
        node.get_logger().info("Gripper test sequence completed")
        
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    except Exception as e:
        node.get_logger().error(f"Error: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
