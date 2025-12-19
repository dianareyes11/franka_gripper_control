#!/usr/bin/env python3
"""
Simple Franka gripper control script.
Only controls the gripper - no arm movement.
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from franka_msgs.action import Grasp, Move
from franka_msgs.msg import GraspEpsilon
import numpy as np

class FrankaGripperControl(Node):
    def __init__(self):
        super().__init__('franka_gripper_control')
        self.get_logger().info("Franka Gripper Control Node Started")
        
        # Create action clients for gripper control
        self.cli_gripper_move = ActionClient(self, Move, '/panda_gripper/move')
        self.cli_gripper_grasp = ActionClient(self, Grasp, '/panda_gripper/grasp')
        
        # Gripper parameters
        self.gripper_speed = float(0.05)  # [m/s]
        self.gripper_width = float(0.08)  # [m] - fully open width
        self.gripper_force = float(1.0)   # [N] - grasping force
        
        self.get_logger().info("Gripper control initialized")

    def _spin_action_complete(self, goal_future):
        """Helper method to wait for action completion"""
        self.executor.spin_until_future_complete(goal_future)
        goal_handle = goal_future.result()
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
        success = result.success if result else False
        self.get_logger().info(f"Gripper open command completed: {success}")
        return success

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
        success = result.success if result else False
        self.get_logger().info(f"Gripper close command completed: {success}")
        return success

    def set_gripper_width(self, width):
        """Set gripper to a specific width (between 0 and 0.08 meters)"""
        width = max(0.0, min(width, 0.08))  # Clamp to valid range
        self.get_logger().info(f"Setting gripper width to {width}m...")
        
        if not self.cli_gripper_move.server_is_ready():
            self.get_logger().error("No 'move' action server available")
            return False
        
        goal = Move.Goal(width=float(width), speed=self.gripper_speed)
        result = self._action_send(self.cli_gripper_move, goal)
        success = result.success if result else False
        self.get_logger().info(f"Set width command completed: {success}")
        return success

def main(args=None):
    rclpy.init(args=args)
    
    # Create the node
    node = FrankaGripperControl()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    
    try:
        # Example sequence: Open, close, set specific width
        node.get_logger().info("Starting gripper test sequence...")
        
        # Open gripper fully
        if node.open_gripper():
            node.get_logger().info("Gripper opened successfully")
            
            # Close gripper
            if node.close_gripper():
                node.get_logger().info("Gripper closed successfully")
                
                # Set to half open
                node.set_gripper_width(0.04)
        
        node.get_logger().info("Gripper test sequence completed")
        
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
