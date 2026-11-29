#!/usr/bin/env python3
"""
test_sitl_mission_control.py - Unit tests for the Mission Control Orchestrator node.
Verifies the robust state machine transitions:
(Init -> Takeoff -> Search -> Target Found -> Return to Home -> Releasing Camera -> Landing).
"""

import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import unittest
from unittest.mock import MagicMock, patch
import rclpy
import rclpy.duration
from addc_autonomy.mission_control_node import MissionControlNode
from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool

class TestMissionControlLogic(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        patcher1 = patch('rclpy.node.Node.create_publisher')
        self.mock_pub = patcher1.start()
        self.addCleanup(patcher1.stop)

        patcher2 = patch('rclpy.node.Node.create_subscription')
        self.mock_sub = patcher2.start()
        self.addCleanup(patcher2.stop)
        
        patcher3 = patch('rclpy.node.Node.create_timer')
        self.mock_timer = patcher3.start()
        self.addCleanup(patcher3.stop)
        
        patcher4 = patch('rclpy.node.Node.create_client')
        self.mock_client = patcher4.start()
        self.addCleanup(patcher4.stop)

        patcher5 = patch('rclpy.node.Node.declare_parameter')
        self.mock_param = patcher5.start()
        self.addCleanup(patcher5.stop)
        
        patcher6 = patch('rclpy.node.Node.get_parameter')
        mock_get_param = patcher6.start()
        
        from rclpy.parameter import Parameter
        def side_effect_get_param(name):
            if name in ['use_sim_time', 'start_type_description_service']:
                return Parameter(name, Parameter.Type.BOOL, False)
            elif name in ['require_vision', 'enable_watchdog']:
                return Parameter(name, Parameter.Type.BOOL, True)
            elif name in ['search_altitude', 'target_altitude']:
                return Parameter(name, Parameter.Type.DOUBLE, 3.0)
            return Parameter(name, Parameter.Type.DOUBLE, 0.0)
        mock_get_param.side_effect = side_effect_get_param
        self.addCleanup(patcher6.stop)

        self.node = MissionControlNode()
        
        # Inject mock publishers and clients for tracking calls
        self.node.local_pos_pub = MagicMock()
        self.node.set_mode_client = MagicMock()
        self.node.arm_client = MagicMock()
        self.node.takeoff_client = MagicMock()
        self.node.search_activate_pub = MagicMock()
        self.node.release_cam_client = MagicMock()
        self.node.landing_start_client = MagicMock()

    def test_01_init_to_takeoff(self):
        """Verifies transition from INIT to TAKEOFF when armed, guided, and telemetry is ready."""
        self.assertEqual(self.node.current_state, "INIT")
        
        self.node.mavros_state.connected = True
        self.node.mavros_state.mode = "GUIDED"
        self.node.mavros_state.armed = True
        self.node.stream_rate_requested = True
        self.node.home_set_requested = True
        
        # Simulate elapsed time > 2 seconds
        self.node.last_service_time = self.node.get_clock().now() - rclpy.duration.Duration(seconds=3)
        self.node.current_pose.header.stamp = self.node.get_clock().now().to_msg()
        self.node.current_pose.pose.position.x = 0.0
        self.node.current_pose.pose.position.y = 0.0
        self.node.current_pose.pose.position.z = 0.0
        
        self.node._state_machine_loop()
        self.assertEqual(self.node.current_state, "TAKEOFF")
        self.node.takeoff_client.call_async.assert_called_once()

    def test_02_takeoff_to_searching(self):
        """Verifies activation of Search Grid when takeoff climb threshold is reached."""
        self.node.mavros_state.connected = True
        self.node.current_state = "TAKEOFF"
        
        # Simulate current altitude reaching target 3.0m (threshold is max(1.5, 3.0-0.4) = 2.6m)
        self.node.current_pose.pose.position.z = 2.9
        
        self.node._state_machine_loop()
        self.assertEqual(self.node.current_state, "SEARCHING")
        self.node.search_activate_pub.publish.assert_called_once()

    def test_03_target_found_trigger(self):
        """Verifies vision callback triggers TARGET_FOUND state correctly."""
        self.node.current_state = "SEARCHING"
        self.assertFalse(self.node.target_found)
        
        msg = String()
        msg.data = "42"
        self.node._vision_cb(msg)
        
        self.assertTrue(self.node.target_found)
        self.assertEqual(self.node.current_state, "TARGET_FOUND")

    def test_04_target_found_to_rth_and_landing(self):
        """Verifies orchestrator executes Return to Home, releases camera sequentially, and triggers landing."""
        self.node.mavros_state.connected = True
        self.node.current_state = "TARGET_FOUND"
        
        # Step A: Transitions from TARGET_FOUND to RETURN_TO_HOME
        self.node._state_machine_loop()
        self.assertEqual(self.node.current_state, "RETURN_TO_HOME")
        
        # Step B: Reaching HOME initiates camera release
        self.node.current_pose.pose.position.x = self.node.home_x
        self.node.current_pose.pose.position.y = self.node.home_y
        self.node._state_machine_loop()
        self.assertEqual(self.node.current_state, "RELEASING_CAMERA")
        self.node.release_cam_client.call_async.assert_called_once()
        
        # Step C: Camera release settling delay expires -> triggers precision landing
        self.node.camera_release_start_time = self.node.get_clock().now() - rclpy.duration.Duration(seconds=2)
        self.node._state_machine_loop()
        self.assertEqual(self.node.current_state, "LANDING")
        self.node.landing_start_client.call_async.assert_called_once()

    def test_05_search_completed_failsafe(self):
        """Verifies orchestrator returns to home if search area is exhausted without spotting target."""
        self.node.current_state = "SEARCHING"
        msg = Bool()
        msg.data = True
        self.node._search_completed_cb(msg)
        self.assertEqual(self.node.current_state, "RETURN_TO_HOME")

if __name__ == '__main__':
    unittest.main()
