#!/usr/bin/env python3
"""
test_sitl_precision_landing.py - Unit test suite for precision_landing_node
Verifies the Fallback logic: Spiral Search, Washout Lock, and Blind GPS Landing.
"""

import sys
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import unittest
from unittest.mock import MagicMock, patch
import rclpy
from addc_autonomy.precision_landing_node import PrecisionLandingNode

class TestPrecisionLandingLogic(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        patcher2 = patch('rclpy.node.Node.create_publisher')
        self.mock_pub = patcher2.start()
        self.addCleanup(patcher2.stop)

        patcher3 = patch('rclpy.node.Node.create_subscription')
        self.mock_sub = patcher3.start()
        self.addCleanup(patcher3.stop)
        
        patcher4 = patch('rclpy.node.Node.create_timer')
        self.mock_timer = patcher4.start()
        self.addCleanup(patcher4.stop)
        
        patcher5 = patch('rclpy.node.Node.create_service')
        self.mock_srv = patcher5.start()
        self.addCleanup(patcher5.stop)

        patcher6 = patch('rclpy.node.Node.declare_parameter')
        self.mock_param = patcher6.start()
        self.addCleanup(patcher6.stop)
        
        patcher7 = patch('rclpy.node.Node.get_parameter')
        mock_get_param = patcher7.start()
        from rclpy.parameter import Parameter
        param_defaults = {
            'landing_alt_threshold': 0.5,
            'descent_speed': 0.3,
            'spiral_radius_max': 2.0,
            'center_threshold': 0.15,
            'recenter_threshold': 0.35,
            'reacquire_trigger_alt': 1.2,
            'reacquire_target_alt': 2.0,
            'search_timeout': 20.0,
            'abort_offset_dist': 1.5,
            'horizontal_gain': 1.0,
        }
        def side_effect_get_param(name):
            if name in ['use_sim_time', 'start_type_description_service']:
                return Parameter(name, Parameter.Type.BOOL, False)
            elif name == 'camera_topic':
                return Parameter(name, Parameter.Type.STRING, '/camera/image_raw')
            val = param_defaults.get(name, 0.5)
            return Parameter(name, Parameter.Type.DOUBLE, float(val))
        mock_get_param.side_effect = side_effect_get_param
        
        self.addCleanup(patcher7.stop)

        self.node = PrecisionLandingNode()
        # Mock the velocity publishers
        self.node.velocity_pub = MagicMock()
        self.node.stamped_vel_pub = MagicMock()
        self.node.landing_cmd_pub = MagicMock()
        self.node.status_pub = MagicMock()

    def test_01_trigger_blind_landing_on_camera_fail(self):
        """Fallback C: If camera fails to init, it should trigger blind land."""
        # Mock hardware failure
        self.node._init_camera = MagicMock(return_value=False)
        
        response = MagicMock()
        self.node._start_landing_cb(None, response)
        
        self.assertTrue(self.node.camera_failed)
        self.node.landing_cmd_pub.publish.assert_called_once()
        self.assertFalse(self.node.is_active)

    def test_02_spiral_search_engagement(self):
        """Fallback A: If pad not found in FOV, engage spiral search."""
        self.node.is_active = True
        self.node.camera_failed = False
        self.node.current_alt = 10.0 # Above washout threshold
        
        # Mock vision to return False (not found)
        self.node._process_vision = MagicMock(return_value=(False, 0.0, 0.0))
        
        self.node._control_loop()
        
        self.assertTrue(self.node.in_spiral_search)
        self.node.velocity_pub.publish.assert_called_once()
        # Check that it commanded spiral velocities, not purely vertical descent
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.z, 0.0) # Maintains altitude during search
        self.node.stamped_vel_pub.publish.assert_called_once()
        stamped_msg = self.node.stamped_vel_pub.publish.call_args[0][0]
        self.assertEqual(stamped_msg.twist.linear.z, 0.0)

    def test_03_washout_lock_engagement(self):
        """Fallback B: If altitude < threshold, lock descent regardless of vision."""
        self.node.is_active = True
        self.node.camera_failed = False
        self.node.current_alt = 0.4 # Below threshold of 0.5
        
        self.node._control_loop()
        
        self.assertTrue(self.node.in_washout_lock)
        self.node.velocity_pub.publish.assert_called_once()
        # Should command pure vertical descent
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.x, 0.0)
        self.assertEqual(vel_msg.linear.y, 0.0)
        self.assertLess(vel_msg.linear.z, 0.0)
        self.node.stamped_vel_pub.publish.assert_called_once()
        stamped_msg = self.node.stamped_vel_pub.publish.call_args[0][0]
        self.assertEqual(stamped_msg.twist.linear.x, 0.0)
        self.assertEqual(stamped_msg.twist.linear.y, 0.0)
        self.assertLess(stamped_msg.twist.linear.z, 0.0)

    def test_04_centering_before_descent(self):
        """Fix 1: Must hold altitude (vz=0) while |err| > center_threshold, descend only when centered."""
        self.node.is_active = True
        self.node.camera_failed = False
        self.node.current_alt = 3.0 # At 3m altitude
        
        # Step A: Large error (err_x=0.4, err_y=0.3 -> err_mag=0.5 > 0.15)
        self.node._process_vision = MagicMock(return_value=(True, 0.4, 0.3))
        self.node._control_loop()
        
        # Should be centering: horizontal velocity applied, but vz MUST BE 0.0
        self.assertFalse(self.node.is_descending)
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.z, 0.0)
        self.assertNotEqual(vel_msg.linear.x, 0.0)
        
        # Step B: Centered error (err_x=0.05, err_y=0.05 -> err_mag=0.07 <= 0.15)
        self.node._process_vision = MagicMock(return_value=(True, 0.05, 0.05))
        self.node._control_loop()
        
        # Should now begin descent
        self.assertTrue(self.node.is_descending)
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.z, -self.node.descent_speed)
        
        # Step C: Pad drifts out beyond recenter_threshold (err_x=0.3, err_y=0.3 -> err_mag=0.42 > 0.35)
        self.node._process_vision = MagicMock(return_value=(True, 0.3, 0.3))
        self.node._control_loop()
        
        # Should pause descent to re-center
        self.assertFalse(self.node.is_descending)
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.z, 0.0)

    def test_05_climb_reacquire_when_pad_lost_at_low_altitude(self):
        """Fix 2: When pad is lost below reacquire_trigger_alt (1.2m), climb to 2.0m before spiraling."""
        self.node.is_active = True
        self.node.camera_failed = False
        self.node.current_alt = 1.0 # Below 1.2m threshold, above 0.5m washout
        self.node._process_vision = MagicMock(return_value=(False, 0.0, 0.0))
        
        self.node._control_loop()
        
        # Should engage climb reacquire, NOT spiral search at 1.0m
        self.assertTrue(self.node.in_climb_reacquire)
        self.assertFalse(self.node.in_spiral_search)
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.x, 0.0)
        self.assertEqual(vel_msg.linear.y, 0.0)
        self.assertEqual(vel_msg.linear.z, 0.35) # Climbing up
        
        # Now simulate climbing up to 2.1m (>= reacquire_target_alt 2.0m)
        self.node.current_alt = 2.1
        self.node._control_loop()
        
        # Reached safe altitude: climb done, spiral search engaged
        self.assertFalse(self.node.in_climb_reacquire)
        self.assertTrue(self.node.in_spiral_search)
        vel_msg = self.node.velocity_pub.publish.call_args[0][0]
        self.assertEqual(vel_msg.linear.z, 0.0)

    def test_06_search_timeout_triggers_offset_and_land(self):
        """Fix 3: Search timeout (20s) translates 1.5m clear of elevated pad and triggers LAND."""
        self.node.is_active = True
        self.node.camera_failed = False
        self.node.current_alt = 2.0
        self.node.home_center_pos = (0.0, 0.0)
        from geometry_msgs.msg import Point
        self.node.current_local_pos = Point(x=0.2, y=0.1, z=2.0)
        self.node._process_vision = MagicMock(return_value=(False, 0.0, 0.0))
        
        # Initialize search timer
        now_ns = self.node.get_clock().now().nanoseconds
        self.node.search_start_time = (now_ns / 1e9) - 25.0 # 25s elapsed (> 20s timeout)
        
        self.node._control_loop()
        
        # Must engage abort offset
        self.assertTrue(self.node.in_abort_offset)
        self.assertIsNotNone(self.node.abort_target_pos)
        target_x, target_y = self.node.abort_target_pos
        import math
        dist = math.hypot(target_x, target_y)
        self.assertAlmostEqual(dist, 1.5, places=2)
        
        # Simulating arrival at offset target
        self.node.current_local_pos.x = target_x
        self.node.current_local_pos.y = target_y
        self.node._control_loop()
        
        # Drone should have triggered blind land and deactivated
        self.node.landing_cmd_pub.publish.assert_called()
        land_call_arg = self.node.landing_cmd_pub.publish.call_args[0][0]
        self.assertEqual(land_call_arg.data, "LAND")
        self.assertFalse(self.node.is_active)

if __name__ == '__main__':
    unittest.main()
