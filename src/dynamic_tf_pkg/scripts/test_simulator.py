import unittest
from unittest.mock import patch
import math
import rospy
from simulator import robot_simulator  # 假设你的模块名为your_module

class TestRobotSimulator(unittest.TestCase):

    @patch('rospy.Time.now')
    def test_update(self, mock_time):
        # 创建一个robot_simulator实例
        simulator = robot_simulator(linear_velocity=0.1, angular_velocity=0.05)

        # 模拟时间
        mock_time.return_value = rospy.Time(0)

        # 设置初始状态
        initial_x = 0.0
        initial_y = 0.0
        initial_theta = 0.0
        
        # 获取模拟器的当前状态
        self.assertEqual(simulator.current_x, initial_x)
        self.assertEqual(simulator.current_y, initial_y)
        self.assertEqual(simulator.current_theta, initial_theta)

        # 设定时间步长 dt 为 1 秒
        dt = 1.0
        simulator.update(dt)

        # 计算预期的结果
        expected_x = initial_x + simulator.linear_velocity * math.cos(initial_theta) * dt
        expected_y = initial_y + simulator.linear_velocity * math.sin(initial_theta) * dt
        expected_theta = initial_theta + simulator.angular_velocity * dt

        # 检查更新后的结果
        self.assertAlmostEqual(simulator.current_x, expected_x, places=5)
        self.assertAlmostEqual(simulator.current_y, expected_y, places=5)
        self.assertAlmostEqual(simulator.current_theta, expected_theta, places=5)

if __name__ == '__main__':
    unittest.main()
