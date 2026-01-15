#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped
import json
import time

class DataLogger(Node):
    def __init__(self):
        super().__init__('data_logger')
        
        self.data_log = []
        self.latest_data = {}
        
        # Subscribers
        self.create_subscription(Imu, 'imu/data', self.imu_callback, 10)
        self.create_subscription(NavSatFix, 'gps/fix', self.gps_callback, 10)
        self.create_subscription(PointStamped, 'gps/xy_position', self.gps_xy_callback, 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(JointState, 'joint_states', self.joint_callback, 10)
        
        # Timer to save data
        self.timer = self.create_timer(0.1, self.save_data)
        
        self.get_logger().info('Data Logger Started - Recording all sensor data')
    
    def imu_callback(self, msg):
        self.latest_data['imu'] = {
            'orientation': {
                'x': msg.orientation.x,
                'y': msg.orientation.y,
                'z': msg.orientation.z,
                'w': msg.orientation.w
            },
            'angular_velocity': {
                'x': msg.angular_velocity.x,
                'y': msg.angular_velocity.y,
                'z': msg.angular_velocity.z
            },
            'linear_acceleration': {
                'x': msg.linear_acceleration.x,
                'y': msg.linear_acceleration.y,
                'z': msg.linear_acceleration.z
            }
        }
    
    def gps_callback(self, msg):
        self.latest_data['gps_raw'] = {
            'latitude': msg.latitude,
            'longitude': msg.longitude,
            'altitude': msg.altitude,
            'status': msg.status.status
        }
    
    def gps_xy_callback(self, msg):
        self.latest_data['gps_xy'] = {
            'x': msg.point.x,
            'y': msg.point.y,
            'z': msg.point.z,
            'frame_id': msg.header.frame_id
        }
    
    def odom_callback(self, msg):
        self.latest_data['odom'] = {
            'position': {
                'x': msg.pose.pose.position.x,
                'y': msg.pose.pose.position.y,
                'z': msg.pose.pose.position.z
            },
            'orientation': {
                'x': msg.pose.pose.orientation.x,
                'y': msg.pose.pose.orientation.y,
                'z': msg.pose.pose.orientation.z,
                'w': msg.pose.pose.orientation.w
            },
            'velocity': {
                'linear': msg.twist.twist.linear.x,
                'angular': msg.twist.twist.angular.z
            }
        }
    
    def joint_callback(self, msg):
        self.latest_data['encoders'] = {
            'names': list(msg.name),
            'positions': list(msg.position),
            'velocities': list(msg.velocity) if msg.velocity else []
        }
    
    def save_data(self):
        if self.latest_data:
            data_point = {
                'timestamp': time.time(),
                'ros_time': self.get_clock().now().nanoseconds / 1e9,
                **self.latest_data
            }
            self.data_log.append(data_point)
            
            # Save every 100 samples
            if len(self.data_log) % 100 == 0:
                self.export_data()
                self.get_logger().info(f'Logged {len(self.data_log)} data points')
    
    def export_data(self):
        filename = f'/tmp/robot_data_{int(time.time())}.json'
        try:
            with open(filename, 'w') as f:
                json.dump(self.data_log, f, indent=2)
            self.get_logger().info(f'Data exported: {len(self.data_log)} points to {filename}')
        except Exception as e:
            self.get_logger().error(f'Failed to export data: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    logger = DataLogger()
    
    try:
        rclpy.spin(logger)
    except KeyboardInterrupt:
        # Save data on exit
        logger.export_data()
        logger.get_logger().info('Data logger shutting down...')
    finally:
        logger.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()