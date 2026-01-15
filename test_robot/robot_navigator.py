#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import Imu, NavSatFix, JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64,String
import math
class RobotNavigator(Node):
    def __init__(self):
        super().__init__('robot_navigator')

        #publishers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel',10)
        self.imu_processed_pub = self.create_publisher(Imu, 'imu/processed',10)
        self.gps_processed_pub = self.create_publisher(NavSatFix, 'gps/processed',10)
        self.odom_processed_pub = self.create_publisher(Odometry, 'odom/processed',10)
        self.yaw_pub =self.create_publisher(Float64, 'robot/yaw',10)
        self.distance_to_goal_pub = self.create_publisher(Float64, 'navigation/distance_to_goal', 10)
        self.status_pub = self.create_publisher(String, 'navigation/status', 10)

        #subscribers
        self.imu_sub = self.create_subscription(Imu,'imu/data',self.imu_callback, 10)
        self.gps_sub = self.create_subscription(NavSatFix,'gps/fix',self.gps_callback, 10)
        self.gps_xy_sub = self.create_subscription(PointStamped,'gps/xy_position',self.gps_xy_callback, 10)
        self.odom_sub = self.create_subscription(Odometry,'odom',self.odom_callback, 10)
        self.joint_sub = self.create_subscription(JointState,'joint_states',self.joint_callback, 10)

        #data storage
        self.current_pose = None
        self.gps_xy_position = None
        self.imu_data = None
        self.gps_data = None
        self.encoder_data = None

        #Navigation state
        self.waypoints = []
        self.current_waypoint_idx = 0
        self.navigation_active = False

        #control parameters
        self.linear_kp = 0.5
        self.angular_kp = 1.0
        self.goal_tolerance = 0.8
        self.max_linear_speed = 0.5
        self.max_angular_speed = 0.5
        self.frame_rotation_offset = math.radians(45) # rotation from robot frmae to world frame
        self.use_frame_compensation = True
        self.invert_angular = False # inverting the turning direction
        
        #timer for navigation loop
        self.timer = self.create_timer(0.1, self.navigation_loop)
        self.get_logger().info('Robot Navigator Node Started')

    def transform_waypoint(self,x,y,rotation_offset):
        cos_theta= math.cos(rotation_offset)
        sin_theta=math.sin(rotation_offset)

        x_new = x * cos_theta - y * sin_theta
        y_new = x * sin_theta + y * cos_theta
        return x_new, y_new

    def imu_callback(self, msg):
        self.imu_data = msg
    
        #publish IMU  data
        self.imu_processed_pub.publish(msg)

        #extract and publish yaw angle
        yaw = self.get_yaw_from_quaternion(msg.orientation)
        yaw_msg = Float64()
        yaw_msg.data = yaw
        self.yaw_pub.publish(yaw_msg)


        # log IMU  data
        self.get_logger().info(
            f'IMU: Yaw={math.degrees(yaw):. 2f},'
            f'Angular Vel Z={msg.angular_velocity.z:.3f} rad/s',
            throttle_duration_sec=2.0
        )

    def gps_callback(self, msg):
        self.gps_data = msg

        #publish gps data
        self.gps_processed_pub.publish(msg)

        #log GPS data

        self.get_logger().info(
            f'GPS: Lat={msg.latitude:.6f}, Lon={msg.longitude:.6f}, Alt={msg.altitude:.2f}m',
            throttle_duration_sec=2.0
        )

    def gps_xy_callback(self, msg):
        self.gps_xy_position = msg
        #gps xy position
        self.get_logger().info(
            f'GPS X/Y: X={msg.point.x:.3f}m, Y={msg.point.y:.3f}m',
            throttle_duration_sec = 2.0
        )
    def odom_callback(self, msg):
        if msg is None or msg.pose is None:
            return
        self.current_pose = msg.pose.pose

        #publish the odometry
        self.odom_processed_pub.publish(msg)

        #log the odometry data
        self.get_logger().info(
            f'Odom: X={msg.pose.pose.position.x:.3f}m,'
            f'Y ={msg.pose.pose.position.y:.3f}m,'
            f'linear vel_X={msg.twist.twist.linear.x:.3f}m/s,'
            f'vel_Y={msg.twist.twist.linear.y:.3f}m/s',
            throttle_duration_sec=2.0
        )

    def joint_callback(self, msg):
        self.encoder_data = msg
        #calculate the wheel speed
        
        name_to_idx = {n: i for i, n in enumerate(msg.name)}

        left_name  = 'front_left_wheel_joint'
        right_name = 'front_right_wheel_joint'

        if left_name in name_to_idx and right_name in name_to_idx:
            li = name_to_idx[left_name]
            ri = name_to_idx[right_name]

        if li < len(msg.velocity) and ri < len(msg.velocity):
            left_vel = msg.velocity[li]
            right_vel = msg.velocity[ri]
            self.get_logger().info(
                f'Encoders: L={left_vel:.2f} rad/s, R={right_vel:.2f} rad/s',
                throttle_duration_sec=2.0
            )
    def set_waypoints(self, waypoints):
        self.waypoints= [
            self.transform_waypoint(x, y, self.frame_rotation_offset) 
            for x, y in waypoints
        ]
        self.current_waypoint_idx = 0
        self.navigation_active = True
        self.get_logger().info(f'waypoints set: {waypoints}')

        #publish state
        status_msg = String()
        status_msg.data = f'Navigation started with {len(waypoints)} waypoints'
        self.status_pub.publish(status_msg)

    def navigation_loop(self):
        if not self.navigation_active or not self.waypoints:
            return
        if self.current_pose is None:
            return
        # get current target
        if self.current_waypoint_idx >= len(self.waypoints):
            self.get_logger().info('all waypoints reached')
            self.navigation_active = False
            self.stop_robot()


            #publish completion status
            status_msg=String()
            status_msg.data = 'all waypoints reached'
            self.status_pub.publish(status_msg)
            return
        
        target_x, target_y = self.waypoints[self.current_waypoint_idx]


        # calculate distance and angle target
        dx = target_x - self.current_pose.position.x
        dy = target_y - self.current_pose.position.y
        distance = math.sqrt(dx**2 + dy **2)
        target_angle = math.atan2(dy,dx)

        # get the currnet yaw 
        current_yaw = self.get_yaw_from_quaternion(self.current_pose.orientation)
        angle_diff = self.normalize_angle(target_angle - current_yaw)

        self.get_logger().info(
        f'Current: ({self.current_pose.position.x:.2f}, {self.current_pose.position.y:.2f}) '
        f'Target: ({target_x:.2f}, {target_y:.2f}) '
        f'Yaw: {math.degrees(current_yaw):.1f}° '
        f'Target angle: {math.degrees(target_angle):.1f}° '
        f'Angle diff: {math.degrees(angle_diff):.1f}° '
        f'Distance: {distance:.2f}m',
        throttle_duration_sec=1.0
        )
        
        #publish distance to goal
        distance_msg = Float64()
        distance_msg.data = distance
        self.distance_to_goal_pub.publish(distance_msg)

        #check if reached target
        if distance < self.goal_tolerance:
             self.get_logger().info(
                f'Reached waypoint {self.current_waypoint_idx + 1}/{len(self.waypoints)}: '
                f'({target_x:.2f}, {target_y:.2f})'
            )
             
            # Publish waypoint reached status
             status_msg = String()
             status_msg.data = f'Reached waypoint {self.current_waypoint_idx + 1}/{len(self.waypoints)}'
             self.status_pub.publish(status_msg)
            
             self.current_waypoint_idx += 1
            
             return

        #control logic
        cmd = Twist()
        cmd.angular.z = self.angular_kp *angle_diff 
        cmd.linear.x = min(0.5,self.linear_kp * distance)

        # reduce linear speed wheen turning
        if abs(angle_diff) > 0.5:
            cmd.linear.x *=0.3
        # DEBUG: Print command
        self.get_logger().info(
            f'CMD: linear={cmd.linear.x:.2f} angular={cmd.angular.z:.2f}',
            throttle_duration_sec=1.0
        )
        self.cmd_vel_pub.publish(cmd)

    def stop_robot(self):
        cmd = Twist()
        self.cmd_vel_pub.publish(cmd)

    def get_yaw_from_quaternion(self, quat):
        siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return yaw
    
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

def main(args = None):
    rclpy.init(args= args)
    navigator = RobotNavigator()

    #define the way points in meters
    waypoints = [
    # Conservative path - shorter loop
        (3.0, 1.0),     # Move forward slowly
        (5.0, 3.0),    # Slight turn
        (7.0, 5.0),    # Continue
        (8.0, 7.0),   # Mid-point
        (9.0, 9.0),   # Turn around point
        (10.0, 11.0),   # Return path
        (9.0, 13.0),    # Continue back
        (6.0, 15.0),    # Approaching start
        (3.0, 17.0),    # Near origin
        (0.0, 20.0)    # Complete loop
    ]

    # delay 5s for initialization
    import time
    time.sleep(5)

    #start navigation
    navigator.set_waypoints(waypoints)

    try:
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass
    finally:
        navigator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()