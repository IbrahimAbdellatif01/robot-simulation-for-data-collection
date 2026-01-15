#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PointStamped
import math

class GPSToXYConverter(Node):
   def __init__(self):
      super().__init__('gps_to_xy_converter')

      #parameters for reference point
      self.declare_parameter('reference_latitude',0.0)
      self.declare_parameter('reference_longitude',0.0)
      self.declare_parameter('reference_altitude',0.0)

      self.ref_lat = None
      self.ref_lon = None
      self.ref_alt = None
      self.origin_set = False

      #subscriber to GPS data
      self.gps_sub = self.create_subscription(
         NavSatFix,
         'gps/fix',
         self.gps_callback,
         10
      )

      #buplisher for xy positions
      self.xy_pub = self.create_publisher(
         PointStamped,
         'gps/xy_position',
         10
      )

      self.get_logger().info(' gps to xy converter node started')
      self.get_logger().info('waiting for the first gps reading to set origin')

   def gps_callback(Self, msg):
    
        #reference point from first gps readings
        if not Self.origin_set:
            Self.ref_lat = msg.latitude
            Self.ref_lon = msg.longitude
            Self.ref_alt = msg.altitude
            Self.origin_set = True
            Self.get_logger().info(f'origin set to: Lat={Self.ref_lat:.6f}, Lon={Self.ref_lon:.6f}, Alt={Self.ref_alt:.6f}')
            return 
        
            #convert gps to xy coordinates
            x, y = Self.latlon_to_xy(msg.latitude, msg.longitude)
            z = msg.altitude - Self.ref_alt

            # create and publish xy position message
            xy_msg = PointStamped()
            xy_msg.header.stamp = Self.get_clock().now().to_msg()
            xy_msg.header.frame_id = 'map'
            xy_msg.point.x = x
            xy_msg.point.y = y
            xy_msg.point.z = z
            
            Self.xy_pub.publish(xy_msg)

            #log periodically
            if Self.get_clock().now().nanoseconds % 1000000000 < 100000000:
                Self.get_logger().info(f'GPS Position: X={x:.3f}m, Y={y:.3f}m, Z={z:.3f}m')

   def latlon_to_xy(Self, lat, lon):
       
       R = 6371000.0 # earth radius

       #convert to radian
       lat_rad = math.radians(lat)
       lon_rad = math.radians(lon)
       ref_lat_rad = math.radians(Self.ref_lat)
       ref_lon_rad = math.radians(Self.ref_lon)

       # calculate x and y in meters

       x = R * (lon_rad - ref_lon_rad) * math.cos(ref_lat_rad)
       y = R * (lat_rad - ref_lat_rad)

       return x, y
def main(args=None):
    rclpy.init(args=args)
    node = GPSToXYConverter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__== '__main__':
    main()
