#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformException

class DummyTransformPublisher(Node):
    def __init__(self):
        super().__init__('dummy_transform_publisher')

        # Declare parameters
        self.declare_parameter('sensor_frame', 'lidar')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('sensor_is_static', True)

        # Get parameters
        self.sensor_frame = self.get_parameter('sensor_frame').get_parameter_value().string_value
        self.world_frame = self.get_parameter('world_frame').get_parameter_value().string_value
        self.sensor_is_static = self.get_parameter('sensor_is_static').get_parameter_value().bool_value

        self.get_logger().info(f"Sensor Frame: {self.sensor_frame}")
        self.get_logger().info(f"World Frame: {self.world_frame}")
        self.get_logger().info(f"Sensor is Static: {self.sensor_is_static}")

        # TF Buffer and Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publisher
        self.transform_pub = self.create_publisher(TransformStamped, 'transform', 10)

        # Subscriber
        self.subscription = self.create_subscription(
            PointCloud2,
            '/pointcloud',
            self.pointcloud_callback,
            10
        )
        
        self.static_transform = None

    def pointcloud_callback(self, msg):
        if self.sensor_is_static:
            if self.static_transform is None:
                try:
                    # Look up transform
                    # We want transform from world to sensor
                    t = self.tf_buffer.lookup_transform(
                        self.world_frame,
                        self.sensor_frame,
                        rclpy.time.Time()) # Get latest available
                    self.static_transform = t
                except TransformException as ex:
                    self.get_logger().info(
                        f'Could not transform {self.world_frame} to {self.sensor_frame}: {ex}')
                    return

            # Publish the transform with the pointcloud timestamp
            if self.static_transform:
                transform_msg = TransformStamped()
                transform_msg.header.stamp = msg.header.stamp
                transform_msg.header.frame_id = self.static_transform.header.frame_id
                transform_msg.child_frame_id = self.static_transform.child_frame_id
                transform_msg.transform = self.static_transform.transform
                
                self.transform_pub.publish(transform_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DummyTransformPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
