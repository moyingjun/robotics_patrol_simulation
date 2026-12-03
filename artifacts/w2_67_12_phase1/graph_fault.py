"""Advertise a DDS endpoint for the topology test. Never publish any message."""
import rclpy
from geometry_msgs.msg import Twist

rclpy.init()
node = rclpy.create_node("w212p1_graph_fault_no_messages")
node.create_publisher(Twist, "/cmd_vel", 10)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
