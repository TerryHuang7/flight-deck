import rclpy, time
from sensor_msgs.msg import BatteryState
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = rclpy.create_node('fake_battery', namespace='crazy01')
p = n.create_publisher(BatteryState, 'sensor_measurements/battery', qos_profile_sensor_data)
while rclpy.ok():
    m = BatteryState(); m.voltage = 3.9; p.publish(m); time.sleep(0.2)
