import rclpy
import numpy as np
import re
from rclpy.node import Node
import serial
from sensor_msgs.msg import Imu
from ackermann_msgs.msg import AckermannDriveStamped
from feb_msgs.msg import State
from std_msgs.msg import Float64MultiArray

class Arduino(Node):
    def __init__(self):
        super().__init__('arduino_connection_node')

        # IMU Data Publisher
        self.imu_publisher = self.create_publisher(
            Imu,
            '/imu',
            1
        )
        self.wheelspeed_publisher = self.create_publisher(
            Float64MultiArray, 
            '/odometry/wheelspeeds',
            1
        )
        
        # Initialize controls
        self.acceleration = 0
        self.steering_angle = 0 
        self.is_serial_communication_active = True
        self.serial_port_teensy = '/dev/serial/by-id/usb-Teensyduino_USB_Serial_15587230-if00'  # Update this with serial port if changes
        self.serial_port_arduino = '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_74132343530351106251-if00'
        self.baud_rate = 115200
        self.ser_arduino = serial.Serial(self.serial_port_arduino, self.baud_rate)
        # Create a timer that goes off every 0.001 seconds, and calls self.recieve_serial_values
        # VERY ABITRARILY CREATED, SOMEBODY WRITE THIS BETTER
        self.serial_timer = self.create_timer(0.001, self.recieve_serial_values)

    def recieve_serial_values(self):
        if self.ser_arduino.in_waiting > 0:
            try:
                data = self.ser_arduino.readline().decode()
            except:
                self.get_logger().warning("ARDUINO NODE IS BEING WEIRD")
                return
            #data = self.ser_arduino.readline().decode('utf-8', errors='ignore').strip()

            imu_pattern = re.compile(
                            r'OX:\s*([-\d.]+)\s*OY:\s*([-\d.]+)\s*OZ:\s*([-\d.]+)\s*'
                            r'AX:\s*([-\d.]+)\s*AY:\s*([-\d.]+)\s*AZ:\s*([-\d.]+)')

            imu_match = imu_pattern.search(data)
            if imu_match:
                ox, oy, oz = map(float, imu_match.group(1, 2, 3))
                ax, ay, az = map(float, imu_match.group(4, 5, 6))

                imu_msg = Imu()
                imu_msg.orientation.x = ox
                imu_msg.orientation.y = oy
                imu_msg.orientation.z = oz

                imu_msg.linear_acceleration.x = ax
                imu_msg.linear_acceleration.y = ay
                imu_msg.linear_acceleration.z = az
                self.imu_publisher.publish(imu_msg)               
                self.get_logger().info(f"Published IMU data: {imu_msg}")

def main(args=None):
    rclpy.init(args=args)
    arduino_node = Arduino()
    rclpy.spin(arduino_node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    