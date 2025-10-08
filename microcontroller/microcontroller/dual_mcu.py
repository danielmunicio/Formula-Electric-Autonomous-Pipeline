import rclpy
import numpy as np
import re
from rclpy.node import Node
import serial
from sensor_msgs.msg import Imu
from ackermann_msgs.msg import AckermannDriveStamped
from feb_msgs.msg import State
from std_msgs.msg import Float64MultiArray, Float64
import time

class Arduino(Node):
    def __init__(self):
        super().__init__('arduino_connection_node')

        self.control_subscriber = self.create_subscription(
            AckermannDriveStamped,
            '/cmd',
            self.cmd_callback,
            1
        )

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
        self.pack_voltage_publisher = self.create_publisher(
            Float64, 
            '/accumulator/voltage',
            1
        )
        # Initialize controls
        self.acceleration = 0
        self.steering_angle = 0 
        self.is_serial_communication_active = True
        self.serial_port_teensy = '/dev/serial/by-id/usb-Teensyduino_USB_Serial_15587230-if00'  # Update this with serial port if changes
        self.serial_port_arduino = '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_6493433313535110B121-if00'
        self.baud_rate = 115200
        self.ser_teensy = serial.Serial(self.serial_port_teensy, self.baud_rate)
        self.ser_arduino = serial.Serial(self.serial_port_arduino, self.baud_rate)
        time.sleep(2)
        self.ser_arduino.write('T\n'.encode()) # set bypass mode (for manual driving)
        # Create a timer that goes off every 0.001 seconds, and calls self.recieve_serial_values
        # VERY ABITRARILY CREATED, SOMEBODY WRITE THIS BETTER
        self.serial_timer = self.create_timer(0.001, self.recieve_serial_values)

    def cmd_callback(self, msg: AckermannDriveStamped):
        """ 
        Callback function that should recieve car commands from MPC.
        Sends the acceleration and steering values to the arduino through Serial.
        """
        print('WHAAAA')
        steering_value = msg.drive.steering_angle
        acceleration_value = msg.drive.acceleration
        print("recieved message: ", steering_value)
        #Convert the steering value to what the motor has to rotate
        motor_value = -1 * np.round(np.clip(steering_value * 8.83, (-5.3), (5.3)), 2)
        motor_str = 't' + str(acceleration_value) + 's' + str(motor_value) + '\n'
        print('motor string: ', motor_str)
        #motor_float = float(motor_str)
        #print("Motor Float: ", motor_float)
        #self.ser.write(str(motor_str).encode('utf-8'))
        #self.ser.write(motor_str.encode())
        self.ser_arduino.write(bytearray(motor_str, 'ascii'))
        print("sent message")
        return 

    def recieve_serial_values(self):
        #Note: This probably isn't the most time efficient method of doing this, but I just wrote this in a day for push-testing
        if self.ser_teensy.in_waiting > 0: 
            data = self.ser_teensy.readline()

            ticks_pattern = re.compile(r'Left Ticks: (-?\d+)\s*\|\s*Right Ticks: (-?\d+)')

            # Case 3: Velocity Data
            velocity_match = ticks_pattern.search(str(data))
            if velocity_match: 
                msg = Float64MultiArray()

                # NOTE: THEYRE ACTUALLY FLIPPED !!!
                msg.data = [np.abs(float(velocity_match.group(2))), np.abs(float(velocity_match.group(1)))]
                self.wheelspeed_publisher.publish(msg)
                #self.get_logger().info(f"Published Wheelspeed data: {msg.data}")

        if self.ser_arduino.in_waiting > 0:
            try:
                data = self.ser_arduino.readline().decode()
            except:
                self.get_logger().warning("ARDUINO NODE IS BEING WEIRD")
                return

            imu_pattern = re.compile(
                            r'OX:\s*([-\d.]+)\s*OY:\s*([-\d.]+)\s*OZ:\s*([-\d.]+)\s*'
                            r'AX:\s*([-\d.]+)\s*AY:\s*([-\d.]+)\s*AZ:\s*([-\d.]+)\s*MT:\s*([-\d.]+)\s*MW:\s*([-\d.]+)\s*MA:\s*([-\d.]+)')
            pack_voltage_pattern = re.compile(r"Vbatt:\s*([-+]?\d*\.?\d+)")

            imu_match = imu_pattern.search(data)
            voltage_match = pack_voltage_pattern.search(data)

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
                #self.get_logger().info(f"Published IMU data: {imu_msg.orientation.x}")
            if voltage_match:
                pack_voltage = float(voltage_match.group(1))
                msg = Float64()
                msg.data = pack_voltage
                self.pack_voltage_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    arduino_node = Arduino()
    rclpy.spin(arduino_node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    