import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy
import time
import sys

class CalibrationNode(Node):
    def __init__(self):
        super().__init__('calibration_node')
        
        # Publishers
        self.cmd_vel_pub = self.create_publisher(
            Twist, 
            '/diff_drive_controller/cmd_vel_unstamped', # <--- CORRECT TOPIC
            10
        )
        self.servo_pub = self.create_publisher(Float64MultiArray, '/servo_position_controller/commands', 10)
        
        # Subscriber for Sensor Test
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        
        self.latest_scan = None

    def scan_callback(self, msg):
        # Find minimum distance in front
        mid = len(msg.ranges) // 2
        center_range = msg.ranges[mid]
        self.latest_scan = center_range

    def move_servo(self, angle_rad):
        msg = Float64MultiArray()
        msg.data = [float(angle_rad)]
        self.servo_pub.publish(msg)
        print(f"-> Servo commanded to {angle_rad:.2f} rad")

    def run_turn_test(self, duration, speed=1.0):
        print(f"--- RUNNING TURN TEST ({duration}s @ {speed} rad/s) ---")
        msg = Twist()
        msg.angular.z = float(speed) # Left turn
        
        # Start
        steps = int(duration * 10)
        for _ in range(steps):
            self.cmd_vel_pub.publish(msg)
            time.sleep(0.1)
        
        # Stop
        msg.angular.z = 0.0
        self.cmd_vel_pub.publish(msg)
        print("--- TEST COMPLETE ---")

    def run_drive_test(self, duration, speed=0.5):
        print(f"--- RUNNING DRIVE TEST ({duration}s @ {speed} m/s) ---")
        msg = Twist()
        msg.linear.x = float(speed)
        
        # Continuous publish loop to keep controller active
        steps = int(duration * 10)
        for _ in range(steps):
            self.cmd_vel_pub.publish(msg)
            time.sleep(0.1)
            
        # Stop
        msg.linear.x = 0.0
        self.cmd_vel_pub.publish(msg)
        print("--- TEST COMPLETE ---")

    def test_sensor(self):
        print("--- WAITING FOR SENSOR DATA ---")
        start = time.time()
        while time.time() - start < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_scan is not None:
                print(f"Sensor Reading: {self.latest_scan:.4f} meters")
                return
        print("ERROR: No sensor data received (Check QoS/Topic)")

def main():
    rclpy.init()
    node = CalibrationNode()
    
    print("1: Test Servo (Center -> Left -> Right)")
    print("2: Test Sensor Distance (Requires Target Box)")
    print("3: Test 90 Degree Turn")
    print("4: Test 1 Block Drive")
    
    choice = input("Select Test [1-4]: ")
    
    if choice == '1':
        node.move_servo(0.0)
        time.sleep(1)
        node.move_servo(1.57)
        time.sleep(1)
        node.move_servo(-1.57)
        time.sleep(1)
        node.move_servo(0.0)
        
    elif choice == '2':
        node.move_servo(0.0) # Ensure looking front
        time.sleep(1)
        node.test_sensor()
        
    elif choice == '3':
        # ADJUST THIS VALUE based on results
        duration = float(input("Enter Turn Duration (try 1.5): "))
        node.run_turn_test(duration, speed=1.0)
        
    elif choice == '4':
        # ADJUST THIS VALUE based on results
        duration = float(input("Enter Drive Duration (try 4.1): "))
        node.run_drive_test(duration, speed=0.5)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()