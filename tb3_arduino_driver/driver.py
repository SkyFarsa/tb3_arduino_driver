import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import serial, struct, threading, time, math

HDR_RX = b'\xCC\xDD'  # Due -> Pi
HDR_TX = b'\xAA\xBB'  # Pi  -> Due

def xor_bytes(bs: bytes) -> int:
    c = 0
    for b in bs:
        c ^= b
    return c & 0xFF

class Driver(Node):
    def __init__(self):
        super().__init__('tb3_arduino_driver')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 1000000)
        self.declare_parameter('wheel_radius', 0.033)
        self.declare_parameter('wheel_separation', 0.160)
        self.declare_parameter('ticks_per_rev', 1000)
        self.declare_parameter('rate_hz', 50)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('invert_left', False)
        self.declare_parameter('invert_right', False)

        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baud = int(self.get_parameter('baud').get_parameter_value().integer_value or 1000000)
        self.R = float(self.get_parameter('wheel_radius').value)
        self.L = float(self.get_parameter('wheel_separation').value)
        self.TPR = float(self.get_parameter('ticks_per_rev').value)
        self.rate = int(self.get_parameter('rate_hz').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.invert_left = bool(self.get_parameter('invert_left').value)
        self.invert_right = bool(self.get_parameter('invert_right').value)

        self.ser = serial.Serial(self.port, self.baud, timeout=0.01)
        self.get_logger().info(f'Opened {self.port} @ {self.baud}')

        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf = TransformBroadcaster(self)

        self.left_ticks = 0
        self.right_ticks = 0
        self.last_left = 0
        self.last_right = 0

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_time = time.time()

        self.rx_thread = threading.Thread(target=self.read_loop, daemon=True)
        self.rx_thread.start()

        self.timer = self.create_timer(1.0/self.rate, self.publish_odom)

    def on_cmd(self, msg: Twist):
        # pack: [HDR][float lx][float az][u8 xor]
        payload = struct.pack('<ff', msg.linear.x, msg.angular.z)
        packet = HDR_TX + payload + bytes([xor_bytes(payload)])
        try:
            self.ser.write(packet)
        except Exception as e:
            self.get_logger().error(f'Serial write failed: {e}')

    def read_loop(self):
        buf = bytearray()
        while rclpy.ok():
            try:
                data = self.ser.read(64)
                if data:
                    buf.extend(data)
                    # find frames
                    while True:
                        idx = buf.find(HDR_RX)
                        if idx < 0:
                            # keep last few bytes only
                            if len(buf) > 16: del buf[:-4]
                            break
                        if len(buf) - idx < 2 + 8 + 1:
                            # incomplete
                            break
                        frame = buf[idx:idx+2+8+1]
                        # remove consumed
                        del buf[:idx+2+8+1]
                        payload = frame[2:10]
                        checksum = frame[10]
                        if xor_bytes(payload) != checksum:
                            continue
                        lt, rt = struct.unpack('<ii', payload)
                        self.left_ticks = lt
                        self.right_ticks = rt
                else:
                    time.sleep(0.001)
            except Exception as e:
                self.get_logger().warn(f'Serial read error: {e}')
                time.sleep(0.1)

    def publish_odom(self):
        now = time.time()
        dt = max(1e-3, now - self.last_time)
        self.last_time = now

        dL = (self.left_ticks - self.last_left)
        dR = (self.right_ticks - self.last_right)
        self.last_left = self.left_ticks
        self.last_right = self.right_ticks

        if self.invert_left:  dL = -dL
        if self.invert_right: dR = -dR

        # ticks -> meters
        dist_l = (dL / self.TPR) * (2.0 * math.pi * self.R)
        dist_r = (dR / self.TPR) * (2.0 * math.pi * self.R)

        # differential drive kinematics
        d_center = 0.5 * (dist_r + dist_l)
        d_theta  = (dist_r - dist_l) / self.L

        self.yaw += d_theta
        self.x += d_center * math.cos(self.yaw)
        self.y += d_center * math.sin(self.yaw)

        # velocities
        vx = d_center / dt
        wz = d_theta / dt

        # publish odom
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        # TF
        t = TransformStamped()
        t.header = odom.header
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf.sendTransform(t)

def main():
    rclpy.init()
    node = Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

