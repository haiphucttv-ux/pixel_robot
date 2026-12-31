import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty

# === TÙY CHỈNH CÁC CHỈ SỐ NÀY ===
# Tìm các chỉ số này bằng cách chạy `ros2 topic echo /joy`
AXIS_LINEAR = 1       # Chỉ số của trục cho tốc độ tiến/lùi (thường là 1 - cần analog trái lên/xuống)
AXIS_ANGULAR = 0      # Chỉ số của trục cho tốc độ xoay (thường là 0 - cần analog trái trái/phải)
AXIS_DPAD_X = 6       # Trục D-pad trái (+1.0 CCW) / phải (-1.0 CW)
AXIS_DPAD_Y = 7       # Trục D-pad lên (+1.0 tiến) / xuống (-1.0 lùi)
DEADMAN_BUTTON = 4    # Chỉ số của nút "kích hoạt" (thường là 4 - nút L1 hoặc LB)
# =================================

class JoyTeleopNode(Node):
    def __init__(self):
        super().__init__('my_joy_teleop_node')
        
        # Tạo một subscriber lắng nghe chủ đề /joy
        self.subscription = self.create_subscription(Joy, 'joy', self.joy_callback, 10)
        
        # Chỉ gửi vào arbiter; không ghi trực tiếp lên đầu ra robot.
        self.publisher = self.create_publisher(Twist, '/cmd_vel_sources/teleop', 1)
        self.release_pub = self.create_publisher(Empty, '/velocity_arbiter/release/teleop', 1)
        self._held = False

        # Đồng bộ với thông số D-pad của STM32 (pixel_stm32/Core/Src/freertos.c)
        self.declare_parameter('scale_linear', 0.15)  # Tốc độ tiến/lùi tối đa (m/s)
        self.declare_parameter('scale_angular', 0.10) # Tốc độ xoay tối đa (rad/s)
        self.declare_parameter('dpad_linear_speed', 0.15)
        self.declare_parameter('dpad_angular_speed', 0.10)
        
        self.declare_parameter('deadzone', 0.1)  # Vùng chết 10%

        self.get_logger().info("Node teleop tùy chỉnh đã khởi động!")
        self.get_logger().info(f"Giữ nút [Button {DEADMAN_BUTTON}] để di chuyển.")


    def joy_callback(self, msg):
        """
        Hàm này được gọi mỗi khi có tin nhắn mới trên chủ đề /joy
        """
        # Đọc giá trị của các tham số
        scale_linear = self.get_parameter('scale_linear').value
        scale_angular = self.get_parameter('scale_angular').value
        dpad_linear = self.get_parameter('dpad_linear_speed').value
        dpad_angular = self.get_parameter('dpad_angular_speed').value
        deadzone = self.get_parameter('deadzone').value

        # Tạo một tin nhắn Twist mới (mặc định là 0)
        twist_msg = Twist()

        # Kiểm tra xem nút "kích hoạt" có đang được giữ không
        held = (len(msg.buttons) > DEADMAN_BUTTON and
                len(msg.axes) > max(AXIS_LINEAR, AXIS_ANGULAR) and
                msg.buttons[DEADMAN_BUTTON] == 1)
        if not held:
            if self._held:
                self.release_pub.publish(Empty())
            self._held = False
            return
        self._held = True

        # Ưu tiên D-pad theo đúng logic STM32: bấm >= 2 hướng cùng lúc sẽ dừng an toàn
        used_dpad = False
        if len(msg.axes) > max(AXIS_DPAD_X, AXIS_DPAD_Y):
            dpad_x = msg.axes[AXIS_DPAD_X]
            dpad_y = msg.axes[AXIS_DPAD_Y]
            if abs(dpad_x) > 0.5 and abs(dpad_y) > 0.5:
                twist_msg.linear.x = 0.0
                twist_msg.angular.z = 0.0
                used_dpad = True
            elif abs(dpad_y) > 0.5:
                twist_msg.linear.x = dpad_linear if dpad_y > 0.5 else -dpad_linear
                twist_msg.angular.z = 0.0
                used_dpad = True
            elif abs(dpad_x) > 0.5:
                twist_msg.linear.x = 0.0
                twist_msg.angular.z = dpad_angular if dpad_x > 0.5 else -dpad_angular
                used_dpad = True

        if not used_dpad:
            # Ánh xạ giá trị từ cần analog sang tốc độ (áp dụng vùng chết)
            raw_lin = msg.axes[AXIS_LINEAR]
            raw_ang = msg.axes[AXIS_ANGULAR]
            twist_msg.linear.x = 0.0 if abs(raw_lin) < deadzone else raw_lin * scale_linear
            twist_msg.angular.z = 0.0 if abs(raw_ang) < deadzone else raw_ang * scale_angular
        
        # Khi nhả deadman, trả quyền ở nhánh phía trên; không spam zero lúc rảnh.

        # Xuất bản tin nhắn Twist
        self.publisher.publish(twist_msg)


def main(args=None):
    rclpy.init(args=args)
    
    joy_teleop_node = JoyTeleopNode()
    
    try:
        rclpy.spin(joy_teleop_node)
    except KeyboardInterrupt:
        pass # Cho phép Ctrl+C để tắt node

    joy_teleop_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
