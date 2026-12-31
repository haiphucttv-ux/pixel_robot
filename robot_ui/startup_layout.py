#!/usr/bin/env python3
import html
import json
import os
import shlex
import signal
import subprocess
import sys
import time
import uuid

from PyQt6.QtCore import QSize, QTimer, Qt
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import (
    QApplication,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import SOURCE_PATH, shell_source_workspace
from load_map_dialog import LoadMapDialog
from map_utils import get_current_map_name, update_map_files
from mapping_process import MappingProcess
from new_map_layout import NewMapUI
from process_manager import ProcessManager
from startup_icons import startup_icon
from startup_style import STARTUP_STYLESHEET, TEXT, repolish
from ui_utils import append_log, setup_clock_timer
from waypoint_dialogs import (
    DIALOG_STYLE,
    DestinationDialog,
    NewPathDialog,
    NewWaypointDialog,
    PathManagerDialog,
    WaypointPickerDialog,
)
from waypoint_store import load_waypoint_file, resolve_waypoint, save_waypoint_file


class RobotUI(QMainWindow):
    def __init__(self, skip_micro_ros=False):
        super().__init__()
        self.process_mgr = ProcessManager()
        self._agent_process = None
        self._lidar_process = None
        self._started_at = time.monotonic()
        self._nav2_started = False
        self.prev_stm32_status = None
        self.prev_lidar_status = None

        # Vị trí cuối cùng của robot
        self._latest_pose = None
        self._latest_amcl_msg = None
        self._last_pose_file = os.path.join(SOURCE_PATH, "robot_ui", "last_robot_pose.json")
        self._last_pose_save_time = 0.0
        self._allow_pose_save = False

        self._stm32_last_msg_time = None
        self._lidar_last_msg_time = None

        try:
            rclpy.init()
        except Exception:
            pass
        self._ros_node = Node("robot_ui_node")

        self._initialpose_pub = self._ros_node.create_publisher(
            PoseWithCovarianceStamped,
            "/initialpose",
            10,
        )

        self._nav_client = ActionClient(
            self._ros_node,
            NavigateToPose,
            "/navigate_to_pose",
        )

        self._nav_goal_handle = None
        self._nav_pending = False
        self._nav_cancel_requested = False
        self._navigation_generation = 0
        self._nav_queue = []

        self._waypoints_file = os.path.join(SOURCE_PATH, "robot_ui", "waypoints.json")
        self._waypoints = {}

        amcl_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._ros_node.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._amcl_callback, amcl_qos
        )
        self._ros_node.create_subscription(
            Odometry, "/odomfromSTM32", self._stm32_odom_callback, qos_profile_sensor_data
        )
        self._ros_node.create_subscription(
            LaserScan, "/scan", self._lidar_callback, qos_profile_sensor_data
        )

        self._ros_spin_timer = QTimer(self)
        self._ros_spin_timer.timeout.connect(self._ros_spin_once)
        self._ros_spin_timer.start(100)

        self.init_ui()
        self._waypoints = self._load_waypoints()

        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.update_status)
        self.status_timer.start(1000)

        if not skip_micro_ros:
            self.start_micro_ros_agent()
            self.start_lidar()

    # ══════════════════════════════════════════════════════════════════════════
    #  ROS callbacks & pose persistence
    # ══════════════════════════════════════════════════════════════════════════

    def _ros_spin_once(self):
        try:
            if rclpy.ok():
                rclpy.spin_once(self._ros_node, timeout_sec=0)
        except Exception:
            self._ros_spin_timer.stop()

    def _amcl_callback(self, msg):
        self._latest_pose = msg.pose.pose
        self._latest_amcl_msg = msg

        if not self._allow_pose_save:
            return

        now = time.monotonic()
        if now - self._last_pose_save_time < 1.0:
            return

        self._last_pose_save_time = now
        self._save_last_robot_pose(msg)

    def _save_last_robot_pose(self, msg):
        try:
            pose = msg.pose.pose
            data = {
                "frame_id": "map",
                "position": {
                    "x": float(pose.position.x),
                    "y": float(pose.position.y),
                    "z": float(pose.position.z),
                },
                "orientation": {
                    "x": float(pose.orientation.x),
                    "y": float(pose.orientation.y),
                    "z": float(pose.orientation.z),
                    "w": float(pose.orientation.w),
                },
                "covariance": [float(value) for value in msg.pose.covariance],
                "saved_at": time.time(),
            }
            temp_file = self._last_pose_file + ".tmp"
            with open(temp_file, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=4)
            os.replace(temp_file, self._last_pose_file)
        except Exception as e:
            self.log(f"Lỗi lưu vị trí robot: {e}")

    def _load_last_robot_pose(self):
        if not os.path.exists(self._last_pose_file):
            self.log("Chưa có vị trí robot đã lưu")
            return None
        try:
            with open(self._last_pose_file, "r", encoding="utf-8") as f:
                data = json.load(f)
            if data.get("frame_id") != "map":
                self.log("Pose đã lưu không thuộc map frame")
                return None
            position = data.get("position", {})
            orientation = data.get("orientation", {})
            covariance = data.get("covariance", [])
            if len(covariance) != 36:
                self.log("Covariance pose đã lưu không hợp lệ")
                return None

            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self._ros_node.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(position["x"])
            msg.pose.pose.position.y = float(position["y"])
            msg.pose.pose.position.z = float(position.get("z", 0.0))
            msg.pose.pose.orientation.x = float(orientation["x"])
            msg.pose.pose.orientation.y = float(orientation["y"])
            msg.pose.pose.orientation.z = float(orientation["z"])
            msg.pose.pose.orientation.w = float(orientation["w"])
            msg.pose.covariance = [float(value) for value in covariance]
            return msg
        except Exception as e:
            self.log(f"Lỗi đọc vị trí robot đã lưu: {e}")
            return None

    def restore_last_robot_pose(self, attempt=0):
        max_attempts = 80
        subscriber_count = self._initialpose_pub.get_subscription_count()
        if subscriber_count == 0:
            if attempt < max_attempts:
                QTimer.singleShot(500, lambda: self.restore_last_robot_pose(attempt + 1))
            else:
                self.log("Không restore được vị trí: AMCL chưa sẵn sàng")
                self._allow_pose_save = False
            return

        msg = self._load_last_robot_pose()
        if msg is None:
            self.log("Không có pose cũ, sử dụng vị trí hiện tại của AMCL")
            QTimer.singleShot(3000, self._enable_pose_saving)
            return

        QTimer.singleShot(1500, lambda: self._execute_publish_pose(msg))

    def _execute_publish_pose(self, msg):
        self._initialpose_pub.publish(msg)
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.log(f"Đã gửi vị trí cũ cho AMCL | x={x:.3f}, y={y:.3f}")
        QTimer.singleShot(300, lambda: self._initialpose_pub.publish(msg))
        QTimer.singleShot(600, lambda: self._initialpose_pub.publish(msg))
        QTimer.singleShot(2500, self._enable_pose_saving)

    def _enable_pose_saving(self):
        self._allow_pose_save = True
        self.log("Đã bật lưu vị trí robot")

    def _stm32_odom_callback(self, msg):
        self._stm32_last_msg_time = time.monotonic()

    def _lidar_callback(self, msg):
        self._lidar_last_msg_time = time.monotonic()

    # ══════════════════════════════════════════════════════════════════════════
    #  UI construction
    # ══════════════════════════════════════════════════════════════════════════

    def init_ui(self):
        self.setWindowTitle("IUH Robot · Điều khiển")
        self.setStyleSheet(DIALOG_STYLE + STARTUP_STYLESHEET)
        self.resize(1280, 720)

        central = QWidget()
        central.setObjectName("startup-root")
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # Left sidebar
        sidebar = QWidget()
        sidebar.setObjectName("left-panel")
        sidebar.setFixedWidth(224)
        menu = QVBoxLayout(sidebar)
        menu.setContentsMargins(16, 20, 16, 16)
        menu.setSpacing(6)

        brand = QLabel("IUH ROBOT")
        brand.setObjectName("wordmark")
        menu.addWidget(brand)

        self.overview_label = QLabel(TEXT["overview"])
        self.overview_label.setObjectName("overview-label")
        self.overview_label.setMinimumHeight(44)
        menu.addWidget(self.overview_label)

        self.menu_heading = QLabel(TEXT["operations"])
        self.menu_heading.setObjectName("section-label")
        menu.addWidget(self.menu_heading)

        actions = [
            ("waypoints", self.open_destination_dialog),
            ("load_map", self.load_map),
            ("new_map", self.start_new_map),
            ("nav2", self.start_nav2),
            ("stop_nav2", self.stop_nav2),
        ]
        for key, callback in actions:
            button = QPushButton(TEXT[key])
            button.setObjectName("mode-btn")
            button.setMinimumHeight(48)
            button.setIcon(startup_icon(key))
            button.setIconSize(QSize(22, 22))
            button.clicked.connect(callback)
            setattr(self, "btn_" + key, button)
            menu.addWidget(button)

        menu.addStretch(1)
        main_layout.addWidget(sidebar)

        # Right content panel
        right = QWidget()
        right.setObjectName("content-panel")
        body = QVBoxLayout(right)
        body.setContentsMargins(24, 20, 24, 20)
        body.setSpacing(16)

        # Header
        header = QHBoxLayout()
        titles = QVBoxLayout()
        self.mode_label = QLabel(TEXT["title"])
        self.mode_label.setObjectName("header-title")
        self.subtitle_label = QLabel(TEXT["subtitle"])
        self.subtitle_label.setObjectName("muted")
        titles.addWidget(self.mode_label)
        titles.addWidget(self.subtitle_label)
        header.addLayout(titles, 1)

        self.clock_label = QLabel()
        self.clock_label.setObjectName("clock")
        header.addWidget(self.clock_label)
        body.addLayout(header)
        self.clock_timer = setup_clock_timer(self.clock_label)

        # Status cards: STM32 & single LiDAR
        cards = QHBoxLayout()
        cards.setSpacing(12)
        self.stm32_card = self._make_status_card("STM32")
        self.lidar_card = self._make_status_card("lidar")
        cards.addWidget(self.stm32_card["widget"], 1)
        cards.addWidget(self.lidar_card["widget"], 1)
        body.addLayout(cards)

        # Main row: operational controls + system log
        content = QHBoxLayout()
        content.setSpacing(16)

        self.control_panel = QWidget()
        self.control_panel.setObjectName("control-panel")
        self.control_panel.setMinimumWidth(280)
        self.control_panel.setMaximumWidth(380)
        ctrl = QVBoxLayout(self.control_panel)
        ctrl.setContentsMargins(20, 20, 20, 20)
        ctrl.setSpacing(12)

        control_title = QLabel(TEXT["control_title"])
        control_title.setObjectName("panel-title")
        ctrl.addWidget(control_title)

        self.current_map_label = QLabel()
        self.current_map_label.setObjectName("muted")
        self.current_map_label.setWordWrap(True)
        ctrl.addWidget(self.current_map_label)
        self._refresh_current_map_label()

        self.nav_status_label = QLabel(TEXT["status_idle"])
        self.nav_status_label.setObjectName("nav-status-label")
        self.nav_status_label.setWordWrap(True)
        self.nav_status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        ctrl.addWidget(self.nav_status_label)

        ctrl.addStretch(1)

        self.stop_btn = QPushButton(TEXT["stop"])
        self.stop_btn.setObjectName("interrupt-btn")
        self.stop_btn.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.stop_btn.setToolTip(TEXT["stop_hint"])
        self.stop_btn.clicked.connect(self.cancel_navigation)
        ctrl.addWidget(self.stop_btn)

        self.stop_hint = QLabel(TEXT["stop_hint"])
        self.stop_hint.setObjectName("muted")
        self.stop_hint.setWordWrap(True)
        ctrl.addWidget(self.stop_hint)

        content.addWidget(self.control_panel, 0)

        log_panel = QWidget()
        log_panel.setObjectName("log-panel")
        log_layout = QVBoxLayout(log_panel)
        log_layout.setContentsMargins(20, 20, 20, 20)
        log_layout.setSpacing(12)

        log_header = QHBoxLayout()
        log_title = QLabel(TEXT["log_title"])
        log_title.setObjectName("panel-title")
        log_header.addWidget(log_title, 1)

        self.btn_clear_log = QPushButton(TEXT["clear_log"])
        self.btn_clear_log.clicked.connect(lambda: self.log_box.clear())
        log_header.addWidget(self.btn_clear_log)
        log_layout.addLayout(log_header)

        self.log_box = QTextEdit()
        self.log_box.setObjectName("log-box")
        self.log_box.setReadOnly(True)
        log_layout.addWidget(self.log_box, 1)

        content.addWidget(log_panel, 1)
        body.addLayout(content, 1)
        main_layout.addWidget(right, 1)

    def _make_status_card(self, device_name):
        card = QWidget()
        card.setObjectName("status-card")
        card.setProperty("state", "checking")
        card.setMinimumHeight(104)
        layout = QHBoxLayout(card)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(10)

        dot = QLabel()
        dot.setObjectName("device-icon")
        dot.setFixedSize(36, 36)
        dot.setAlignment(Qt.AlignmentFlag.AlignCenter)
        dot.setPixmap(startup_icon(device_name, size=24).pixmap(QSize(24, 24)))

        info = QVBoxLayout()
        name = QLabel(TEXT.get(device_name, device_name))
        name.setObjectName("device-name")
        name.setWordWrap(True)
        state = QLabel()
        state.setObjectName("device-state")
        state.setWordWrap(True)
        info.addWidget(name)
        info.addWidget(state)

        layout.addWidget(dot)
        layout.addLayout(info, 1)

        detail = None
        if device_name == "STM32":
            detail = QPushButton("i")
            detail.setObjectName("diagnostics-btn")
            detail.setFixedSize(48, 48)
            detail.setToolTip(TEXT["diagnostics"])
            detail.setAccessibleName(TEXT["diagnostics"])
            detail.clicked.connect(self.show_stm32_diagnostics)
            layout.addWidget(detail)

        result = dict(
            widget=card,
            dot=dot,
            state=state,
            name=name,
            device=device_name,
            available=None,
            detail_btn=detail,
        )
        self._set_card_status(result, None)
        return result

    def _set_card_status(self, card, available):
        card["available"] = available
        state = "checking" if available is None else "online" if available else "offline"
        card["state"].setText(TEXT[state])
        card["name"].setText(TEXT.get(card["device"], card["device"]))
        card["widget"].setAccessibleName(card["name"].text() + ": " + TEXT[state])
        if card["widget"].property("state") != state:
            card["widget"].setProperty("state", state)
            repolish(card["widget"])

    def _refresh_current_map_label(self):
        if hasattr(self, "current_map_label"):
            self.current_map_label.setText(f"{TEXT['map_prefix']}: {get_current_map_name()}")

    def _update_nav_status(self, text):
        if hasattr(self, "nav_status_label"):
            self.nav_status_label.setText(text)

    # ══════════════════════════════════════════════════════════════════════════
    #  Status monitoring & STM32 diagnostics
    # ══════════════════════════════════════════════════════════════════════════

    def show_stm32_diagnostics(self):
        STM32_IP = os.environ.get("STM32_IP", "192.168.4.150")
        STM32_IFACE = os.environ.get("STM32_IFACE", "enp132s0")
        now = time.monotonic()

        # 1. Heartbeat /odomfromSTM32
        if self._stm32_last_msg_time is None:
            odom_age = None
            odom_ok = False
        else:
            odom_age = now - self._stm32_last_msg_time
            odom_ok = odom_age < 3.0

        # 2. micro-ROS Agent UDP port 8888
        agent_port_ok = False
        try:
            result = subprocess.run(["ss", "-lun"], capture_output=True, text=True, timeout=1.0)
            agent_port_ok = ":8888" in result.stdout
        except Exception:
            agent_port_ok = False

        # systemd state
        service_state = "Không đọc được trạng thái"
        try:
            result = subprocess.run(
                ["systemctl", "show", "microros_agent.service", "--property=ActiveState,SubState,Result"],
                capture_output=True,
                text=True,
                timeout=1.0,
            )
            if result.returncode == 0:
                values = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
                service_state = "/".join(values.get(key, "?") for key in ("ActiveState", "SubState", "Result"))
        except (OSError, subprocess.TimeoutExpired):
            pass

        # 3. micro_ros_agent process
        agent_process_ok = False
        try:
            result = subprocess.run(["pgrep", "-af", "micro_ros_agent"], capture_output=True, text=True, timeout=1.0)
            agent_process_ok = result.returncode == 0 and "micro_ros_agent" in result.stdout
        except Exception:
            agent_process_ok = False

        # 4. Ethernet physical carrier
        ethernet_carrier_ok = False
        try:
            with open(f"/sys/class/net/{STM32_IFACE}/carrier", "r", encoding="utf-8") as f:
                ethernet_carrier_ok = f.read().strip() == "1"
        except Exception:
            ethernet_carrier_ok = False

        # 5. Ping STM32 via Ethernet interface
        stm32_ping_ok = False
        try:
            result = subprocess.run(
                ["ping", "-I", STM32_IFACE, "-c", "1", "-W", "1", STM32_IP],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2.0,
            )
            stm32_ping_ok = result.returncode == 0
        except Exception:
            stm32_ping_ok = False

        # 6. ROS publisher /odomfromSTM32
        try:
            publisher_count = self._ros_node.count_publishers("/odomfromSTM32")
        except Exception:
            publisher_count = 0

        # 7. stm32_odom_node
        stm32_node_ok = False
        try:
            stm32_node_ok = "stm32_odom_node" in self._ros_node.get_node_names()
        except Exception:
            stm32_node_ok = False

        # 8. Diagnosis
        if odom_ok:
            diagnosis = "STM32 đang hoạt động bình thường."
        elif not agent_process_ok:
            diagnosis = (
                "micro-ROS Agent không chạy.\n\n"
                f"Service: {service_state}.\n"
                "Nếu ở activating/start-pre: kiểm tra điều kiện "
                "ExecStartPre và IP Ethernet của mini PC."
            )
        elif not agent_port_ok:
            diagnosis = (
                "micro-ROS Agent có process nhưng UDP port 8888 không hoạt động.\n\n"
                "Kiểm tra lại Agent hoặc port."
            )
        elif not ethernet_carrier_ok:
            diagnosis = (
                "Không có Ethernet physical link tới STM32.\n\n"
                "Có thể do:\n"
                "• Cáp Ethernet bị rút\n"
                "• Jack/cáp bị lỗi\n"
                "• USB Ethernet adapter mất link\n"
                "• PHY Ethernet phía STM32 chưa lên"
            )
        elif not stm32_ping_ok:
            diagnosis = (
                "Ethernet physical link đang UP nhưng STM32 không trả lời ping.\n\n"
                "Có thể do:\n"
                "• STM32 mất nguồn hoặc bị treo\n"
                "• Ethernet MAC/DMA/LwIP trên STM32 chưa hoạt động\n"
                "• STM32 đang trong quá trình recover Ethernet"
            )
        elif publisher_count == 0:
            diagnosis = (
                "STM32 ping được và Agent đang chạy, nhưng ROS 2 không thấy publisher /odomfromSTM32.\n\n"
                "Khả năng cao micro-ROS session STM32 ↔ Agent chưa được tạo hoặc đang reconnect."
            )
        else:
            diagnosis = (
                "STM32 ping được và ROS 2 vẫn thấy publisher /odomfromSTM32, "
                "nhưng không nhận được dữ liệu.\n\n"
                "Khả năng task publish ODOM hoặc micro-ROS publisher trên STM32 đang bị dừng/kẹt."
            )

        odom_text = "Chưa từng nhận dữ liệu" if odom_age is None else f"{odom_age:.2f} giây trước"
        detail = (
            f"/odomfromSTM32: {'OK' if odom_ok else 'MẤT'}\n"
            f"Lần cuối nhận: {odom_text}\n\n"
            f"Service Agent: {service_state}\n"
            f"micro-ROS process: {'OK' if agent_process_ok else 'DOWN'}\n"
            f"UDP :8888: {'OK' if agent_port_ok else 'DOWN'}\n"
            f"Ethernet {STM32_IFACE}: {'LINK UP' if ethernet_carrier_ok else 'LINK DOWN'}\n"
            f"STM32 {STM32_IP}: {'REACHABLE' if stm32_ping_ok else 'UNREACHABLE'}\n"
            f"stm32_odom_node: {'CÓ' if stm32_node_ok else 'KHÔNG'}\n"
            f"Publisher /odomfromSTM32: {publisher_count}\n\n"
            f"CHẨN ĐOÁN:\n{diagnosis}"
        )
        QMessageBox.information(self, "Chẩn đoán kết nối STM32", detail)

    def _is_udp_8888_listening(self):
        try:
            result = subprocess.run(["ss", "-lun"], capture_output=True, text=True, timeout=1.0)
            return ":8888" in result.stdout
        except Exception:
            return False

    def _is_lidar_running(self):
        if self._lidar_process is not None and self._lidar_process.poll() is None:
            return True
        try:
            result = subprocess.run(
                ["pgrep", "-f", "sick_generic_caller|sllidar_node"],
                capture_output=True,
                text=True,
                timeout=1.0,
            )
            return result.returncode == 0 and bool(result.stdout.strip())
        except Exception:
            return False

    def start_micro_ros_agent(self):
        if self._agent_process is not None and self._agent_process.poll() is None:
            return
        if self._is_udp_8888_listening():
            self.log("micro-ROS agent đã chạy sẵn trên cổng UDP 8888")
            return
        try:
            self._agent_process = MappingProcess(
                shell_source_workspace(
                    "exec ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888"
                )
            )
            self.log("Đang khởi động micro-ROS agent (UDP :8888)...")
        except Exception as exc:
            self._agent_process = None
            self.log(f"✗ Lỗi khởi động micro-ROS agent: {exc}")

    def start_lidar(self):
        if self._is_lidar_running():
            self.log("LiDAR đã chạy sẵn")
            return
        lidar_type = os.environ.get("LIDAR_TYPE", "sick_tim571").strip() or "sick_tim571"
        lidar_ip = os.environ.get("LIDAR_IP", "192.168.3.150").strip() or "192.168.3.150"
        try:
            self._lidar_process = MappingProcess(
                shell_source_workspace(
                    f"exec ros2 launch view_robot_pkg single_lidar.launch.py "
                    f"lidar_type:={shlex.quote(lidar_type)} lidar_ip:={shlex.quote(lidar_ip)}"
                )
            )
            if lidar_type == "rplidar":
                self.log("Đang khởi động LiDAR RPLiDAR (/dev/rplidar -> /scan)...")
            else:
                self.log(f"Đang khởi động LiDAR SICK TiM571 ({lidar_ip} -> /scan)...")
        except Exception as exc:
            self._lidar_process = None
            self.log(f"✗ Lỗi khởi động LiDAR: {exc}")

    def update_status(self):
        now = time.monotonic()

        for attr, label in (
            ("_agent_process", "micro-ROS agent"),
            ("_lidar_process", "LiDAR"),
        ):
            proc = getattr(self, attr, None)
            if proc is not None:
                code = proc.poll()
                if code is not None:
                    detail = proc.error_detail()
                    try:
                        proc.stop()
                    except Exception:
                        pass
                    setattr(self, attr, None)
                    msg = f"✗ Tiến trình {label} đã dừng (mã {code})."
                    if detail:
                        last_line = detail.splitlines()[-1].strip()
                        if last_line:
                            msg += f" {last_line}"
                    self.log(msg)

        in_grace = (now - self._started_at) < 6.0

        if self._stm32_last_msg_time is None and in_grace:
            stm32_state = None
        else:
            stm32_state = (
                self._stm32_last_msg_time is not None and now - self._stm32_last_msg_time < 3.0
            )
        self._set_card_status(self.stm32_card, stm32_state)
        if stm32_state is True and self.prev_stm32_status is not True:
            self.log("✓ Đã kết nối STM32 (/odomfromSTM32)")
        elif stm32_state is False and self.prev_stm32_status is True:
            self.log("✗ Mất kết nối STM32")
        self.prev_stm32_status = stm32_state

        if self._lidar_last_msg_time is None and in_grace:
            lidar_state = None
        else:
            lidar_state = (
                self._lidar_last_msg_time is not None and now - self._lidar_last_msg_time < 3.0
            )
        self._set_card_status(self.lidar_card, lidar_state)
        if lidar_state is True and self.prev_lidar_status is not True:
            self.log("✓ Đã kết nối LiDAR (/scan)")
        elif lidar_state is False and self.prev_lidar_status is True:
            self.log("✗ Mất kết nối LiDAR")
        self.prev_lidar_status = lidar_state

    # ══════════════════════════════════════════════════════════════════════════
    #  Nav2, Maps & Waypoints
    # ══════════════════════════════════════════════════════════════════════════

    def _load_waypoints(self):
        try:
            data, _ = load_waypoint_file(self._waypoints_file)
            self.log(f"Đã tải {len(data)} waypoint")
            return data
        except Exception as e:
            self.log(f"Lỗi đọc waypoints.json: {e}")
            return {}

    def start_nav2(self):
        nav2_is_running = False
        try:
            result = subprocess.run(
                ["pgrep", "-f", "NAV2_BRINGUP.launch.py"],
                capture_output=True,
                text=True,
                timeout=1.0,
            )
            nav2_is_running = result.returncode == 0 and bool(result.stdout.strip())
        except Exception:
            nav2_is_running = False

        if nav2_is_running:
            self.log("Nav2 đã được khởi động và đang chạy")
            return

        self._nav2_started = True
        self._allow_pose_save = False
        try:
            self.process_mgr.launch_terminal(
                shell_source_workspace(
                    f'ros2 launch {shlex.quote(os.path.join(SOURCE_PATH, "src/view_robot/launch/NAV2_BRINGUP.launch.py"))}; exec bash'
                ),
                "Nav2",
            )
            self.log("Đã khởi động hệ thống điều hướng Nav2")
            QTimer.singleShot(1000, self.restore_last_robot_pose)
        except Exception as e:
            self._nav2_started = False
            self.log(f"Lỗi khởi động Nav2: {e}")

    def stop_nav2(self):
        nav2_is_running = False
        try:
            result = subprocess.run(
                ["pgrep", "-f", "NAV2_BRINGUP.launch.py"],
                capture_output=True,
                text=True,
                timeout=1.0,
            )
            nav2_is_running = result.returncode == 0 and bool(result.stdout.strip())
        except Exception:
            nav2_is_running = False

        if not nav2_is_running:
            self.log("Nav2 hiện chưa chạy.")
            return

        self.cancel_navigation()
        subprocess.run(["pkill", "-INT", "-f", "NAV2_BRINGUP.launch.py"], check=False)
        self._nav2_started = False
        self._allow_pose_save = False
        self._latest_pose = None
        self._latest_amcl_msg = None
        self.log("Đang tắt Nav2 (STM32 và LiDAR vẫn giữ nguyên)...")
        QTimer.singleShot(3000, self._verify_nav2_stopped)

    def _verify_nav2_stopped(self):
        try:
            result = subprocess.run(
                ["pgrep", "-f", "NAV2_BRINGUP.launch.py"],
                capture_output=True,
                text=True,
                timeout=1.0,
            )
            still_running = result.returncode == 0 and bool(result.stdout.strip())
        except Exception:
            still_running = False

        if still_running:
            subprocess.run(["pkill", "-TERM", "-f", "NAV2_BRINGUP.launch.py"], check=False)
            self.log("Đã gửi tín hiệu dừng Nav2")
        else:
            self.log("✓ Đã tắt Nav2")

    def start_new_map(self):
        if getattr(self, "_new_map_dialog", None) is None:
            self._new_map_dialog = NewMapUI(self)
        self._new_map_dialog.show()
        self._new_map_dialog.raise_()
        self._new_map_dialog.activateWindow()

    def load_map(self):
        dialog = LoadMapDialog(self)
        if dialog.exec():
            map_name = dialog.get_selected_map()
            if map_name:
                self.log(f"Đang tải bản đồ: {map_name}")
                self.cancel_navigation()
                if update_map_files(map_name, self.log):
                    self._latest_pose = None
                    self._latest_amcl_msg = None
                    self._waypoints = self._load_waypoints()
                    self._refresh_current_map_label()

    def open_destination_dialog(self):
        if getattr(self, "_destination_dialog", None) is None:
            self._destination_dialog = DestinationDialog(self)
        self._destination_dialog.show()
        self._destination_dialog.raise_()
        self._destination_dialog.activateWindow()

    def open_waypoint_picker(self):
        self._waypoints = self._load_waypoints()
        dialog = WaypointPickerDialog(self._waypoints, get_current_map_name(), self)
        if dialog.exec() and dialog.get_selected_key():
            self._run_waypoint_sequence([dialog.get_selected_key()])

    def open_path_manager(self):
        path = os.path.join(SOURCE_PATH, "robot_ui", "multi_waypoints.json")
        while True:
            current_map = get_current_map_name()
            dialog = PathManagerDialog(path, current_map, self)
            dialog.run_path_requested.connect(self._run_waypoint_sequence)
            if dialog.exec() != 2:
                break
            self._waypoints = self._load_waypoints()
            NewPathDialog(self._waypoints, current_map, path, self).exec()

    def _run_waypoint_sequence(self, sequence):
        if self._navigation_busy():
            self.log("Đang chạy hoặc chờ hủy; hãy dừng và chờ kết quả trước khi chọn waypoint mới.")
            return
        self._waypoints = self._load_waypoints()
        current_map = get_current_map_name()
        if (
            not isinstance(sequence, list)
            or not sequence
            or any(resolve_waypoint(self._waypoints, key, current_map) is None for key in sequence)
        ):
            QMessageBox.warning(
                self,
                "Không thể điều hướng",
                "Lộ trình trống hoặc có địa điểm không thuộc bản đồ hiện tại.",
            )
            return
        self.cancel_navigation()
        self._nav_queue = list(sequence)
        self._send_next_goal()

    def open_new_waypoint_dialog(self):
        if self._latest_pose is None:
            QMessageBox.warning(
                self,
                "Chưa có vị trí",
                "Robot chưa có pose AMCL. Hãy định vị robot trước khi tạo địa điểm.",
            )
            return
        current_map = get_current_map_name()
        dialog = NewWaypointDialog(self)
        if not dialog.exec():
            return
        if self._latest_pose is None or current_map != get_current_map_name():
            QMessageBox.warning(
                self,
                "Không thể lưu địa điểm",
                "Bản đồ hoặc pose đã thay đổi. Hãy định vị và thử lại.",
            )
            return
        name = dialog.get_name()
        try:
            data, snapshot = load_waypoint_file(self._waypoints_file)
            if not name or name.startswith("__") or any(name.casefold() == key.casefold() for key in data):
                raise ValueError("Tên trống, trùng tên hoặc bắt đầu bằng __. Hãy chọn tên khác.")
            pose = self._latest_pose
            data[name] = {
                "id": str(uuid.uuid4()),
                "display_name": name,
                "deletable": dialog.get_deletable(),
                "map_name": current_map,
                "x": pose.position.x,
                "y": pose.position.y,
                "z": pose.position.z,
                "qx": pose.orientation.x,
                "qy": pose.orientation.y,
                "qz": pose.orientation.z,
                "qw": pose.orientation.w,
            }
            self._waypoints, _ = save_waypoint_file(self._waypoints_file, data, snapshot)
        except (OSError, ValueError, UnicodeError) as exc:
            QMessageBox.warning(self, "Không thể lưu địa điểm", str(exc))
            return
        self.log(f"Đã lưu địa điểm mới: {name}")

    # ══════════════════════════════════════════════════════════════════════════
    #  Navigation goal execution & cancellation
    # ══════════════════════════════════════════════════════════════════════════

    def _send_next_goal(self, generation=None):
        if generation is not None and generation != self._navigation_generation:
            return
        generation = self._navigation_generation

        if not self._nav_queue:
            self.log("Đã hoàn thành hành trình")
            self._update_nav_status(TEXT["status_idle"])
            return

        target = self._nav_queue.pop(0)
        self._waypoints = self._load_waypoints()
        key = resolve_waypoint(self._waypoints, target, get_current_map_name())
        waypoint = self._waypoints.get(key)
        if waypoint is None:
            self.log(f"Không tìm thấy waypoint: {target}")
            self._update_nav_status(TEXT["status_idle"])
            return

        display_name = waypoint.get("display_name", target)
        if not self._nav_client.wait_for_server(timeout_sec=1.0):
            self.log("Nav2 chưa sẵn sàng: /navigate_to_pose không tồn tại")
            self._update_nav_status("Nav2 chưa sẵn sàng")
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self._ros_node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(waypoint["x"])
        goal.pose.pose.position.y = float(waypoint["y"])
        goal.pose.pose.position.z = float(waypoint.get("z", 0.0))
        goal.pose.pose.orientation.x = float(waypoint.get("qx", 0.0))
        goal.pose.pose.orientation.y = float(waypoint.get("qy", 0.0))
        goal.pose.pose.orientation.z = float(waypoint["qz"])
        goal.pose.pose.orientation.w = float(waypoint["qw"])

        self.log(f"Đang đi tới {display_name} | x={waypoint['x']:.2f}, y={waypoint['y']:.2f}")
        self._update_nav_status(f"Đang đi tới {display_name}...")

        self._nav_pending = True
        self._nav_cancel_requested = False
        try:
            future = self._nav_client.send_goal_async(
                goal, feedback_callback=self._nav_feedback_callback
            )
        except Exception as exc:
            self._nav_pending = False
            self._nav_queue.clear()
            self.log(f"Lỗi gửi waypoint: {exc}")
            self._update_nav_status(TEXT["status_idle"])
            return

        future.add_done_callback(lambda done: self._nav_goal_response_callback(done, generation))

    def _nav_goal_response_callback(self, future, generation=None):
        self._nav_pending = False
        if generation is None:
            generation = self._navigation_generation

        try:
            goal_handle = future.result()
            if generation != self._navigation_generation:
                if goal_handle.accepted:
                    self._nav_goal_handle = goal_handle
                    goal_handle.get_result_async().add_done_callback(
                        lambda done: self._nav_result_callback(done, generation)
                    )
                    goal_handle.cancel_goal_async()
                return
        except Exception as e:
            self.log(f"Lỗi gửi Nav2 goal: {e}")
            self._nav_queue.clear()
            self._update_nav_status(TEXT["status_idle"])
            return

        if not goal_handle.accepted:
            self.log("Nav2 từ chối waypoint")
            self._nav_queue.clear()
            self._update_nav_status("Nav2 từ chối waypoint")
            return

        self._nav_goal_handle = goal_handle
        self.log("Nav2 đã nhận waypoint")
        goal_handle.get_result_async().add_done_callback(
            lambda done: self._nav_result_callback(done, generation)
        )

    def _nav_result_callback(self, future, generation=None):
        if generation is None:
            generation = self._navigation_generation
        if generation != self._navigation_generation:
            try:
                future.result()
                self._nav_goal_handle = None
                self.log("Waypoint đã kết thúc sau yêu cầu hủy.")
                self._update_nav_status(TEXT["status_idle"])
                self.stop_hint.setText(TEXT["stop_hint"])
            except Exception as exc:
                self.log(f"Chưa xác nhận waypoint dừng: {exc}")
            return

        try:
            status = future.result().status
        except Exception as e:
            self.log(f"Lỗi nhận kết quả Nav2: {e}")
            self._nav_queue.clear()
            self._update_nav_status(TEXT["status_idle"])
            return

        self._nav_goal_handle = None
        self.stop_hint.setText(TEXT["stop_hint"])

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.log("Đã tới waypoint")
            if self._nav_queue:
                QTimer.singleShot(300, lambda: self._send_next_goal(generation))
            else:
                self._update_nav_status(TEXT["status_idle"])
        elif status == GoalStatus.STATUS_CANCELED:
            self.log("Navigation đã bị hủy")
            self._nav_queue.clear()
            self._update_nav_status("Đã hủy điều hướng")
        else:
            self.log(f"Navigation thất bại, status={status}")
            self._nav_queue.clear()
            self._update_nav_status(f"Thất bại (status={status})")

    def _nav_feedback_callback(self, feedback_msg):
        try:
            distance = feedback_msg.feedback.distance_remaining
            self._update_nav_status(f"Đang di chuyển · Còn {distance:.2f} m")
        except Exception:
            pass

    def cancel_navigation(self):
        self._navigation_generation += 1
        self._nav_queue.clear()

        if self._nav_goal_handle is None:
            if getattr(self, "_nav_pending", False):
                self.log("Đang chờ phản hồi goal để hủy.")
                self._update_nav_status("Đang chờ phản hồi hủy…")
                self.stop_hint.setText(TEXT["stop_pending"])
            else:
                self.log("Không có waypoint goal đang chạy.")
                self._update_nav_status(TEXT["status_idle"])
                self.stop_hint.setText(TEXT["stop_hint"])
            return

        self.log("Đang hủy navigation")
        self._update_nav_status("Đang hủy điều hướng…")
        self.stop_hint.setText(TEXT["stop_pending"])

        if not getattr(self, "_nav_cancel_requested", False):
            self._nav_cancel_requested = True
            self._nav_goal_handle.cancel_goal_async().add_done_callback(
                self._waypoint_cancel_response
            )

    def _waypoint_cancel_response(self, future):
        try:
            if not future.result().goals_canceling:
                self._nav_cancel_requested = False
                self.log("Nav2 chưa nhận hủy waypoint; chờ kết quả hoặc nhấn Dừng để thử lại.")
        except Exception as exc:
            self._nav_cancel_requested = False
            self.log(f"Lỗi hủy waypoint; chưa xác nhận dừng: {exc}")

    def _navigation_busy(self):
        return (
            self._nav_goal_handle is not None
            or getattr(self, "_nav_pending", False)
            or bool(self._nav_queue)
        )

    def log(self, message):
        print(f"[LOG] {message}")
        if hasattr(self, "log_box"):
            append_log(self.log_box, html.escape(str(message)))

    def closeEvent(self, event):
        self.cancel_navigation()
        deadline = time.monotonic() + 5.0
        while (
            self._nav_goal_handle is not None or getattr(self, "_nav_pending", False)
        ) and time.monotonic() < deadline:
            rclpy.spin_once(self._ros_node, timeout_sec=0.05)
        if self._nav_goal_handle is not None or getattr(self, "_nav_pending", False):
            self.log("Chưa xác nhận waypoint đã dừng; giữ giao diện mở để xử lý hủy.")
            event.ignore()
            return

        new_map_dialog = getattr(self, "_new_map_dialog", None)
        if new_map_dialog is not None and not new_map_dialog.close():
            event.ignore()
            return

        dest_dialog = getattr(self, "_destination_dialog", None)
        if dest_dialog is not None:
            dest_dialog.close()

        self._nav2_started = False
        self._ros_spin_timer.stop()
        self.status_timer.stop()
        if hasattr(self, "clock_timer"):
            self.clock_timer.stop()
        self._ros_node.destroy_node()
        for attr in ("_lidar_process", "_agent_process"):
            proc = getattr(self, attr, None)
            if proc is not None:
                try:
                    proc.stop()
                except Exception:
                    pass
                setattr(self, attr, None)
        self.process_mgr.cleanup_all()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setFont(QFont("Noto Sans", 12))
    signal_timer = QTimer()
    signal_timer.timeout.connect(lambda: None)
    signal_timer.start(250)
    skip_micro_ros = "--skip-micro-ros" in sys.argv
    window = RobotUI(skip_micro_ros)
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.showMaximized()
    exit_code = app.exec()
    sys.exit(exit_code)
