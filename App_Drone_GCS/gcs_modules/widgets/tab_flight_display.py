"""
==============================================================================
tab_flight_display.py — Tab 1: FLIGHT DISPLAY (Màn hình bay chính kiểu ArduPilot)
Gộp hoàn chỉnh:
  - Cột TRÁI: HUDWidget (Artificial Horizon) + QuickDataWidget (6 ô số to)
  - Cột PHẢI: Bản đồ vệ tinh GPS tương tác Leaflet (QWebEngineView)
==============================================================================
"""
import json
import os
from PyQt5.QtCore import Qt, pyqtSignal, QTime, QUrl
from PyQt5.QtWidgets import (
    QWidget, QHBoxLayout, QVBoxLayout, QSplitter,
    QPushButton, QLabel, QFrame, QTabWidget, QTextEdit, QLineEdit, QCheckBox
)
from PyQt5.QtGui import QFont
from PyQt5.QtWebEngineWidgets import QWebEngineView

from gcs_modules.ban_do_html import MAP_HTML, ASSETS_DIR
from gcs_modules.widgets.hud_widget import HUDWidget
from gcs_modules.widgets.quick_data_widget import QuickDataWidget


class TabFlightDisplay(QWidget):
    """
    Tab hiển thị trung tâm điều khiển bay kiểu ArduPilot Mission Planner:
    - Bên trái: HUD chân trời nhân tạo + Thanh Tab phụ (Quick Data / Messages)
    - Bên phải: Bản đồ vệ tinh GPS thời gian thực
    """
    command_sent = pyqtSignal(str) # Tín hiệu gửi lệnh từ tab Messages

    def __init__(self, parent=None):
        super().__init__(parent)
        
        self.map_loaded = False
        self.map_initialized = False
        self.last_mission_data = None  # Lưu trữ kịch bản nhiệm vụ từ Tab 2

        self._current_roll = 0.0
        self._current_pitch = 0.0
        self._current_yaw = 0.0
        self._current_alt = 0.0
        self._current_speed = 0.0
        self._current_vspeed = 0.0
        self._last_alt = 0.0
        self._last_alt_time = 0
        self._current_armed = False
        self._current_mode = "DISCONNECTED"

        self.init_ui()

    def init_ui(self):
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(4, 4, 4, 4)
        main_layout.setSpacing(4)

        # Sử dụng QSplitter để linh hoạt kéo chỉnh tỷ lệ giữa Cột trái và Bản đồ
        splitter = QSplitter(Qt.Horizontal)
        splitter.setStyleSheet("""
            QSplitter::handle {
                background-color: #2b313d;
                width: 4px;
            }
        """)

        # =====================================================================
        # 1. CỘT BÊN TRÁI (LEFT PANEL): HUD + SUB-TABS (QUICK / MESSAGES)
        # =====================================================================
        left_widget = QWidget()
        left_widget.setMinimumWidth(340)
        left_widget.setMaximumWidth(500)
        left_layout = QVBoxLayout(left_widget)
        left_layout.setContentsMargins(2, 2, 2, 2)
        left_layout.setSpacing(4)

        # 1.1. HUD Widget (Chân trời nhân tạo, la bàn, speed/altitude tape)
        self.hud = HUDWidget()
        self.hud.setMinimumHeight(320)
        left_layout.addWidget(self.hud, stretch=3)

        # 1.2. Thanh Tab Phụ Dưới HUD (Mô phỏng 100% thanh Tab ArduPilot Hình 3)
        self.sub_tabs = QTabWidget()
        self.sub_tabs.setMinimumHeight(240)
        self.sub_tabs.setStyleSheet("""
            QTabWidget::pane {
                border: 1px solid #2d3139;
                background-color: #1a1c23;
                border-radius: 3px;
            }
            QTabBar::tab {
                background-color: #d8dde4;
                color: #1e2024;
                font-size: 11px;
                font-weight: bold;
                padding: 4px 12px;
                margin-right: 2px;
                border-top-left-radius: 3px;
                border-top-right-radius: 3px;
                border: 1px solid #b0b8c4;
                border-bottom: none;
                min-width: 65px;
            }
            QTabBar::tab:selected {
                background-color: #ffffff;
                color: #000000;
                border-bottom: 2px solid #00bb88;
            }
            QTabBar::tab:hover {
                background-color: #eef2f7;
            }
        """)

        # ── TAB CON 1: Quick (Bảng 6 ô số to kiểu ArduPilot) ──
        self.quick_data = QuickDataWidget()
        self.sub_tabs.addTab(self.quick_data, "Quick")

        # ── TAB CON 2: Messages (Tin nhắn hệ thống + Khung chat lệnh) ──
        msg_widget = QWidget()
        msg_layout = QVBoxLayout(msg_widget)
        msg_layout.setContentsMargins(4, 4, 4, 4)
        msg_layout.setSpacing(4)

        # Khung văn bản hiển thị nhật ký tin nhắn
        self.txt_console = QTextEdit()
        self.txt_console.setReadOnly(True)
        self.txt_console.setStyleSheet("""
            QTextEdit {
                background-color: #121418;
                color: #ffffff;
                font-family: 'Consolas', 'Courier New', monospace;
                font-size: 11px;
                border: 1px solid #2d3139;
                border-radius: 3px;
            }
        """)
        msg_layout.addWidget(self.txt_console, stretch=1)

        # Ô nhập lệnh và nút gửi
        input_row = QHBoxLayout()
        input_row.setSpacing(4)
        self.txt_input = QLineEdit()
        self.txt_input.setPlaceholderText("Nhập lệnh ('c' calib accel, 'r' calib rc...)...")
        self.txt_input.setStyleSheet("""
            QLineEdit {
                background-color: #212328;
                color: #00ffcc;
                border: 1px solid #333945;
                border-radius: 3px;
                padding: 4px 6px;
                font-size: 11px;
            }
        """)
        self.txt_input.returnPressed.connect(self.on_send_command)
        input_row.addWidget(self.txt_input)

        btn_send = QPushButton("Gửi")
        btn_send.setStyleSheet("""
            QPushButton {
                background-color: #0088cc;
                color: white;
                font-weight: bold;
                border-radius: 3px;
                padding: 4px 10px;
                font-size: 11px;
            }
            QPushButton:hover { background-color: #0099e6; }
        """)
        btn_send.clicked.connect(self.on_send_command)
        input_row.addWidget(btn_send)

        btn_clear = QPushButton("🧹 Xóa")
        btn_clear.setStyleSheet("""
            QPushButton {
                background-color: #2b313d;
                color: #ff9999;
                border: 1px solid #444;
                border-radius: 3px;
                padding: 4px 8px;
                font-size: 11px;
            }
            QPushButton:hover { background-color: #3b4252; }
        """)
        btn_clear.clicked.connect(lambda: self.txt_console.clear())
        input_row.addWidget(btn_clear)

        msg_layout.addLayout(input_row)

        self.sub_tabs.addTab(msg_widget, "Messages")

        left_layout.addWidget(self.sub_tabs, stretch=2)
        splitter.addWidget(left_widget)

        # =====================================================================
        # 2. CỘT BÊN PHẢI (RIGHT PANEL): BẢN ĐỒ VỆ TINH GPS
        # =====================================================================
        map_container = QWidget()
        map_layout = QVBoxLayout(map_container)
        map_layout.setContentsMargins(2, 2, 2, 2)
        map_layout.setSpacing(4)

        # Thanh công cụ trên bản đồ
        map_toolbar = QHBoxLayout()
        map_toolbar.setContentsMargins(4, 2, 4, 2)

        # Nút xóa vệt đường bay
        self.btn_clear_path = QPushButton("🧹 Xóa vệt đường bay")
        self.btn_clear_path.setToolTip("Xóa sạch vệt đường bay trên bản đồ (Hệ thống lưu giữ tới 10.000 điểm trọn vẹn cả chuyến bay)")
        self.btn_clear_path.setStyleSheet("""
            QPushButton {
                background-color: #2a2a3a;
                color: #00ffcc;
                border: 1px solid #00ffcc;
                border-radius: 4px;
                padding: 4px 12px;
                font-weight: bold;
                font-size: 11px;
            }
            QPushButton:hover {
                background-color: #00ffcc;
                color: #121212;
            }
        """)
        self.btn_clear_path.clicked.connect(self.clear_map_trail)
        map_toolbar.addWidget(self.btn_clear_path)

        # Nút đưa bản đồ về tâm vị trí Drone
        self.btn_center_drone = QPushButton("🎯 Tâm Drone")
        self.btn_center_drone.setToolTip("Đưa bản đồ về căn giữa vị trí Drone")
        self.btn_center_drone.setStyleSheet("""
            QPushButton {
                background-color: #2a2a3a;
                color: #00ffcc;
                border: 1px solid #00ffcc;
                border-radius: 4px;
                padding: 4px 12px;
                font-weight: bold;
                font-size: 11px;
            }
            QPushButton:hover {
                background-color: #00ffcc;
                color: #121212;
            }
        """)
        self.btn_center_drone.clicked.connect(self.center_on_drone)
        map_toolbar.addWidget(self.btn_center_drone)

        # Checkbox khóa tâm theo Drone (Auto Pan) - Mặc định TẮT giống ArduPilot
        self.chk_follow_drone = QCheckBox("Theo dõi Drone")
        self.chk_follow_drone.setToolTip("Tắt: Màn hình đứng yên cho phép phóng to/thu nhỏ và kéo bản đồ tự do (chuẩn ArduPilot) | Bật: Tự động cuộn theo Drone")
        self.chk_follow_drone.setChecked(False)
        self.chk_follow_drone.setStyleSheet("""
            QCheckBox {
                color: #cbd5e0;
                font-size: 11px;
                font-weight: bold;
                margin-left: 6px;
            }
            QCheckBox:hover {
                color: #00ffcc;
            }
        """)
        self.chk_follow_drone.toggled.connect(self.on_follow_drone_toggled)
        map_toolbar.addWidget(self.chk_follow_drone)

        # Nhãn hiển thị trạng thái vệ tinh & tọa độ nhanh
        self.lbl_map_gps_info = QLabel("GPS: Chưa có tín hiệu | Sats: 0 | HDOP: 0.0")
        self.lbl_map_gps_info.setStyleSheet("color: #a0aec0; font-size: 11px; font-weight: bold;")
        map_toolbar.addSpacing(12)
        map_toolbar.addWidget(self.lbl_map_gps_info)

        map_toolbar.addStretch()
        map_layout.addLayout(map_toolbar, 0)

        # Bản đồ vệ tinh tương tác Leaflet (QWebEngineView)
        self.web_view = QWebEngineView()
        self.web_view.loadFinished.connect(self.on_map_load_finished)
        self.web_view.setHtml(MAP_HTML, QUrl.fromLocalFile(ASSETS_DIR + os.sep))
        map_layout.addWidget(self.web_view, 1)

        splitter.addWidget(map_container)

        # Thiết lập tỷ lệ mặc định: Cột trái chiếm ~35%, Bản đồ chiếm ~65%
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 7)

        main_layout.addWidget(splitter)

    # ─────────────────────────────────────────────────────────────────
    # CALLBACK BẢN ĐỒ
    # ─────────────────────────────────────────────────────────────────
    def on_map_load_finished(self, ok):
        """Kích hoạt khi bản đồ Leaflet nạp xong."""
        self.map_loaded = True
        self.web_view.page().runJavaScript("initMap(10.8231, 106.6297);")
        self.map_initialized = True
        # Nếu đã có kịch bản nhiệm vụ từ Tab 2 gửi sang trước khi bản đồ load xong -> vẽ ngay
        if self.last_mission_data:
            self.set_mission_data(self.last_mission_data)

    def set_mission_data(self, data: dict):
        """Nhận kịch bản nhiệm vụ bay từ Tab 2 (Plan Mission) và vẽ lên bản đồ Tab 1."""
        self.last_mission_data = data
        if self.map_loaded and self.map_initialized:
            if data and (data.get("items") or data.get("home")):
                json_str = json.dumps(data)
                self.web_view.page().runJavaScript(f"renderMission('{json_str}');")
            else:
                self.web_view.page().runJavaScript("clearMission();")

    def on_tab_activated(self):
        """Kích hoạt khi chuyển về Tab 1: Flight Display."""
        if self.map_loaded and self.map_initialized:
            self.web_view.page().runJavaScript("resizeMap();")

    def showEvent(self, event):
        super().showEvent(event)
        self.on_tab_activated()

    def center_on_drone(self):
        """Đưa bản đồ về căn giữa vị trí Drone."""
        if self.map_loaded and self.map_initialized:
            self.web_view.page().runJavaScript("centerOnDrone();")

    def on_follow_drone_toggled(self, checked):
        """Bật/tắt chế độ tự động cuộn bản đồ theo Drone."""
        if self.map_loaded and self.map_initialized:
            js_val = "true" if checked else "false"
            self.web_view.page().runJavaScript(f"setAutoPan({js_val});")

    def clear_map_trail(self):
        """Xóa vệt đường bay trên bản đồ."""
        if self.map_loaded and self.map_initialized:
            self.web_view.page().runJavaScript("clearFlightPath();")

    def reset_display(self):
        """Đặt lại trạng thái hiển thị an toàn khi ngắt kết nối."""
        self._current_roll = 0.0
        self._current_pitch = 0.0
        self._current_speed = 0.0
        self._current_vspeed = 0.0
        self.hud.update_attitude(
            roll=0.0, pitch=0.0, yaw=self._current_yaw,
            alt=self._current_alt, spd=0.0,
            armed=False, mode="DISCONNECTED"
        )
        self.quick_data.update_data(
            alt=self._current_alt, speed=0.0,
            roll=0.0, yaw=self._current_yaw,
            vspeed=0.0, pitch=0.0
        )

    # ─────────────────────────────────────────────────────────────────
    # CẬP NHẬT DỮ LIỆU TỪ TELEMETRY & GPS
    # ─────────────────────────────────────────────────────────────────
    def update_telemetry(self, roll, pitch, yaw, alt, raw_alt, target_alt, armed, flight_mode):
        """Cập nhật dữ liệu góc nghiêng, độ cao, chế độ bay từ gói TELEMETRY."""
        self._current_roll = roll
        self._current_pitch = pitch
        self._current_yaw = yaw
        self._current_alt = alt

        # Tính toán ước lượng vận tốc leo đứng (Vertical Speed) với bộ lọc thông thấp (LPF) mượt mà
        import time
        now = time.time()
        if self._last_alt_time > 0 and (now - self._last_alt_time) > 0.02:
            dt = now - self._last_alt_time
            raw_vspeed = (alt - self._last_alt) / dt
            # Giới hạn vật lý để chặn gai áp kế
            raw_vspeed = max(-8.0, min(8.0, raw_vspeed))
            # Bộ lọc LPF 75/25 giúp số hiển thị mượt mà, không bị rung lắc số lẻ
            self._current_vspeed = 0.75 * self._current_vspeed + 0.25 * raw_vspeed
        self._last_alt = alt
        self._last_alt_time = now

        # Chuyển đổi mã flight_mode sang chuỗi tên
        mode_names = {0: "STABILIZE", 1: "ALT_HOLD", 2: "POS_HOLD", 3: "AUTO_MISSION"}
        mode_str = mode_names.get(flight_mode, "STABILIZE")
        is_armed = bool(armed)
        if is_armed and not self._current_armed:
            # Tự động xóa sạch vệt đường bay cũ (quá trình GPS hội tụ ngoài sân) ngay khi gạt ARM
            self.clear_map_trail()
        self._current_armed = is_armed
        self._current_mode = mode_str

        # 1. Cập nhật HUD Widget
        self.hud.update_attitude(
            roll=self._current_roll,
            pitch=self._current_pitch,
            yaw=self._current_yaw,
            alt=self._current_alt,
            spd=self._current_speed,
            armed=is_armed,
            mode=mode_str
        )

        # 2. Cập nhật Bảng Quick Data (6 ô số to, đồng bộ với góc nhìn HUD và Đồ thị)
        self.quick_data.update_data(
            alt=self._current_alt,
            speed=self._current_speed,
            roll=self._current_roll,
            yaw=self._current_yaw,
            vspeed=self._current_vspeed,
            pitch=-self._current_pitch
        )

    def update_gps(self, lat, lon, sats, hdop, speed, alt, fix, hacc, pos_err_kalman, kalman_lat, kalman_lon, yaw):
        """Cập nhật dữ liệu định vị vệ tinh GPS & Kalman 2D."""
        self._current_speed = speed
        self._current_yaw = yaw

        # Nhãn tóm tắt thông tin GPS trên thanh công cụ bản đồ
        fix_str = "3D-FIX" if fix == 3 else ("2D-FIX" if fix == 2 else "NO FIX")
        color_hex = "#00ff66" if fix >= 3 else ("#ffcc00" if fix == 2 else "#ff4444")
        self.lbl_map_gps_info.setText(
            f"GPS: <font color='{color_hex}'>{fix_str}</font> | "
            f"Sats: <b>{sats}</b> | HDOP: <b>{hdop:.1f}</b> | "
            f"Tọa độ: {kalman_lat:.6f}, {kalman_lon:.6f}"
        )

        # Cập nhật vị trí máy bay và vệt đường bay trên bản đồ Leaflet
        if self.map_loaded and self.map_initialized:
            k_lat = kalman_lat if kalman_lat != 0.0 else lat
            k_lon = kalman_lon if kalman_lon != 0.0 else lon
            if k_lat != 0.0 or k_lon != 0.0:
                self.web_view.page().runJavaScript(f"updateDronePosition({k_lat}, {k_lon}, {yaw});")

        # Cập nhật lại tốc độ mặt đất vào HUD và Quick Data (giữ nguyên armed & mode)
        self.hud.update_attitude(
            roll=self._current_roll,
            pitch=self._current_pitch,
            yaw=self._current_yaw,
            alt=self._current_alt,
            spd=self._current_speed,
            armed=self._current_armed,
            mode=self._current_mode
        )
        self.quick_data.update_data(
            alt=self._current_alt,
            speed=self._current_speed,
            roll=self._current_roll,
            yaw=self._current_yaw,
            vspeed=self._current_vspeed,
            pitch=-self._current_pitch
        )

    # ─────────────────────────────────────────────────────────────────
    # QUẢN LÝ TIN NHẮN VÀ LỆNH GỬI (SUB-TAB MESSAGES)
    # ─────────────────────────────────────────────────────────────────
    def add_console_message(self, severity: int, text: str):
        """Thêm tin nhắn hệ thống vào tab Messages."""
        current_time = QTime.currentTime().toString("hh:mm:ss")
        if severity == 0:
            color = "#00ffcc"
            prefix = "[INFO]"
        elif severity == 1:
            color = "#ffff00"
            prefix = "[WARN]"
        elif severity == 2:
            color = "#ff3333"
            prefix = "[ERROR]"
        else:
            color = "#ff0055"
            prefix = "[CRITICAL]"

        log_html = f'<span style="color: #888888;">[{current_time}]</span> ' \
                   f'<span style="color: {color}; font-weight: bold;">{prefix} {text}</span>'
        self.txt_console.append(log_html)
        self.txt_console.moveCursor(self.txt_console.textCursor().End)

    def on_send_command(self):
        """Gửi lệnh gõ từ ô chat trong tab Messages."""
        cmd = self.txt_input.text().strip()
        if cmd:
            self.txt_input.clear()
            self.command_sent.emit(cmd)
