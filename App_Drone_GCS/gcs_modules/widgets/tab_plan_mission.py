# -*- coding: utf-8 -*-
"""
tab_plan_mission.py — Tab Lập Kế Hoạch Bay (Plan Mission) chuẩn ArduPilot
Chức năng:
  - Bản đồ vệ tinh Google Maps tương tác (Leaflet + QWebEngineView)
  - Cột công cụ BÊN PHẢI với nút Toggle (▶ / ◀) thu gọn/mở rộng linh hoạt
  - Tương tác chuột trực quan: Click thêm điểm, Kéo thả đổi vị trí, Menu chuột phải
  - Tự động tính toán khoảng cách (Dist), góc bay (Azimuth) và tổng chiều dài hành trình
  - Bảng danh sách lệnh bay (Mission Command Table) đầy đủ thông số
  - Quản lý File kịch bản (.json) cho phép Lưu / Mở nhiệm vụ
  - Sẵn sàng nút giao tiếp Drone (Read/Write)
"""

import json
import math
import os
from PyQt5.QtCore import Qt, pyqtSignal, QTimer, QUrl
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QSplitter, QFrame,
    QPushButton, QLabel, QDoubleSpinBox, QComboBox, QTableWidget,
    QTableWidgetItem, QHeaderView, QGroupBox, QFileDialog, QMessageBox,
    QProgressBar
)
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWebEngineWidgets import QWebEngineView, QWebEnginePage

from gcs_modules.ban_do_plan_mission_html import PLAN_MAP_HTML, ASSETS_DIR


# ==============================================================================
# HÀM TOÁN HỌC TÍNH TOÁN ĐỊA LÝ (HAVERSINE & BEARING)
# ==============================================================================
def haversine_distance(lat1, lon1, lat2, lon2):
    """Tính khoảng cách đường tròn lớn giữa 2 toạ độ GPS (đơn vị: mét)."""
    R = 6371000.0  # Bán kính Trái Đất (m)
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = (math.sin(delta_phi / 2.0) ** 2 +
         math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2.0) ** 2)
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return R * c


def calculate_bearing(lat1, lon1, lat2, lon2):
    """Tính góc phương vị (Azimuth / Heading từ 0 - 360 độ) từ toạ độ 1 sang toạ độ 2."""
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_lambda = math.radians(lon2 - lon1)

    y = math.sin(delta_lambda) * math.cos(phi2)
    x = (math.cos(phi1) * math.sin(phi2) -
         math.sin(phi1) * math.cos(phi2) * math.cos(delta_lambda))
    bearing = math.degrees(math.atan2(y, x))
    return (bearing + 360.0) % 360.0


# ==============================================================================
# LỚP BẮT THÔNG ĐIỆP TỪ JAVASCRIPT LEAFLET VỀ PYTHON PYQT5
# ==============================================================================
class PlanMapWebPage(QWebEnginePage):
    """Lớp con QWebEnginePage bắt các thông điệp console.log từ bản đồ Leaflet."""
    def __init__(self, message_handler, parent=None):
        super().__init__(parent)
        self.message_handler = message_handler

    def javaScriptConsoleMessage(self, level, message, line, sourceID):
        if message.startswith("PYQT_"):
            self.message_handler(message)
        else:
            super().javaScriptConsoleMessage(level, message, line, sourceID)

    def javaScriptAlert(self, securityOrigin, msg):
        pass

    def javaScriptConfirm(self, securityOrigin, msg):
        return True


# ==============================================================================
# LỚP WIDGET TAB PLAN MISSION CHÍNH
# ==============================================================================
class TabPlanMission(QWidget):
    """Tab 2: Lập Kế Hoạch Bay (Plan Mission) chuẩn phong cách ArduPilot."""
    mission_changed = pyqtSignal(dict)  # Phát tín hiệu đồng bộ kịch bản bay sang Tab 1
    # Tín hiệu giao tiếp không dây ESP-NOW với Drone
    mission_clear_requested   = pyqtSignal()
    mission_wp_send_requested = pyqtSignal(int, int, int, int, int, float, float, float)
    mission_read_requested    = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)

        self.map_loaded = False
        self.drone_lat = 10.7997418
        self.drone_lon = 106.6543600
        self.drone_yaw = 0.0
        self.drone_alt = 0.0
        self.has_gps_fix = False
        self.has_auto_set_home = False
        self.is_drone_armed = False

        # Quản lý hàng đợi truyền nạp Waypoint không dây (GCS -> Drone qua ESP-NOW)
        self._upload_queue = []
        self._upload_idx = -1
        self._upload_retries = 0
        self._is_uploading = False
        self._upload_timer = QTimer(self)
        self._upload_timer.setSingleShot(True)
        self._upload_timer.timeout.connect(self._on_upload_timeout)

        # Quản lý kéo từng điểm Waypoint từ Drone chuẩn MAVLink/INAV (WP_READ,idx)
        self._read_list = []
        self._read_idx = 0
        self._read_expected_total = 0
        self._read_retries = 0
        self._is_reading = False
        self._read_timer = QTimer(self)
        self._read_timer.setSingleShot(True)
        self._read_timer.timeout.connect(self._on_read_timeout)

        # Tự động lưu bản nháp (Auto-Save Debounce 300ms + Atomic Replace)
        base_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self._autosave_path = os.path.join(base_dir, "last_mission_autosave.json")
        self._autosave_timer = QTimer(self)
        self._autosave_timer.setSingleShot(True)
        self._autosave_timer.timeout.connect(self.flush_autosave_now)
        self._is_synced_with_drone = False
        self._suspend_autosave = False
        self._pending_arm_home_latch = False

        # Mốc toạ độ Home mặc định (WP 0)
        self.home_location = {
            "lat": 10.7997418,
            "lon": 106.6543600,
            "alt": 0.0
        }

        # Danh sách các điểm nhiệm vụ Waypoint
        # Mẫu: {"seq": 1, "command": "WAYPOINT", "delay": 0.0, "lat": ..., "lon": ..., "alt": 10.0, "frame": "Relative", "radius": 2.0}
        self.mission_items = []
        self.default_alt = 2.0

        self.init_ui()
        self._autoload_draft()

    def init_ui(self):
        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(4, 4, 4, 4)
        main_layout.setSpacing(4)

        # Sử dụng QSplitter dọc: Nửa trên (Bản đồ + Cột phải), Nửa dưới (Bảng nhiệm vụ)
        splitter_vert = QSplitter(Qt.Vertical)
        splitter_vert.setStyleSheet("""
            QSplitter::handle {
                background-color: #2b313d;
                height: 4px;
            }
        """)

        # =====================================================================
        # 1. KHU VỰC TRÊN: BẢN ĐỒ VỆ TINH + NÚT TOGGLE + CỘT CÔNG CỤ BÊN PHẢI
        # =====================================================================
        top_container = QWidget()
        top_layout = QHBoxLayout(top_container)
        top_layout.setContentsMargins(0, 0, 0, 0)
        top_layout.setSpacing(2)

        # 1.1. Bản đồ vệ tinh Leaflet (QWebEngineView)
        self.web_view = QWebEngineView()
        self.web_page = PlanMapWebPage(self.handle_js_message, self.web_view)
        self.web_view.setPage(self.web_page)
        self.web_view.loadFinished.connect(self.on_map_load_finished)
        self.web_view.setHtml(PLAN_MAP_HTML, QUrl.fromLocalFile(ASSETS_DIR + os.sep))
        top_layout.addWidget(self.web_view, stretch=1)

        # 1.2. Nút Toggle mũi tên gập/mở thanh công cụ bên phải
        self.btn_toggle_panel = QPushButton("▶")
        self.btn_toggle_panel.setFixedWidth(20)
        self.btn_toggle_panel.setToolTip("Thu gọn / Mở rộng thanh công cụ bên phải")
        self.btn_toggle_panel.setStyleSheet("""
            QPushButton {
                background-color: #1e222b;
                color: #00ffcc;
                border: 1px solid #2d3748;
                border-radius: 3px;
                font-weight: bold;
                font-size: 11px;
                padding: 0px;
            }
            QPushButton:hover {
                background-color: #00ffcc;
                color: #121418;
            }
        """)
        self.btn_toggle_panel.clicked.connect(self.toggle_right_panel)
        top_layout.addWidget(self.btn_toggle_panel)

        # 1.3. Cột Công Cụ Bên Phải (Right Control Panel)
        self.right_panel = QFrame()
        self.right_panel.setFixedWidth(270)
        self.right_panel.setStyleSheet("""
            QFrame {
                background-color: #181b22;
                border: 1px solid #2b313d;
                border-radius: 4px;
            }
            QGroupBox {
                background-color: #1d212a;
                border: 1px solid #363d4e;
                border-radius: 4px;
                margin-top: 14px;
                padding-top: 8px;
                font-size: 11px;
                font-weight: bold;
                color: #00f0ff;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 8px;
                padding: 0 4px;
            }
            QPushButton {
                background-color: #28303e;
                color: #e2e8f0;
                border: 1px solid #475569;
                border-radius: 3px;
                padding: 5px 8px;
                font-weight: bold;
                font-size: 11px;
            }
            QPushButton:hover {
                background-color: #0099cc;
                color: white;
                border-color: #00f0ff;
            }
            QLabel {
                color: #cbd5e1;
                font-size: 11px;
            }
            QDoubleSpinBox {
                background-color: #111419;
                color: #00ffcc;
                border: 1px solid #475569;
                border-radius: 3px;
                padding: 2px 4px;
                font-weight: bold;
                font-size: 11px;
            }
        """)

        right_layout = QVBoxLayout(self.right_panel)
        right_layout.setContentsMargins(6, 6, 6, 6)
        right_layout.setSpacing(6)

        # --- NHÓM 1: QUẢN LÝ FILE KỊCH BẢN ---
        grp_file = QGroupBox("📁 Kịch Bản Bay")
        l_file = QVBoxLayout(grp_file)
        l_file.setSpacing(4)
        self.btn_save_file = QPushButton("💾 Lưu Kịch Bản (.json)")
        self.btn_save_file.clicked.connect(self.save_mission_file)
        self.btn_load_file = QPushButton("📂 Mở Kịch Bản (.json)")
        self.btn_load_file.clicked.connect(self.load_mission_file)
        l_file.addWidget(self.btn_save_file)
        l_file.addWidget(self.btn_load_file)
        right_layout.addWidget(grp_file)

        # --- NHÓM 2: GIAO TIẾP DRONE (SẴN SÀNG) ---
        grp_drone = QGroupBox("📡 Kết Nối Drone")
        l_drone = QVBoxLayout(grp_drone)
        l_drone.setSpacing(4)
        self.btn_read_fc = QPushButton("⬇️ Đọc từ Drone (Read)")
        self.btn_read_fc.setStyleSheet("background-color: #1e3a4c; color: #38bdf8;")
        self.btn_read_fc.clicked.connect(self.on_read_from_drone)
        self.btn_write_fc = QPushButton("⬆️ Ghi xuống Drone (Write)")
        self.btn_write_fc.setStyleSheet("background-color: #1c4532; color: #4ade80;")
        self.btn_write_fc.clicked.connect(self.on_write_to_drone)
        l_drone.addWidget(self.btn_read_fc)
        l_drone.addWidget(self.btn_write_fc)

        # Thanh tiến trình truyền tải không dây
        self.progress_drone = QProgressBar()
        self.progress_drone.setRange(0, 100)
        self.progress_drone.setValue(0)
        self.progress_drone.setFixedHeight(14)
        self.progress_drone.setTextVisible(True)
        self.progress_drone.setVisible(False)
        self.progress_drone.setStyleSheet("""
            QProgressBar {
                background-color: #0f172a;
                border: 1px solid #334155;
                border-radius: 3px;
                text-align: center;
                color: #e2e8f0;
                font-size: 10px;
                font-weight: bold;
            }
            QProgressBar::chunk {
                background-color: #00f0ff;
                border-radius: 2px;
            }
        """)
        l_drone.addWidget(self.progress_drone)

        self.lbl_sync_badge = QLabel("⚪ Chưa có lộ trình")
        self.lbl_sync_badge.setStyleSheet(
            "background-color: #1e293b; color: #94a3b8; border: 1px solid #334155; "
            "border-radius: 3px; padding: 3px 6px; font-size: 10px; font-weight: bold;"
        )
        self.lbl_sync_badge.setWordWrap(True)
        l_drone.addWidget(self.lbl_sync_badge)

        self.lbl_drone_status = QLabel("Trạng thái: Sẵn sàng")
        self.lbl_drone_status.setStyleSheet("color: #94a3b8; font-size: 10px; font-style: italic;")
        self.lbl_drone_status.setWordWrap(True)
        l_drone.addWidget(self.lbl_drone_status)

        right_layout.addWidget(grp_drone)

        # --- NHÓM 3: ĐIỀU HƯỚNG BẢN ĐỒ ---
        grp_nav = QGroupBox("🎯 Điều Hướng")
        l_nav = QHBoxLayout(grp_nav)
        l_nav.setSpacing(4)
        self.btn_center_drone = QPushButton("🎯 Tâm Drone")
        self.btn_center_drone.clicked.connect(self.center_on_drone)
        self.btn_center_mission = QPushButton("📍 Toàn Cảnh")
        self.btn_center_mission.clicked.connect(self.center_on_mission)
        l_nav.addWidget(self.btn_center_drone)
        l_nav.addWidget(self.btn_center_mission)
        right_layout.addWidget(grp_nav)

        # --- NHÓM 4: MỐC HOME LOCATION ---
        grp_home = QGroupBox("🏠 Mốc Xuất Phát (HOME)")
        l_home = QVBoxLayout(grp_home)
        l_home.setSpacing(3)
        self.btn_set_home_drone = QPushButton("🏠 Đặt Home theo Drone")
        self.btn_set_home_drone.setStyleSheet("background-color: #4a2818; color: #fb923c;")
        self.btn_set_home_drone.clicked.connect(self.set_home_to_drone_pos)
        l_home.addWidget(self.btn_set_home_drone)

        row_h_lat = QHBoxLayout()
        row_h_lat.addWidget(QLabel("Lat:"))
        self.spn_home_lat = QDoubleSpinBox()
        self.spn_home_lat.setRange(-90.0, 90.0)
        self.spn_home_lat.setDecimals(7)
        self.spn_home_lat.setValue(self.home_location["lat"])
        self.spn_home_lat.valueChanged.connect(self.on_home_coords_edited)
        row_h_lat.addWidget(self.spn_home_lat)
        l_home.addLayout(row_h_lat)

        row_h_lon = QHBoxLayout()
        row_h_lon.addWidget(QLabel("Lon:"))
        self.spn_home_lon = QDoubleSpinBox()
        self.spn_home_lon.setRange(-180.0, 180.0)
        self.spn_home_lon.setDecimals(7)
        self.spn_home_lon.setValue(self.home_location["lon"])
        self.spn_home_lon.valueChanged.connect(self.on_home_coords_edited)
        row_h_lon.addWidget(self.spn_home_lon)
        l_home.addLayout(row_h_lon)

        row_h_alt = QHBoxLayout()
        row_h_alt.addWidget(QLabel("Alt (m):"))
        self.spn_home_alt = QDoubleSpinBox()
        self.spn_home_alt.setRange(-100.0, 5000.0)
        self.spn_home_alt.setDecimals(1)
        self.spn_home_alt.setValue(0.0)
        self.spn_home_alt.valueChanged.connect(self.on_home_coords_edited)
        row_h_alt.addWidget(self.spn_home_alt)
        l_home.addLayout(row_h_alt)
        right_layout.addWidget(grp_home)

        # --- NHÓM 5: THÔNG SỐ BAY MẶC ĐỊNH ---
        grp_defaults = QGroupBox("⚙️ Cài Đặt Mặc Định")
        l_defaults = QVBoxLayout(grp_defaults)
        l_defaults.setSpacing(3)

        row_rad = QHBoxLayout()
        row_rad.addWidget(QLabel("Bán kính WP (m):"))
        self.spn_wp_radius = QDoubleSpinBox()
        self.spn_wp_radius.setRange(0.5, 50.0)
        self.spn_wp_radius.setValue(2.0)
        self.spn_wp_radius.valueChanged.connect(self.on_wp_radius_changed)
        row_rad.addWidget(self.spn_wp_radius)
        l_defaults.addLayout(row_rad)

        row_delay = QHBoxLayout()
        row_delay.addWidget(QLabel("Thời gian chờ (s):"))
        self.spn_default_delay = QDoubleSpinBox()
        self.spn_default_delay.setRange(0.0, 300.0)
        self.spn_default_delay.setValue(0.0)
        row_delay.addWidget(self.spn_default_delay)
        l_defaults.addLayout(row_delay)
        right_layout.addWidget(grp_defaults)

        # --- NHÓM 6: THỐNG KÊ HÀNH TRÌNH ---
        grp_stats = QGroupBox("📊 Thống Kê Hành Trình")
        l_stats = QVBoxLayout(grp_stats)
        l_stats.setSpacing(2)
        self.lbl_stats_wps = QLabel("Số điểm WP: 0 điểm")
        self.lbl_stats_dist = QLabel("Tổng chiều dài: 0.0 m")
        self.lbl_stats_dist.setStyleSheet("color: #ffe600; font-weight: bold;")
        l_stats.addWidget(self.lbl_stats_wps)
        l_stats.addWidget(self.lbl_stats_dist)
        right_layout.addWidget(grp_stats)

        right_layout.addStretch()
        top_layout.addWidget(self.right_panel)

        splitter_vert.addWidget(top_container)

        # =====================================================================
        # 2. KHU VỰC DƯỚI: BẢNG LỆNH BAY (MISSION COMMAND TABLE)
        # =====================================================================
        bottom_container = QWidget()
        bottom_layout = QVBoxLayout(bottom_container)
        bottom_layout.setContentsMargins(2, 2, 2, 2)
        bottom_layout.setSpacing(4)

        # Thanh thao tác bảng nhanh
        table_toolbar = QHBoxLayout()
        table_toolbar.setContentsMargins(2, 0, 2, 0)

        self.btn_add_below = QPushButton("➕ Thêm Điểm Dưới")
        self.btn_add_below.setStyleSheet("""
            QPushButton {
                background-color: #2563eb;
                color: white;
                font-weight: bold;
                border-radius: 3px;
                padding: 4px 10px;
                font-size: 11px;
            }
            QPushButton:hover { background-color: #3b82f6; }
        """)
        self.btn_add_below.clicked.connect(self.add_waypoint_below_selected)
        table_toolbar.addWidget(self.btn_add_below)

        self.btn_clear_all = QPushButton("🧹 Xóa Toàn Bộ Nhiệm Vụ")
        self.btn_clear_all.setStyleSheet("""
            QPushButton {
                background-color: #374151;
                color: #f87171;
                border: 1px solid #4b5563;
                border-radius: 3px;
                padding: 4px 10px;
                font-size: 11px;
            }
            QPushButton:hover { background-color: #ef4444; color: white; }
        """)
        self.btn_clear_all.clicked.connect(self.clear_all_mission)
        table_toolbar.addWidget(self.btn_clear_all)

        self.lbl_table_info = QLabel("💡 Mẹo: Nhấp chuột trái lên bản đồ để thả điểm | Kéo chuột để di chuyển | Chuột phải để mở menu")
        self.lbl_table_info.setStyleSheet("color: #94a3b8; font-size: 11px; font-style: italic; margin-left: 10px;")
        table_toolbar.addWidget(self.lbl_table_info)

        table_toolbar.addStretch()
        bottom_layout.addLayout(table_toolbar)

        # Bảng danh sách lệnh bay (QTableWidget)
        self.table_mission = QTableWidget()
        self.table_mission.setColumnCount(10)
        self.table_mission.setHorizontalHeaderLabels([
            "#", "Lệnh (Command)", "Chờ (s)", "Vĩ độ (Lat)", "Kinh độ (Long)",
            "Alt (m)", "Xóa", "Di chuyển", "Dist (m)", "Azimuth"
        ])
        self.table_mission.horizontalHeader().setSectionResizeMode(QHeaderView.Interactive)
        self.table_mission.horizontalHeader().setStretchLastSection(True)
        self.table_mission.verticalHeader().setVisible(False)
        self.table_mission.setStyleSheet("""
            QTableWidget {
                background-color: #12151c;
                color: #e2e8f0;
                gridline-color: #2b313d;
                border: 1px solid #2b313d;
                font-size: 11px;
            }
            QHeaderView::section {
                background-color: #1e222b;
                color: #00f0ff;
                font-weight: bold;
                border: 1px solid #2b313d;
                padding: 4px;
                font-size: 11px;
            }
            QTableWidget::item:selected {
                background-color: #1e3a5f;
            }
        """)
        self.table_mission.setColumnWidth(0, 35)   # #
        self.table_mission.setColumnWidth(1, 120)  # Lệnh
        self.table_mission.setColumnWidth(2, 65)   # Chờ
        self.table_mission.setColumnWidth(3, 110)  # Lat
        self.table_mission.setColumnWidth(4, 110)  # Lon
        self.table_mission.setColumnWidth(5, 75)   # Alt
        self.table_mission.setColumnWidth(6, 45)   # Xóa
        self.table_mission.setColumnWidth(7, 70)   # Di chuyển
        self.table_mission.setColumnWidth(8, 75)   # Dist
        self.table_mission.setColumnWidth(9, 65)   # Azimuth

        bottom_layout.addWidget(self.table_mission)
        splitter_vert.addWidget(bottom_container)

        # Tỷ lệ: Nửa trên Bản đồ chiếm 65%, Bảng lệnh chiếm 35%
        splitter_vert.setStretchFactor(0, 65)
        splitter_vert.setStretchFactor(1, 35)

        main_layout.addWidget(splitter_vert)

    # ─────────────────────────────────────────────────────────────────
    # ẢN / HIỆN THANH CÔNG CỤ BÊN PHẢI (TOGGLE PANEL)
    # ─────────────────────────────────────────────────────────────────
    def toggle_right_panel(self):
        """Bấm nút mũi tên để ẩn/hiện cột bên phải của bản đồ."""
        is_visible = self.right_panel.isVisible()
        if is_visible:
            self.right_panel.hide()
            self.btn_toggle_panel.setText("◀")
            self.btn_toggle_panel.setToolTip("Mở rộng thanh công cụ (Expand)")
        else:
            self.right_panel.show()
            self.btn_toggle_panel.setText("▶")
            self.btn_toggle_panel.setToolTip("Thu gọn thanh công cụ (Collapse)")

    # ─────────────────────────────────────────────────────────────────
    # CALLBACK XỬ LÝ SỰ KIỆN TỪ BẢN ĐỒ LEAFLET
    # ─────────────────────────────────────────────────────────────────
    def on_map_load_finished(self, ok):
        """Kích hoạt khi bản đồ tải xong."""
        self.map_loaded = True
        self.web_view.page().runJavaScript(
            f"initPlanMap({self.home_location['lat']}, {self.home_location['lon']});"
        )
        self.render_mission_to_map()

    def handle_js_message(self, message: str):
        """Bóc tách và xử lý các thông điệp PYQT_ gửi từ JavaScript."""
        try:
            if message.startswith("PYQT_MAP_CLICKED:"):
                payload = message.replace("PYQT_MAP_CLICKED:", "")
                parts = payload.split(",")
                lat, lon = float(parts[0]), float(parts[1])
                self.add_waypoint(lat, lon, command="WAYPOINT")

            elif message.startswith("PYQT_WP_MOVED:"):
                payload = message.replace("PYQT_WP_MOVED:", "")
                parts = payload.split(",")
                seq, lat, lon = int(parts[0]), float(parts[1]), float(parts[2])
                self.update_waypoint_coord(seq, lat, lon)

            elif message.startswith("PYQT_HOME_MOVED:"):
                payload = message.replace("PYQT_HOME_MOVED:", "")
                parts = payload.split(",")
                lat, lon = float(parts[0]), float(parts[1])
                self.set_home_location(lat, lon)

            elif message.startswith("PYQT_CONTEXT_ACTION:"):
                payload = message.replace("PYQT_CONTEXT_ACTION:", "")
                parts = payload.split(",")
                action = parts[0]
                lat, lon = float(parts[1]), float(parts[2])
                self.handle_context_action(action, lat, lon)

            elif message.startswith("PYQT_WP_DELETE:"):
                seq = int(message.replace("PYQT_WP_DELETE:", ""))
                self.delete_waypoint_by_seq(seq)

        except Exception as e:
            print(f"[ERROR] handle_js_message loi: {e}")

    def handle_context_action(self, action: str, lat: float, lon: float):
        """Xử lý hành động chọn từ menu chuột phải."""
        if action == "SET_HOME":
            self.set_home_location(lat, lon)
        elif action in ("TAKEOFF", "WAYPOINT", "LAND", "RTL"):
            self.add_waypoint(lat, lon, command=action)
        elif action == "CLEAR_MISSION":
            self.clear_all_mission()

    # ─────────────────────────────────────────────────────────────────
    # QUẢN LÝ DỮ LIỆU NHIỆM VỤ (MISSION LOGIC)
    # ─────────────────────────────────────────────────────────────────
    def set_home_location(self, lat: float, lon: float, alt: float = 0.0, mark_modified: bool = True):
        """Đặt toạ độ mốc Home."""
        self.home_location["lat"] = lat
        self.home_location["lon"] = lon
        self.home_location["alt"] = alt

        # Cập nhật hiển thị lên các ô SpinBox mà không kích hoạt loop sự kiện
        self.spn_home_lat.blockSignals(True)
        self.spn_home_lon.blockSignals(True)
        self.spn_home_alt.blockSignals(True)
        self.spn_home_lat.setValue(lat)
        self.spn_home_lon.setValue(lon)
        self.spn_home_alt.setValue(alt)
        self.spn_home_lat.blockSignals(False)
        self.spn_home_lon.blockSignals(False)
        self.spn_home_alt.blockSignals(False)

        self.rebuild_table()
        self.render_mission_to_map()
        if mark_modified:
            self._mark_local_modified()

    def set_home_to_drone_pos(self):
        """Lấy toạ độ GPS hiện tại của Drone làm mốc Home."""
        if self.drone_lat != 0.0 and self.drone_lon != 0.0:
            self.set_home_location(self.drone_lat, self.drone_lon, self.drone_alt)
            QMessageBox.information(
                self, "Mốc HOME",
                f"Đã đặt Home theo vị trí Drone thành công!\nLat: {self.drone_lat:.7f}\nLon: {self.drone_lon:.7f}"
            )
        else:
            QMessageBox.warning(
                self, "Chưa có GPS",
                "Drone hiện tại chưa có toạ độ GPS 3D-Fix hợp lệ!"
            )

    def on_home_coords_edited(self):
        """Khi người dùng chỉnh sửa toạ độ Home bằng tay trên ô SpinBox."""
        self.home_location["lat"] = self.spn_home_lat.value()
        self.home_location["lon"] = self.spn_home_lon.value()
        self.home_location["alt"] = self.spn_home_alt.value()
        self.rebuild_table()
        self.render_mission_to_map()
        self._mark_local_modified()

    def on_wp_radius_changed(self):
        """Khi người dùng thay đổi bán kính WP chung -> đồng bộ vào toàn bộ điểm đã vẽ."""
        new_radius = float(self.spn_wp_radius.value())
        for item in self.mission_items:
            item["radius"] = new_radius
        self.render_mission_to_map()
        self._mark_local_modified()

    def add_waypoint(self, lat: float, lon: float, command: str = "WAYPOINT", delay: float = None, alt: float = None):
        """Thêm một điểm bay mới vào danh sách.
        Tự động kế thừa độ cao từ điểm liền trước (hoặc lệnh TAKEOFF).
        """
        seq = len(self.mission_items) + 1
        if alt is not None:
            alt_val = float(alt)
        elif self.mission_items:
            alt_val = float(self.mission_items[-1].get("alt", self.default_alt))
        else:
            alt_val = self.default_alt

        delay_val = delay if delay is not None else self.spn_default_delay.value()

        item = {
            "seq": seq,
            "command": command,
            "delay": delay_val,
            "lat": lat,
            "lon": lon,
            "alt": alt_val,
            "frame": "Relative",
            "radius": self.spn_wp_radius.value()
        }
        self.mission_items.append(item)
        self.rebuild_table()
        self.render_mission_to_map()
        self._mark_local_modified()

    def add_waypoint_below_selected(self):
        """Thêm một dòng điểm mới bên dưới dòng đang được chọn trong bảng."""
        curr_row = self.table_mission.currentRow()
        base_lat = self.home_location["lat"]
        base_lon = self.home_location["lon"]
        base_alt = None

        if self.mission_items:
            if 0 <= curr_row < len(self.mission_items):
                base_lat = self.mission_items[curr_row]["lat"] + 0.0001
                base_lon = self.mission_items[curr_row]["lon"] + 0.0001
                base_alt = self.mission_items[curr_row].get("alt", self.default_alt)
            else:
                base_lat = self.mission_items[-1]["lat"] + 0.0001
                base_lon = self.mission_items[-1]["lon"] + 0.0001
                base_alt = self.mission_items[-1].get("alt", self.default_alt)

        self.add_waypoint(base_lat, base_lon, command="WAYPOINT", alt=base_alt)

    def update_waypoint_coord(self, seq: int, lat: float, lon: float):
        """Cập nhật toạ độ khi người dùng kéo thả marker trên bản đồ."""
        idx = seq - 1
        if 0 <= idx < len(self.mission_items):
            self.mission_items[idx]["lat"] = lat
            self.mission_items[idx]["lon"] = lon
            self.rebuild_table()
            self.render_mission_to_map()
            self._mark_local_modified()

    def delete_waypoint_by_seq(self, seq: int):
        """Xoá một điểm theo số thứ tự seq."""
        idx = seq - 1
        if 0 <= idx < len(self.mission_items):
            self.mission_items.pop(idx)
            self.resequence_waypoints()
            self.rebuild_table()
            self.render_mission_to_map()
            self._mark_local_modified()

    def move_waypoint(self, index: int, direction: int):
        """Di chuyển thứ tự điểm lên (direction = -1) hoặc xuống (direction = 1)."""
        new_index = index + direction
        if 0 <= new_index < len(self.mission_items):
            self.mission_items[index], self.mission_items[new_index] = (
                self.mission_items[new_index], self.mission_items[index]
            )
            self.resequence_waypoints()
            self.rebuild_table()
            self.render_mission_to_map()
            self._mark_local_modified()

    def resequence_waypoints(self):
        """Đánh lại số thứ tự seq từ 1 -> N sau khi xóa hoặc đảo vị trí."""
        for i, item in enumerate(self.mission_items):
            item["seq"] = i + 1

    def clear_all_mission(self):
        """Xóa sạch danh sách nhiệm vụ."""
        if self.mission_items:
            confirm = QMessageBox.question(
                self, "Xác nhận", "Bạn có chắc chắn muốn xóa toàn bộ các điểm nhiệm vụ không?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No
            )
            if confirm == QMessageBox.Yes:
                self.mission_items = []
                self.rebuild_table()
                self.render_mission_to_map()
                self._mark_local_modified()

    # ─────────────────────────────────────────────────────────────────
    # ĐỒNG BỘ BẢNG DỮ LIỆU VÀ BẢN ĐỒ
    # ─────────────────────────────────────────────────────────────────
    def rebuild_table(self):
        """Tái cấu trúc và điền dữ liệu vào Bảng Mission Table."""
        self.table_mission.setRowCount(0)

        total_distance = 0.0
        prev_lat = self.home_location["lat"]
        prev_lon = self.home_location["lon"]

        for row_idx, item in enumerate(self.mission_items):
            self.table_mission.insertRow(row_idx)

            # Cột 0: STT (#)
            item_seq = QTableWidgetItem(f"> {item['seq']}" if row_idx == 0 else f"{item['seq']}")
            item_seq.setTextAlignment(Qt.AlignCenter)
            item_seq.setFont(QFont("Arial", 9, QFont.Bold))
            item_seq.setForeground(QColor("#ffe600" if row_idx == 0 else "#00f0ff"))
            self.table_mission.setItem(row_idx, 0, item_seq)

            # Cột 1: Lệnh (Command)
            cmb_cmd = QComboBox()
            cmb_cmd.addItems(["WAYPOINT", "TAKEOFF", "LAND", "RTL", "LOITER"])
            cmb_cmd.setCurrentText(item["command"])
            cmb_cmd.currentTextChanged.connect(
                lambda val, idx=row_idx: self.on_table_cmd_changed(idx, val)
            )
            self.table_mission.setCellWidget(row_idx, 1, cmb_cmd)

            # Cột 2: Thời gian chờ Delay (s)
            spn_delay = QDoubleSpinBox()
            spn_delay.setRange(0.0, 300.0)
            spn_delay.setValue(item["delay"])
            spn_delay.valueChanged.connect(
                lambda val, idx=row_idx: self.on_table_delay_changed(idx, val)
            )
            self.table_mission.setCellWidget(row_idx, 2, spn_delay)

            # Cột 3: Vĩ độ (Lat)
            spn_lat = QDoubleSpinBox()
            spn_lat.setRange(-90.0, 90.0)
            spn_lat.setDecimals(7)
            spn_lat.setValue(item["lat"])
            spn_lat.valueChanged.connect(
                lambda val, idx=row_idx: self.on_table_lat_changed(idx, val)
            )
            self.table_mission.setCellWidget(row_idx, 3, spn_lat)

            # Cột 4: Kinh độ (Long)
            spn_lon = QDoubleSpinBox()
            spn_lon.setRange(-180.0, 180.0)
            spn_lon.setDecimals(7)
            spn_lon.setValue(item["lon"])
            spn_lon.valueChanged.connect(
                lambda val, idx=row_idx: self.on_table_lon_changed(idx, val)
            )
            self.table_mission.setCellWidget(row_idx, 4, spn_lon)

            # Cột 5: Độ cao Alt (m)
            spn_alt = QDoubleSpinBox()
            spn_alt.setRange(-50.0, 500.0)
            spn_alt.setValue(item["alt"])
            spn_alt.valueChanged.connect(
                lambda val, idx=row_idx: self.on_table_alt_changed(idx, val)
            )
            self.table_mission.setCellWidget(row_idx, 5, spn_alt)

            # Cột 6: Nút Xóa (X)
            btn_del = QPushButton("✖")
            btn_del.setStyleSheet("color: #f87171; font-weight: bold;")
            btn_del.clicked.connect(lambda _, seq=item["seq"]: self.delete_waypoint_by_seq(seq))
            self.table_mission.setCellWidget(row_idx, 6, btn_del)

            # Cột 7: Nút Di chuyển Lên/Xuống [▲][▼]
            cell_moves = QWidget()
            l_moves = QHBoxLayout(cell_moves)
            l_moves.setContentsMargins(1, 1, 1, 1)
            l_moves.setSpacing(2)

            btn_up = QPushButton("▲")
            btn_up.setEnabled(row_idx > 0)
            btn_up.setFixedWidth(28)
            btn_up.clicked.connect(lambda _, idx=row_idx: self.move_waypoint(idx, -1))

            btn_down = QPushButton("▼")
            btn_down.setEnabled(row_idx < len(self.mission_items) - 1)
            btn_down.setFixedWidth(28)
            btn_down.clicked.connect(lambda _, idx=row_idx: self.move_waypoint(idx, 1))

            l_moves.addWidget(btn_up)
            l_moves.addWidget(btn_down)
            self.table_mission.setCellWidget(row_idx, 7, cell_moves)

            # Tính toán khoảng cách và góc phương vị
            dist = haversine_distance(prev_lat, prev_lon, item["lat"], item["lon"])
            azimuth = calculate_bearing(prev_lat, prev_lon, item["lat"], item["lon"])
            total_distance += dist

            # Cột 8: Dist (m)
            item_dist = QTableWidgetItem(f"{dist:.1f}")
            item_dist.setTextAlignment(Qt.AlignCenter)
            item_dist.setForeground(QColor("#94a3b8"))
            self.table_mission.setItem(row_idx, 8, item_dist)

            # Cột 9: Azimuth (độ)
            item_az = QTableWidgetItem(f"{azimuth:.0f}°")
            item_az.setTextAlignment(Qt.AlignCenter)
            item_az.setForeground(QColor("#94a3b8"))
            self.table_mission.setItem(row_idx, 9, item_az)

            prev_lat = item["lat"]
            prev_lon = item["lon"]

        # Cập nhật thông số thống kê
        self.lbl_stats_wps.setText(f"Số điểm WP: {len(self.mission_items)} điểm")
        self.lbl_stats_dist.setText(f"Tổng chiều dài: {total_distance:.1f} m")

    def on_table_cmd_changed(self, idx: int, val: str):
        if 0 <= idx < len(self.mission_items):
            self.mission_items[idx]["command"] = val
            self.render_mission_to_map()
            self._mark_local_modified()

    def on_table_delay_changed(self, idx: int, val: float):
        if 0 <= idx < len(self.mission_items):
            self.mission_items[idx]["delay"] = val
            self._mark_local_modified()

    def _update_distance_columns(self):
        """Tính lại cột Khoảng cách (cột 8), Góc phương vị (cột 9) và Tổng chiều dài mà không làm mất focus ô nhập."""
        total_distance = 0.0
        prev_lat = self.home_location["lat"]
        prev_lon = self.home_location["lon"]

        for row_idx, item in enumerate(self.mission_items):
            dist = haversine_distance(prev_lat, prev_lon, item["lat"], item["lon"])
            azimuth = calculate_bearing(prev_lat, prev_lon, item["lat"], item["lon"])
            total_distance += dist

            item_dist = self.table_mission.item(row_idx, 8)
            if item_dist is None:
                item_dist = QTableWidgetItem()
                item_dist.setTextAlignment(Qt.AlignCenter)
                item_dist.setForeground(QColor("#94a3b8"))
                self.table_mission.setItem(row_idx, 8, item_dist)
            item_dist.setText(f"{dist:.1f}")

            item_az = self.table_mission.item(row_idx, 9)
            if item_az is None:
                item_az = QTableWidgetItem()
                item_az.setTextAlignment(Qt.AlignCenter)
                item_az.setForeground(QColor("#94a3b8"))
                self.table_mission.setItem(row_idx, 9, item_az)
            item_az.setText(f"{azimuth:.0f}°")

            prev_lat = item["lat"]
            prev_lon = item["lon"]

        self.lbl_stats_dist.setText(f"Tổng chiều dài: {total_distance:.1f} m")

    def on_table_lat_changed(self, idx: int, val: float):
        if 0 <= idx < len(self.mission_items):
            self.mission_items[idx]["lat"] = val
            self._update_distance_columns()
            self.render_mission_to_map()
            self._mark_local_modified()

    def on_table_lon_changed(self, idx: int, val: float):
        if 0 <= idx < len(self.mission_items):
            self.mission_items[idx]["lon"] = val
            self._update_distance_columns()
            self.render_mission_to_map()
            self._mark_local_modified()

    def on_table_alt_changed(self, idx: int, val: float):
        if 0 <= idx < len(self.mission_items):
            self.mission_items[idx]["alt"] = val
            self.render_mission_to_map()
            self._mark_local_modified()

    def render_mission_to_map(self):
        """Đóng gói dữ liệu kịch bản sang JSON và nạp xuống Leaflet vẽ bản đồ."""
        payload = {
            "home": self.home_location,
            "default_radius": self.spn_wp_radius.value(),
            "items": self.mission_items
        }
        # Phát tín hiệu đồng bộ sang Tab 1 (Flight Display)
        self.mission_changed.emit(payload)

        if not self.map_loaded:
            return

        json_str = json.dumps(payload)
        self.web_view.page().runJavaScript(f"renderMission('{json_str}');")

    # ─────────────────────────────────────────────────────────────────
    # ĐIỀU HƯỚNG BẢN ĐỒ VÀ CẬP NHẬT TELEMETRY
    # ─────────────────────────────────────────────────────────────────
    def on_tab_activated(self):
        """Kích hoạt khi người dùng chuyển sang Tab 2: Lập kế hoạch bay."""
        if self.map_loaded:
            self.web_view.page().runJavaScript("resizeMap();")
            if self.has_gps_fix and (self.drone_lat != 0.0 or self.drone_lon != 0.0):
                self.center_on_drone()

    def showEvent(self, event):
        super().showEvent(event)
        self.on_tab_activated()

    def center_on_drone(self):
        """Căn giữa bản đồ vào vị trí Drone."""
        if self.map_loaded:
            self.web_view.page().runJavaScript("centerOnDrone();")

    def center_on_mission(self):
        """Bao quát toàn bộ nhiệm vụ (Home + Waypoints)."""
        if self.map_loaded:
            self.web_view.page().runJavaScript("centerOnMission();")

    def center_on_waypoints_only(self):
        """Chỉ phóng to vào cụm Waypoint (KHÔNG làm thay đổi mốc Home khi xem offline)."""
        if self.map_loaded:
            self.web_view.page().runJavaScript("centerOnWaypointsOnly();")

    def set_armed_status(self, is_armed: bool):
        """Cập nhật trạng thái Armed từ Drone. Khi chuyển DISARMED -> ARMED, tự chốt mốc H về đúng vị trí thực tế của Drone (khớp Firmware)."""
        was_armed = self.is_drone_armed
        self.is_drone_armed = bool(is_armed)

        if self.is_drone_armed and not was_armed:
            if self.has_gps_fix and (self.drone_lat != 0.0 or self.drone_lon != 0.0):
                self.set_home_location(self.drone_lat, self.drone_lon, self.drone_alt, mark_modified=False)
                self.has_auto_set_home = True
                self._pending_arm_home_latch = False
            else:
                self._pending_arm_home_latch = True
        elif not self.is_drone_armed:
            self._pending_arm_home_latch = False

    def update_gps(self, lat, lon, sats, hdop, speed, alt, fix, yaw):
        """Nhận dữ liệu GPS thời gian thực từ Serial và cập nhật vị trí Drone."""
        self.drone_lat = lat
        self.drone_lon = lon
        self.drone_alt = alt
        self.drone_yaw = yaw
        self.has_gps_fix = (fix >= 3)

        # 1. Nếu vừa ARM khi chưa kịp có 3D-Fix -> chốt Home ngay tại gói 3D-Fix đầu tiên sau khi ARM
        if self._pending_arm_home_latch and self.has_gps_fix and (lat != 0.0 or lon != 0.0):
            self.set_home_location(lat, lon, alt, mark_modified=False)
            self.has_auto_set_home = True
            self._pending_arm_home_latch = False
        # 2. Khi chưa ARM: chỉ tự động đặt Home 1 lần duy nhất lúc mới có GPS Fix đầu tiên
        elif self.has_gps_fix and not self.has_auto_set_home and (lat != 0.0 or lon != 0.0):
            self.set_home_location(lat, lon, alt, mark_modified=False)
            self.has_auto_set_home = True

        if self.map_loaded and (lat != 0.0 or lon != 0.0):
            self.web_view.page().runJavaScript(
                f"updateDronePosition({lat}, {lon}, {yaw});"
            )

    # ─────────────────────────────────────────────────────────────────
    # QUẢN LÝ FILE NHIỆM VỤ (.json)
    # ─────────────────────────────────────────────────────────────────
    def save_mission_file(self):
        """Lưu toàn bộ nhiệm vụ ra file JSON."""
        if not self.mission_items:
            QMessageBox.warning(self, "Thông báo", "Chưa có điểm nhiệm vụ nào để lưu!")
            return

        file_path, _ = QFileDialog.getSaveFileName(
            self, "Lưu Kịch Bản Bay", "", "Mission Plan Files (*.json);;All Files (*)"
        )
        if file_path:
            try:
                data = {
                    "version": "2.0",
                    "home": self.home_location,
                    "default_alt": float(self.mission_items[0].get("alt", self.default_alt)) if self.mission_items else self.default_alt,
                    "wp_radius": self.spn_wp_radius.value(),
                    "items": self.mission_items
                }
                with open(file_path, 'w', encoding='utf-8') as f:
                    json.dump(data, f, indent=2, ensure_ascii=False)
                QMessageBox.information(self, "Thành công", f"Đã lưu kịch bản vào file:\n{file_path}")
            except Exception as e:
                QMessageBox.critical(self, "Lỗi", f"Không thể lưu file:\n{e}")

    def load_mission_file(self):
        """Mở file kịch bản JSON và nạp lên giao diện."""
        file_path, _ = QFileDialog.getOpenFileName(
            self, "Mở Kịch Bản Bay", "", "Mission Plan Files (*.json);;All Files (*)"
        )
        if file_path:
            try:
                with open(file_path, 'r', encoding='utf-8') as f:
                    data = json.load(f)

                self._suspend_autosave = True
                try:
                    if "home" in data and isinstance(data["home"], dict):
                        self.home_location = {
                            "lat": float(data["home"].get("lat", self.home_location["lat"])),
                            "lon": float(data["home"].get("lon", self.home_location["lon"])),
                            "alt": float(data["home"].get("alt", 0.0)),
                        }
                        self.spn_home_lat.blockSignals(True)
                        self.spn_home_lon.blockSignals(True)
                        self.spn_home_alt.blockSignals(True)
                        self.spn_home_lat.setValue(self.home_location["lat"])
                        self.spn_home_lon.setValue(self.home_location["lon"])
                        self.spn_home_alt.setValue(self.home_location["alt"])
                        self.spn_home_lat.blockSignals(False)
                        self.spn_home_lon.blockSignals(False)
                        self.spn_home_alt.blockSignals(False)

                    if "default_alt" in data:
                        self.default_alt = float(data["default_alt"])
                    if "wp_radius" in data:
                        self.spn_wp_radius.blockSignals(True)
                        self.spn_wp_radius.setValue(float(data["wp_radius"]))
                        self.spn_wp_radius.blockSignals(False)

                    self.mission_items = data.get("items", [])
                    self.resequence_waypoints()
                    self.rebuild_table()
                    self.render_mission_to_map()
                    self.center_on_mission()
                finally:
                    self._suspend_autosave = False

                self._mark_local_modified()

                QMessageBox.information(
                    self, "Thành công",
                    f"Đã mở kịch bản thành công ({len(self.mission_items)} điểm)!\n"
                    f"Lưu ý: Kịch bản đang là bản nháp trên máy, hãy bấm 'Ghi xuống Drone (Write)' để đồng bộ."
                )
            except Exception as e:
                QMessageBox.critical(self, "Lỗi", f"Không thể mở file:\n{e}")

    # ─────────────────────────────────────────────────────────────────
    # GIAO TIẾP VỚI DRONE (100% KHÔNG DÂY QUA ESP-NOW)
    # ─────────────────────────────────────────────────────────────────
    CMD_TO_ACTION = {
        "TAKEOFF": 0,
        "WAYPOINT": 1,
        "LOITER": 2,
        "HOLD": 2,
        "RTL": 3,
        "LAND": 4
    }
    ACTION_TO_CMD = {
        0: "TAKEOFF",
        1: "WAYPOINT",
        2: "LOITER",
        3: "RTL",
        4: "LAND"
    }

    def on_write_to_drone(self):
        """Bắt đầu quá trình nạp kịch bản bay xuống Drone qua ESP-NOW (Ping-Pong + Single-Blob NVS)."""
        if self._is_uploading or self._is_reading:
            return

        # Trường hợp bảng trống (0 điểm): hỏi phi công có muốn XÓA SẠCH Flash NVS trên Drone không
        if not self.mission_items:
            confirm = QMessageBox.question(
                self, "Xóa Lộ Trình Trên Drone",
                "Bảng nhiệm vụ hiện đang TRỐNG (0 điểm).\n"
                "Bạn có muốn gửi lệnh XÓA SẠCH lộ trình đang lưu trong Flash NVS của Drone không?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No
            )
            if confirm != QMessageBox.Yes:
                return

            self._upload_queue = []
            self._is_uploading = True
            self._upload_idx = -1  # -1 = đang chờ xác nhận WP_CLEAR + ghi Flash NVS (0 điểm)
            self._upload_retries = 0

            self.btn_write_fc.setEnabled(False)
            self.btn_read_fc.setEnabled(False)
            self.progress_drone.setVisible(True)
            self.progress_drone.setValue(30)
            self.lbl_drone_status.setText("Đang xóa lộ trình trong Flash NVS Drone...")

            self.mission_clear_requested.emit()
            self._upload_timer.start(1800)
            return

        if len(self.mission_items) > 50:
            QMessageBox.warning(self, "Vượt Giới Hạn", "Bộ nhớ Drone chỉ lưu tối đa 50 điểm Waypoint! Vui lòng giảm số điểm.")
            return

        # Xác nhận với phi công
        confirm = QMessageBox.question(
            self, "Xác nhận nạp lộ trình",
            f"Bạn có chắc muốn nạp {len(self.mission_items)} điểm nhiệm vụ xuống Drone qua ESP-NOW?\n"
            f"(Kịch bản sẽ được nạp nguyên tử vào ngăn dự phòng và lưu bền vững vào Flash NVS).",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.Yes
        )
        if confirm != QMessageBox.Yes:
            return

        # Chuẩn bị hàng đợi các điểm cần gửi theo toạ độ WGS-84 tuyệt đối (* 1e7) chuẩn ArduPilot MAVLink
        self._upload_queue = []
        total_wps = len(self.mission_items)

        for idx, item in enumerate(self.mission_items):
            cmd_str = item.get("command", "WAYPOINT")
            action = self.CMD_TO_ACTION.get(cmd_str, 1)

            # Đóng gói toạ độ tuyệt đối WGS-84 (* 1e7)
            lat_e7 = int(round(float(item["lat"]) * 1e7))
            lon_e7 = int(round(float(item["lon"]) * 1e7))
            alt_m = float(item.get("alt", self.default_alt))
            stay_time_s = float(item.get("delay", 0.0))
            radius_m = float(item.get("radius", self.spn_wp_radius.value()))

            self._upload_queue.append((
                idx, total_wps, action, lat_e7, lon_e7, alt_m, stay_time_s, radius_m
            ))

        # Khởi động trạng thái Upload trực tiếp từ WP 0 (KHÔNG gửi WP_CLEAR trước!
        # Ngăn Ping-Pong trên Drone bảo toàn lộ trình cũ nếu rớt sóng giữa chừng)
        self._is_uploading = True
        self._upload_idx = 0
        self._upload_retries = 0

        self.btn_write_fc.setEnabled(False)
        self.btn_read_fc.setEnabled(False)
        self.progress_drone.setVisible(True)
        self.progress_drone.setValue(0)
        self.send_next_wp()

    def send_next_wp(self):
        """Gửi điểm Waypoint tiếp theo trong hàng đợi."""
        if not self._is_uploading:
            return

        if 0 <= self._upload_idx < len(self._upload_queue):
            wp_data = self._upload_queue[self._upload_idx]
            is_final = (self._upload_idx == len(self._upload_queue) - 1)
            if is_final:
                self.lbl_drone_status.setText(
                    f"Đang nạp WP {self._upload_idx + 1}/{len(self._upload_queue)} & lưu Flash NVS..."
                )
            else:
                self.lbl_drone_status.setText(f"Đang nạp WP {self._upload_idx + 1}/{len(self._upload_queue)}...")
            self.mission_wp_send_requested.emit(*wp_data)
            # Điểm cuối cần thêm thời gian chờ Drone ghi Single-Blob Flash NVS xong mới bắn ACK
            self._upload_timer.start(1800 if is_final else 1200)

    def _on_upload_timeout(self):
        """Xử lý khi quá thời gian chờ ACK từ Drone."""
        if not self._is_uploading:
            return

        self._upload_retries += 1
        if self._upload_retries > 3:
            self.abort_upload("Hết thời gian chờ phản hồi ACK từ Drone (Timeout sau 3 lần thử). Hãy kiểm tra nguồn Drone hoặc kết nối ESP-NOW!")
            return

        self.lbl_drone_status.setText(f"Thử lại lần {self._upload_retries}/3...")
        if self._upload_idx == -1:
            self.mission_clear_requested.emit()
            self._upload_timer.start(1800)
        else:
            wp_data = self._upload_queue[self._upload_idx]
            is_final = (self._upload_idx == len(self._upload_queue) - 1)
            self.mission_wp_send_requested.emit(*wp_data)
            self._upload_timer.start(1800 if is_final else 1200)

    def abort_upload(self, error_msg: str):
        """Hủy bỏ quá trình nạp kịch bản khi gặp lỗi."""
        self._is_uploading = False
        self._upload_timer.stop()
        self.btn_write_fc.setEnabled(True)
        self.btn_read_fc.setEnabled(True)
        self.progress_drone.setVisible(False)
        self.lbl_drone_status.setText("Nạp bị hủy.")
        QMessageBox.warning(self, "Lỗi Nạp Lộ Trình", error_msg)

    def on_mission_ack(self, received_idx: int, total_stored: int, status: int):
        """Nhận phản hồi MISSION_ACK từ Drone (qua ESP-NOW -> GCS Bridge -> Serial)."""
        if not self._is_uploading:
            return

        # Kiểm tra mã trạng thái từ Drone FC
        if status == 1:
            self.abort_upload("⚠️ Drone đang ở trạng thái KÍCH HOẠT ĐỘNG CƠ (ARMED) hoặc đang ghi Flash!\nVì lý do an toàn bay tuyệt đối, FC từ chối thao tác nạp/xóa lúc này.")
            return
        elif status == 2:
            self.abort_upload("⚠️ Bộ nhớ Drone đã đầy (>50 điểm) hoặc sai giới hạn số điểm!")
            return
        elif status == 3:
            self.abort_upload("⚠️ Dữ liệu Waypoint không hợp lệ (sai độ cao, bán kính, toạ độ hoặc thứ tự gói tin)!")
            return
        elif status == 4:
            self.abort_upload("⚠️ Lỗi ghi Flash NVS trên Drone! Lộ trình chỉ nằm trên RAM và chưa được lưu bền vững.")
            return
        elif status != 0:
            self.abort_upload(f"⚠️ Drone phản hồi lỗi nạp điểm (Mã lỗi: {status}).")
            return

        # Nếu đang thực thi lệnh xóa sạch (0 điểm)
        if self._upload_idx == -1:
            self._upload_timer.stop()
            if len(self._upload_queue) == 0:
                self._is_uploading = False
                self.btn_write_fc.setEnabled(True)
                self.btn_read_fc.setEnabled(True)
                self.progress_drone.setValue(100)
                self.lbl_drone_status.setText("✅ Đã xóa sạch lộ trình trên Flash Drone!")
                self._set_sync_state(True)
                self.flush_autosave_now()
                QMessageBox.information(
                    self, "Xóa Thành Công",
                    "✅ Đã xóa sạch toàn bộ lộ trình trong bộ nhớ RAM và Flash NVS của Drone (0 điểm)."
                )
            else:
                self._upload_retries = 0
                self._upload_idx = 0
                self.send_next_wp()
            return

        # Bỏ qua gói ACK trùng/cũ không khớp điểm đang đợi
        if received_idx != self._upload_idx:
            return

        self._upload_timer.stop()
        self._upload_retries = 0
        self._upload_idx += 1
        progress = int((self._upload_idx / len(self._upload_queue)) * 100)
        self.progress_drone.setValue(progress)
        self.lbl_drone_status.setText(f"Đã ghi: {self._upload_idx}/{len(self._upload_queue)} điểm")

        if self._upload_idx < len(self._upload_queue):
            self.send_next_wp()
        else:
            # Hoàn tất nạp toàn bộ kịch bản và đã lưu bền vững vào Flash NVS!
            self._is_uploading = False
            self.btn_write_fc.setEnabled(True)
            self.btn_read_fc.setEnabled(True)
            self.progress_drone.setValue(100)
            self.lbl_drone_status.setText(f"✅ Đã lưu {len(self._upload_queue)} điểm vào Flash Drone!")
            self._set_sync_state(True)
            self.flush_autosave_now()
            QMessageBox.information(
                self, "Nạp Thành Công",
                f"✅ Đã nạp và lưu bền vững {len(self._upload_queue)} điểm nhiệm vụ vào Flash NVS của Drone!\n"
                f"Tổng số điểm đang kích hoạt trên FC: {total_stored} điểm."
            )

    def on_read_from_drone(self):
        """Bắt đầu kéo từng điểm Waypoint từ Drone chuẩn MAVLink/INAV (WP_READ,idx)."""
        if self._is_uploading or self._is_reading:
            return

        self._is_reading = True
        self._read_list = []
        self._read_idx = 0
        self._read_expected_total = 0
        self._read_retries = 0

        self.btn_write_fc.setEnabled(False)
        self.btn_read_fc.setEnabled(False)
        self.progress_drone.setVisible(True)
        self.progress_drone.setValue(0)
        self.lbl_drone_status.setText("Đang yêu cầu WP #1 từ Drone...")

        self._request_current_read_wp()

    def _request_current_read_wp(self):
        """Phát lệnh kéo đúng 1 điểm WP theo chỉ số _read_idx (phi trạng thái)."""
        if not self._is_reading:
            return
        self.mission_read_requested.emit(self._read_idx)
        self._read_timer.start(800)

    def _on_read_timeout(self):
        """Hết 800ms chưa nhận được đúng WP _read_idx -> hỏi lại đúng điểm đó (tối đa 3 lần)."""
        if not self._is_reading:
            return

        self._read_retries += 1
        if self._read_retries <= 3:
            self.lbl_drone_status.setText(
                f"Mất gói WP #{self._read_idx + 1}, đang hỏi lại ({self._read_retries}/3)..."
            )
            self._request_current_read_wp()
            return

        self._is_reading = False
        self.btn_write_fc.setEnabled(True)
        self.btn_read_fc.setEnabled(True)
        self.progress_drone.setVisible(False)
        self.lbl_drone_status.setText("Hết thời gian đọc (Timeout).")
        QMessageBox.warning(
            self, "Lỗi Đọc Lộ Trình",
            f"Hết thời gian chờ dữ liệu WP #{self._read_idx + 1} từ Drone (sau 3 lần hỏi lại).\n"
            f"Hãy kiểm tra Drone đã bật nguồn và kết nối ESP-NOW ổn định."
        )

    def on_mission_wp_received(self, wp_idx: int, total_wps: int, action: int,
                               lat_e7: int, lon_e7: int, alt_m: float,
                               stay_time_s: float, acceptance_radius_m: float, is_last: int):
        """Nhận 1 điểm Waypoint từ Drone (MISSION_WP_DATA) theo giao thức Pull từng điểm."""
        if not self._is_reading:
            return

        # Trường hợp Drone chưa lưu điểm nào (Flash/RAM trống)
        if total_wps == 0:
            self._read_timer.stop()
            self._is_reading = False
            self.btn_write_fc.setEnabled(True)
            self.btn_read_fc.setEnabled(True)
            self.progress_drone.setVisible(False)
            self.lbl_drone_status.setText("Drone chưa lưu kịch bản nào (0 điểm).")

            if self.mission_items:
                keep = QMessageBox.question(
                    self, "Drone Không Có Lộ Trình",
                    f"Drone hiện đang TRỐNG (0 điểm trong Flash), nhưng màn hình đang có bản nháp {len(self.mission_items)} điểm.\n"
                    f"Bạn có muốn GIỮ LẠI bản nháp hiện tại trên máy tính không?\n"
                    f"(Chọn 'No' để xóa trắng màn hình cho khớp với Drone).",
                    QMessageBox.Yes | QMessageBox.No, QMessageBox.Yes
                )
                if keep == QMessageBox.No:
                    self.mission_items = []
                    self.rebuild_table()
                    self.render_mission_to_map()
                    self._set_sync_state(True)
                    self.flush_autosave_now()
                else:
                    self._set_sync_state(False)
            else:
                self._set_sync_state(True)
                QMessageBox.information(
                    self, "Lộ Trình Trống",
                    "Drone hiện chưa lưu điểm nhiệm vụ nào trong bộ nhớ Flash NVS."
                )
            return

        # Nếu tổng số điểm trên Drone bị thay đổi giữa chừng -> khởi động lại từ WP 0
        if self._read_expected_total > 0 and total_wps != self._read_expected_total:
            self._read_timer.stop()
            self._read_list = []
            self._read_idx = 0
            self._read_expected_total = 0
            self._read_retries = 0
            self._request_current_read_wp()
            return

        # Bỏ qua gói trùng / gói trễ không khớp với điểm _read_idx đang yêu cầu
        if wp_idx != self._read_idx:
            return

        self._read_timer.stop()
        self._read_retries = 0
        self._read_expected_total = total_wps

        # Khôi phục trực tiếp toạ độ tuyệt đối WGS-84 từ số nguyên 1e7
        lat = float(lat_e7) * 1e-7
        lon = float(lon_e7) * 1e-7
        cmd_str = self.ACTION_TO_CMD.get(action, "WAYPOINT")

        item = {
            "seq": wp_idx + 1,
            "command": cmd_str,
            "delay": round(stay_time_s, 1),
            "lat": round(lat, 7),
            "lon": round(lon, 7),
            "alt": round(alt_m, 1),
            "frame": "Relative",
            "radius": round(acceptance_radius_m, 1)
        }
        self._read_list.append(item)
        self._read_idx += 1

        progress = int((self._read_idx / total_wps) * 100)
        self.progress_drone.setValue(progress)
        self.lbl_drone_status.setText(f"Đã kéo: {self._read_idx}/{total_wps} điểm...")

        # Kiểm tra đã kéo đủ 0 .. total_wps - 1 chưa
        if self._read_idx >= total_wps:
            self._is_reading = False
            self.mission_items = list(self._read_list)
            self.resequence_waypoints()
            self.rebuild_table()
            self.render_mission_to_map()

            # Khi xem offline chưa có GPS Fix: nếu WP cách Home mặc định > 500m thì chỉ phóng khung nhìn
            # vào cụm Waypoint (centerOnWaypointsOnly), TUYỆT ĐỐI KHÔNG tự ý sửa đổi self.home_location!
            if not self.has_gps_fix and self.mission_items:
                dist_home_wp1 = haversine_distance(
                    self.home_location["lat"], self.home_location["lon"],
                    self.mission_items[0]["lat"], self.mission_items[0]["lon"]
                )
                if dist_home_wp1 > 500.0:
                    self.center_on_waypoints_only()
                else:
                    self.center_on_mission()
            else:
                self.center_on_mission()

            self.btn_write_fc.setEnabled(True)
            self.btn_read_fc.setEnabled(True)
            self.progress_drone.setValue(100)
            self.lbl_drone_status.setText(f"✅ Đã đọc xong {len(self.mission_items)} điểm từ Drone!")
            self._set_sync_state(True)
            self.flush_autosave_now()

            QMessageBox.information(
                self, "Đọc Thành Công",
                f"✅ Đã đọc thành công {len(self.mission_items)} điểm nhiệm vụ từ Drone qua ESP-NOW!\n"
                f"Bản đồ vệ tinh và bảng lệnh bay đã được đồng bộ với Flash Drone."
            )
        else:
            # Tiếp tục kéo điểm kế tiếp
            self._request_current_read_wp()

    # ─────────────────────────────────────────────────────────────────
    # TRẠNG THÁI ĐỒNG BỘ & TỰ ĐỘNG LƯU BẢN NHÁP (AUTO-SAVE DEBOUNCE)
    # ─────────────────────────────────────────────────────────────────
    def _set_sync_state(self, synced: bool):
        """Cập nhật nhãn trạng thái đồng bộ giữa màn hình GCS và Flash Drone."""
        self._is_synced_with_drone = synced
        if not self.mission_items and not synced:
            self.lbl_sync_badge.setText("⚪ Chưa có lộ trình")
            self.lbl_sync_badge.setStyleSheet(
                "background-color: #1e293b; color: #94a3b8; border: 1px solid #334155; "
                "border-radius: 3px; padding: 3px 6px; font-size: 10px; font-weight: bold;"
            )
        elif synced:
            self.lbl_sync_badge.setText("✅ Đã đồng bộ Flash Drone")
            self.lbl_sync_badge.setStyleSheet(
                "background-color: #143625; color: #4ade80; border: 1px solid #22c55e; "
                "border-radius: 3px; padding: 3px 6px; font-size: 10px; font-weight: bold;"
            )
        else:
            self.lbl_sync_badge.setText("📝 Bản nháp trên máy (Chưa nạp xuống Drone)")
            self.lbl_sync_badge.setStyleSheet(
                "background-color: #422b11; color: #fbbf24; border: 1px solid #f59e0b; "
                "border-radius: 3px; padding: 3px 6px; font-size: 10px; font-weight: bold;"
            )

    def _mark_local_modified(self):
        """Gọi mỗi khi người dùng thay đổi lộ trình trên giao diện."""
        if self._suspend_autosave:
            return
        self._set_sync_state(False)
        self.schedule_autosave()

    def schedule_autosave(self):
        """Hẹn giờ ghi bản nháp sau 300ms (debounce khi kéo thả / gõ số liên tục)."""
        if not self._suspend_autosave:
            self._autosave_timer.start(300)

    def flush_autosave_now(self):
        """Ghi ngay bản nháp ra đĩa theo cơ chế nguyên tử (.tmp -> os.replace)."""
        if self._autosave_timer.isActive():
            self._autosave_timer.stop()
        try:
            data = {
                "version": "2.0",
                "synced_with_drone": bool(self._is_synced_with_drone),
                "home": self.home_location,
                "default_alt": float(self.mission_items[0].get("alt", self.default_alt)) if self.mission_items else self.default_alt,
                "wp_radius": float(self.spn_wp_radius.value()),
                "items": self.mission_items
            }
            tmp_path = self._autosave_path + ".tmp"
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(data, f, indent=2, ensure_ascii=False)
            os.replace(tmp_path, self._autosave_path)
        except Exception as e:
            print(f"[WARN] Khong the luu ban nhap auto-save: {e}")

    def _autoload_draft(self):
        """Tự động nạp lại bản nháp gần nhất khi khởi động phần mềm (bọc try/except chống file hỏng)."""
        if not os.path.exists(self._autosave_path):
            self._set_sync_state(False)
            return
        try:
            with open(self._autosave_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if not isinstance(data, dict):
                self._set_sync_state(False)
                return

            self._suspend_autosave = True
            try:
                if "home" in data and isinstance(data["home"], dict):
                    self.home_location = {
                        "lat": float(data["home"].get("lat", self.home_location["lat"])),
                        "lon": float(data["home"].get("lon", self.home_location["lon"])),
                        "alt": float(data["home"].get("alt", 0.0)),
                    }
                    self.spn_home_lat.blockSignals(True)
                    self.spn_home_lon.blockSignals(True)
                    self.spn_home_alt.blockSignals(True)
                    self.spn_home_lat.setValue(self.home_location["lat"])
                    self.spn_home_lon.setValue(self.home_location["lon"])
                    self.spn_home_alt.setValue(self.home_location["alt"])
                    self.spn_home_lat.blockSignals(False)
                    self.spn_home_lon.blockSignals(False)
                    self.spn_home_alt.blockSignals(False)

                if "default_alt" in data:
                    self.default_alt = float(data["default_alt"])
                if "wp_radius" in data:
                    self.spn_wp_radius.blockSignals(True)
                    self.spn_wp_radius.setValue(float(data["wp_radius"]))
                    self.spn_wp_radius.blockSignals(False)

                raw_items = data.get("items", [])
                if isinstance(raw_items, list):
                    self.mission_items = [it for it in raw_items if isinstance(it, dict) and "lat" in it and "lon" in it]
                self.resequence_waypoints()
                self.rebuild_table()
                self.render_mission_to_map()
            finally:
                self._suspend_autosave = False

            # Luôn hiển thị là bản nháp khi mới mở app (vì chưa xác nhận đồng bộ trực tiếp với Drone)
            self._set_sync_state(False)
            if self.mission_items:
                self.lbl_drone_status.setText(f"Đã khôi phục bản nháp ({len(self.mission_items)} điểm).")
        except Exception as e:
            print(f"[WARN] Bo qua file auto-save bi hong: {e}")
            self._set_sync_state(False)

