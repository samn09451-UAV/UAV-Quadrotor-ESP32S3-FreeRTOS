"""
==============================================================================
tab_poshold_monitor.py — Tab 5: GIÁM SÁT VỊ TRÍ & VẬN TỐC POSHOLD (KALMAN 2D)
==============================================================================
Mục đích:
- Giám sát thời gian thực Vị trí (Pos_North, Pos_East) và Vận tốc (Vel_North, Vel_East)
  từ bộ lọc Kalman 2D trước và trong khi bay chế độ PosHold.
- Kiểm tra chính xác dấu vector di chuyển quy ước NED (North-East-Down):
    + North (+): Drone tiến về hướng Bắc / North (-): Drone lùi về hướng Nam
    + East (+):  Drone dạt sang hướng Đông / East (-):  Drone dạt sang hướng Tây
- Bản đồ quỹ đạo 2D Top-Down thể hiện mốc Home (0,0), vệt di chuyển và vị trí tức thời.
==============================================================================
"""

import math
from collections import deque
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGroupBox,
    QCheckBox, QPushButton, QLabel, QFrame, QScrollArea, QSplitter
)
from PyQt5.QtGui import QFont, QColor
import pyqtgraph as pg


class TabPosHoldMonitor(QWidget):
    """
    Giao diện giám sát vị trí và vận tốc Kalman 2D phục vụ tinh chỉnh chế độ PosHold.
    """
    BUFFER_SIZE = 300       # Số mẫu hiển thị trên đồ thị sóng thời gian thực
    TRAIL_MAX_POINTS = 500  # Số điểm tối đa lưu trên bản đồ 2D Top-Down
    METERS_PER_DEG_LAT = 111320.0  # Hằng số quy đổi 1 độ vĩ tuyến ~ 111.32 km

    # Tín hiệu điều khiển ghi log chuyến bay PosHold
    log_start_requested = pyqtSignal()
    log_stop_requested = pyqtSignal()
    auto_log_toggled = pyqtSignal(bool)
    view_summary_requested = pyqtSignal()
    open_folder_requested = pyqtSignal()
    pos_calculated = pyqtSignal(float, float, object, object)

    def __init__(self, parent=None):
        super().__init__(parent)

        # Mốc tọa độ Home (0, 0)
        self.home_lat = None
        self.home_lon = None
        self.auto_home_locked = False

        # Chế độ bay hiện tại để theo dõi việc chuyển sang PosHold
        self.current_flight_mode = 0

        # Cờ trạng thái ghi log
        self._is_logging_active = False

        # Cờ tạm dừng vẽ đồ thị
        self.is_paused = False

        # Bộ đệm dữ liệu (rolling buffer) cho biểu đồ sóng
        self.buf_pos_n = deque(maxlen=self.BUFFER_SIZE)
        self.buf_pos_e = deque(maxlen=self.BUFFER_SIZE)
        self.buf_vel_n = deque(maxlen=self.BUFFER_SIZE)
        self.buf_vel_e = deque(maxlen=self.BUFFER_SIZE)
        self.buf_err_2d = deque(maxlen=self.BUFFER_SIZE)

        # Bộ đệm tọa độ 2D quỹ đạo mặt phẳng
        self.trail_east = deque(maxlen=self.TRAIL_MAX_POINTS)
        self.trail_north = deque(maxlen=self.TRAIL_MAX_POINTS)

        # Giá trị tức thời gần nhất
        self.cur_pos_n = 0.0
        self.cur_pos_e = 0.0
        self.cur_vel_n = 0.0
        self.cur_vel_e = 0.0
        self.cur_err_2d = 0.0

        self.init_ui()

    def init_ui(self):
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(8, 8, 8, 8)
        main_layout.setSpacing(8)

        # =====================================================================
        # CỘT ĐIỀU KHIỂN BÊN TRÁI (LEFT PANEL - SCROLLABLE)
        # =====================================================================
        scroll_area = QScrollArea()
        scroll_area.setFixedWidth(310)
        scroll_area.setWidgetResizable(True)
        scroll_area.setFrameShape(QFrame.NoFrame)
        scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll_area.setStyleSheet("""
            QScrollArea { background: #141922; border: 1px solid #1e2a38; border-radius: 4px; }
            QScrollBar:vertical { background: #111827; width: 6px; }
            QScrollBar::handle:vertical { background: #007acc; border-radius: 3px; min-height: 20px; }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
        """)

        left_widget = QWidget()
        left_widget.setStyleSheet("background: #141922;")
        left_layout = QVBoxLayout(left_widget)
        left_layout.setContentsMargins(8, 8, 8, 8)
        left_layout.setSpacing(8)

        # ---------------------------------------------------------------------
        # 1. CỤM VỊ TRÍ KALMAN XY (m)
        # ---------------------------------------------------------------------
        pos_group = QGroupBox("1. VỊ TRÍ KALMAN (m)")
        pos_group.setStyleSheet("""
            QGroupBox {
                color: #00b4ff;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #1a4a6e;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 10px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
        """)
        pos_layout = QVBoxLayout(pos_group)
        pos_layout.setSpacing(4)

        self.chk_pos_n = QCheckBox("Pos North (m) [Xanh]")
        self.chk_pos_n.setChecked(True)
        self.chk_pos_n.setStyleSheet("QCheckBox { color: #00b4ff; font-weight: bold; font-size: 11px; }")
        self.chk_pos_n.stateChanged.connect(self.update_curves_visibility)
        pos_layout.addWidget(self.chk_pos_n)

        self.chk_pos_e = QCheckBox("Pos East (m) [Vàng]")
        self.chk_pos_e.setChecked(True)
        self.chk_pos_e.setStyleSheet("QCheckBox { color: #ffcc00; font-weight: bold; font-size: 11px; }")
        self.chk_pos_e.stateChanged.connect(self.update_curves_visibility)
        pos_layout.addWidget(self.chk_pos_e)

        self.lbl_pos_val = QLabel("North: +0.00 m | East: +0.00 m")
        self.lbl_pos_val.setStyleSheet("color: #e2e8f0; font-family: Consolas; font-size: 11px; background: #0f172a; padding: 4px; border-radius: 3px;")
        pos_layout.addWidget(self.lbl_pos_val)

        left_layout.addWidget(pos_group)

        # ---------------------------------------------------------------------
        # 2. CỤM VẬN TỐC KALMAN XY (m/s)
        # ---------------------------------------------------------------------
        vel_group = QGroupBox("2. VẬN TỐC KALMAN (m/s)")
        vel_group.setStyleSheet("""
            QGroupBox {
                color: #00e676;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #1a5a3a;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 10px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
        """)
        vel_layout = QVBoxLayout(vel_group)
        vel_layout.setSpacing(4)

        self.chk_vel_n = QCheckBox("Vel North (m/s) [Đỏ]")
        self.chk_vel_n.setChecked(True)
        self.chk_vel_n.setStyleSheet("QCheckBox { color: #ff3344; font-weight: bold; font-size: 11px; }")
        self.chk_vel_n.stateChanged.connect(self.update_curves_visibility)
        vel_layout.addWidget(self.chk_vel_n)

        self.chk_vel_e = QCheckBox("Vel East (m/s) [Lá]")
        self.chk_vel_e.setChecked(True)
        self.chk_vel_e.setStyleSheet("QCheckBox { color: #00e676; font-weight: bold; font-size: 11px; }")
        self.chk_vel_e.stateChanged.connect(self.update_curves_visibility)
        vel_layout.addWidget(self.chk_vel_e)

        self.lbl_vel_val = QLabel("VN: +0.00 m/s | VE: +0.00 m/s")
        self.lbl_vel_val.setStyleSheet("color: #e2e8f0; font-family: Consolas; font-size: 11px; background: #0f172a; padding: 4px; border-radius: 3px;")
        vel_layout.addWidget(self.lbl_vel_val)

        left_layout.addWidget(vel_group)

        # ---------------------------------------------------------------------
        # 3. CỤM SAI SỐ & TÍN HIỆU GPS
        # ---------------------------------------------------------------------
        err_group = QGroupBox("3. SAI SỐ & ĐỘ CHÍNH XÁC")
        err_group.setStyleSheet("""
            QGroupBox {
                color: #cbd5e1;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #334155;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 10px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
        """)
        err_layout = QVBoxLayout(err_group)
        err_layout.setSpacing(4)

        self.chk_err_2d = QCheckBox("Sai số 2D (m) [Trắng]")
        self.chk_err_2d.setChecked(False)
        self.chk_err_2d.setStyleSheet("QCheckBox { color: #cbd5e1; font-weight: bold; font-size: 11px; }")
        self.chk_err_2d.stateChanged.connect(self.update_curves_visibility)
        err_layout.addWidget(self.chk_err_2d)

        self.lbl_gps_status = QLabel("GPS: NO FIX | Sats: 0 | HDOP: 0.0")
        self.lbl_gps_status.setStyleSheet("color: #a0aec0; font-family: Consolas; font-size: 11px; background: #0f172a; padding: 4px; border-radius: 3px;")
        err_layout.addWidget(self.lbl_gps_status)

        left_layout.addWidget(err_group)

        # ---------------------------------------------------------------------
        # 4. ĐIỀU KHIỂN & ĐẶT MỐC HOME
        # ---------------------------------------------------------------------
        ctrl_group = QGroupBox("4. ĐIỀU KHIỂN MỐC HOME")
        ctrl_group.setStyleSheet("""
            QGroupBox {
                color: #f59e0b;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #6b4f12;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 10px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
        """)
        ctrl_layout = QVBoxLayout(ctrl_group)
        ctrl_layout.setSpacing(6)

        # Tùy chọn tự động chốt mốc (0,0) khi gạt công tắc PosHold
        self.chk_auto_reset_on_poshold = QCheckBox("Tự động chốt (0,0) khi gạt PosHold")
        self.chk_auto_reset_on_poshold.setChecked(True)
        self.chk_auto_reset_on_poshold.setStyleSheet("QCheckBox { color: #f59e0b; font-weight: bold; font-size: 11px; }")
        ctrl_layout.addWidget(self.chk_auto_reset_on_poshold)

        self.btn_reset_home = QPushButton("🎯 Đặt Lại Mốc Neo (0,0) Tại Đây")
        self.btn_reset_home.setStyleSheet("""
            QPushButton {
                background: #007acc;
                color: #ffffff;
                font-weight: bold;
                border-radius: 4px;
                padding: 6px;
            }
            QPushButton:hover { background: #0099ff; }
        """)
        self.btn_reset_home.clicked.connect(lambda: self.reset_home_position(reason="Thủ công"))
        ctrl_layout.addWidget(self.btn_reset_home)

        btn_row = QHBoxLayout()
        self.btn_pause = QPushButton("⏸️ Tạm Dừng")
        self.btn_pause.setStyleSheet("QPushButton { background: #374151; color: white; padding: 5px; border-radius: 3px; font-weight: bold; }")
        self.btn_pause.clicked.connect(self.toggle_pause)
        btn_row.addWidget(self.btn_pause)

        self.btn_clear = QPushButton("🧹 Xóa Vết")
        self.btn_clear.setStyleSheet("QPushButton { background: #374151; color: white; padding: 5px; border-radius: 3px; font-weight: bold; }")
        self.btn_clear.clicked.connect(self.clear_data)
        btn_row.addWidget(self.btn_clear)
        ctrl_layout.addLayout(btn_row)

        self.lbl_home_info = QLabel("Home: Chưa khóa")
        self.lbl_home_info.setStyleSheet("color: #f59e0b; font-family: Consolas; font-size: 10px;")
        ctrl_layout.addWidget(self.lbl_home_info)

        left_layout.addWidget(ctrl_group)

        # ---------------------------------------------------------------------
        # 5. HƯỚNG DẪN QUY ƯỚC DẤU NED
        # ---------------------------------------------------------------------
        guide_group = QGroupBox("5. QUY ƯỚC DẤU VECTOR NED")
        guide_group.setStyleSheet("""
            QGroupBox {
                color: #94a3b8;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #334155;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 8px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
        """)
        guide_layout = QVBoxLayout(guide_group)
        guide_layout.setSpacing(3)

        guide_text = (
            "<b style='color:#00b4ff;'>⬆️ North (+)</b>: Tiến về Bắc<br>"
            "<b style='color:#00b4ff;'>⬇️ North (-)</b>: Lùi về Nam<br>"
            "<b style='color:#ffcc00;'>➡️ East (+)</b>: Dạt sang Đông (Phải)<br>"
            "<b style='color:#ffcc00;'>⬅️ East (-)</b>: Dạt sang Tây (Trái)<br>"
            "<span style='color:#94a3b8; font-size:10px;'>Dừng tay: Vận tốc về 0 m/s</span>"
        )
        lbl_guide = QLabel(guide_text)
        lbl_guide.setTextFormat(Qt.RichText)
        guide_layout.addWidget(lbl_guide)

        left_layout.addWidget(guide_group)

        # ---------------------------------------------------------------------
        # 6. NHẬT KÝ CHUYẾN BAY ĐA CHẾ ĐỘ (ALL-MODE FLIGHT LOG & ANALYSIS)
        # ---------------------------------------------------------------------
        log_group = QGroupBox("6. NHẬT KÝ CHUYẾN BAY (ALL MODES)")
        log_group.setStyleSheet("""
            QGroupBox {
                color: #00ffcc;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #00aa88;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 10px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
        """)
        log_layout = QVBoxLayout(log_group)
        log_layout.setSpacing(5)

        self.chk_auto_log = QCheckBox("Tự động ghi mọi chế độ khi ARM")
        self.chk_auto_log.setChecked(True)
        self.chk_auto_log.setStyleSheet("QCheckBox { color: #cbd5e1; font-weight: bold; font-size: 11px; }")
        self.chk_auto_log.toggled.connect(self.auto_log_toggled.emit)
        log_layout.addWidget(self.chk_auto_log)

        self.lbl_log_status = QLabel("Trạng thái: Sẵn sàng (Tự ghi mọi chế độ khi ARM)")
        self.lbl_log_status.setStyleSheet("color: #a0aec0; font-family: Consolas; font-size: 10px; background: #0f172a; padding: 4px; border-radius: 3px;")
        self.lbl_log_status.setWordWrap(True)
        log_layout.addWidget(self.lbl_log_status)

        self.lbl_log_metrics = QLabel("Thời gian: 0.0s | Mẫu: 0")
        self.lbl_log_metrics.setStyleSheet("color: #00ffcc; font-family: Consolas; font-size: 10px;")
        log_layout.addWidget(self.lbl_log_metrics)

        self.btn_toggle_log = QPushButton("⏺️ Bắt Đầu Ghi Thủ Công")
        self.btn_toggle_log.setStyleSheet("""
            QPushButton {
                background: #0284c7;
                color: white;
                font-weight: bold;
                padding: 6px;
                border-radius: 4px;
                font-size: 11px;
            }
            QPushButton:hover { background: #0369a1; }
        """)
        self.btn_toggle_log.clicked.connect(self._on_toggle_log_clicked)
        log_layout.addWidget(self.btn_toggle_log)

        btn_log_row = QHBoxLayout()
        self.btn_view_summary = QPushButton("📊 Xem Tóm Tắt")
        self.btn_view_summary.setStyleSheet("""
            QPushButton {
                background: #374151;
                color: white;
                padding: 5px;
                border-radius: 3px;
                font-size: 11px;
                font-weight: bold;
            }
            QPushButton:hover { background: #4b5563; }
        """)
        self.btn_view_summary.clicked.connect(self.view_summary_requested.emit)
        btn_log_row.addWidget(self.btn_view_summary)

        self.btn_open_folder = QPushButton("📂 Mở Thư Mục")
        self.btn_open_folder.setStyleSheet("""
            QPushButton {
                background: #374151;
                color: white;
                padding: 5px;
                border-radius: 3px;
                font-size: 11px;
                font-weight: bold;
            }
            QPushButton:hover { background: #4b5563; }
        """)
        self.btn_open_folder.clicked.connect(self.open_folder_requested.emit)
        btn_log_row.addWidget(self.btn_open_folder)
        log_layout.addLayout(btn_log_row)

        left_layout.addWidget(log_group)
        left_layout.addStretch()

        scroll_area.setWidget(left_widget)
        main_layout.addWidget(scroll_area, 0)

        # =====================================================================
        # KHUNG ĐỒ THỊ BÊN PHẢI (RIGHT PANEL - SPLITTER DỌC)
        # =====================================================================
        right_splitter = QSplitter(Qt.Vertical)

        # 1. Biểu đồ sóng Waveform (trên)
        self.plot_wave = pg.PlotWidget(title="ĐỒ THỊ SÓNG THỜI GIAN THỰC (POS & VEL KALMAN)")
        self.plot_wave.setBackground("#111827")
        self.plot_wave.showGrid(x=True, y=True, alpha=0.3)
        self.plot_wave.setLabel('left', 'Biên độ', units='m / (m/s)')
        self.plot_wave.setLabel('bottom', 'Số mẫu (Ticks 100ms)')
        self.plot_wave.addLegend(offset=(10, 10))

        # Khởi tạo các Curve biểu đồ sóng
        self.curve_pos_n = self.plot_wave.plot(pen=pg.mkPen(color='#00b4ff', width=2), name="Pos North (m)")
        self.curve_pos_e = self.plot_wave.plot(pen=pg.mkPen(color='#ffcc00', width=2), name="Pos East (m)")
        self.curve_vel_n = self.plot_wave.plot(pen=pg.mkPen(color='#ff3344', width=2), name="Vel North (m/s)")
        self.curve_vel_e = self.plot_wave.plot(pen=pg.mkPen(color='#00e676', width=2), name="Vel East (m/s)")
        self.curve_err_2d = self.plot_wave.plot(pen=pg.mkPen(color='#cbd5e1', width=1.5, style=Qt.DashLine), name="Err 2D (m)")

        right_splitter.addWidget(self.plot_wave)

        # 2. Bản đồ 2D Top-Down XY (dưới)
        self.plot_map2d = pg.PlotWidget(title="BẢN ĐỒ QUỸ ĐẠO 2D MẶT PHẲNG (EAST vs NORTH)")
        self.plot_map2d.setBackground("#0d131d")
        self.plot_map2d.showGrid(x=True, y=True, alpha=0.35)
        self.plot_map2d.setLabel('left', 'North (m)', units='Tiến [+] / Lùi [-]')
        self.plot_map2d.setLabel('bottom', 'East (m)', units='Phải [+] / Trái [-]')
        self.plot_map2d.setAspectLocked(True)  # Giữ tỉ lệ vuông thực tế 1:1 mét

        # Đường vẽ vệt quỹ đạo di chuyển
        self.curve_trail = self.plot_map2d.plot(pen=pg.mkPen(color='#00e676', width=1.5, style=Qt.DotLine), name="Quỹ đạo")

        # Marker điểm Home (0, 0)
        self.scatter_home = pg.ScatterPlotItem(
            size=15, pen=pg.mkPen(None), brush=pg.mkBrush('#f59e0b'), symbol='star'
        )
        self.plot_map2d.addItem(self.scatter_home)
        self.scatter_home.setData([0], [0])

        # Marker vị trí Drone hiện tại
        self.scatter_drone = pg.ScatterPlotItem(
            size=14, pen=pg.mkPen(color='#ffffff', width=1.5), brush=pg.mkBrush('#00b4ff'), symbol='o'
        )
        self.plot_map2d.addItem(self.scatter_drone)
        self.scatter_drone.setData([0], [0])

        right_splitter.addWidget(self.plot_map2d)

        # Thiết lập tỷ lệ màn hình trên/dưới 55% / 45%
        right_splitter.setStretchFactor(0, 55)
        right_splitter.setStretchFactor(1, 45)

        main_layout.addWidget(right_splitter, 1)

        self.update_curves_visibility()

    def update_curves_visibility(self):
        """Ẩn/hiện các đường trên biểu đồ sóng dựa theo checkbox."""
        self.curve_pos_n.setVisible(self.chk_pos_n.isChecked())
        self.curve_pos_e.setVisible(self.chk_pos_e.isChecked())
        self.curve_vel_n.setVisible(self.chk_vel_n.isChecked())
        self.curve_vel_e.setVisible(self.chk_vel_e.isChecked())
        self.curve_err_2d.setVisible(self.chk_err_2d.isChecked())

    def toggle_pause(self):
        """Bật/tắt trạng thái tạm dừng vẽ đồ thị."""
        self.is_paused = not self.is_paused
        if self.is_paused:
            self.btn_pause.setText("▶️ Tiếp Tục")
            self.btn_pause.setStyleSheet("QPushButton { background: #b91c1c; color: white; padding: 5px; border-radius: 3px; font-weight: bold; }")
        else:
            self.btn_pause.setText("⏸️ Tạm Dừng")
            self.btn_pause.setStyleSheet("QPushButton { background: #374151; color: white; padding: 5px; border-radius: 3px; font-weight: bold; }")

    def clear_data(self):
        """Xóa sạch các bộ đệm đồ thị sóng và vệt quỹ đạo."""
        self.buf_pos_n.clear()
        self.buf_pos_e.clear()
        self.buf_vel_n.clear()
        self.buf_vel_e.clear()
        self.buf_err_2d.clear()
        self.trail_east.clear()
        self.trail_north.clear()

        self.curve_pos_n.clear()
        self.curve_pos_e.clear()
        self.curve_vel_n.clear()
        self.curve_vel_e.clear()
        self.curve_err_2d.clear()
        self.curve_trail.clear()
        self.scatter_drone.setData([0], [0])

    def set_flight_mode(self, mode: int):
        """
        Theo dõi sự thay đổi chế độ bay từ Telemetry.
        Khi phi công vừa gạt công tắc sang POSITION HOLD (Mode 2), tự động chốt mốc neo (0,0)
        ngay tại vị trí tức thời để bắt đầu đo sai số trôi dạt thực tế.
        """
        if mode != self.current_flight_mode:
            # Vừa chuyển từ chế độ khác (Stabilize / AltHold) sang POSITION HOLD (Mode 2)
            if mode == 2 and self.current_flight_mode != 2:
                if hasattr(self, 'chk_auto_reset_on_poshold') and self.chk_auto_reset_on_poshold.isChecked():
                    self.reset_home_position(reason="Auto PosHold Lock")
            self.current_flight_mode = mode

    def reset_home_position(self, reason="Thủ công"):
        """
        Đặt lại mốc tọa độ Home / PosHold Anchor là vị trí hiện tại của Drone.
        Tất cả tọa độ NED (North/East) trên biểu đồ sóng và bản đồ 2D sẽ lấy điểm này làm gốc (0,0).
        """
        target_lat = getattr(self, '_last_raw_lat', 0.0)
        target_lon = getattr(self, '_last_raw_lon', 0.0)

        if target_lat != 0.0 and target_lon != 0.0:
            self.home_lat = target_lat
            self.home_lon = target_lon

            # Xóa các bộ đệm và vệt bay cũ để reset về mốc (0,0) mới
            self.trail_east.clear()
            self.trail_north.clear()
            self.buf_pos_n.clear()
            self.buf_pos_e.clear()
            self.trail_east.append(0.0)
            self.trail_north.append(0.0)
            self.scatter_drone.setData([0.0], [0.0])
            self.curve_trail.setData([0.0], [0.0])

            self.cur_pos_n = 0.0
            self.cur_pos_e = 0.0
            self.lbl_pos_val.setText("North: +00.00 m | East: +00.00 m")

            if "PosHold" in reason:
                self.lbl_home_info.setText(f"🎯 Mốc PosHold: {self.home_lat:.6f}, {self.home_lon:.6f} [Khóa Neo]")
                self.lbl_home_info.setStyleSheet("color: #00ffcc; font-family: Consolas; font-size: 10px; font-weight: bold;")
            else:
                self.lbl_home_info.setText(f"Home ({reason}): {self.home_lat:.6f}, {self.home_lon:.6f}")
                self.lbl_home_info.setStyleSheet("color: #f59e0b; font-family: Consolas; font-size: 10px;")

            # Phát tín hiệu sang FlightLogger để cập nhật mốc đo sai số trôi dạt
            self.pos_calculated.emit(0.0, 0.0, self.home_lat, self.home_lon)
            return

        self.lbl_home_info.setText("Home: Chờ GPS có tín hiệu...")
        self.lbl_home_info.setStyleSheet("color: #ef4444; font-family: Consolas; font-size: 10px;")

    def update_poshold(self, vel_n: float, vel_e: float, kalman_lat: float, kalman_lon: float,
                       pos_err: float, fix: int, sats: int, hdop: float):
        """
        Nhận gói dữ liệu GPS & Kalman từ luồng Serial (10Hz).
        Tính toán vị trí tương đối so với mốc Home theo hệ trục NED và vẽ đồ thị.
        """
        self._last_raw_lat = kalman_lat
        self._last_raw_lon = kalman_lon

        # Tự động chốt mốc Home lần đầu tiên khi đạt 3D-FIX
        if not self.auto_home_locked and fix >= 3 and kalman_lat != 0.0 and kalman_lon != 0.0:
            self.home_lat = kalman_lat
            self.home_lon = kalman_lon
            self.auto_home_locked = True
            self.lbl_home_info.setText(f"Home: {self.home_lat:.6f}, {self.home_lon:.6f} [Auto]")

        # Tính toán tọa độ vị trí tương đối mét theo hệ quy chiếu phẳng NED
        if self.home_lat is not None and kalman_lat != 0.0 and kalman_lon != 0.0:
            d_lat = kalman_lat - self.home_lat
            d_lon = kalman_lon - self.home_lon
            pos_north = d_lat * self.METERS_PER_DEG_LAT
            pos_east = d_lon * self.METERS_PER_DEG_LAT * math.cos(math.radians(self.home_lat))
        else:
            pos_north = 0.0
            pos_east = 0.0

        # Lưu giá trị tức thời
        self.cur_pos_n = pos_north
        self.cur_pos_e = pos_east
        self.cur_vel_n = vel_n
        self.cur_vel_e = vel_e
        self.cur_err_2d = pos_err

        # Cập nhật nhãn hiển thị tức thời
        self.lbl_pos_val.setText(f"North: {pos_north:+06.2f} m | East: {pos_east:+06.2f} m")
        self.lbl_vel_val.setText(f"VN: {vel_n:+05.2f} m/s | VE: {vel_e:+05.2f} m/s")

        fix_str = "3D-FIX" if fix == 3 else ("2D-FIX" if fix == 2 else "NO FIX")
        color_hex = "#00ff66" if fix >= 3 else ("#ffcc00" if fix == 2 else "#ff4444")
        self.lbl_gps_status.setText(
            f"GPS: <font color='{color_hex}'>{fix_str}</font> | Sats: {sats} | HDOP: {hdop:.2f}"
        )

        if self.is_paused:
            return

        # Nạp dữ liệu vào hàng đợi
        self.buf_pos_n.append(pos_north)
        self.buf_pos_e.append(pos_east)
        self.buf_vel_n.append(vel_n)
        self.buf_vel_e.append(vel_e)
        self.buf_err_2d.append(pos_err)

        self.trail_east.append(pos_east)
        self.trail_north.append(pos_north)

        # Cập nhật đường biểu đồ sóng
        if self.chk_pos_n.isChecked():
            self.curve_pos_n.setData(list(self.buf_pos_n))
        if self.chk_pos_e.isChecked():
            self.curve_pos_e.setData(list(self.buf_pos_e))
        if self.chk_vel_n.isChecked():
            self.curve_vel_n.setData(list(self.buf_vel_n))
        if self.chk_vel_e.isChecked():
            self.curve_vel_e.setData(list(self.buf_vel_e))
        if self.chk_err_2d.isChecked():
            self.curve_err_2d.setData(list(self.buf_err_2d))

        # Phát tín hiệu tọa độ đã tính toán sang FlightLogger
        self.pos_calculated.emit(pos_north, pos_east, self.home_lat, self.home_lon)

        # Cập nhật bản đồ 2D Top-Down
        self.curve_trail.setData(list(self.trail_east), list(self.trail_north))
        self.scatter_drone.setData([pos_east], [pos_north])

    def _on_toggle_log_clicked(self):
        """Xử lý nút bấm bắt đầu / dừng ghi log thủ công."""
        if self._is_logging_active:
            self.log_stop_requested.emit()
        else:
            self.log_start_requested.emit()

    def update_log_status(self, is_logging: bool, status_text: str, sample_count: int, elapsed_sec: float):
        """Cập nhật trạng thái hiển thị của cụm ghi log thời gian thực."""
        self._is_logging_active = is_logging
        self.lbl_log_status.setText(status_text)
        if is_logging:
            self.btn_toggle_log.setText("⏹️ Dừng Ghi & Lưu Log")
            self.btn_toggle_log.setStyleSheet("""
                QPushButton {
                    background: #dc2626;
                    color: white;
                    font-weight: bold;
                    padding: 6px;
                    border-radius: 4px;
                    font-size: 11px;
                }
                QPushButton:hover { background: #b91c1c; }
            """)
            self.lbl_log_metrics.setText(f"Thời gian: {elapsed_sec:.1f}s | Mẫu: {sample_count}")
        else:
            self.btn_toggle_log.setText("⏺️ Bắt Đầu Ghi Thủ Công")
            self.btn_toggle_log.setStyleSheet("""
                QPushButton {
                    background: #0284c7;
                    color: white;
                    font-weight: bold;
                    padding: 6px;
                    border-radius: 4px;
                    font-size: 11px;
                }
                QPushButton:hover { background: #0369a1; }
            """)
            self.lbl_log_metrics.setText(f"Tổng mẫu: {sample_count} ({elapsed_sec:.1f}s)")
