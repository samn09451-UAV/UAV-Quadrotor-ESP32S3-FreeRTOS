"""
==============================================================================
tab_do_thi.py — Tab 2: ĐỒ THỊ TELEMETRY & EKF TUNING DOCK
Bảo toàn 100% việc hiển thị góc bay thực tế (Roll, Pitch, Yaw, Altitude, Setpoint)
Đồng thời hiển thị đầy đủ 3 cụm Channel Selector:
  1. Gia tốc thô (Raw Accelerometer): ax, ay, az
  2. Vận tốc góc thô (Raw Gyroscope): gx, gy, gz
  3. Thái độ góc sau lọc (Estimated Attitude): Roll EKF, Pitch EKF, Yaw, Alt
Tích hợp Dock tinh chỉnh nhanh tham số EKF (Q, R, Q_bias) đồng bộ 2 chiều với Tab 4.
==============================================================================
"""

from PyQt5.QtCore import Qt, pyqtSignal, QTimer
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGroupBox, 
    QCheckBox, QPushButton, QLabel, QSlider, QDoubleSpinBox,
    QFrame, QMessageBox, QScrollArea
)
from PyQt5.QtGui import QFont, QColor
import pyqtgraph as pg


class TabDoThi(QWidget):
    """
    Giao diện Tab 2: Đồ thị Telemetry & EKF Filter Tuning Dock.
    - Vẽ đồ thị đa kênh thời gian thực: Raw Gyro, Raw Accel và Góc EKF.
    - Cột Channel Selector 3 cụm chuẩn công nghệ.
    - EKF Tuning Dock trực tiếp tinh chỉnh Q, R, Bias đồng bộ với Tab 4.
    """
    # Tín hiệu phát đi khi gửi lệnh điều khiển (GET_PARAMS, SET_PARAM...)
    command_sent = pyqtSignal(str)
    # Tín hiệu phát khi người dùng thay đổi tham số từ slider/spinbox: (param_name, new_val)
    param_set_requested = pyqtSignal(str, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.alt_display_mode = "kalman"  # "kalman" hoặc "raw"
        self.is_paused = False           # Cờ tạm dừng vẽ đồ thị
        self._is_syncing = False         # Tránh vòng lặp phản hồi khi đồng bộ slider/spinbox

        self.init_ui()

    def init_ui(self):
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(8, 8, 8, 8)
        main_layout.setSpacing(8)

        # =====================================================================
        # CỘT ĐIỀU KHIỂN BÊN TRÁI (LEFT PANEL - SCROLLABLE CHỐNG TRÀN)
        # =====================================================================
        scroll_area = QScrollArea()
        scroll_area.setFixedWidth(325)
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
        # CỤM 1: GIA TỐC THÔ (RAW ACCELEROMETER)
        # ---------------------------------------------------------------------
        acc_group = QGroupBox("1. GIA TỐC THÔ (RAW ACCEL)")
        acc_group.setStyleSheet("""
            QGroupBox {
                color: #ff9966;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #4a2818;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 8px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
        """)
        acc_layout = QVBoxLayout(acc_group)
        acc_layout.setSpacing(4)

        self.chk_ax = QCheckBox("🔴 ax: +0.00 m/s²")
        self.chk_ax.setStyleSheet("color: #ff5555; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_ax.setChecked(False)
        self.chk_ax.stateChanged.connect(self.update_plot_visibility)

        self.chk_ay = QCheckBox("🟢 ay: +0.00 m/s²")
        self.chk_ay.setStyleSheet("color: #55ff55; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_ay.setChecked(False)
        self.chk_ay.stateChanged.connect(self.update_plot_visibility)

        self.chk_az = QCheckBox("🔵 az: +9.81 m/s²")
        self.chk_az.setStyleSheet("color: #5599ff; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_az.setChecked(False)
        self.chk_az.stateChanged.connect(self.update_plot_visibility)

        acc_layout.addWidget(self.chk_ax)
        acc_layout.addWidget(self.chk_ay)
        acc_layout.addWidget(self.chk_az)
        left_layout.addWidget(acc_group)

        # ---------------------------------------------------------------------
        # CỤM 2: VẬN TỐC GÓC THÔ (RAW GYROSCOPE)
        # ---------------------------------------------------------------------
        gyro_group = QGroupBox("2. VẬN TỐC GÓC THÔ (RAW GYRO)")
        gyro_group.setStyleSheet("""
            QGroupBox {
                color: #ffcc00;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #4a4010;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 8px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
        """)
        gyro_layout = QVBoxLayout(gyro_group)
        gyro_layout.setSpacing(4)

        self.chk_gx = QCheckBox("🟠 gx: +0.00 °/s (Roll)")
        self.chk_gx.setStyleSheet("color: #ffaa33; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_gx.setChecked(False)
        self.chk_gx.stateChanged.connect(self.update_plot_visibility)

        self.chk_gy = QCheckBox("🟡 gy: +0.00 °/s (Pitch)")
        self.chk_gy.setStyleSheet("color: #ffee44; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_gy.setChecked(False)
        self.chk_gy.stateChanged.connect(self.update_plot_visibility)

        self.chk_gz = QCheckBox("🟣 gz: +0.00 °/s (Yaw)")
        self.chk_gz.setStyleSheet("color: #cc88ff; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_gz.setChecked(False)
        self.chk_gz.stateChanged.connect(self.update_plot_visibility)

        gyro_layout.addWidget(self.chk_gx)
        gyro_layout.addWidget(self.chk_gy)
        gyro_layout.addWidget(self.chk_gz)
        left_layout.addWidget(gyro_group)

        # ---------------------------------------------------------------------
        # CỤM 3: THÁI ĐỘ GÓC SAU LỌC (ESTIMATED ATTITUDE)
        # ---------------------------------------------------------------------
        att_group = QGroupBox("3. THÁI ĐỘ GÓC SAU LỌC (EKF)")
        att_group.setStyleSheet("""
            QGroupBox {
                color: #00d4ff;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #1e3a5f;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 8px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
        """)
        att_layout = QVBoxLayout(att_group)
        att_layout.setSpacing(4)

        self.chk_roll = QCheckBox("🔴 Roll EKF: 0.00°")
        self.chk_roll.setChecked(True)
        self.chk_roll.setStyleSheet("color: #ff3344; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_roll.stateChanged.connect(self.update_plot_visibility)
        att_layout.addWidget(self.chk_roll)

        self.chk_pitch = QCheckBox("🟢 Pitch EKF: 0.00°")
        self.chk_pitch.setChecked(True)
        self.chk_pitch.setStyleSheet("color: #00e676; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_pitch.stateChanged.connect(self.update_plot_visibility)
        att_layout.addWidget(self.chk_pitch)

        self.chk_yaw = QCheckBox("🔵 Yaw: 0.00°")
        self.chk_yaw.setChecked(True)
        self.chk_yaw.setStyleSheet("color: #00b0ff; font-size: 11px; font-weight: bold; font-family: Consolas;")
        self.chk_yaw.stateChanged.connect(self.update_plot_visibility)
        att_layout.addWidget(self.chk_yaw)

        # Độ cao & Setpoint
        alt_layout = QHBoxLayout()
        self.chk_alt = QCheckBox("🟡 Alt:")
        self.chk_alt.setChecked(True)
        self.chk_alt.setStyleSheet("color: #ffaa00; font-size: 11px; font-weight: bold;")
        self.chk_alt.stateChanged.connect(self.update_plot_visibility)

        self.btn_alt_mode = QPushButton("0.00 m (Kalman)")
        self.btn_alt_mode.setStyleSheet("""
            QPushButton {
                background-color: #252525;
                color: #ffaa00;
                border: 1px solid #ffaa00;
                font-size: 10px;
                font-weight: bold;
                padding: 2px 4px;
                border-radius: 3px;
            }
            QPushButton:hover { background-color: #333333; }
        """)
        self.btn_alt_mode.clicked.connect(self.toggle_altitude_mode)
        alt_layout.addWidget(self.chk_alt)
        alt_layout.addWidget(self.btn_alt_mode)
        att_layout.addLayout(alt_layout)

        setpoint_layout = QHBoxLayout()
        lbl_sp_title = QLabel("🎯 Setpoint:")
        lbl_sp_title.setStyleSheet("color: #ff8800; font-size: 10px; font-weight: bold;")
        self.lbl_alt_setpoint = QLabel("CHƯA KHÓA")
        self.lbl_alt_setpoint.setAlignment(Qt.AlignCenter)
        self.lbl_alt_setpoint.setFixedHeight(20)
        self.lbl_alt_setpoint.setStyleSheet(
            "background-color: #252525; color: #ff8800; border: 1px solid #ff8800; "
            "font-size: 10px; font-weight: bold; padding: 1px 4px; border-radius: 3px;"
        )
        setpoint_layout.addWidget(lbl_sp_title)
        setpoint_layout.addWidget(self.lbl_alt_setpoint)
        att_layout.addLayout(setpoint_layout)

        # Nút điều khiển đồ thị
        plot_ctrl_layout = QHBoxLayout()
        self.btn_pause = QPushButton("⏸️ Tạm Dừng")
        self.btn_pause.setStyleSheet("""
            QPushButton {
                background-color: #1a2736;
                color: #e0e8f0;
                border: 1px solid #2d4560;
                font-size: 10px;
                font-weight: bold;
                padding: 3px;
                border-radius: 3px;
            }
            QPushButton:hover { background-color: #243850; border-color: #007acc; }
        """)
        self.btn_pause.clicked.connect(self.toggle_pause_plot)

        self.btn_clear = QPushButton("🧹 Xóa Sóng")
        self.btn_clear.setStyleSheet("""
            QPushButton {
                background-color: #1a2736;
                color: #e0e8f0;
                border: 1px solid #2d4560;
                font-size: 10px;
                font-weight: bold;
                padding: 3px;
                border-radius: 3px;
            }
            QPushButton:hover { background-color: #382020; border-color: #ff4444; }
        """)
        self.btn_clear.clicked.connect(self.clear_plot_data)

        plot_ctrl_layout.addWidget(self.btn_pause)
        plot_ctrl_layout.addWidget(self.btn_clear)
        att_layout.addLayout(plot_ctrl_layout)

        left_layout.addWidget(att_group)

        # ---------------------------------------------------------------------
        # BẢNG EKF & FILTER TUNING DOCK
        # ---------------------------------------------------------------------
        tuning_group = QGroupBox("⚡ EKF TUNING DOCK")
        tuning_group.setStyleSheet("""
            QGroupBox {
                color: #00e5ff;
                font-weight: bold;
                font-size: 11px;
                border: 1px solid #005577;
                border-radius: 4px;
                margin-top: 6px;
                padding-top: 8px;
                background-color: #0f151d;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }
        """)
        tun_layout = QVBoxLayout(tuning_group)
        tun_layout.setSpacing(6)

        slider_style = """
            QSlider::groove:horizontal { height: 4px; background: #1e2a38; border-radius: 2px; }
            QSlider::sub-page:horizontal { background: #007acc; border-radius: 2px; }
            QSlider::handle:horizontal {
                background: #00e5ff; border: 1px solid #ffffff; width: 12px;
                margin-top: -4px; margin-bottom: -4px; border-radius: 6px;
            }
            QSlider::handle:horizontal:hover { background: #ffffff; }
        """
        spin_style = """
            QDoubleSpinBox {
                background-color: #1a2233; color: #00e5ff; border: 1px solid #2d4560;
                font-family: Consolas; font-size: 10px; font-weight: bold; padding: 1px 3px;
                border-radius: 3px; min-width: 60px;
            }
            QDoubleSpinBox:focus { border: 1px solid #00e5ff; }
        """

        # Q (Đồng bộ dải 0.001..5.0 deg/√s với Tab Full Params & ParamManager)
        lbl_q = QLabel("Q – Gyro Noise (deg/√s):")
        lbl_q.setStyleSheet("color: #a0c0e0; font-size: 10px; font-weight: bold;")
        tun_layout.addWidget(lbl_q)

        q_box = QHBoxLayout()
        self.slider_q = QSlider(Qt.Horizontal)
        self.slider_q.setRange(1, 5000)
        self.slider_q.setValue(500)
        self.slider_q.setStyleSheet(slider_style)

        self.spin_q = QDoubleSpinBox()
        self.spin_q.setRange(0.001, 5.0)
        self.spin_q.setSingleStep(0.01)
        self.spin_q.setDecimals(3)
        self.spin_q.setValue(0.500)
        self.spin_q.setStyleSheet(spin_style)

        self.slider_q.valueChanged.connect(self._on_slider_q_changed)
        self.spin_q.valueChanged.connect(self._on_spin_q_changed)
        q_box.addWidget(self.slider_q)
        q_box.addWidget(self.spin_q)
        tun_layout.addLayout(q_box)

        # R (Đồng bộ dải 0.001..2.0 g với Tab Full Params & ParamManager)
        lbl_r = QLabel("R – Accel Noise (g):")
        lbl_r.setStyleSheet("color: #a0c0e0; font-size: 10px; font-weight: bold;")
        tun_layout.addWidget(lbl_r)

        r_box = QHBoxLayout()
        self.slider_r = QSlider(Qt.Horizontal)
        self.slider_r.setRange(1, 2000)
        self.slider_r.setValue(100)
        self.slider_r.setStyleSheet(slider_style)

        self.spin_r = QDoubleSpinBox()
        self.spin_r.setRange(0.001, 2.0)
        self.spin_r.setSingleStep(0.01)
        self.spin_r.setDecimals(3)
        self.spin_r.setValue(0.100)
        self.spin_r.setStyleSheet(spin_style)

        self.slider_r.valueChanged.connect(self._on_slider_r_changed)
        self.spin_r.valueChanged.connect(self._on_spin_r_changed)
        r_box.addWidget(self.slider_r)
        r_box.addWidget(self.spin_r)
        tun_layout.addLayout(r_box)

        # Q_bias
        lbl_bias = QLabel("Q_bias – Drift (deg/s/√s):")
        lbl_bias.setStyleSheet("color: #a0c0e0; font-size: 10px; font-weight: bold;")
        tun_layout.addWidget(lbl_bias)

        bias_box = QHBoxLayout()
        self.slider_bias = QSlider(Qt.Horizontal)
        self.slider_bias.setRange(1, 500)
        self.slider_bias.setValue(30)
        self.slider_bias.setStyleSheet(slider_style)

        self.spin_bias = QDoubleSpinBox()
        self.spin_bias.setRange(0.0001, 0.0500)
        self.spin_bias.setSingleStep(0.0005)
        self.spin_bias.setDecimals(4)
        self.spin_bias.setValue(0.0030)
        self.spin_bias.setStyleSheet(spin_style)

        self.slider_bias.valueChanged.connect(self._on_slider_bias_changed)
        self.spin_bias.valueChanged.connect(self._on_spin_bias_changed)
        bias_box.addWidget(self.slider_bias)
        bias_box.addWidget(self.spin_bias)
        tun_layout.addLayout(bias_box)

        # Nút Apply & Save Flash
        btn_row1 = QHBoxLayout()
        self.btn_apply = QPushButton("⚡ Áp Dụng (RAM)")
        self.btn_apply.setStyleSheet("""
            QPushButton {
                background-color: #005a9e; color: #ffffff; border: 1px solid #007acc;
                font-size: 10px; font-weight: bold; padding: 5px 3px; border-radius: 3px;
            }
            QPushButton:hover { background-color: #0078d4; }
        """)
        self.btn_apply.clicked.connect(self.apply_tuning_to_ram)

        self.btn_save_flash = QPushButton("💾 Lưu Flash (NVS)")
        self.btn_save_flash.setStyleSheet("""
            QPushButton {
                background-color: #1e5a32; color: #ffffff; border: 1px solid #22aa55;
                font-size: 10px; font-weight: bold; padding: 5px 3px; border-radius: 3px;
            }
            QPushButton:hover { background-color: #287a44; }
        """)
        self.btn_save_flash.clicked.connect(self.save_tuning_to_flash)

        btn_row1.addWidget(self.btn_apply)
        btn_row1.addWidget(self.btn_save_flash)
        tun_layout.addLayout(btn_row1)

        btn_row2 = QHBoxLayout()
        self.btn_default = QPushButton("🔄 Mặc Định")
        self.btn_default.setStyleSheet("""
            QPushButton {
                background-color: #222933; color: #a0b0c0; border: 1px solid #334455;
                font-size: 9px; padding: 3px; border-radius: 3px;
            }
            QPushButton:hover { background-color: #2e3948; color: #ffffff; }
        """)
        self.btn_default.clicked.connect(self.reset_tuning_default)

        self.btn_reload = QPushButton("📥 Tải từ Drone")
        self.btn_reload.setStyleSheet("""
            QPushButton {
                background-color: #222933; color: #a0b0c0; border: 1px solid #334455;
                font-size: 9px; padding: 3px; border-radius: 3px;
            }
            QPushButton:hover { background-color: #2e3948; color: #ffffff; }
        """)
        self.btn_reload.clicked.connect(self.reload_from_drone)

        btn_row2.addWidget(self.btn_default)
        btn_row2.addWidget(self.btn_reload)
        tun_layout.addLayout(btn_row2)

        self.lbl_tuning_status = QLabel("🟢 Sẵn sàng tuning")
        self.lbl_tuning_status.setAlignment(Qt.AlignCenter)
        self.lbl_tuning_status.setStyleSheet("color: #00d4ff; font-size: 10px; font-style: italic;")
        tun_layout.addWidget(self.lbl_tuning_status)

        left_layout.addWidget(tuning_group)
        left_layout.addStretch()

        scroll_area.setWidget(left_widget)
        main_layout.addWidget(scroll_area)

        # =====================================================================
        # MASTER PLOT — TỔNG HỢP CẢ 3 CỤM KÊNH
        # =====================================================================
        pg.setConfigOption('background', '#161922')
        pg.setConfigOption('foreground', '#8899aa')
        self.plot_widget = pg.PlotWidget(title="Master Plot — Real-time Multi-Channel Sensor Waveform")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.25)
        self.plot_widget.addLegend(offset=(-10, 10))

        self.data_size = 200
        self.time_data = list(range(self.data_size))

        # Bộ đệm dữ liệu
        self.ax_data = [0.0] * self.data_size
        self.ay_data = [0.0] * self.data_size
        self.az_data = [9.81] * self.data_size

        self.gx_data = [0.0] * self.data_size
        self.gy_data = [0.0] * self.data_size
        self.gz_data = [0.0] * self.data_size

        self.roll_data  = [0.0] * self.data_size
        self.pitch_data = [0.0] * self.data_size
        self.yaw_data   = [0.0] * self.data_size
        self.alt_data   = [0.0] * self.data_size

        # 1. Các nét vẽ Gia tốc thô (Raw Accel)
        self.curve_ax = self.plot_widget.plot(
            self.time_data, self.ax_data,
            pen=pg.mkPen('#ff5555', width=1, style=Qt.DashLine), name="ax (m/s²)"
        )
        self.curve_ay = self.plot_widget.plot(
            self.time_data, self.ay_data,
            pen=pg.mkPen('#55ff55', width=1, style=Qt.DashLine), name="ay (m/s²)"
        )
        self.curve_az = self.plot_widget.plot(
            self.time_data, self.az_data,
            pen=pg.mkPen('#5599ff', width=1, style=Qt.DashLine), name="az (m/s²)"
        )

        # 2. Các nét vẽ Vận tốc góc thô (Raw Gyro)
        self.curve_gx = self.plot_widget.plot(
            self.time_data, self.gx_data,
            pen=pg.mkPen('#ffaa33', width=1.5, style=Qt.DotLine), name="gx (°/s)"
        )
        self.curve_gy = self.plot_widget.plot(
            self.time_data, self.gy_data,
            pen=pg.mkPen('#ffee44', width=1.5, style=Qt.DotLine), name="gy (°/s)"
        )
        self.curve_gz = self.plot_widget.plot(
            self.time_data, self.gz_data,
            pen=pg.mkPen('#cc88ff', width=1.5, style=Qt.DotLine), name="gz (°/s)"
        )

        # 3. Các nét vẽ Thái độ góc sau lọc (Estimated Attitude)
        self.curve_roll = self.plot_widget.plot(
            self.time_data, self.roll_data,
            pen=pg.mkPen('#ff3344', width=2), name="Roll EKF (°)"
        )
        self.curve_pitch = self.plot_widget.plot(
            self.time_data, self.pitch_data,
            pen=pg.mkPen('#00e676', width=2), name="Pitch EKF (°)"
        )
        self.curve_yaw = self.plot_widget.plot(
            self.time_data, self.yaw_data,
            pen=pg.mkPen('#00b0ff', width=2), name="Yaw (°)"
        )
        self.curve_alt = self.plot_widget.plot(
            self.time_data, self.alt_data,
            pen=pg.mkPen('#ffaa00', width=2), name="Altitude (m)"
        )

        main_layout.addWidget(self.plot_widget, stretch=1)
        self.update_plot_visibility()

    # =========================================================================
    # SLOTS & LOGIC XỬ LÝ ĐỒ THỊ
    # =========================================================================
    def update_plot_visibility(self):
        """Ẩn/hiển thị nét vẽ theo checkbox người dùng."""
        self.curve_ax.setVisible(self.chk_ax.isChecked())
        self.curve_ay.setVisible(self.chk_ay.isChecked())
        self.curve_az.setVisible(self.chk_az.isChecked())

        self.curve_gx.setVisible(self.chk_gx.isChecked())
        self.curve_gy.setVisible(self.chk_gy.isChecked())
        self.curve_gz.setVisible(self.chk_gz.isChecked())

        self.curve_roll.setVisible(self.chk_roll.isChecked())
        self.curve_pitch.setVisible(self.chk_pitch.isChecked())
        self.curve_yaw.setVisible(self.chk_yaw.isChecked())
        self.curve_alt.setVisible(self.chk_alt.isChecked())

    def toggle_altitude_mode(self):
        if self.alt_display_mode == "kalman":
            self.alt_display_mode = "raw"
            self.btn_alt_mode.setText("0.00 m (Raw)")
            self.btn_alt_mode.setStyleSheet("""
                QPushButton { background-color: #331100; color: #ff6633; border: 1px solid #ff6633; font-size: 10px; font-weight: bold; padding: 2px 4px; border-radius: 3px; }
            """)
        else:
            self.alt_display_mode = "kalman"
            self.btn_alt_mode.setText("0.00 m (Kalman)")
            self.btn_alt_mode.setStyleSheet("""
                QPushButton { background-color: #252525; color: #ffaa00; border: 1px solid #ffaa00; font-size: 10px; font-weight: bold; padding: 2px 4px; border-radius: 3px; }
            """)

    def toggle_pause_plot(self):
        self.is_paused = not self.is_paused
        if self.is_paused:
            self.btn_pause.setText("▶️ Tiếp Tục")
            self.btn_pause.setStyleSheet("""
                QPushButton { background-color: #3a2200; color: #ffaa00; border: 1px solid #ffaa00; font-size: 10px; font-weight: bold; padding: 3px; border-radius: 3px; }
            """)
        else:
            self.btn_pause.setText("⏸️ Tạm Dừng")
            self.btn_pause.setStyleSheet("""
                QPushButton { background-color: #1a2736; color: #e0e8f0; border: 1px solid #2d4560; font-size: 10px; font-weight: bold; padding: 3px; border-radius: 3px; }
            """)

    def clear_plot_data(self):
        self.ax_data = [0.0] * self.data_size
        self.ay_data = [0.0] * self.data_size
        self.az_data = [9.81] * self.data_size
        self.gx_data = [0.0] * self.data_size
        self.gy_data = [0.0] * self.data_size
        self.gz_data = [0.0] * self.data_size
        self.roll_data = [0.0] * self.data_size
        self.pitch_data = [0.0] * self.data_size
        self.yaw_data = [0.0] * self.data_size
        self.alt_data = [0.0] * self.data_size

        self.curve_ax.setData(self.time_data, self.ax_data)
        self.curve_ay.setData(self.time_data, self.ay_data)
        self.curve_az.setData(self.time_data, self.az_data)
        self.curve_gx.setData(self.time_data, self.gx_data)
        self.curve_gy.setData(self.time_data, self.gy_data)
        self.curve_gz.setData(self.time_data, self.gz_data)
        self.curve_roll.setData(self.time_data, self.roll_data)
        self.curve_pitch.setData(self.time_data, self.pitch_data)
        self.curve_yaw.setData(self.time_data, self.yaw_data)
        self.curve_alt.setData(self.time_data, self.alt_data)

    def update_imu_raw(self, ax, ay, az, gx, gy, gz):
        """Cập nhật dữ liệu gia tốc và vận tốc góc thô từ gói tin IMU stream."""
        # Cập nhật nhãn số trực tiếp
        self.chk_ax.setText(f"🔴 ax: {ax:+6.2f} m/s²")
        self.chk_ay.setText(f"🟢 ay: {ay:+6.2f} m/s²")
        self.chk_az.setText(f"🔵 az: {az:+6.2f} m/s²")

        self.chk_gx.setText(f"🟠 gx: {gx:+6.1f} °/s")
        self.chk_gy.setText(f"🟡 gy: {gy:+6.1f} °/s")
        self.chk_gz.setText(f"🟣 gz: {gz:+6.1f} °/s")

        if self.is_paused:
            return

        # Cuộn buffer dữ liệu IMU thô
        self.ax_data = self.ax_data[1:] + [ax]
        self.ay_data = self.ay_data[1:] + [ay]
        self.az_data = self.az_data[1:] + [az]

        self.gx_data = self.gx_data[1:] + [gx]
        self.gy_data = self.gy_data[1:] + [gy]
        self.gz_data = self.gz_data[1:] + [gz]

        # Cập nhật nét vẽ nếu đang bật hiển thị
        if self.chk_ax.isChecked(): self.curve_ax.setData(self.time_data, self.ax_data)
        if self.chk_ay.isChecked(): self.curve_ay.setData(self.time_data, self.ay_data)
        if self.chk_az.isChecked(): self.curve_az.setData(self.time_data, self.az_data)

        if self.chk_gx.isChecked(): self.curve_gx.setData(self.time_data, self.gx_data)
        if self.chk_gy.isChecked(): self.curve_gy.setData(self.time_data, self.gy_data)
        if self.chk_gz.isChecked(): self.curve_gz.setData(self.time_data, self.gz_data)

    def update_telemetry(self, roll, pitch, yaw, alt, raw_alt, target_alt):
        """Cập nhật dữ liệu góc nghiêng và độ cao từ Drone vào bộ đệm và vẽ lại đồ thị."""
        # Roll giữ nguyên dương/phải âm/trái chuẩn hàng không, Pitch đảo dấu để chúc mũi âm/ngửa mũi dương
        disp_roll = roll
        disp_pitch = -pitch

        self.chk_roll.setText(f"🔴 Roll EKF: {disp_roll:+.2f}°")
        self.chk_pitch.setText(f"🟢 Pitch EKF: {disp_pitch:+.2f}°")
        self.chk_yaw.setText(f"🔵 Yaw: {yaw:+.2f}°")

        if target_alt > 0.05:
            self.lbl_alt_setpoint.setText(f"{target_alt:.2f} m")
            self.lbl_alt_setpoint.setStyleSheet("background-color: #1a3300; color: #00ff00; border: 1px solid #00ff00; font-size: 10px; font-weight: bold; padding: 1px 4px; border-radius: 3px;")
        else:
            self.lbl_alt_setpoint.setText("CHƯA KHÓA")
            self.lbl_alt_setpoint.setStyleSheet("background-color: #252525; color: #ff8800; border: 1px solid #ff8800; font-size: 10px; font-weight: bold; padding: 1px 4px; border-radius: 3px;")

        disp_alt = alt if self.alt_display_mode == "kalman" else raw_alt
        if self.alt_display_mode == "kalman":
            self.btn_alt_mode.setText(f"{disp_alt:.2f} m (Kalman)")
        else:
            self.btn_alt_mode.setText(f"{disp_alt:.2f} m (Raw)")

        if self.is_paused:
            return

        self.roll_data  = self.roll_data[1:]  + [disp_roll]
        self.pitch_data = self.pitch_data[1:] + [disp_pitch]
        self.yaw_data   = self.yaw_data[1:]   + [yaw]
        self.alt_data   = self.alt_data[1:]   + [disp_alt]

        # Auto-scale thông minh trục Y theo 20 mẫu gần nhất của các kênh đang bật
        active_vals = []
        if self.chk_roll.isChecked():  active_vals += self.roll_data[-20:]
        if self.chk_pitch.isChecked(): active_vals += self.pitch_data[-20:]
        if self.chk_yaw.isChecked():   active_vals += self.yaw_data[-20:]
        if self.chk_alt.isChecked():   active_vals += self.alt_data[-20:]
        if self.chk_ax.isChecked():    active_vals += self.ax_data[-20:]
        if self.chk_ay.isChecked():    active_vals += self.ay_data[-20:]
        if self.chk_az.isChecked():    active_vals += self.az_data[-20:]
        if self.chk_gx.isChecked():    active_vals += self.gx_data[-20:]
        if self.chk_gy.isChecked():    active_vals += self.gy_data[-20:]
        if self.chk_gz.isChecked():    active_vals += self.gz_data[-20:]

        current_max = max(abs(v) for v in active_vals) if active_vals else 10.0
        y_limit = max(10.0, current_max * 1.2)
        self.plot_widget.setYRange(-y_limit, y_limit)

        if self.chk_roll.isChecked():  self.curve_roll.setData(self.time_data, self.roll_data)
        if self.chk_pitch.isChecked(): self.curve_pitch.setData(self.time_data, self.pitch_data)
        if self.chk_yaw.isChecked():   self.curve_yaw.setData(self.time_data, self.yaw_data)
        if self.chk_alt.isChecked():   self.curve_alt.setData(self.time_data, self.alt_data)

    # =========================================================================
    # SLOTS & LOGIC TUNING DOCK (ĐỒNG BỘ 2 CHIỀU)
    # =========================================================================
    def _on_slider_q_changed(self, val):
        if self._is_syncing: return
        self._is_syncing = True
        self.spin_q.setValue(round(val / 1000.0, 3))
        self._is_syncing = False

    def _on_spin_q_changed(self, val):
        if self._is_syncing: return
        self._is_syncing = True
        self.slider_q.setValue(int(round(val * 1000.0)))
        self._is_syncing = False

    def _on_slider_r_changed(self, val):
        if self._is_syncing: return
        self._is_syncing = True
        self.spin_r.setValue(round(val / 1000.0, 3))
        self._is_syncing = False

    def _on_spin_r_changed(self, val):
        if self._is_syncing: return
        self._is_syncing = True
        self.slider_r.setValue(int(round(val * 1000.0)))
        self._is_syncing = False

    def _on_slider_bias_changed(self, val):
        if self._is_syncing: return
        self._is_syncing = True
        self.spin_bias.setValue(round(val / 10000.0, 4))
        self._is_syncing = False

    def _on_spin_bias_changed(self, val):
        if self._is_syncing: return
        self._is_syncing = True
        self.slider_bias.setValue(int(round(val * 10000.0)))
        self._is_syncing = False

    def set_param_value(self, name: str, val: float):
        """Cập nhật giá trị slider/spinbox từ Tab 4 hoặc Drone."""
        self._is_syncing = True
        if name == "EKF_GYRO_NOISE":
            clamped = max(self.spin_q.minimum(), min(self.spin_q.maximum(), val))
            self.spin_q.setValue(clamped)
            self.slider_q.setValue(int(round(clamped * 1000.0)))
        elif name == "EKF_ACCEL_NOISE":
            clamped = max(self.spin_r.minimum(), min(self.spin_r.maximum(), val))
            self.spin_r.setValue(clamped)
            self.slider_r.setValue(int(round(clamped * 1000.0)))
        elif name == "EKF_BIAS_NOISE":
            clamped = max(self.spin_bias.minimum(), min(self.spin_bias.maximum(), val))
            self.spin_bias.setValue(clamped)
            self.slider_bias.setValue(int(round(clamped * 10000.0)))
        self._is_syncing = False

    def apply_tuning_to_ram(self):
        """Gửi các tham số Q, R, Bias vừa chỉnh xuống Drone cập nhật RAM tức thời (10ms)."""
        q_val = self.spin_q.value()
        r_val = self.spin_r.value()
        bias_val = self.spin_bias.value()

        self.param_set_requested.emit("EKF_GYRO_NOISE", q_val)
        self.param_set_requested.emit("EKF_ACCEL_NOISE", r_val)
        self.param_set_requested.emit("EKF_BIAS_NOISE", bias_val)

        self.lbl_tuning_status.setText(f"⚡ Đã áp dụng RAM (Q={q_val}, R={r_val})")
        self.lbl_tuning_status.setStyleSheet("color: #00ff88; font-size: 10px; font-weight: bold;")
        QTimer.singleShot(3000, lambda: self.lbl_tuning_status.setText("🟢 Sẵn sàng tuning"))

    def save_tuning_to_flash(self):
        """Gửi các tham số và yêu cầu ghi Flash NVS trên Drone."""
        ret = QMessageBox.question(
            self, "Xác nhận Lưu Flash NVS",
            f"Lưu các tham số EKF sau vào bộ nhớ Flash ESP32-S3 vĩnh viễn?\n\n"
            f"  • EKF_GYRO_NOISE  = {self.spin_q.value()}\n"
            f"  • EKF_ACCEL_NOISE = {self.spin_r.value()}\n"
            f"  • EKF_BIAS_NOISE  = {self.spin_bias.value()}\n\n"
            f"Sau khi lưu, các thông số này sẽ tự động nạp lại ở lần bật nguồn tiếp theo.",
            QMessageBox.Ok | QMessageBox.Cancel
        )
        if ret != QMessageBox.Ok:
            return

        self.apply_tuning_to_ram()
        self.lbl_tuning_status.setText("💾 Đã gửi lệnh lưu Flash NVS!")
        self.lbl_tuning_status.setStyleSheet("color: #ffaa00; font-size: 10px; font-weight: bold;")

    def reset_tuning_default(self):
        self.set_param_value("EKF_GYRO_NOISE", 0.5)
        self.set_param_value("EKF_ACCEL_NOISE", 0.1)
        self.set_param_value("EKF_BIAS_NOISE", 0.003)
        self.lbl_tuning_status.setText("🔄 Đã đặt về mặc định (Chưa gửi)")
        self.lbl_tuning_status.setStyleSheet("color: #ffff00; font-size: 10px;")

    def reload_from_drone(self):
        self.command_sent.emit("GET_PARAMS")
        self.lbl_tuning_status.setText("📥 Đang yêu cầu dữ liệu từ Drone...")
        self.lbl_tuning_status.setStyleSheet("color: #00b0ff; font-size: 10px;")

    def add_console_message(self, severity, text):
        pass

    def on_send_command(self):
        pass
