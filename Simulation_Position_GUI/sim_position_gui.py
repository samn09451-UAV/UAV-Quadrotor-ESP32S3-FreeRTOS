# -*- coding: utf-8 -*-
"""
=============================================================================
  GIAO DIỆN MÔ PHỎNG & KIỂM THỬ THUẬT TOÁN KALMAN 2D VỊ TRÍ & VẬN TỐC (v1.5)
  Nâng cấp: Mô phỏng đầy đủ các kịch bản VỆ TINH GPS (Sats, HDOP, Fix Type, Failsafe)
=============================================================================

TÍNH NĂNG NỔI BẬT:
1. Mô phỏng động học Drone 2D mặt phẳng ngang (Trục Dọc - North, Trục Ngang - East).
2. Tái hiện 100% thuật toán C++ Kalman2D_Position v1.5 (3 trạng thái: p, v, b).
3. MÔ PHỎNG ĐA DẠNG SỐ LƯỢNG VỆ TINH:
   - Ngoài trời thông thoáng (>10 sats, 3D Fix, HDOP < 1.0, PosHold mượt mà).
   - Vệ tinh yếu (5-6 sats, HDOP ~ 2.5, sai số tăng, GPS bắt đầu trôi).
   - Thiếu vệ tinh (<6 sats, 2D Fix, HDOP > 3.5): FC tự động ngắt nhận GPS bẩn,
     chuyển sang Failsafe AltHold & Dead-Reckoning bằng IMU.
   - Mất tín hiệu hoàn toàn (0-2 sats, No Fix).
4. Đồ thị trực quan thời gian thực (pyqtgraph):
   - Vị trí, Vận tốc, Bias gia tốc tự học.
   - Bản đồ 2D Top-down Arena với vệt đường bay.
5. Bộ đánh giá tự động: Chấm điểm 5 tiêu chí kỹ thuật chuẩn xác.
"""

import sys
import math
import random
import numpy as np
from collections import deque

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QPushButton, QLabel, QSlider, QCheckBox, QGroupBox,
    QRadioButton, QButtonGroup, QFrame, QSplitter, QStatusBar, QProgressBar
)
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont, QColor, QKeyEvent
import pyqtgraph as pg

# =============================================================================
# 1. BẢN DỊCH 1:1 CỦA THUẬT TOÁN C++ Kalman2D_Position (v1.5)
# =============================================================================
class Kalman2D_Position:
    def __init__(self, q_accel=0.5, r_gps_pos=2.25, r_gps_vel=0.04):
        self._Q = q_accel
        self._Rpos = r_gps_pos
        self._Rvel = r_gps_vel
        self._gatePos = 5.0
        self.reset()

    def reset(self):
        self._p = 0.0  # Vị trí (m)
        self._v = 0.0  # Vận tốc (m/s)
        self._b = 0.0  # Bias gia tốc (m/s²)

        # Ma trận hiệp phương sai P (3x3 đối xứng)
        self._P00 = 10.0; self._P01 = 0.0; self._P02 = 0.0
        self._P11 =  1.0; self._P12 = 0.0
        self._P22 =  0.1

        self._consecutiveGateFail = 0
        self.last_gate_rejected = False

    def setR(self, r_pos, r_vel):
        self._Rpos = r_pos
        self._Rvel = r_vel

    def predict(self, accel, dt):
        dt2 = dt * dt
        dt3 = dt2 * dt

        # Bù bias gia tốc đã ước lượng
        a_eff = accel - self._b

        # Dự báo trạng thái động học
        self._p += self._v * dt + 0.5 * a_eff * dt2
        self._v += a_eff * dt

        # Lan truyền ma trận hiệp phương sai P_new = F*P*F^T + Q
        p00 = self._P00; p01 = self._P01; p02 = self._P02
        p11 = self._P11; p12 = self._P12
        p22 = self._P22

        # Bước A: FP = F * P
        FP00 = p00 + dt*p01 - (dt2/2.0)*p02
        FP01 = p01 + dt*p11 - (dt2/2.0)*p12
        FP02 = p02 + dt*p12 - (dt2/2.0)*p22

        FP10 = p01 - dt*p02
        FP11 = p11 - dt*p12
        FP12 = p12 - dt*p22

        FP20 = p02
        FP21 = p12
        FP22 = p22

        # Process noise Q đúng vật lý
        Qpp = self._Q * dt3 / 3.0
        Qpv = self._Q * dt2 / 2.0
        Qvv = self._Q * dt
        Qbb = self._Q * 0.01 * dt

        # Bước B: P_new = FP * F^T + Q
        self._P00 = FP00 + FP01*dt - FP02*(dt2/2.0) + Qpp
        self._P01 = FP01 - FP02*dt + Qpv
        self._P02 = FP02

        self._P11 = FP11 - FP12*dt + Qvv
        self._P12 = FP12

        self._P22 = FP22 + Qbb

    def _scalar_update(self, H_p, H_v, H_b, z, R):
        # A. Innovation y = z - H·x
        y = z - (H_p * self._p + H_v * self._v + H_b * self._b)

        # B. Phương sai vô hướng S = H·P·H^T + R
        PH0 = self._P00*H_p + self._P01*H_v + self._P02*H_b
        PH1 = self._P01*H_p + self._P11*H_v + self._P12*H_b
        PH2 = self._P02*H_p + self._P12*H_v + self._P22*H_b

        S = H_p*PH0 + H_v*PH1 + H_b*PH2 + R
        if S < 1e-9: return

        # C. Kalman Gain K = PH / S
        K0 = PH0 / S
        K1 = PH1 / S
        K2 = PH2 / S

        # D. Cập nhật state x = x + K*y
        self._p += K0 * y
        self._v += K1 * y
        self._b += K2 * y

        # E. Thu hẹp P = (I - K*H) * P
        self._P00 -= K0 * PH0; self._P01 -= K0 * PH1; self._P02 -= K0 * PH2
        self._P11 -= K1 * PH1; self._P12 -= K1 * PH2
        self._P22 -= K2 * PH2

        if self._P00 < 1e-6: self._P00 = 1e-6
        if self._P11 < 1e-6: self._P11 = 1e-6
        if self._P22 < 1e-9: self._P22 = 1e-9

    def update(self, gps_pos, gps_vel):
        innov = gps_pos - self._p

        # Lọc gai nhiễu vọt GPS > gate (mặc định 5m)
        if abs(innov) > self._gatePos:
            self._consecutiveGateFail += 1
            self.last_gate_rejected = True
            if self._consecutiveGateFail > 10:
                # Sau 10 lần liên tiếp (~1s), reset cứng theo GPS
                self._p = gps_pos
                self._v = gps_vel
                self._b = 0.0
                self._P00 = self._Rpos; self._P01 = 0.0; self._P02 = 0.0
                self._P11 = self._Rvel; self._P12 = 0.0
                self._P22 = 0.1
                self._consecutiveGateFail = 0
                return True
            return False

        self.last_gate_rejected = False
        self._consecutiveGateFail = 0

        # Sequential Scalar Update
        self._scalar_update(1.0, 0.0, 0.0, gps_pos, self._Rpos)
        self._scalar_update(0.0, 1.0, 0.0, gps_vel, self._Rvel)
        return True

    def get_position(self): return self._p
    def get_velocity(self): return self._v
    def get_bias(self):     return self._b


# =============================================================================
# 2. MÔ PHỎNG ĐỘNG HỌC VẬT LÝ DRONE (TRUTH MODEL)
# =============================================================================
class DronePhysics2D:
    def __init__(self):
        self.pos_n = 0.0   # Vị trí Bắc thật (m)
        self.vel_n = 0.0   # Vận tốc Bắc thật (m/s)
        self.acc_n = 0.0   # Gia tốc Bắc thật (m/s²)

        self.pos_e = 0.0   # Vị trí Đông thật (m)
        self.vel_e = 0.0   # Vận tốc Đông thật (m/s)
        self.acc_e = 0.0   # Gia tốc Đông thật (m/s²)

        self.drag = 0.8    # Hệ số cản khí động học

    def reset(self):
        self.pos_n = self.vel_n = self.acc_n = 0.0
        self.pos_e = self.vel_e = self.acc_e = 0.0

    def step(self, cmd_acc_n, cmd_acc_e, dt):
        self.acc_n = cmd_acc_n - self.drag * self.vel_n
        self.acc_e = cmd_acc_e - self.drag * self.vel_e

        self.vel_n += self.acc_n * dt
        self.vel_e += self.acc_e * dt

        self.pos_n += self.vel_n * dt
        self.pos_e += self.vel_e * dt


# =============================================================================
# 3. GIAO DIỆN CHÍNH (PYQT5 + PYQTGRAPH)
# =============================================================================
class SimulationMainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Drone Position Kalman 2D v1.5 - Satellite Quality & Failsafe Simulation")
        self.resize(1420, 920)

        # Cấu hình pyqtgraph tông màu tối sang trọng
        pg.setConfigOption('background', '#16191f')
        pg.setConfigOption('foreground', '#dcdcdc')
        pg.setConfigOption('antialias', True)

        # Khởi tạo mô hình & bộ lọc
        self.physics = DronePhysics2D()
        self.kf_north = Kalman2D_Position(q_accel=0.5, r_gps_pos=2.25, r_gps_vel=0.04)
        self.kf_east  = Kalman2D_Position(q_accel=0.5, r_gps_pos=2.25, r_gps_vel=0.04)

        # Trạng thái điều khiển
        self.key_states = {'w': False, 's': False, 'a': False, 'd': False}
        self.auto_mode = "circle"
        self.sim_time = 0.0

        # Trạng thái Vệ tinh & GPS
        self.num_sats = 14
        self.fix_type = 3     # 0: No Fix, 2: 2D Fix, 3: 3D Fix
        self.hdop = 0.85
        self.gps_quality_ok = True
        self.multipath_drift_n = 0.0
        self.multipath_drift_e = 0.0

        # Lỗi tiêm vào
        self.glitch_pos_n = 0.0
        self.glitch_pos_e = 0.0

        # GPS timing
        self.last_gps_time = 0.0
        self.gps_sample_interval = 0.1 # 10Hz

        # Ring buffers lưu dữ liệu vẽ đồ thị (300 mẫu ~ 6 giây)
        self.BUF_LEN = 300
        self.time_buf = deque(maxlen=self.BUF_LEN)
        self.true_pn_buf = deque(maxlen=self.BUF_LEN)
        self.gps_pn_buf  = deque(maxlen=self.BUF_LEN)
        self.kf_pn_buf   = deque(maxlen=self.BUF_LEN)

        self.true_pe_buf = deque(maxlen=self.BUF_LEN)
        self.gps_pe_buf  = deque(maxlen=self.BUF_LEN)
        self.kf_pe_buf   = deque(maxlen=self.BUF_LEN)

        self.true_vn_buf = deque(maxlen=self.BUF_LEN)
        self.kf_vn_buf   = deque(maxlen=self.BUF_LEN)

        self.true_bias_n_buf = deque(maxlen=self.BUF_LEN)
        self.kf_bias_n_buf   = deque(maxlen=self.BUF_LEN)

        # Vết đường bay 2D (500 mẫu)
        self.ARENA_BUF = 500
        self.arena_true_x = deque(maxlen=self.ARENA_BUF)
        self.arena_true_y = deque(maxlen=self.ARENA_BUF)
        self.arena_gps_x  = deque(maxlen=self.ARENA_BUF)
        self.arena_gps_y  = deque(maxlen=self.ARENA_BUF)
        self.arena_kf_x   = deque(maxlen=self.ARENA_BUF)
        self.arena_kf_y   = deque(maxlen=self.ARENA_BUF)

        self.latest_gps_n = 0.0
        self.latest_gps_e = 0.0

        # Xây dựng giao diện
        self._init_ui()

        # Timer mô phỏng 50Hz (dt = 0.02s)
        self.dt = 0.02
        self.timer = QTimer()
        self.timer.timeout.connect(self._physics_loop)
        self.timer.start(int(self.dt * 1000))

    def _init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setSpacing(10)

        # ---------------------------------------------------------------------
        # CỘT 1: BẢNG ĐIỀU KHIỂN & MÔ PHỎNG VỆ TINH (CONTROL PANEL)
        # ---------------------------------------------------------------------
        panel = QWidget()
        panel.setFixedWidth(340)
        panel_layout = QVBoxLayout(panel)
        panel_layout.setContentsMargins(0, 0, 0, 0)
        panel_layout.setSpacing(6)

        # Nhóm 1: Điều khiển bay
        grp_ctrl = QGroupBox("🎮 1. Điều khiển di chuyển")
        grp_ctrl.setStyleSheet("QGroupBox { font-weight: bold; color: #58a6ff; }")
        grid_ctrl = QGridLayout(grp_ctrl)
        grid_ctrl.setContentsMargins(8, 8, 8, 8)
        grid_ctrl.setSpacing(4)

        self.btn_up = QPushButton("▲ TIẾN [W]")
        self.btn_down = QPushButton("▼ LÙI [S]")
        self.btn_left = QPushButton("◄ TRÁI [A]")
        self.btn_right = QPushButton("► PHẢI [D]")
        self.btn_stop = QPushButton("⏹ DỪNG [Space]")

        btn_style = "QPushButton { background-color: #21262d; color: #f0f6fc; font-weight: bold; border: 1px solid #30363d; border-radius: 4px; padding: 5px; } QPushButton:pressed { background-color: #1f6feb; }"
        for b in [self.btn_up, self.btn_down, self.btn_left, self.btn_right]:
            b.setStyleSheet(btn_style)
        self.btn_stop.setStyleSheet("QPushButton { background-color: #b3261e; color: white; font-weight: bold; border-radius: 4px; padding: 5px; }")

        grid_ctrl.addWidget(self.btn_up, 0, 1)
        grid_ctrl.addWidget(self.btn_left, 1, 0)
        grid_ctrl.addWidget(self.btn_stop, 1, 1)
        grid_ctrl.addWidget(self.btn_right, 1, 2)
        grid_ctrl.addWidget(self.btn_down, 2, 1)

        self.btn_up.pressed.connect(lambda: self._set_key('w', True))
        self.btn_up.released.connect(lambda: self._set_key('w', False))
        self.btn_down.pressed.connect(lambda: self._set_key('s', True))
        self.btn_down.released.connect(lambda: self._set_key('s', False))
        self.btn_left.pressed.connect(lambda: self._set_key('a', True))
        self.btn_left.released.connect(lambda: self._set_key('a', False))
        self.btn_right.pressed.connect(lambda: self._set_key('d', True))
        self.btn_right.released.connect(lambda: self._set_key('d', False))
        self.btn_stop.clicked.connect(self._emergency_stop)

        # Chế độ tự động
        self.rb_manual = QRadioButton("Thủ công (W-A-S-D)")
        self.rb_sine = QRadioButton("Tự động: Tiến - Lùi sin")
        self.rb_circle = QRadioButton("Tự động: Vòng tròn 2D")
        self.rb_circle.setChecked(True)
        self.rb_manual.toggled.connect(lambda: self._set_auto_mode("manual"))
        self.rb_sine.toggled.connect(lambda: self._set_auto_mode("sine"))
        self.rb_circle.toggled.connect(lambda: self._set_auto_mode("circle"))

        grid_ctrl.addWidget(self.rb_manual, 3, 0, 1, 3)
        grid_ctrl.addWidget(self.rb_sine, 4, 0, 1, 3)
        grid_ctrl.addWidget(self.rb_circle, 5, 0, 1, 3)

        panel_layout.addWidget(grp_ctrl)

        # Nhóm 2: MÔ PHỎNG VỆ TINH GPS & CHẤT LƯỢNG SÓNG
        grp_sat = QGroupBox("🛰️ 2. Mô phỏng Vệ tinh GPS (Sats & HDOP)")
        grp_sat.setStyleSheet("QGroupBox { font-weight: bold; color: #f0883e; }")
        vbox_sat = QVBoxLayout(grp_sat)
        vbox_sat.setContentsMargins(8, 8, 8, 8)
        vbox_sat.setSpacing(6)

        # Slider số vệ tinh
        self.lbl_sats = QLabel("Số lượng vệ tinh: 14 sats (Rất tốt)")
        self.lbl_sats.setStyleSheet("font-weight: bold; color: #f0f6fc;")
        self.sld_sats = QSlider(Qt.Horizontal)
        self.sld_sats.setRange(0, 20)
        self.sld_sats.setValue(14)
        self.sld_sats.valueChanged.connect(self._on_sats_slider_changed)
        vbox_sat.addWidget(self.lbl_sats)
        vbox_sat.addWidget(self.sld_sats)

        # Thông số kỹ thuật GPS suy ra
        self.lbl_gps_specs = QLabel("Fix: 3D-FIX | HDOP: 0.85 | Sai số: ±1.2m")
        self.lbl_gps_specs.setStyleSheet("color: #79c0ff; font-size: 11px;")
        vbox_sat.addWidget(self.lbl_gps_specs)

        # Trạng thái điều kiện Flight Controller
        self.lbl_fc_decision = QLabel("● ĐỦ ĐIỀU KIỆN POSHOLD (GPS OK)")
        self.lbl_fc_decision.setStyleSheet("background-color: #238636; color: white; padding: 4px; border-radius: 3px; font-weight: bold; font-size: 11px; text-align: center;")
        self.lbl_fc_decision.setAlignment(Qt.AlignCenter)
        vbox_sat.addWidget(self.lbl_fc_decision)

        # 4 Kịch bản mẫu nhanh
        lbl_preset = QLabel("Kịch bản thử nghiệm nhanh:")
        lbl_preset.setStyleSheet("color: #8b949e; font-size: 11px;")
        vbox_sat.addWidget(lbl_preset)

        grid_presets = QGridLayout()
        self.btn_p_outdoor = QPushButton("☀️ 16 Sats (Chuẩn)")
        self.btn_p_weak    = QPushButton("🏢 5 Sats (Yếu)")
        self.btn_p_poor    = QPushButton("🏠 3 Sats (Thiếu)")
        self.btn_p_zero    = QPushButton("❌ 0 Sats (Mất sóng)")

        p_style = "QPushButton { background-color: #30363d; color: #c9d1d9; font-size: 10px; border-radius: 3px; padding: 4px; } QPushButton:hover { background-color: #1f6feb; color: white; }"
        for b in [self.btn_p_outdoor, self.btn_p_weak, self.btn_p_poor, self.btn_p_zero]:
            b.setStyleSheet(p_style)

        grid_presets.addWidget(self.btn_p_outdoor, 0, 0)
        grid_presets.addWidget(self.btn_p_weak, 0, 1)
        grid_presets.addWidget(self.btn_p_poor, 1, 0)
        grid_presets.addWidget(self.btn_p_zero, 1, 1)

        self.btn_p_outdoor.clicked.connect(lambda: self.sld_sats.setValue(16))
        self.btn_p_weak.clicked.connect(lambda: self.sld_sats.setValue(5))
        self.btn_p_poor.clicked.connect(lambda: self.sld_sats.setValue(3))
        self.btn_p_zero.clicked.connect(lambda: self.sld_sats.setValue(0))

        vbox_sat.addLayout(grid_presets)
        panel_layout.addWidget(grp_sat)

        # Nhóm 3: Tiêm lỗi phụ trợ
        grp_fault = QGroupBox("⚙️ 3. Thử thách thuật toán")
        grp_fault.setStyleSheet("QGroupBox { font-weight: bold; color: #bc8cff; }")
        vbox_fault = QVBoxLayout(grp_fault)
        vbox_fault.setContentsMargins(8, 8, 8, 8)
        vbox_fault.setSpacing(4)

        # Slider Bias Accel (Do drone nghiêng 1-2 độ)
        self.lbl_bias_imu = QLabel("Gia tốc Bias lệch: +0.20 m/s²")
        self.lbl_bias_imu.setStyleSheet("font-size: 11px; color: #c9d1d9;")
        self.sld_bias_imu = QSlider(Qt.Horizontal)
        self.sld_bias_imu.setRange(-50, 50)
        self.sld_bias_imu.setValue(20)
        self.sld_bias_imu.valueChanged.connect(lambda v: self.lbl_bias_imu.setText(f"Gia tốc Bias lệch: {v/100:+.2f} m/s²"))
        vbox_fault.addWidget(self.lbl_bias_imu)
        vbox_fault.addWidget(self.sld_bias_imu)

        # Nút tiêm gai nhiễu GPS vọt 8m
        self.btn_glitch = QPushButton("⚡ Bơm gai nhiễu GPS vọt 8m (Test Gate)")
        self.btn_glitch.setStyleSheet("QPushButton { background-color: #8957e5; color: white; font-weight: bold; border-radius: 4px; padding: 5px; }")
        self.btn_glitch.clicked.connect(self._inject_gps_glitch)
        vbox_fault.addWidget(self.btn_glitch)

        # Nút Reset
        self.btn_reset = QPushButton("🔄 Reset vị trí về gốc (0, 0)")
        self.btn_reset.setStyleSheet("QPushButton { background-color: #238636; color: white; font-weight: bold; border-radius: 4px; padding: 5px; }")
        self.btn_reset.clicked.connect(self._reset_all)
        vbox_fault.addWidget(self.btn_reset)

        panel_layout.addWidget(grp_fault)

        # Nhóm 4: Tiêu chuẩn đánh giá "Như thế nào là ĐÚNG"
        grp_rules = QGroupBox("📋 4. Đánh giá tính ĐÚNG ĐẮN")
        grp_rules.setStyleSheet("QGroupBox { font-weight: bold; color: #3fb950; }")
        vbox_rules = QVBoxLayout(grp_rules)
        vbox_rules.setContentsMargins(8, 8, 8, 8)
        vbox_rules.setSpacing(2)

        self.lbl_chk1 = QLabel("1. Đứng yên: Vận tốc về 0")
        self.lbl_chk2 = QLabel("2. Giảm nhiễu: Kalman mượt hơn GPS")
        self.lbl_chk3 = QLabel("3. Tự học Bias: Hấp thụ góc nghiêng")
        self.lbl_chk4 = QLabel("4. Lọc gai vọt: Gate chặn bước nhảy >5m")
        self.lbl_chk5 = QLabel("5. Thiếu vệ tinh: Failsafe ngắt GPS bẩn")

        rule_style = "font-size: 10px; color: #8b949e;"
        for lbl in [self.lbl_chk1, self.lbl_chk2, self.lbl_chk3, self.lbl_chk4, self.lbl_chk5]:
            lbl.setStyleSheet(rule_style)
            vbox_rules.addWidget(lbl)

        panel_layout.addWidget(grp_rules)
        panel_layout.addStretch()

        main_layout.addWidget(panel)

        # ---------------------------------------------------------------------
        # CỘT 2: BẢN ĐỒ 2D TOP-DOWN VÀ CÁC ĐỒ THỊ
        # ---------------------------------------------------------------------
        center_splitter = QSplitter(Qt.Horizontal)

        # 2A: Bản đồ 2D Top-down Arena (X - Y)
        arena_widget = QWidget()
        arena_layout = QVBoxLayout(arena_widget)
        arena_layout.setContentsMargins(0, 0, 0, 0)

        lbl_arena_title = QLabel("📍 BẢN ĐỒ QUỸ ĐẠO MẶT PHẲNG 2D (TOP-DOWN)")
        lbl_arena_title.setStyleSheet("font-weight: bold; color: #58a6ff; font-size: 12px;")
        arena_layout.addWidget(lbl_arena_title)

        self.plot_arena = pg.PlotWidget()
        self.plot_arena.setAspectLocked(True)
        self.plot_arena.showGrid(x=True, y=True, alpha=0.3)
        self.plot_arena.setLabel('bottom', "Trục Ngang - East (m)")
        self.plot_arena.setLabel('left', "Trục Dọc - North (m)")
        self.plot_arena.setXRange(-8, 8)
        self.plot_arena.setYRange(-8, 8)

        # Vệt vẽ
        self.curve_arena_truth = self.plot_arena.plot(pen=pg.mkPen('#8b949e', width=1, style=Qt.DashLine), name="Truth")
        self.curve_arena_gps   = self.plot_arena.plot(pen=None, symbol='o', symbolSize=4, symbolBrush='#ff7b72', name="GPS")
        self.curve_arena_kf    = self.plot_arena.plot(pen=pg.mkPen('#3fb950', width=2.5), name="Kalman v1.5")
        self.drone_marker      = self.plot_arena.plot(pen=None, symbol='t', symbolSize=14, symbolBrush='#58a6ff')

        arena_layout.addWidget(self.plot_arena)
        center_splitter.addWidget(arena_widget)

        # 2B: 4 Đồ thị thời gian thực pyqtgraph
        plots_widget = QWidget()
        plots_layout = QVBoxLayout(plots_widget)
        plots_layout.setContentsMargins(0, 0, 0, 0)
        plots_layout.setSpacing(4)

        # Đồ thị 1: Vị trí Trục Dọc (North)
        self.plot_pn = pg.PlotWidget()
        self.plot_pn.showGrid(x=True, y=True, alpha=0.25)
        self.plot_pn.setLabel('left', "Vị trí Dọc (m)")
        self.plot_pn.setTitle("1. VỊ TRÍ TRỤC DỌC (North - Tiến / Lùi)", color='#58a6ff', size='9pt')
        self.curve_pn_truth = self.plot_pn.plot(pen=pg.mkPen('#8b949e', width=1, style=Qt.DashLine))
        self.curve_pn_gps   = self.plot_pn.plot(pen=pg.mkPen('#ff7b72', width=1))
        self.curve_pn_kf    = self.plot_pn.plot(pen=pg.mkPen('#3fb950', width=2))
        plots_layout.addWidget(self.plot_pn)

        # Đồ thị 2: Vận tốc Trục Dọc (North Vel)
        self.plot_vn = pg.PlotWidget()
        self.plot_vn.showGrid(x=True, y=True, alpha=0.25)
        self.plot_vn.setLabel('left', "V_Dọc (m/s)")
        self.plot_vn.setTitle("2. VẬN TỐC TRỤC DỌC (North Velocity)", color='#79c0ff', size='9pt')
        self.curve_vn_truth = self.plot_vn.plot(pen=pg.mkPen('#8b949e', width=1, style=Qt.DashLine))
        self.curve_vn_kf    = self.plot_vn.plot(pen=pg.mkPen('#388bfd', width=2))
        plots_layout.addWidget(self.plot_vn)

        # Đồ thị 3: Vị trí Trục Ngang (East)
        self.plot_pe = pg.PlotWidget()
        self.plot_pe.showGrid(x=True, y=True, alpha=0.25)
        self.plot_pe.setLabel('left', "Vị trí Ngang (m)")
        self.plot_pe.setTitle("3. VỊ TRÍ TRỤC NGANG (East - Trái / Phải)", color='#d29922', size='9pt')
        self.curve_pe_truth = self.plot_pe.plot(pen=pg.mkPen('#8b949e', width=1, style=Qt.DashLine))
        self.curve_pe_gps   = self.plot_pe.plot(pen=pg.mkPen('#ff7b72', width=1))
        self.curve_pe_kf    = self.plot_pe.plot(pen=pg.mkPen('#e3b341', width=2))
        plots_layout.addWidget(self.plot_pe)

        # Đồ thị 4: Bias gia tốc tự học (State _b)
        self.plot_bias = pg.PlotWidget()
        self.plot_bias.showGrid(x=True, y=True, alpha=0.25)
        self.plot_bias.setLabel('left', "Bias (m/s²)")
        self.plot_bias.setLabel('bottom', "Thời gian (s)")
        self.plot_bias.setTitle("4. TỰ HỌC BIAS GIA TỐC (State _b: Bù offset góc nghiêng)", color='#bc8cff', size='9pt')
        self.curve_bias_truth = self.plot_bias.plot(pen=pg.mkPen('#ff7b72', width=1.5, style=Qt.DashLine))
        self.curve_bias_kf    = self.plot_bias.plot(pen=pg.mkPen('#d2a8ff', width=2))
        plots_layout.addWidget(self.plot_bias)

        center_splitter.addWidget(plots_widget)
        center_splitter.setSizes([450, 600])

        main_layout.addWidget(center_splitter)

        # Thanh trạng thái dưới cùng (Status Bar)
        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self.status.setStyleSheet("background-color: #0d1117; color: #c9d1d9; font-weight: bold;")

    # -------------------------------------------------------------------------
    # XỬ LÝ THAY ĐỔI VỆ TINH & TÍNH TOÁN HDOP
    # -------------------------------------------------------------------------
    def _on_sats_slider_changed(self, val):
        self.num_sats = val

        # Phân loại trạng thái tín hiệu GPS theo số lượng vệ tinh
        if self.num_sats >= 10:
            self.fix_type = 3
            self.hdop = 0.8 + (16 - min(self.num_sats, 16)) * 0.05
            gps_noise = 1.0 + (self.hdop - 0.8) * 0.5
            desc = "Rất tốt (Ngoài trời thông thoáng)"
        elif self.num_sats >= 6:
            self.fix_type = 3
            self.hdop = 1.4 + (10 - self.num_sats) * 0.25
            gps_noise = 1.5 + (self.hdop - 1.4) * 1.0
            desc = "Đủ chuẩn 3D-Fix (Biên độ vừa)"
        elif self.num_sats >= 4:
            self.fix_type = 2 # 2D Fix (Không đủ vệ tinh tính 3D)
            self.hdop = 3.2 + (6 - self.num_sats) * 0.8
            gps_noise = 5.0 + (self.hdop - 3.2) * 2.0
            desc = "YẾU - 2D Fix (Tòa nhà / Tán cây che)"
        else:
            self.fix_type = 0 # No Fix
            self.hdop = 99.0
            gps_noise = 20.0
            desc = "MẤT SÓNG / No Fix (Dưới mái che / Trong nhà)"

        self.lbl_sats.setText(f"Số lượng vệ tinh: {self.num_sats} sats ({desc})")
        self.lbl_gps_specs.setText(f"Fix: {'3D' if self.fix_type==3 else '2D' if self.fix_type==2 else 'NO-FIX'} | HDOP: {self.hdop:.2f} | Sai số ước tính: ±{gps_noise:.1f}m")

        # Kiểm tra tiêu chuẩn Flight Controller (ModePosHold.cpp: NumSV >= 6, Fix >= 3, HDOP < 2.5)
        self.gps_quality_ok = (self.num_sats >= 6) and (self.fix_type >= 3) and (self.hdop < 2.5)

        if self.gps_quality_ok:
            self.lbl_fc_decision.setText("● ĐỦ ĐIỀU KIỆN POSHOLD (GPS OK)")
            self.lbl_fc_decision.setStyleSheet("background-color: #238636; color: white; padding: 4px; border-radius: 3px; font-weight: bold; font-size: 11px;")
        else:
            if self.num_sats < 4:
                reason = "MẤT HẲN TÍN HIỆU"
            elif self.fix_type < 3:
                reason = "KHÔNG ĐỦ 3D-FIX (Chỉ có 2D)"
            else:
                reason = "HDOP QUÁ CAO (> 2.5)"
            self.lbl_fc_decision.setText(f"⚠️ FAILSAFE: NGẮT GPS -> ALTHOLD ({reason})")
            self.lbl_fc_decision.setStyleSheet("background-color: #da3633; color: white; padding: 4px; border-radius: 3px; font-weight: bold; font-size: 11px;")

    # -------------------------------------------------------------------------
    # XỬ LÝ PHÍM BÀN PHÍM (WASD)
    # -------------------------------------------------------------------------
    def keyPressEvent(self, event: QKeyEvent):
        key = event.text().lower()
        if key in self.key_states:
            self._set_key(key, True)
        elif event.key() == Qt.Key_Space:
            self._emergency_stop()
        elif key == 'r':
            self._reset_all()

    def keyReleaseEvent(self, event: QKeyEvent):
        key = event.text().lower()
        if key in self.key_states:
            self._set_key(key, False)

    def _set_key(self, k, state):
        self.key_states[k] = state
        if state:
            self.rb_manual.setChecked(True)

    def _set_auto_mode(self, mode):
        self.auto_mode = mode

    def _emergency_stop(self):
        self.key_states = {'w': False, 's': False, 'a': False, 'd': False}
        self.physics.vel_n = 0.0
        self.physics.vel_e = 0.0
        self.rb_manual.setChecked(True)

    def _reset_all(self):
        self.physics.reset()
        self.kf_north.reset()
        self.kf_east.reset()
        self.time_buf.clear()
        self.true_pn_buf.clear(); self.gps_pn_buf.clear(); self.kf_pn_buf.clear()
        self.true_pe_buf.clear(); self.gps_pe_buf.clear(); self.kf_pe_buf.clear()
        self.true_vn_buf.clear(); self.kf_vn_buf.clear()
        self.true_bias_n_buf.clear(); self.kf_bias_n_buf.clear()
        self.arena_true_x.clear(); self.arena_true_y.clear()
        self.arena_gps_x.clear();  self.arena_gps_y.clear()
        self.arena_kf_x.clear();   self.arena_kf_y.clear()

    def _inject_gps_glitch(self):
        self.glitch_pos_n = 8.0
        self.glitch_pos_e = 8.0

    # -------------------------------------------------------------------------
    # VÒNG LẶP MÔ PHỎNG VẬT LÝ & KALMAN (50Hz)
    # -------------------------------------------------------------------------
    def _physics_loop(self):
        self.sim_time += self.dt

        # 1. Xác định lệnh gia tốc điều khiển
        cmd_acc_n = 0.0
        cmd_acc_e = 0.0

        if self.auto_mode == "manual":
            acc_power = 2.0 # m/s²
            if self.key_states['w']: cmd_acc_n += acc_power
            if self.key_states['s']: cmd_acc_n -= acc_power
            if self.key_states['d']: cmd_acc_e += acc_power
            if self.key_states['a']: cmd_acc_e -= acc_power
        elif self.auto_mode == "sine":
            w = 2.0 * math.pi / 6.0 # Chu kỳ 6 giây
            cmd_acc_n = -2.5 * w * w * math.sin(w * self.sim_time)
            cmd_acc_e = 0.0
        elif self.auto_mode == "circle":
            w = 2.0 * math.pi / 8.0 # Chu kỳ 8 giây
            cmd_acc_n = -2.5 * w * w * math.sin(w * self.sim_time)
            cmd_acc_e = -2.5 * w * w * math.cos(w * self.sim_time)

        # 2. Cập nhật động học vật lý thực (Ground Truth)
        self.physics.step(cmd_acc_n, cmd_acc_e, self.dt)

        # 3. Giả lập cảm biến IMU (Gia tốc có nhiễu + Bias do lệch góc)
        bias_injected = self.sld_bias_imu.value() / 100.0
        imu_acc_n = self.physics.acc_n + bias_injected + random.gauss(0.0, 0.15)
        imu_acc_e = self.physics.acc_e - (bias_injected * 0.5) + random.gauss(0.0, 0.15)

        # Bước PREDICT của Kalman 2D v1.5 (Chạy liên tục ở tần số cao 50Hz/500Hz)
        self.kf_north.predict(imu_acc_n, self.dt)
        self.kf_east.predict(imu_acc_e, self.dt)

        # 4. Giả lập GPS theo ĐẶC TÍNH SỐ LƯỢNG VỆ TINH (10Hz)
        if (self.sim_time - self.last_gps_time) >= self.gps_sample_interval:
            self.last_gps_time = self.sim_time

            # Tính toán độ nhiễu và độ trôi multipath phụ thuộc vào số lượng vệ tinh
            if self.num_sats >= 10:
                gps_noise_std = 1.0 + (self.hdop - 0.8) * 0.5
                drift_step = 0.0
                packet_loss_prob = 0.0
            elif self.num_sats >= 6:
                gps_noise_std = 1.5 + (self.hdop - 1.4) * 1.0
                drift_step = 0.02
                packet_loss_prob = 0.05
            elif self.num_sats >= 4:
                # Không đủ vệ tinh: sai số lớn và bị trôi dạt do đa đường (multipath)
                gps_noise_std = 4.5 + (self.hdop - 3.0) * 1.5
                drift_step = 0.06
                packet_loss_prob = 0.35 # Rớt gói 35%
            else:
                # Mất sóng hoàn toàn
                gps_noise_std = 25.0
                drift_step = 0.2
                packet_loss_prob = 0.90 # Rớt 90%

            # Tích lũy trôi multipath khi vệ tinh yếu
            self.multipath_drift_n += random.gauss(0.0, drift_step)
            self.multipath_drift_e += random.gauss(0.0, drift_step)

            # Mô phỏng việc nhận gói GPS
            if self.num_sats > 0 and (random.random() > packet_loss_prob):
                self.latest_gps_n = self.physics.pos_n + random.gauss(0.0, gps_noise_std) + self.multipath_drift_n + self.glitch_pos_n
                self.latest_gps_e = self.physics.pos_e + random.gauss(0.0, gps_noise_std) + self.multipath_drift_e + self.glitch_pos_e
                gps_vel_n = self.physics.vel_n + random.gauss(0.0, 0.15 * max(1.0, self.hdop))
                gps_vel_e = self.physics.vel_e + random.gauss(0.0, 0.15 * max(1.0, self.hdop))

                # Reset gai vọt sau khi bơm
                self.glitch_pos_n = 0.0
                self.glitch_pos_e = 0.0

                self.arena_gps_x.append(self.latest_gps_e)
                self.arena_gps_y.append(self.latest_gps_n)

                # =============================================================
                # CƠ CHẾ BẢO VỆ CỦA FLIGHT CONTROLLER (ModePosHold.cpp):
                # Chỉ khi GPS đủ tiêu chuẩn (NumSV >= 6, Fix 3D, HDOP < 2.5) mới nạp vào Kalman!
                # Nếu thiếu vệ tinh -> CHẶN NẠP ĐỂ TRÁNH KÉO LỆCH DRONE!
                # =============================================================
                if self.gps_quality_ok:
                    # Tự động nới lỏng R theo HDOP thực tế (Dynamic Rpos)
                    r_scaled = max(2.25, (1.2 * self.hdop)**2)
                    self.kf_north.setR(r_scaled, 0.04 * max(1.0, self.hdop))
                    self.kf_east.setR(r_scaled, 0.04 * max(1.0, self.hdop))

                    self.kf_north.update(self.latest_gps_n, gps_vel_n)
                    self.kf_east.update(self.latest_gps_e, gps_vel_e)
                else:
                    # KHÔNG ĐỦ VỆ TINH: Drone chuyển sang Dead-Reckoning bằng IMU
                    # Không gọi kf.update -> Tránh dữ liệu bẩn làm sụp đổ ước lượng!
                    pass

        # 5. Lưu vào buffer vẽ đồ thị
        self.time_buf.append(self.sim_time)
        self.true_pn_buf.append(self.physics.pos_n)
        self.gps_pn_buf.append(self.latest_gps_n)
        self.kf_pn_buf.append(self.kf_north.get_position())

        self.true_pe_buf.append(self.physics.pos_e)
        self.gps_pe_buf.append(self.latest_gps_e)
        self.kf_pe_buf.append(self.kf_east.get_position())

        self.true_vn_buf.append(self.physics.vel_n)
        self.kf_vn_buf.append(self.kf_north.get_velocity())

        self.true_bias_n_buf.append(bias_injected)
        self.kf_bias_n_buf.append(self.kf_north.get_bias())

        self.arena_true_x.append(self.physics.pos_e)
        self.arena_true_y.append(self.physics.pos_n)
        self.arena_kf_x.append(self.kf_east.get_position())
        self.arena_kf_y.append(self.kf_north.get_position())

        # 6. Cập nhật đồ thị
        self._update_plots()

        # 7. Đánh giá tính đúng đắn & Status bar
        self._evaluate_criteria(bias_injected)

    def _update_plots(self):
        t = list(self.time_buf)

        # Đồ thị 1: Vị trí Dọc
        self.curve_pn_truth.setData(t, list(self.true_pn_buf))
        self.curve_pn_gps.setData(t, list(self.gps_pn_buf))
        self.curve_pn_kf.setData(t, list(self.kf_pn_buf))

        # Đồ thị 2: Vận tốc Dọc
        self.curve_vn_truth.setData(t, list(self.true_vn_buf))
        self.curve_vn_kf.setData(t, list(self.kf_vn_buf))

        # Đồ thị 3: Vị trí Ngang
        self.curve_pe_truth.setData(t, list(self.true_pe_buf))
        self.curve_pe_gps.setData(t, list(self.gps_pe_buf))
        self.curve_pe_kf.setData(t, list(self.kf_pe_buf))

        # Đồ thị 4: Bias ước lượng
        self.curve_bias_truth.setData(t, list(self.true_bias_n_buf))
        self.curve_bias_kf.setData(t, list(self.kf_bias_n_buf))

        # Bản đồ 2D Arena
        self.curve_arena_truth.setData(list(self.arena_true_x), list(self.arena_true_y))
        self.curve_arena_gps.setData(list(self.arena_gps_x), list(self.arena_gps_y))
        self.curve_arena_kf.setData(list(self.arena_kf_x), list(self.arena_kf_y))
        self.drone_marker.setData([self.physics.pos_e], [self.physics.pos_n])

    def _evaluate_criteria(self, target_bias):
        err_pos = math.sqrt((self.kf_north.get_position() - self.physics.pos_n)**2 +
                            (self.kf_east.get_position() - self.physics.pos_e)**2)
        err_bias = abs(self.kf_north.get_bias() - target_bias)

        # Tiêu chí 1: Đứng yên
        if abs(self.physics.vel_n) < 0.05 and abs(self.physics.vel_e) < 0.05:
            if abs(self.kf_north.get_velocity()) < 0.15:
                self.lbl_chk1.setText("1. Đứng yên: [ĐẠT] Vận tốc triệt tiêu về 0")
                self.lbl_chk1.setStyleSheet("color: #3fb950; font-weight: bold; font-size: 10px;")
            else:
                self.lbl_chk1.setText("1. Đứng yên: [CHỜ] Đang hãm...")
                self.lbl_chk1.setStyleSheet("color: #d29922; font-size: 10px;")

        # Tiêu chí 2: Giảm nhiễu so với GPS
        if self.gps_quality_ok:
            if err_pos < 1.0:
                self.lbl_chk2.setText(f"2. Độ chính xác: [ĐẠT] Sai số {err_pos*100:.1f} cm (< 1m)")
                self.lbl_chk2.setStyleSheet("color: #3fb950; font-weight: bold; font-size: 10px;")
            else:
                self.lbl_chk2.setText(f"2. Độ chính xác: Sai số {err_pos*100:.1f} cm")
                self.lbl_chk2.setStyleSheet("color: #f0883e; font-size: 10px;")
        else:
            self.lbl_chk2.setText(f"2. Chế độ IMU Dead-Reckoning: Lệch {err_pos:.1f}m")
            self.lbl_chk2.setStyleSheet("color: #f0883e; font-size: 10px;")

        # Tiêu chí 3: Tự học Bias
        if err_bias < 0.06:
            self.lbl_chk3.setText(f"3. Tự học Bias: [ĐẠT] {self.kf_north.get_bias():+.2f} m/s² (chuẩn)")
            self.lbl_chk3.setStyleSheet("color: #3fb950; font-weight: bold; font-size: 10px;")
        else:
            self.lbl_chk3.setText(f"3. Tự học Bias: B = {self.kf_north.get_bias():+.2f} m/s²")
            self.lbl_chk3.setStyleSheet("color: #8b949e; font-size: 10px;")

        # Tiêu chí 4: Lọc gai vọt
        if self.kf_north.last_gate_rejected:
            self.lbl_chk4.setText("4. Lọc gai vọt: [ĐẠT] Gate chặn bước nhảy >5m")
            self.lbl_chk4.setStyleSheet("color: #3fb950; font-weight: bold; font-size: 10px;")

        # Tiêu chí 5: Phản ứng khi thiếu vệ tinh (< 6 sats)
        if not self.gps_quality_ok:
            self.lbl_chk5.setText("5. Thiếu vệ tinh: [ĐẠT] FC ngắt GPS bẩn, giữ drone an toàn")
            self.lbl_chk5.setStyleSheet("color: #3fb950; font-weight: bold; font-size: 10px;")
        else:
            self.lbl_chk5.setText("5. Vệ tinh: Đủ chuẩn (≥6 sats, 3D Fix)")
            self.lbl_chk5.setStyleSheet("color: #8b949e; font-size: 10px;")

        # Cập nhật status bar
        status_text = (
            f"Vệ tinh: {self.num_sats} sats | HDOP: {self.hdop:.2f} | "
            f"Chế độ: {'POSHOLD 3D' if self.gps_quality_ok else 'FAILSAFE ALTHOLD (Dead-Reckoning)'} | "
            f"Vị trí thật: N={self.physics.pos_n:+.2f}m, E={self.physics.pos_e:+.2f}m | "
            f"Kalman: N={self.kf_north.get_position():+.2f}m, E={self.kf_east.get_position():+.2f}m | "
            f"Bias ước lượng: {self.kf_north.get_bias():+.3f} m/s²"
        )
        self.status.showMessage(status_text)


# =============================================================================
# MAIN ENTRY POINT
# =============================================================================
if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    win = SimulationMainWindow()
    win.show()
    sys.exit(app.exec_())
