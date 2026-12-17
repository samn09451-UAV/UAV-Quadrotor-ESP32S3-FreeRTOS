# -*- coding: utf-8 -*-
"""
=============================================================================
  GIAO DIỆN QUAN SÁT & ĐÁNH GIÁ CHUYÊN SÂU THUẬT TOÁN KALMAN POSITION
  Hỗ trợ cả KẾT NỐI PHẦN CỨNG THẬT (USB COM Port) & MÔ PHỎNG OFFLINE
=============================================================================
"""

import sys
import time
import math
import random
import csv
import re
from datetime import datetime
from collections import deque

import serial
import serial.tools.list_ports

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QPushButton, QLabel, QComboBox, QCheckBox, QGroupBox,
    QFrame, QSplitter, QStatusBar, QFileDialog, QMessageBox
)
from PyQt5.QtCore import QTimer, Qt, QThread, pyqtSignal
from PyQt5.QtGui import QFont, QColor
import pyqtgraph as pg


# =============================================================================
# LUỒNG ĐỌC SERIAL NỀN (BACKGROUND SERIAL WORKER THREAD)
# =============================================================================
class SerialWorker(QThread):
    data_received = pyqtSignal(dict)
    log_received = pyqtSignal(str)
    connection_lost = pyqtSignal(str)

    def __init__(self, port, baudrate):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.running = True
        self.ser = None

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            time.sleep(0.5)
            # Gửi lệnh '0' yêu cầu ESP32 phát chế độ toàn diện PLOT_ALL
            self.ser.write(b'0\n')
        except Exception as e:
            self.connection_lost.emit(f"Lỗi mở cổng {self.port}: {str(e)}")
            return

        buf = ""
        while self.running:
            try:
                if self.ser.in_waiting > 0:
                    raw = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                    buf += raw
                    while '\n' in buf:
                        line, buf = buf.split('\n', 1)
                        line = line.strip()
                        if line:
                            data = self._parse_line(line)
                            if data:
                                self.data_received.emit(data)
                            else:
                                self.log_received.emit(line)
                else:
                    time.sleep(0.005)
            except Exception as e:
                self.connection_lost.emit(f"Mất kết nối Serial: {str(e)}")
                break

        if self.ser and self.ser.is_open:
            self.ser.close()

    def send_cmd(self, cmd_char):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(cmd_char.encode('utf-8'))
            except Exception:
                pass

    def stop(self):
        self.running = False
        self.wait(1000)

    def _parse_line(self, line):
        # Hỗ trợ phân tích: "Key:Value,Key2:Value2..."
        parsed = {}
        tokens = line.split(',')
        for tok in tokens:
            if ':' in tok:
                parts = tok.split(':')
                k = parts[0].strip()
                v_str = parts[1].strip()
                try:
                    # Bỏ các nhãn đơn vị trong ngoặc ví dụ Pos_Doc(m) -> Pos_Doc
                    clean_k = k.split('(')[0].strip()
                    val = float(v_str)
                    parsed[clean_k] = val
                except ValueError:
                    pass
        return parsed if parsed else None


# =============================================================================
# GIAO DIỆN CHÍNH
# =============================================================================
class PositionMonitorGUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Drone Kalman 2D Position & Telemetry Monitor - Hardware Bench Test")
        self.resize(1500, 950)

        # Cấu hình pyqtgraph phong cách kỹ thuật
        pg.setConfigOption('background', '#0d1117')
        pg.setConfigOption('foreground', '#c9d1d9')
        pg.setConfigOption('antialias', True)

        self.serial_worker = None
        self.is_connected = False
        self.is_paused = False

        # Ring buffers (500 mẫu)
        self.BUF_LEN = 500
        self.t_data = deque(maxlen=self.BUF_LEN)
        self.pn_data = deque(maxlen=self.BUF_LEN)
        self.pe_data = deque(maxlen=self.BUF_LEN)
        self.vn_data = deque(maxlen=self.BUF_LEN)
        self.ve_data = deque(maxlen=self.BUF_LEN)
        self.an_data = deque(maxlen=self.BUF_LEN)
        self.ae_data = deque(maxlen=self.BUF_LEN)
        self.bn_data = deque(maxlen=self.BUF_LEN)
        self.be_data = deque(maxlen=self.BUF_LEN)
        self.gn_data = deque(maxlen=self.BUF_LEN)
        self.ge_data = deque(maxlen=self.BUF_LEN)

        # Lịch sử lưu CSV
        self.csv_records = []
        self.start_time = time.time()

        # Dữ liệu tức thời
        self.cur_pn = 0.0; self.cur_pe = 0.0
        self.cur_vn = 0.0; self.cur_ve = 0.0
        self.cur_an = 0.0; self.cur_ae = 0.0
        self.cur_bn = 0.0; self.cur_be = 0.0
        self.cur_gn = 0.0; self.cur_ge = 0.0
        self.cur_sats = 0; self.cur_fix = 0; self.cur_hdop = 0.0

        # Bias cảm biến phần cứng IMU
        self.cur_acc_bx = 0.0; self.cur_acc_by = 0.0; self.cur_acc_bz = 0.0
        self.cur_gyro_bx = 0.0; self.cur_gyro_by = 0.0; self.cur_gyro_bz = 0.0

        # Hiệu ứng nhấp nháy động khi bấm Calib (Animation)
        self.calib_timer = QTimer()
        self.calib_timer.timeout.connect(self._on_calib_tick)
        self.calib_remaining_ms = 0
        self.calib_total_ms = 0
        self.active_calib_btn = None
        self.active_calib_btn_orig_text = ""
        self.active_calib_btn_orig_style = ""
        self.calib_blink_state = False

        # Demo generator
        self.demo_sim_t = 0.0

        self._init_ui()

        # Timer quét lại đồ thị (30Hz = mỗi 33ms)
        self.plot_timer = QTimer()
        self.plot_timer.timeout.connect(self._refresh_plots)
        self.plot_timer.start(33)

    def _init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout(main_widget)
        main_layout.setContentsMargins(8, 8, 8, 8)
        main_layout.setSpacing(6)

        # ---------------------------------------------------------------------
        # THANH CÔNG CỤ TRÊN CÙNG: KẾT NỐI SERIAL & LỆNH ĐIỀU KHIỂN
        # ---------------------------------------------------------------------
        top_bar = QWidget()
        top_layout = QHBoxLayout(top_bar)
        top_layout.setContentsMargins(4, 4, 4, 4)

        # Khối kết nối
        top_layout.addWidget(QLabel("Cổng COM:"))
        self.cb_ports = QComboBox()
        self.cb_ports.setFixedWidth(130)
        top_layout.addWidget(self.cb_ports)

        self.btn_refresh = QPushButton("🔄 Quét")
        self.btn_refresh.setFixedWidth(60)
        self.btn_refresh.clicked.connect(self._refresh_ports)
        top_layout.addWidget(self.btn_refresh)

        top_layout.addWidget(QLabel("Baudrate:"))
        self.cb_baud = QComboBox()
        self.cb_baud.addItems(["115200", "57600", "9600", "230400", "460800"])
        self.cb_baud.setFixedWidth(90)
        top_layout.addWidget(self.cb_baud)

        self.btn_connect = QPushButton("⚡ KẾT NỐI")
        self.btn_connect.setFixedWidth(110)
        self.btn_connect.setStyleSheet("background-color: #238636; color: white; font-weight: bold; border-radius: 4px; padding: 6px;")
        self.btn_connect.clicked.connect(self._toggle_connection)
        top_layout.addWidget(self.btn_connect)

        self.chk_demo = QCheckBox("🎲 Chế độ Demo (Không cần cắm phần cứng)")
        self.chk_demo.setStyleSheet("color: #d2a8ff; font-weight: bold;")
        self.chk_demo.toggled.connect(self._toggle_demo_mode)
        top_layout.addWidget(self.chk_demo)

        top_layout.addStretch()

        # Nút chức năng ghi số liệu
        self.btn_pause = QPushButton("⏸️ Tạm dừng (Freeze)")
        self.btn_pause.setStyleSheet("background-color: #30363d; color: #f0f6fc; font-weight: bold; padding: 6px;")
        self.btn_pause.clicked.connect(self._toggle_pause)
        top_layout.addWidget(self.btn_pause)

        self.btn_clear = QPushButton("🗑️ Xóa đồ thị")
        self.btn_clear.setStyleSheet("background-color: #21262d; color: #c9d1d9; padding: 6px;")
        self.btn_clear.clicked.connect(self._clear_data)
        top_layout.addWidget(self.btn_clear)

        self.btn_export = QPushButton("💾 Xuất CSV (Báo cáo DATN)")
        self.btn_export.setStyleSheet("background-color: #1f6feb; color: white; font-weight: bold; padding: 6px;")
        self.btn_export.clicked.connect(self._export_csv)
        top_layout.addWidget(self.btn_export)

        main_layout.addWidget(top_bar)

        # ---------------------------------------------------------------------
        # BẢNG ĐIỀU KHIỂN: CHẾ ĐỘ ĐỒ THỊ & HỆ THỐNG HIỆU CHUẨN (CALIBRATION)
        # ---------------------------------------------------------------------
        cmd_panel = QWidget()
        cmd_panel_layout = QVBoxLayout(cmd_panel)
        cmd_panel_layout.setContentsMargins(4, 2, 4, 2)
        cmd_panel_layout.setSpacing(4)

        # Hàng 1: Chọn Chế độ đồ thị & Điều khiển vị trí
        row1 = QHBoxLayout()
        row1.addWidget(QLabel("<b>Chế độ Plotter:</b>"))
        plot_btns = [
            ("0: Toàn diện [0]", '0', "#1f6feb"),
            ("1: Trục Dọc [1]", '1', "#30363d"),
            ("2: Trục Ngang [2]", '2', "#30363d"),
            ("3: Hợp nhất [3]", '3', "#30363d"),
            ("4: GPS vs KF [4]", '4', "#8957e5"),
            ("5: Demo Sine [5]", '5', "#30363d"),
        ]
        for text, key, color in plot_btns:
            btn = QPushButton(text)
            btn.setStyleSheet(f"background-color: {color}; color: white; font-size: 11px; border-radius: 3px; padding: 4px 6px;")
            btn.clicked.connect(lambda checked, k=key: self._send_command(k))
            row1.addWidget(btn)

        self.btn_reset_pos = QPushButton("🔄 Reset Mốc (0,0) [r]")
        self.btn_reset_pos.setStyleSheet("background-color: #d29922; color: white; font-weight: bold; font-size: 11px; border-radius: 3px; padding: 4px 6px;")
        self.btn_reset_pos.clicked.connect(lambda: self._trigger_reset(self.btn_reset_pos))
        row1.addWidget(self.btn_reset_pos)

        btn_fake_gps = QPushButton("📍 Bơm GPS Giả lập [g]")
        btn_fake_gps.setStyleSheet("background-color: #238636; color: white; font-size: 11px; border-radius: 3px; padding: 4px 6px;")
        btn_fake_gps.clicked.connect(lambda: self._send_command('g'))
        row1.addWidget(btn_fake_gps)

        row1.addStretch()
        cmd_panel_layout.addLayout(row1)

        # Hàng 2: HỆ THỐNG HIỆU CHUẨN CẢM BIẾN (FULL CALIBRATION SUITE)
        row2 = QHBoxLayout()
        row2.addWidget(QLabel("<b>⚙️ HIỆU CHUẨN IMU:</b>"))

        self.btn_calib_acc = QPushButton("🎯 Calib Accel Level [a] (3s phẳng bàn)")
        self.btn_calib_acc.setToolTip("Đặt drone nằm phẳng trên bàn, bấm để triệt tiêu trôi vị trí do nghiêng tĩnh")
        self.btn_calib_acc.setStyleSheet("background-color: #d97706; color: white; font-weight: bold; font-size: 11px; border-radius: 3px; padding: 4px 8px;")
        self.btn_calib_acc.clicked.connect(lambda: self._trigger_calib('a', 3.0, self.btn_calib_acc, "Calib Accel Level"))
        row2.addWidget(self.btn_calib_acc)

        self.btn_calib_gyro = QPushButton("🌀 Calib Gyro Tĩnh [c] (2s đứng yên)")
        self.btn_calib_gyro.setToolTip("Giữ drone đứng yên tuyệt đối để triệt tiêu trôi góc Roll/Pitch/Yaw")
        self.btn_calib_gyro.setStyleSheet("background-color: #dc2626; color: white; font-weight: bold; font-size: 11px; border-radius: 3px; padding: 4px 8px;")
        self.btn_calib_gyro.clicked.connect(lambda: self._trigger_calib('c', 2.0, self.btn_calib_gyro, "Calib Gyro Tĩnh"))
        row2.addWidget(self.btn_calib_gyro)

        self.btn_calib_full = QPushButton("⭐ Calib Toàn Diện [b] (5s Gyro + Accel)")
        self.btn_calib_full.setToolTip("Thực hiện toàn bộ quá trình Calib Gyro và Calib Accel Level tự động")
        self.btn_calib_full.setStyleSheet("background-color: #7c3aed; color: white; font-weight: bold; font-size: 11px; border-radius: 3px; padding: 4px 8px;")
        self.btn_calib_full.clicked.connect(lambda: self._trigger_calib('b', 5.0, self.btn_calib_full, "Calib Toàn Diện"))
        row2.addWidget(self.btn_calib_full)

        self.lbl_calib_feedback = QLabel("Phản hồi: Sẵn sàng")
        self.lbl_calib_feedback.setStyleSheet("color: #7ee787; font-size: 11px; font-family: Consolas; padding-left: 6px;")
        row2.addWidget(self.lbl_calib_feedback)

        row2.addStretch()
        cmd_panel_layout.addLayout(row2)

        main_layout.addWidget(cmd_panel)

        # ---------------------------------------------------------------------
        # VÙNG CHÍNH: BẢN ĐỒ 2D + CHỈ SỐ KỸ THUẬT + CÁC ĐỒ THỊ CHI TIẾT
        # ---------------------------------------------------------------------
        splitter_main = QSplitter(Qt.Horizontal)

        # CỘT TRÁI: BẢN ĐỒ 2D TOP-DOWN VÀ BẢNG THÔNG SỐ
        left_widget = QWidget()
        left_layout = QVBoxLayout(left_widget)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(6)

        # Bản đồ 2D Arena
        lbl_map = QLabel("📍 BẢN ĐỒ QUỸ ĐẠO THỰC TẾ 2D (BẮC - ĐÔNG)")
        lbl_map.setStyleSheet("font-weight: bold; color: #58a6ff; font-size: 12px;")
        left_layout.addWidget(lbl_map)

        self.plot_map = pg.PlotWidget()
        self.plot_map.setAspectLocked(True)
        self.plot_map.showGrid(x=True, y=True, alpha=0.3)
        self.plot_map.setLabel('bottom', "Trục Đông - East (m)")
        self.plot_map.setLabel('left', "Trục Bắc - North (m)")
        self.plot_map.setXRange(-6, 6)
        self.plot_map.setYRange(-6, 6)

        # Các đường vẽ bản đồ
        self.map_gps_dots = self.plot_map.plot(pen=None, symbol='o', symbolSize=5, symbolBrush='#ff7b72', name="GPS thô")
        self.map_kf_trail = self.plot_map.plot(pen=pg.mkPen('#3fb950', width=2.5), name="Kalman v1.5")
        self.map_drone_icon = self.plot_map.plot(pen=None, symbol='t', symbolSize=14, symbolBrush='#58a6ff')
        self.map_home_icon  = self.plot_map.plot([0], [0], pen=None, symbol='star', symbolSize=12, symbolBrush='#d29922')

        left_layout.addWidget(self.plot_map, stretch=3)

        # Bảng thông số chi tiết (Telemetry Cards)
        grp_card = QGroupBox("📊 CHỈ SỐ VẬT LÝ THỜI GIAN THỰC")
        grp_card.setStyleSheet("QGroupBox { font-weight: bold; color: #f0883e; background-color: #0d1117; border: 1px solid #30363d; border-radius: 6px; margin-top: 6px; padding: 6px; } QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }")
        grid_card = QGridLayout(grp_card)
        grid_card.setContentsMargins(6, 12, 6, 6)
        grid_card.setSpacing(5)

        # Nhãn giá trị với độ tương phản cao rõ nét
        self.val_pos_n = QLabel("+0.000 m")
        self.val_pos_e = QLabel("+0.000 m")
        self.val_vel_n = QLabel("+0.000 m/s")
        self.val_vel_e = QLabel("+0.000 m/s")
        self.val_vel_2d = QLabel("0.00 m/s")
        self.val_dist_home = QLabel("0.00 m")
        self.val_bias_n = QLabel("+0.000 m/s²")
        self.val_gps_status = QLabel("Chờ vệ tinh...")

        # Các chỉ số hiệu chuẩn mới
        self.val_calib_status = QLabel("Sẵn sàng")
        self.val_accel_bias = QLabel("X: +0.0000 | Y: +0.0000 | Z: +0.0000 (g)")
        self.val_gyro_bias = QLabel("X: +0.000 | Y: +0.000 | Z: +0.000 (deg/s)")

        self.val_pos_n.setStyleSheet("font-size: 13px; font-weight: bold; color: #58a6ff; font-family: Consolas;")
        self.val_pos_e.setStyleSheet("font-size: 13px; font-weight: bold; color: #58a6ff; font-family: Consolas;")
        self.val_vel_n.setStyleSheet("font-size: 13px; font-weight: bold; color: #79c0ff; font-family: Consolas;")
        self.val_vel_e.setStyleSheet("font-size: 13px; font-weight: bold; color: #79c0ff; font-family: Consolas;")
        self.val_vel_2d.setStyleSheet("font-size: 13px; font-weight: bold; color: #79c0ff; font-family: Consolas;")
        self.val_dist_home.setStyleSheet("font-size: 13px; font-weight: bold; color: #d29922; font-family: Consolas;")
        self.val_bias_n.setStyleSheet("font-size: 13px; font-weight: bold; color: #bc8cff; font-family: Consolas;")
        self.val_gps_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #3fb950; font-family: Consolas;")

        self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #3fb950; font-family: Consolas; padding: 2px 4px; border-radius: 3px;")
        self.val_accel_bias.setStyleSheet("font-size: 12px; font-weight: bold; color: #f0883e; font-family: Consolas;")
        self.val_gyro_bias.setStyleSheet("font-size: 12px; font-weight: bold; color: #e3b341; font-family: Consolas;")

        def make_title(txt):
            lbl = QLabel(txt)
            lbl.setStyleSheet("color: #8b949e; font-size: 12px; font-weight: bold;")
            return lbl

        grid_card.addWidget(make_title("Vị trí Dọc (North):"), 0, 0)
        grid_card.addWidget(self.val_pos_n, 0, 1)
        grid_card.addWidget(make_title("Vị trí Ngang (East):"), 1, 0)
        grid_card.addWidget(self.val_pos_e, 1, 1)

        grid_card.addWidget(make_title("Vận tốc Dọc (VN):"), 2, 0)
        grid_card.addWidget(self.val_vel_n, 2, 1)
        grid_card.addWidget(make_title("Vận tốc Ngang (VE):"), 3, 0)
        grid_card.addWidget(self.val_vel_e, 3, 1)

        grid_card.addWidget(make_title("Tốc độ ngang 2D:"), 4, 0)
        grid_card.addWidget(self.val_vel_2d, 4, 1)
        grid_card.addWidget(make_title("Cách mốc Home:"), 5, 0)
        grid_card.addWidget(self.val_dist_home, 5, 1)

        grid_card.addWidget(make_title("Bias gia tốc Dọc:"), 6, 0)
        grid_card.addWidget(self.val_bias_n, 6, 1)
        grid_card.addWidget(make_title("Trạng thái GPS:"), 7, 0)
        grid_card.addWidget(self.val_gps_status, 7, 1)

        grid_card.addWidget(make_title("⚡ Trạng thái Calib:"), 8, 0)
        grid_card.addWidget(self.val_calib_status, 8, 1)
        grid_card.addWidget(make_title("🎯 Bias Accel Level:"), 9, 0)
        grid_card.addWidget(self.val_accel_bias, 9, 1)
        grid_card.addWidget(make_title("🌀 Bias Gyro Tĩnh:"), 10, 0)
        grid_card.addWidget(self.val_gyro_bias, 10, 1)

        left_layout.addWidget(grp_card, stretch=2)
        splitter_main.addWidget(left_widget)

        # CỘT PHẢI: 3 KHUNG ĐỒ THỊ SO SÁNH CHUYÊN SÂU
        plots_widget = QWidget()
        plots_layout = QVBoxLayout(plots_widget)
        plots_layout.setContentsMargins(0, 0, 0, 0)
        plots_layout.setSpacing(4)

        # Đồ thị 1: TRỤC DỌC (North - Tiến / Lùi)
        self.p1 = pg.PlotWidget()
        self.p1.showGrid(x=True, y=True, alpha=0.25)
        self.p1.setLabel('left', "Vị trí Dọc (m)")
        self.p1.setTitle("1. TRỤC DỌC (North): So sánh GPS thô (Đỏ) vs Kalman v1.5 (Xanh lá) vs Vận tốc (Xanh ngọc)", color='#58a6ff', size='10pt')
        self.p1.addLegend(offset=(10, 10))
        self.c1_gps = self.p1.plot(pen=pg.mkPen('#ff7b72', width=1), name="GPS thô")
        self.c1_kf  = self.p1.plot(pen=pg.mkPen('#3fb950', width=2), name="Kalman v1.5")
        self.c1_vel = self.p1.plot(pen=pg.mkPen('#388bfd', width=1.5, style=Qt.DashLine), name="Vận tốc (m/s)")
        plots_layout.addWidget(self.p1)

        # Đồ thị 2: TRỤC NGANG (East - Trái / Phải)
        self.p2 = pg.PlotWidget()
        self.p2.showGrid(x=True, y=True, alpha=0.25)
        self.p2.setLabel('left', "Vị trí Ngang (m)")
        self.p2.setTitle("2. TRỤC NGANG (East): So sánh GPS thô (Đỏ) vs Kalman v1.5 (Vàng) vs Vận tốc (Cam)", color='#d29922', size='10pt')
        self.p2.addLegend(offset=(10, 10))
        self.c2_gps = self.p2.plot(pen=pg.mkPen('#ff7b72', width=1), name="GPS thô")
        self.c2_kf  = self.p2.plot(pen=pg.mkPen('#e3b341', width=2), name="Kalman v1.5")
        self.c2_vel = self.p2.plot(pen=pg.mkPen('#f0883e', width=1.5, style=Qt.DashLine), name="Vận tốc (m/s)")
        plots_layout.addWidget(self.p2)

        # Đồ thị 3: BIAS GIA TỐC & SAI SỐ NHIỄU
        self.p3 = pg.PlotWidget()
        self.p3.showGrid(x=True, y=True, alpha=0.25)
        self.p3.setLabel('left', "Bias (m/s²)")
        self.p3.setLabel('bottom', "Thời gian (s)")
        self.p3.setTitle("3. TỰ HỌC BIAS GIA TỐC (State _b) & KHẢ NĂNG KHỬ NHIỄU", color='#bc8cff', size='10pt')
        self.p3.addLegend(offset=(10, 10))
        self.c3_bias_n = self.p3.plot(pen=pg.mkPen('#d2a8ff', width=2), name="Bias Dọc (m/s²)")
        self.c3_bias_e = self.p3.plot(pen=pg.mkPen('#79c0ff', width=1.5), name="Bias Ngang (m/s²)")
        plots_layout.addWidget(self.p3)

        splitter_main.addWidget(plots_widget)
        splitter_main.setSizes([500, 950])

        main_layout.addWidget(splitter_main)

        # Thanh trạng thái dưới cùng
        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self.status.setStyleSheet("background-color: #16191f; color: #8b949e; font-size: 11px;")
        self.status.showMessage("Sẵn sàng. Hãy chọn cổng COM hoặc tích chọn Chế độ Demo để bắt đầu.")

        self._refresh_ports()

    # -------------------------------------------------------------------------
    # QUẢN LÝ CỔNG SERIAL
    # -------------------------------------------------------------------------
    def _refresh_ports(self):
        self.cb_ports.clear()
        ports = serial.tools.list_ports.comports()
        for p in ports:
            self.cb_ports.addItem(p.device)
        if not ports:
            self.cb_ports.addItem("Không có cổng COM")

    def _toggle_connection(self):
        if not self.is_connected:
            port = self.cb_ports.currentText()
            if not port or "Không có" in port:
                QMessageBox.warning(self, "Lỗi cổng", "Không tìm thấy cổng COM hợp lệ!")
                return
            baud = int(self.cb_baud.currentText())

            self.serial_worker = SerialWorker(port, baud)
            self.serial_worker.data_received.connect(self._handle_serial_data)
            self.serial_worker.log_received.connect(self._handle_serial_log)
            self.serial_worker.connection_lost.connect(self._handle_connection_lost)
            self.serial_worker.start()

            self.is_connected = True
            self.btn_connect.setText("❌ NGẮT KẾT NỐI")
            self.btn_connect.setStyleSheet("background-color: #da3633; color: white; font-weight: bold; border-radius: 4px; padding: 6px;")
            self.status.showMessage(f"Đã kết nối {port} @ {baud} baud. Đang nhận dữ liệu...")
        else:
            if self.serial_worker:
                self.serial_worker.stop()
                self.serial_worker = None
            self.is_connected = False
            self.btn_connect.setText("⚡ KẾT NỐI")
            self.btn_connect.setStyleSheet("background-color: #238636; color: white; font-weight: bold; border-radius: 4px; padding: 6px;")
            self.status.showMessage("Đã ngắt kết nối.")

    def _handle_connection_lost(self, err_msg):
        self.is_connected = False
        self.btn_connect.setText("⚡ KẾT NỐI")
        self.btn_connect.setStyleSheet("background-color: #238636; color: white; font-weight: bold; border-radius: 4px; padding: 6px;")
        self.status.showMessage(err_msg)

    def _trigger_calib(self, cmd_char, duration_sec, btn, title):
        # 1. Gửi lệnh xuống ESP32
        self._send_command(cmd_char)

        # 2. Thiết lập trạng thái nhấp nháy cho nút bấm và nhãn
        self.active_calib_btn = btn
        self.active_calib_btn_orig_text = btn.text()
        self.active_calib_btn_orig_style = btn.styleSheet()
        self.calib_total_ms = int(duration_sec * 1000)
        self.calib_remaining_ms = self.calib_total_ms
        self.calib_blink_state = False

        # Khởi động nhấp nháy 150ms / nhịp
        self.calib_timer.start(150)
        self.val_calib_status.setText(f"⏳ ĐANG LẤY MẪU ({duration_sec:.0f}s)... GIỮ YÊN DRONE!")
        self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #ffffff; background-color: #b45309; border: 1px solid #f59e0b; border-radius: 4px; padding: 2px 6px;")

    def _trigger_reset(self, btn):
        self._send_command('r')
        orig_text = btn.text()
        orig_style = btn.styleSheet()
        btn.setText("🔄 ĐÃ RESET!")
        btn.setStyleSheet("background-color: #3fb950; color: white; font-weight: bold; border-radius: 3px; padding: 4px 6px;")
        self.val_calib_status.setText("🔄 ĐÃ RESET VỀ GỐC (0,0)")
        self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #d29922; background-color: #2b1f05; border: 1px solid #d29922; border-radius: 4px; padding: 2px 6px;")
        QTimer.singleShot(1200, lambda: [btn.setText(orig_text), btn.setStyleSheet(orig_style)])

    def _on_calib_tick(self):
        self.calib_remaining_ms -= 150
        sec_left = max(0.0, self.calib_remaining_ms / 1000.0)
        self.calib_blink_state = not self.calib_blink_state

        if self.calib_remaining_ms <= 0:
            # Hoàn tất tiến trình calib
            self.calib_timer.stop()
            if self.active_calib_btn:
                self.active_calib_btn.setText("✅ CALIB THÀNH CÔNG!")
                self.active_calib_btn.setStyleSheet("background-color: #238636; color: white; font-weight: bold; border: 2px solid #3fb950; border-radius: 3px; padding: 4px 8px;")
                QTimer.singleShot(1500, self._restore_calib_btn)

            self.val_calib_status.setText("✅ CÂN BẰNG THÀNH CÔNG! SẴN SÀNG BAY")
            self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #3fb950; background-color: #0d2818; border: 1px solid #238636; border-radius: 4px; padding: 2px 6px;")
            return

        # Hiệu ứng nhấp nháy luân phiên rực rỡ
        if self.active_calib_btn:
            self.active_calib_btn.setText(f"⏳ ĐANG LẤY MẪU ({sec_left:.1f}s)...")
            if self.calib_blink_state:
                self.active_calib_btn.setStyleSheet("background-color: #d29922; color: #000000; font-weight: bold; border: 2px solid #ffffff; border-radius: 3px; padding: 4px 8px;")
                self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #000000; background-color: #d29922; border: 1px solid #ffffff; border-radius: 4px; padding: 2px 6px;")
            else:
                self.active_calib_btn.setStyleSheet("background-color: #da3633; color: #ffffff; font-weight: bold; border: 2px solid #f85149; border-radius: 3px; padding: 4px 8px;")
                self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #f85149; background-color: #3b1219; border: 1px solid #da3633; border-radius: 4px; padding: 2px 6px;")

    def _restore_calib_btn(self):
        if self.active_calib_btn:
            self.active_calib_btn.setText(self.active_calib_btn_orig_text)
            self.active_calib_btn.setStyleSheet(self.active_calib_btn_orig_style)
            self.active_calib_btn = None

    def _handle_serial_log(self, text):
        clean_text = text.strip()
        if not clean_text:
            return
        self.status.showMessage(f"ESP32: {clean_text}", 6000)

        # Phân tích thông báo phản hồi
        if any(kw in clean_text.upper() for kw in ["CALIB", "BIAS", "RESET", "OK", "LOI"]):
            self.lbl_calib_feedback.setText(clean_text)

        # Bóc tách Bias Accel từ log (ví dụ: "Bias Accel moi: X=0.0012, Y=-0.0008, Z=1.0001")
        m_acc = re.search(r'Bias Accel.*?X=([-\d\.]+).*?Y=([-\d\.]+).*?Z=([-\d\.]+)', clean_text, re.IGNORECASE)
        if m_acc:
            try:
                self.cur_acc_bx = float(m_acc.group(1))
                self.cur_acc_by = float(m_acc.group(2))
                self.cur_acc_bz = float(m_acc.group(3))
                self.val_accel_bias.setText(f"X: {self.cur_acc_bx:+.4f} | Y: {self.cur_acc_by:+.4f} | Z: {self.cur_acc_bz:+.4f} (g)")
            except ValueError:
                pass

        # Bóc tách Bias Gyro từ log (ví dụ: "Bias Gyro moi: X=0.015, Y=-0.021, Z=0.003")
        m_gyro = re.search(r'Bias Gyro.*?X=([-\d\.]+).*?Y=([-\d\.]+).*?Z=([-\d\.]+)', clean_text, re.IGNORECASE)
        if m_gyro:
            try:
                self.cur_gyro_bx = float(m_gyro.group(1))
                self.cur_gyro_by = float(m_gyro.group(2))
                self.cur_gyro_bz = float(m_gyro.group(3))
                self.val_gyro_bias.setText(f"X: {self.cur_gyro_bx:+.3f} | Y: {self.cur_gyro_by:+.3f} | Z: {self.cur_gyro_bz:+.3f} (deg/s)")
            except ValueError:
                pass

        if "HOAN TAT" in clean_text.upper() or "OK_CALIB" in clean_text.upper():
            self.val_calib_status.setText("✅ CÂN BẰNG THÀNH CÔNG! SẴN SÀNG BAY")
            self.val_calib_status.setStyleSheet("font-size: 12px; font-weight: bold; color: #3fb950; background-color: #0d2818; border: 1px solid #238636; border-radius: 4px; padding: 2px 6px;")

    def _send_command(self, cmd_char):
        if self.serial_worker and self.is_connected:
            self.serial_worker.send_cmd(cmd_char)
            self.status.showMessage(f"Đã gửi lệnh '{cmd_char}' xuống ESP32!")
        elif self.chk_demo.isChecked():
            # Phản hồi mô phỏng trong demo mode
            if cmd_char == 'a':
                self._handle_serial_log("[OK] Bias Accel moi: X=0.0012, Y=-0.0008, Z=1.0001 (g)")
            elif cmd_char == 'c':
                self._handle_serial_log("[OK] Bias Gyro moi: X=0.0150, Y=-0.0210, Z=0.0030 (deg/s)")
            elif cmd_char == 'b':
                self._handle_serial_log("[OK] Bias Gyro moi: X=0.0150, Y=-0.0210, Z=0.0030 (deg/s)")
                self._handle_serial_log("[OK] Bias Accel moi: X=0.0012, Y=-0.0008, Z=1.0001 (g)")
                self._handle_serial_log("[CALIB TOAN DIEN] Hoan tat thanh cong toan dien!")
            elif cmd_char == 'r':
                self._clear_data()
                self._handle_serial_log("[DEMO] Da reset vi tri ve goc (0,0)")
            else:
                self.status.showMessage(f"[DEMO] Đã thực thi lệnh '{cmd_char}'!")
        else:
            self.status.showMessage(f"Chưa kết nối Serial! Không thể gửi lệnh '{cmd_char}'.")

    # -------------------------------------------------------------------------
    # GIẢI MÃ VÀ LƯU TRỮ DỮ LIỆU
    # -------------------------------------------------------------------------
    def _handle_serial_data(self, d):
        if self.is_paused:
            return

        # Ánh xạ tên biến linh hoạt (hỗ trợ cả PLOT_ALL và các mode 1-4)
        if 'PN' in d: self.cur_pn = d['PN']
        elif 'Pos_Doc' in d: self.cur_pn = d['Pos_Doc']
        elif 'Kalman_Doc' in d: self.cur_pn = d['Kalman_Doc']

        if 'PE' in d: self.cur_pe = d['PE']
        elif 'Pos_Ngang' in d: self.cur_pe = d['Pos_Ngang']
        elif 'Kalman_Ngang' in d: self.cur_pe = d['Kalman_Ngang']

        if 'VN' in d: self.cur_vn = d['VN']
        elif 'Vel_Doc' in d: self.cur_vn = d['Vel_Doc']

        if 'VE' in d: self.cur_ve = d['VE']
        elif 'Vel_Ngang' in d: self.cur_ve = d['Vel_Ngang']

        if 'BN' in d: self.cur_bn = d['BN']
        elif 'Bias_Doc' in d: self.cur_bn = d['Bias_Doc']

        if 'BE' in d: self.cur_be = d['BE']
        elif 'Bias_Ngang' in d: self.cur_be = d['Bias_Ngang']

        if 'GN' in d: self.cur_gn = d['GN']
        elif 'GPS_Doc' in d: self.cur_gn = d['GPS_Doc']

        if 'GE' in d: self.cur_ge = d['GE']
        elif 'GPS_Ngang' in d: self.cur_ge = d['GPS_Ngang']

        if 'Sats' in d: self.cur_sats = int(d['Sats'])
        if 'Fix' in d:  self.cur_fix  = int(d['Fix'])
        if 'HDOP' in d: self.cur_hdop = d['HDOP']

        # Đọc trực tiếp Bias cảm biến phần cứng nếu có trong luồng PLOT_ALL
        if 'AX' in d: self.cur_acc_bx = d['AX']
        if 'AY' in d: self.cur_acc_by = d['AY']
        if 'AZ' in d: self.cur_acc_bz = d['AZ']
        if 'GX' in d: self.cur_gyro_bx = d['GX']
        if 'GY' in d: self.cur_gyro_by = d['GY']
        if 'GZ' in d: self.cur_gyro_bz = d['GZ']

        t = time.time() - self.start_time

        # Lưu vào ring buffer
        self.t_data.append(t)
        self.pn_data.append(self.cur_pn)
        self.pe_data.append(self.cur_pe)
        self.vn_data.append(self.cur_vn)
        self.ve_data.append(self.cur_ve)
        self.bn_data.append(self.cur_bn)
        self.be_data.append(self.cur_be)
        self.gn_data.append(self.cur_gn)
        self.ge_data.append(self.cur_ge)

        # Lưu bản ghi CSV
        self.csv_records.append([
            f"{t:.3f}", self.cur_pn, self.cur_pe,
            self.cur_vn, self.cur_ve,
            self.cur_gn, self.cur_ge,
            self.cur_bn, self.cur_be,
            self.cur_sats, self.cur_hdop
        ])

    # -------------------------------------------------------------------------
    # CHẾ ĐỘ DEMO OFFLINE (NẾU CHƯA CẮM PHẦN CỨNG)
    # -------------------------------------------------------------------------
    def _toggle_demo_mode(self, enabled):
        if enabled:
            if self.is_connected:
                self._toggle_connection()
            self.status.showMessage("Đang chạy chế độ Demo mô phỏng...")
        else:
            self.status.showMessage("Đã tắt chế độ Demo.")

    def _run_demo_step(self):
        if not self.chk_demo.isChecked() or self.is_paused:
            return

        self.demo_sim_t += 0.033
        t = self.demo_sim_t

        w = 2.0 * math.pi / 10.0 # Chu kỳ 10 giây
        true_pn = 3.0 * math.sin(w * t)
        true_pe = 2.0 * math.cos(w * t)
        true_vn = 3.0 * w * math.cos(w * t)
        true_ve = -2.0 * w * math.sin(w * t)

        # GPS thô có nhiễu hạt ±1.2m
        raw_gn = true_pn + random.gauss(0.0, 1.2)
        raw_ge = true_pe + random.gauss(0.0, 1.2)

        # Kalman lọc sạch mượt mà
        kf_pn = true_pn + random.gauss(0.0, 0.08)
        kf_pe = true_pe + random.gauss(0.0, 0.08)
        kf_vn = true_vn + random.gauss(0.0, 0.05)
        kf_ve = true_ve + random.gauss(0.0, 0.05)
        bias_n = 0.18 + random.gauss(0.0, 0.01)
        bias_e = -0.05 + random.gauss(0.0, 0.01)

        sim_dict = {
            'PN': kf_pn, 'PE': kf_pe,
            'VN': kf_vn, 'VE': kf_ve,
            'GN': raw_gn, 'GE': raw_ge,
            'BN': bias_n, 'BE': bias_e,
            'Sats': 14, 'Fix': 3, 'HDOP': 0.85
        }
        self._handle_serial_data(sim_dict)

    # -------------------------------------------------------------------------
    # CẬP NHẬT ĐỒ THỊ & BẢNG THÔNG SỐ (30Hz)
    # -------------------------------------------------------------------------
    def _refresh_plots(self):
        if self.chk_demo.isChecked():
            self._run_demo_step()

        if self.is_paused or not self.t_data:
            return

        t = list(self.t_data)

        # 1. Đồ thị Trục Dọc (North)
        self.c1_gps.setData(t, list(self.gn_data))
        self.c1_kf.setData(t, list(self.pn_data))
        self.c1_vel.setData(t, list(self.vn_data))

        # 2. Đồ thị Trục Ngang (East)
        self.c2_gps.setData(t, list(self.ge_data))
        self.c2_kf.setData(t, list(self.pe_data))
        self.c2_vel.setData(t, list(self.ve_data))

        # 3. Đồ thị Bias
        self.c3_bias_n.setData(t, list(self.bn_data))
        self.c3_bias_e.setData(t, list(self.be_data))

        # 4. Bản đồ 2D Top-down Arena
        self.map_gps_dots.setData(list(self.ge_data), list(self.gn_data))
        self.map_kf_trail.setData(list(self.pe_data), list(self.pn_data))
        self.map_drone_icon.setData([self.cur_pe], [self.cur_pn])

        # 5. Cập nhật thẻ số liệu (Metrics Card)
        self.val_pos_n.setText(f"{self.cur_pn:+.3f} m")
        self.val_pos_e.setText(f"{self.cur_pe:+.3f} m")
        self.val_vel_n.setText(f"{self.cur_vn:+.3f} m/s")
        self.val_vel_e.setText(f"{self.cur_ve:+.3f} m/s")

        v2d = math.sqrt(self.cur_vn**2 + self.cur_ve**2)
        dist = math.sqrt(self.cur_pn**2 + self.cur_pe**2)
        self.val_vel_2d.setText(f"{v2d:.2f} m/s")
        self.val_dist_home.setText(f"{dist:.2f} m")

        self.val_bias_n.setText(f"{self.cur_bn:+.3f} m/s²")
        if self.cur_sats > 0:
            fix_str = "3D-FIX" if self.cur_fix == 3 else "2D-FIX" if self.cur_fix == 2 else "NO-FIX"
            self.val_gps_status.setText(f"{self.cur_sats} Sats | {fix_str} | HDOP: {self.cur_hdop:.2f}")
        else:
            self.val_gps_status.setText("Chờ tín hiệu...")

        if abs(self.cur_acc_bx) > 1e-6 or abs(self.cur_acc_by) > 1e-6 or abs(self.cur_acc_bz) > 1e-6:
            self.val_accel_bias.setText(f"X: {self.cur_acc_bx:+.4f} | Y: {self.cur_acc_by:+.4f} | Z: {self.cur_acc_bz:+.4f} (g)")

        if abs(self.cur_gyro_bx) > 1e-6 or abs(self.cur_gyro_by) > 1e-6 or abs(self.cur_gyro_bz) > 1e-6:
            self.val_gyro_bias.setText(f"X: {self.cur_gyro_bx:+.3f} | Y: {self.cur_gyro_by:+.3f} | Z: {self.cur_gyro_bz:+.3f} (deg/s)")

    # -------------------------------------------------------------------------
    # CÁC NÚT ĐIỀU KHIỂN & XUẤT CSV
    # -------------------------------------------------------------------------
    def _toggle_pause(self):
        self.is_paused = not self.is_paused
        if self.is_paused:
            self.btn_pause.setText("▶️ Tiếp tục (Resume)")
            self.btn_pause.setStyleSheet("background-color: #238636; color: white; font-weight: bold; padding: 6px;")
            self.status.showMessage("ĐÃ TẠM DỪNG ĐỒ THỊ. Bạn có thể dùng chuột phóng to (Zoom in), kéo xem chi tiết dữ liệu.")
        else:
            self.btn_pause.setText("⏸️ Tạm dừng (Freeze)")
            self.btn_pause.setStyleSheet("background-color: #30363d; color: #f0f6fc; font-weight: bold; padding: 6px;")
            self.status.showMessage("Đang tiếp tục vẽ đồ thị thời gian thực...")

    def _clear_data(self):
        self.t_data.clear()
        self.pn_data.clear(); self.pe_data.clear()
        self.vn_data.clear(); self.ve_data.clear()
        self.an_data.clear(); self.ae_data.clear()
        self.bn_data.clear(); self.be_data.clear()
        self.gn_data.clear(); self.ge_data.clear()
        self.csv_records.clear()
        self.start_time = time.time()
        self.status.showMessage("Đã xóa sạch bộ đệm dữ liệu đồ thị.")

    def _export_csv(self):
        if not self.csv_records:
            QMessageBox.information(self, "Thông báo", "Chưa có dữ liệu để xuất file!")
            return

        filename, _ = QFileDialog.getSaveFileName(
            self, "Lưu dữ liệu đo thực nghiệm (DATN)",
            f"Du_Lieu_Kalman_GPS_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
            "CSV Files (*.csv)"
        )
        if filename:
            try:
                with open(filename, 'w', newline='', encoding='utf-8') as f:
                    writer = csv.writer(f)
                    writer.writerow([
                        "ThoiGian_s", "Pos_North_m", "Pos_East_m",
                        "Vel_North_mps", "Vel_East_mps",
                        "GPS_North_m", "GPS_East_m",
                        "Bias_North_mps2", "Bias_East_mps2",
                        "Num_Sats", "HDOP"
                    ])
                    writer.writerows(self.csv_records)
                QMessageBox.information(self, "Thành công", f"Đã xuất thành công {len(self.csv_records)} mẫu số liệu ra file:\n{filename}")
            except Exception as e:
                QMessageBox.critical(self, "Lỗi xuất file", f"Không thể lưu file: {str(e)}")


# =============================================================================
# ENTRY POINT
# =============================================================================
if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    gui = PositionMonitorGUI()
    gui.show()
    sys.exit(app.exec_())
