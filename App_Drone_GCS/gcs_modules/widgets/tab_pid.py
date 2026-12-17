import os
import json
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox, 
                             QLabel, QLineEdit, QPushButton, QMessageBox, QComboBox,
                             QDoubleSpinBox, QProgressBar)

class TabPid(QWidget):
    """
    Giao diện Tab 2 / Setup Config: Tinh chỉnh hệ số bộ điều khiển PID của Drone,
    tích hợp Tuning thời gian thực bằng núm xoay CH6 (ArduPilot Style),
    các giới hạn vận tốc / gia tốc PosHold 
    và tinh chỉnh tần số cắt của các bộ lọc thông thấp (LPF) phần cứng.
    Hỗ trợ lưu cấu hình cục bộ vào file `pid_config.json` để tự khôi phục sau khi tắt ứng dụng.
    """
    # Tín hiệu phát đi yêu cầu gửi chuỗi cấu hình PID xuống Drone
    pid_send_requested = pyqtSignal(str, str) # payload, type_name ("PID" hoặc "BỘ LỌC")
    # Tín hiệu gửi lệnh Serial dạng text (SET_TUNE, SAVE_TUNE, STOP_TUNE)
    command_sent       = pyqtSignal(str)

    # Bảng 24 tham số Tuning núm xoay CH6 cùng dải Min - Max mặc định tối ưu
    TUNE_ITEMS = [
        (0,  "0 - TẮT TUNING (Khóa núm xoay)",                   0.0,    0.0),
        (1,  "1 - ROLL_RATE_P (P tốc độ Roll)",                 0.8,    3.0),
        (2,  "2 - ROLL_RATE_I (I tốc độ Roll)",                 0.2,    2.2),
        (3,  "3 - ROLL_RATE_D (D tốc độ Roll)",                 0.002,  0.030),
        (4,  "4 - PITCH_RATE_P (P tốc độ Pitch)",               0.8,    3.0),
        (5,  "5 - PITCH_RATE_I (I tốc độ Pitch)",               0.2,    2.2),
        (6,  "6 - PITCH_RATE_D (D tốc độ Pitch)",               0.002,  0.030),
        (7,  "7 - ROLL_PITCH_RATE_P (Đồng bộ Roll & Pitch P)",   0.8,    3.0),
        (8,  "8 - ROLL_PITCH_RATE_I (Đồng bộ Roll & Pitch I)",   0.2,    2.2),
        (9,  "9 - ROLL_PITCH_RATE_D (Đồng bộ Roll & Pitch D)",   0.002,  0.030),
        (10, "10 - YAW_RATE_P (P tốc độ xoay Yaw)",             0.8,    3.2),
        (11, "11 - YAW_RATE_I (I tốc độ xoay Yaw)",             0.2,    2.2),
        (12, "12 - YAW_RATE_D [Dự phòng - chưa bật trong PID]", 0.003,  0.045),
        (13, "13 - ROLL_ANGLE_P (P góc nghiêng Roll)",          1.0,    5.0),
        (14, "14 - PITCH_ANGLE_P (P góc nghiêng Pitch)",        1.0,    5.0),
        (15, "15 - ROLL_PITCH_ANGLE_P (Đồng bộ Roll & Pitch)",   1.0,    5.0),
        (16, "16 - YAW_ANGLE_P (P khóa hướng Yaw)",             1.0,    5.0),
        (17, "17 - ALT_POS_P (P vị trí độ cao AltHold)",        0.2,    2.5),
        (18, "18 - ALT_VEL_P (P vận tốc leo/hạ AltHold)",       80.0,   280.0),
        (19, "19 - ALT_VEL_I (I vận tốc leo/hạ AltHold)",       0.3,    4.0),
        (20, "20 - ALT_VEL_D (D vận tốc leo/hạ AltHold)",       0.5,    5.0),
        (21, "21 - POS_POS_P (P vị trí tọa độ GPS)",            0.05,   0.80),
        (22, "22 - POS_VEL_P (P vận tốc ngang PosHold)",        0.03,   0.40),
        (23, "23 - POS_VEL_I (I vận tốc chống gió PosHold)",    0.00,   0.15),
        (24, "24 - POS_VEL_D (D vận tốc hãm phanh PosHold)",    0.01,   0.30),
    ]

    # Bản đồ ánh xạ từ Param ID sang ô nhập QLineEdit của bảng PID chính
    TUNE_MAP = {
        1:  [("ROLL_RATE", "P")],
        2:  [("ROLL_RATE", "I")],
        3:  [("ROLL_RATE", "D")],
        4:  [("PITCH_RATE", "P")],
        5:  [("PITCH_RATE", "I")],
        6:  [("PITCH_RATE", "D")],
        7:  [("ROLL_RATE", "P"), ("PITCH_RATE", "P")],
        8:  [("ROLL_RATE", "I"), ("PITCH_RATE", "I")],
        9:  [("ROLL_RATE", "D"), ("PITCH_RATE", "D")],
        10: [("YAW_RATE", "P")],
        11: [("YAW_RATE", "I")],
        12: [("YAW_RATE", "D")],
        13: [("ROLL_ANGLE", "P")],
        14: [("PITCH_ANGLE", "P")],
        15: [("ROLL_ANGLE", "P"), ("PITCH_ANGLE", "P")],
        16: [("YAW_ANGLE", "P")],
        17: [("ALT_POSITION", "P")],
        18: [("ALT_VELOCITY", "P")],
        19: [("ALT_VELOCITY", "I")],
        20: [("ALT_VELOCITY", "D")],
        21: [("POS_POSITION", "P")],
        22: [("POS_VELOCITY", "P")],
        23: [("POS_VELOCITY", "I")],
        24: [("POS_VELOCITY", "D")],
    }

    def __init__(self, parent=None):
        super().__init__(parent)
        base_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self.config_file = os.path.join(base_dir, "pid_config.json")
        self.init_ui()
        self.load_pid_from_file()

    def init_ui(self):
        layout = QVBoxLayout(self)
        layout.setSpacing(12)

        # =====================================================================
        # 0. KHU VỰC TUNING NÚM XOAY CH6 THỜI GIAN THỰC (ARDUPILOT STYLE)
        # =====================================================================
        tune_group = QGroupBox("🎛️ IN-FLIGHT TUNING KÊNH CH6 (NÚM XOAY TAY CẦM - ARDUPILOT STYLE)")
        tune_group.setStyleSheet("""
            QGroupBox {
                color: #00ffcc;
                font-weight: bold;
                font-size: 13px;
                border: 2px solid #00aa88;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 14px;
                background-color: #121922;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 14px;
                padding: 0 6px;
            }
        """)
        tune_layout = QVBoxLayout(tune_group)
        tune_layout.setSpacing(10)

        # Hàng 1: Dropdown chọn tham số và 2 ô SpinBox dải Min - Max
        row1 = QHBoxLayout()
        row1.addWidget(QLabel("Tham số Tuning:"))
        self.cmb_tune_param = QComboBox()
        self.cmb_tune_param.setStyleSheet("""
            QComboBox {
                background-color: #1e2633;
                color: #ffffff;
                font-size: 12px;
                font-weight: bold;
                padding: 5px 8px;
                border: 1px solid #008877;
                border-radius: 4px;
                min-width: 280px;
            }
            QComboBox QAbstractItemView {
                background-color: #1e2633;
                color: #ffffff;
                selection-background-color: #007acc;
            }
        """)
        for item in self.TUNE_ITEMS:
            self.cmb_tune_param.addItem(item[1], item[0])
        self.cmb_tune_param.currentIndexChanged.connect(self.on_tune_param_changed)
        row1.addWidget(self.cmb_tune_param, stretch=2)

        lbl_min = QLabel("Min (1000us):")
        lbl_min.setStyleSheet("color: #ffaa00; font-weight: bold;")
        row1.addWidget(lbl_min)
        self.spin_tune_min = QDoubleSpinBox()
        self.spin_tune_min.setDecimals(4)
        self.spin_tune_min.setRange(0.0000, 1000.0)
        self.spin_tune_min.setSingleStep(0.05)
        self.spin_tune_min.setAlignment(Qt.AlignCenter)
        self.spin_tune_min.setStyleSheet("background-color: #1e2633; color: #ffaa00; font-weight: bold; padding: 4px; border-radius: 3px;")
        row1.addWidget(self.spin_tune_min, stretch=1)

        lbl_max = QLabel("Max (2000us):")
        lbl_max.setStyleSheet("color: #00ff88; font-weight: bold;")
        row1.addWidget(lbl_max)
        self.spin_tune_max = QDoubleSpinBox()
        self.spin_tune_max.setDecimals(4)
        self.spin_tune_max.setRange(0.0000, 1000.0)
        self.spin_tune_max.setSingleStep(0.05)
        self.spin_tune_max.setAlignment(Qt.AlignCenter)
        self.spin_tune_max.setStyleSheet("background-color: #1e2633; color: #00ff88; font-weight: bold; padding: 4px; border-radius: 3px;")
        row1.addWidget(self.spin_tune_max, stretch=1)

        tune_layout.addLayout(row1)

        # Hàng 2: Các nút bấm điều khiển Bật / Lưu / Tắt
        row2 = QHBoxLayout()
        self.btn_tune_start = QPushButton("🚀 BẬT CH6 TUNING")
        self.btn_tune_start.setStyleSheet("""
            QPushButton {
                background-color: #008855;
                color: white;
                font-weight: bold;
                font-size: 12px;
                padding: 8px 16px;
                border-radius: 4px;
            }
            QPushButton:hover { background-color: #00aa66; }
        """)
        self.btn_tune_start.clicked.connect(self.on_start_tune)
        row2.addWidget(self.btn_tune_start)

        self.btn_tune_save = QPushButton("💾 LƯU VÀO FLASH (CHỐT)")
        self.btn_tune_save.setStyleSheet("""
            QPushButton {
                background-color: #0066aa;
                color: white;
                font-weight: bold;
                font-size: 12px;
                padding: 8px 16px;
                border-radius: 4px;
            }
            QPushButton:hover { background-color: #0088cc; }
        """)
        self.btn_tune_save.clicked.connect(self.on_save_tune)
        row2.addWidget(self.btn_tune_save)

        self.btn_tune_stop = QPushButton("🛑 TẮT TUNING")
        self.btn_tune_stop.setStyleSheet("""
            QPushButton {
                background-color: #662222;
                color: white;
                font-weight: bold;
                font-size: 12px;
                padding: 8px 16px;
                border-radius: 4px;
            }
            QPushButton:hover { background-color: #882222; }
        """)
        self.btn_tune_stop.clicked.connect(self.on_stop_tune)
        row2.addWidget(self.btn_tune_stop)

        tune_layout.addLayout(row2)

        # Hàng 3: Hiển thị giá trị LIVE, trạng thái Soft-Pickup và thanh trượt xung CH6 PWM
        row3 = QHBoxLayout()
        row3.addWidget(QLabel("Xung CH6:"))

        self.bar_ch6 = QProgressBar()
        self.bar_ch6.setRange(1000, 2000)
        self.bar_ch6.setValue(1500)
        self.bar_ch6.setTextVisible(True)
        self.bar_ch6.setFormat("%v us")
        self.bar_ch6.setAlignment(Qt.AlignCenter)
        self.bar_ch6.setStyleSheet("""
            QProgressBar {
                background-color: #16202c;
                border: 1px solid #334455;
                border-radius: 4px;
                color: #ffffff;
                font-weight: bold;
                height: 24px;
            }
            QProgressBar::chunk {
                background-color: #0099cc;
                border-radius: 3px;
            }
        """)
        row3.addWidget(self.bar_ch6, stretch=2)

        self.lbl_tune_live = QLabel("GIÁ TRỊ LIVE: --")
        self.lbl_tune_live.setAlignment(Qt.AlignCenter)
        self.lbl_tune_live.setStyleSheet("""
            background-color: #0b1118;
            color: #ffdd00;
            font-size: 15px;
            font-weight: bold;
            font-family: Consolas, monospace;
            padding: 4px 12px;
            border: 2px solid #ffaa00;
            border-radius: 4px;
            min-width: 190px;
        """)
        row3.addWidget(self.lbl_tune_live)

        tune_layout.addLayout(row3)

        self.lbl_tune_status = QLabel("Trạng thái: Chưa kích hoạt (Khóa núm xoay).")
        self.lbl_tune_status.setStyleSheet("color: #8899aa; font-size: 11px; font-style: italic;")
        tune_layout.addWidget(self.lbl_tune_status)

        layout.addWidget(tune_group)

        # =====================================================================
        # 1. BẢNG CẤU HÌNH CÁC HỆ SỐ PID CHO CÁC VÒNG ĐIỀU KHIỂN
        # =====================================================================
        pid_group = QGroupBox("THÔNG SỐ BỘ ĐIỀU KHIỂN (PID)")
        grid = QGridLayout()
        grid.setSpacing(12)

        grid.addWidget(QLabel("TRỤC / KHÂU"),          0, 0)
        grid.addWidget(QLabel("Proportional (P)"),      0, 1, alignment=Qt.AlignCenter)
        grid.addWidget(QLabel("Integral (I)"),          0, 2, alignment=Qt.AlignCenter)
        grid.addWidget(QLabel("Derivative (D)"),        0, 3, alignment=Qt.AlignCenter)

        axes = [
            "ROLL_ANGLE", "PITCH_ANGLE", "YAW_ANGLE",
            "ROLL_RATE", "PITCH_RATE", "YAW_RATE",
            "ALT_POSITION", "ALT_VELOCITY",
            "POS_POSITION", "POS_VELOCITY"
        ]
        self.pid_inputs = {}

        for row, axis in enumerate(axes, start=1):
            lbl_axis = QLabel(f"{axis}:")
            lbl_axis.setStyleSheet("color: #ff9900; font-size: 13px; font-weight: bold;")
            grid.addWidget(lbl_axis, row, 0)
            self.pid_inputs[axis] = {}
            for col, param in enumerate(['P', 'I', 'D'], start=1):
                input_box = QLineEdit()
                input_box.setPlaceholderText("0.00")
                input_box.setAlignment(Qt.AlignCenter)
                input_box.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px; border-radius: 3px;")
                self.pid_inputs[axis][param] = input_box
                grid.addWidget(input_box, row, col)

                if axis in ["ROLL_ANGLE", "PITCH_ANGLE", "YAW_ANGLE", "ALT_POSITION", "POS_POSITION"] and param in ['I', 'D']:
                    input_box.setText("0.00")
                    input_box.setReadOnly(True)
                    input_box.setStyleSheet(
                        "background-color: #181d24; color: #555555; border: 1px solid #28303a;"
                    )
                elif axis == "YAW_RATE" and param == 'D':
                    input_box.setToolTip(
                        "Dự phòng (chưa dùng trong Yaw Rate PID) — giữ lại trong gói 27 float để tương thích Dongle."
                    )
                    input_box.setStyleSheet(
                        "background-color: #181e28; color: #7f8fa6; padding: 4px; border: 1px dashed #3d4f66; border-radius: 3px;"
                    )

        pid_group.setLayout(grid)
        layout.addWidget(pid_group)

        # =====================================================================
        # 2. KHU VỰC CẤU HÌNH GIỚI HẠN POSHOLD (POSITION LIMITS)
        # =====================================================================
        pos_tuning_group = QGroupBox("POSITION TUNING LIMITS")
        pos_layout = QGridLayout()
        pos_layout.setSpacing(12)

        lbl_style = "color: #00ccff; font-weight: bold; font-size: 12px;"

        lbl_accel = QLabel("Gia tốc hành trình Auto (WPNAV_ACCEL):")
        lbl_accel.setStyleSheet(lbl_style)
        lbl_accel.setToolTip("Gia tốc tăng tốc và hãm phanh danh định khi Drone tự bay chuyển điểm hoặc giữ vị trí (đơn vị: m/s²).")
        pos_layout.addWidget(lbl_accel, 0, 0)
        self.txt_max_accel_xy = QLineEdit()
        self.txt_max_accel_xy.setPlaceholderText("1.5 m/s²")
        self.txt_max_accel_xy.setToolTip("Gia tốc tăng/hãm phanh tự động Auto (m/s²)")
        self.txt_max_accel_xy.setAlignment(Qt.AlignCenter)
        self.txt_max_accel_xy.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px;")
        pos_layout.addWidget(self.txt_max_accel_xy, 0, 1)

        lbl_vel = QLabel("Tốc độ hành trình Auto (WPNAV_SPEED):")
        lbl_vel.setStyleSheet(lbl_style)
        lbl_vel.setToolTip("Tốc độ bay ngang tối đa khi Drone tự động bay giữa các điểm Waypoint hoặc tự về Home (đơn vị: m/s).")
        pos_layout.addWidget(lbl_vel, 0, 2)
        self.txt_max_vel_xy = QLineEdit()
        self.txt_max_vel_xy.setPlaceholderText("1.5 m/s")
        self.txt_max_vel_xy.setToolTip("Tốc độ bay hành trình tự động Auto (m/s)")
        self.txt_max_vel_xy.setAlignment(Qt.AlignCenter)
        self.txt_max_vel_xy.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px;")
        pos_layout.addWidget(self.txt_max_vel_xy, 0, 3)

        lbl_stick = QLabel("Vận tốc tay cầm tối đa (MAX_VEL_XY_STICK):")
        lbl_stick.setStyleSheet(lbl_style)
        pos_layout.addWidget(lbl_stick, 1, 0)
        self.txt_max_vel_xy_stick = QLineEdit()
        self.txt_max_vel_xy_stick.setPlaceholderText("6.0 m/s")
        self.txt_max_vel_xy_stick.setAlignment(Qt.AlignCenter)
        self.txt_max_vel_xy_stick.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px;")
        pos_layout.addWidget(self.txt_max_vel_xy_stick, 1, 1)

        lbl_lean = QLabel("Góc nghiêng tối đa PosHold (MAX_LEAN_ANGLE):")
        lbl_lean.setStyleSheet(lbl_style)
        pos_layout.addWidget(lbl_lean, 1, 2)
        self.txt_max_lean_angle = QLineEdit()
        self.txt_max_lean_angle.setPlaceholderText("30.0 deg")
        self.txt_max_lean_angle.setAlignment(Qt.AlignCenter)
        self.txt_max_lean_angle.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px;")
        pos_layout.addWidget(self.txt_max_lean_angle, 1, 3)

        pos_tuning_group.setLayout(pos_layout)
        layout.addWidget(pos_tuning_group)

        # Nút bấm gửi thông số PID và Position Limits xuống Drone
        self.btn_update_pid = QPushButton("🚀 GỬI CẬP NHẬT TOÀN BỘ BẢNG PID XUỐNG DRONE")
        self.btn_update_pid.setFixedHeight(44)
        self.btn_update_pid.setStyleSheet("""
            QPushButton {
                background-color: #007acc;
                color: white;
                font-weight: bold;
                font-size: 13px;
                border-radius: 4px;
            }
            QPushButton:hover { background-color: #0099ff; }
        """)
        self.btn_update_pid.clicked.connect(self.on_send_pid)
        layout.addWidget(self.btn_update_pid)

        # =====================================================================
        # 3. KHU VỰC CẤU HÌNH CÁC BỘ LỌC TẦN SỐ CẮT (BASIC FILTERS - LPF)
        # =====================================================================
        filter_group = QGroupBox("BASIC FILTERS (BỘ LỌC TẦN SỐ CẮT)")
        filter_layout = QGridLayout()
        filter_layout.setSpacing(12)

        lbl_gyro_lpf = QLabel("Gyro LPF [Dự phòng] (Hz):")
        lbl_gyro_lpf.setStyleSheet("color: #7f8fa6;")
        lbl_gyro_lpf.setToolTip("Dự phòng — giữ trong gói 27 float để tương thích Dongle; ICM-20602 đang dùng DLPF nội 92 Hz.")
        filter_layout.addWidget(lbl_gyro_lpf, 0, 0)
        self.txt_gyro_lpf = QLineEdit()
        self.txt_gyro_lpf.setPlaceholderText("80.0")
        self.txt_gyro_lpf.setToolTip("Dự phòng — không thay đổi DLPF phần cứng ICM-20602.")
        self.txt_gyro_lpf.setAlignment(Qt.AlignCenter)
        self.txt_gyro_lpf.setStyleSheet("background-color: #181e28; color: #7f8fa6; padding: 4px; border: 1px dashed #3d4f66;")
        filter_layout.addWidget(self.txt_gyro_lpf, 0, 1)

        filter_layout.addWidget(QLabel("Accel LPF (Hz):"), 0, 2)
        self.txt_accel_lpf = QLineEdit()
        self.txt_accel_lpf.setPlaceholderText("55.0")
        self.txt_accel_lpf.setAlignment(Qt.AlignCenter)
        self.txt_accel_lpf.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px;")
        filter_layout.addWidget(self.txt_accel_lpf, 0, 3)

        filter_layout.addWidget(QLabel("D-Term LPF (Hz):"), 0, 4)
        self.txt_dterm_lpf = QLineEdit()
        self.txt_dterm_lpf.setPlaceholderText("5.4")
        self.txt_dterm_lpf.setAlignment(Qt.AlignCenter)
        self.txt_dterm_lpf.setStyleSheet("background-color: #1e2633; color: #ffffff; padding: 4px;")
        filter_layout.addWidget(self.txt_dterm_lpf, 0, 5)

        self.btn_update_filters = QPushButton("⚡ GỬI BỘ LỌC")
        self.btn_update_filters.setFixedHeight(28)
        self.btn_update_filters.clicked.connect(self.on_send_filters)
        filter_layout.addWidget(self.btn_update_filters, 0, 6)

        filter_group.setLayout(filter_layout)
        layout.addWidget(filter_group)
        layout.addStretch()

        # Khởi tạo giá trị ban đầu cho Dropdown CH6
        self.cmb_tune_param.setCurrentIndex(0)

    def on_tune_param_changed(self, index):
        """Tự động điền giá trị Min - Max tối ưu khi người dùng chọn tham số tuning."""
        if 0 <= index < len(self.TUNE_ITEMS):
            _, _, def_min, def_max = self.TUNE_ITEMS[index]
            self.spin_tune_min.setValue(def_min)
            self.spin_tune_max.setValue(def_max)

    def on_start_tune(self):
        """Gửi lệnh kích hoạt CH6 Tuning xuống Drone."""
        param_id = self.cmb_tune_param.currentData()
        if param_id == 0 or param_id is None:
            QMessageBox.information(self, "Thông Báo", "Vui lòng chọn một tham số PID từ danh sách để bắt đầu tuning.")
            return

        min_val = self.spin_tune_min.value()
        max_val = self.spin_tune_max.value()

        if min_val >= max_val:
            QMessageBox.warning(self, "Lỗi Nhập Liệu", "Giá trị Min phải nhỏ hơn Max.")
            return

        cmd = f"SET_TUNE,{param_id},{min_val:.5f},{max_val:.5f}"
        self.command_sent.emit(cmd)
        self.lbl_tune_status.setText(
            f"Đã gửi cấu hình Param {param_id}. Soft-Pickup đang khóa 🔒 -> Hãy xoay núm CH6 lệch >15us để bắt đầu!"
        )

    def on_save_tune(self):
        """Gửi lệnh chốt lưu giá trị vừa tune vào Flash NVS và cập nhật ngay pid_config.json."""
        self.command_sent.emit("SAVE_TUNE")
        self.lbl_tune_status.setText("Đã gửi lệnh chốt lưu Flash NVS (Nếu đang bay: sẽ tự động lưu khi Disarm).")
        # Ràng buộc 5: Lưu ngay các giá trị hiện tại trên bảng vào pid_config.json
        try:
            self.get_payload() # get_payload() tự động gọi save_pid_to_file()
        except Exception as e:
            print(f"Lỗi tự động lưu file cấu hình: {e}")

    def on_stop_tune(self):
        """Gửi lệnh tắt chế độ tuning CH6."""
        self.cmb_tune_param.setCurrentIndex(0)
        self.command_sent.emit("STOP_TUNE")
        self.lbl_tune_status.setText("Đã tắt tuning CH6 (Khóa núm xoay, bảo lưu giá trị hiện tại).")
        self.lbl_tune_live.setText("GIÁ TRỊ LIVE: --")

    def on_tune_feedback(self, param_id, value, pwm):
        """
        Callback nhận bản tin [TUNE] từ Drone gửi về luồng Serial.
        Cập nhật vị trí thanh CH6 PWM, ô số lớn và ĐỒNG BỘ NGƯỢC vào bảng PID chính.
        """
        self.bar_ch6.setValue(int(pwm))
        txt_val = f"{value:.1f}" if value >= 10.0 else (f"{value:.4f}" if value < 0.1 else f"{value:.3f}")
        self.lbl_tune_live.setText(f"GIÁ TRỊ LIVE: {txt_val}")
        self.lbl_tune_status.setText(f"Đang tune Param {param_id} @ {pwm}us (Đang mở khóa)")

        # Ràng buộc 5: Đồng bộ ngược vào bảng QLineEdit chính
        targets = self.TUNE_MAP.get(param_id, [])
        for axis, param in targets:
            if axis in self.pid_inputs and param in self.pid_inputs[axis]:
                box = self.pid_inputs[axis][param]
                box.setText(txt_val)
                # Đổi màu nhẹ để phi công nhận biết ô này đang được thay đổi trực tiếp từ núm xoay
                box.setStyleSheet("background-color: #1a3320; color: #00ff88; font-weight: bold; border: 1px solid #00aa55;")

    def load_pid_from_file(self):
        """Đọc tệp cấu hình JSON từ đĩa cứng PC để hiển thị lên GUI khi khởi động app."""
        if os.path.exists(self.config_file):
            try:
                with open(self.config_file, "r") as f:
                    data = json.load(f)
                
                # Cập nhật các ô nhập PID
                for axis, params in data.items():
                    if axis in self.pid_inputs:
                        for param, val in params.items():
                            if param in self.pid_inputs[axis]:
                                self.pid_inputs[axis][param].setText(str(val))
                
                # Cập nhật thông số vị trí PosHold Tuning
                if "POS_TUNING" in data:
                    pos_data = data["POS_TUNING"]
                    self.txt_max_accel_xy.setText(str(pos_data.get("MAX_ACCEL_XY", "2.0")))
                    self.txt_max_vel_xy.setText(str(pos_data.get("MAX_VEL_XY", "2.0")))
                    self.txt_max_vel_xy_stick.setText(str(pos_data.get("MAX_VEL_XY_STICK", "6.0")))
                    self.txt_max_lean_angle.setText(str(pos_data.get("MAX_LEAN_ANGLE_POSHOLD", "30.0")))

                # Cập nhật giá trị tần số cắt bộ lọc
                if "FILTER" in data:
                    f_data = data["FILTER"]
                    self.txt_gyro_lpf.setText(str(f_data.get("GYRO_LPF", "80.0")))
                    self.txt_accel_lpf.setText(str(f_data.get("ACCEL_LPF", "55.0")))
                    self.txt_dterm_lpf.setText(str(f_data.get("DTERM_LPF", "5.4")))
            except Exception as e:
                print(f"Lỗi đọc file cấu hình: {e}")

    def save_pid_to_file(self, values, pos_tuning_values, filter_values):
        """Lưu trữ các giá trị PID và bộ lọc hiện tại trên ô nhập xuống tệp JSON cục bộ trên PC."""
        try:
            data = {}
            for k, val in values.items():
                axis, param = k.rsplit('_', 1)
                if axis not in data:
                    data[axis] = {}
                data[axis][param] = val
            data["POS_TUNING"] = pos_tuning_values
            data["FILTER"] = filter_values
            
            with open(self.config_file, "w") as f:
                json.dump(data, f, indent=4)
        except Exception as e:
            print(f"Lỗi lưu file cấu hình: {e}")

    def get_payload(self):
        """
        Đọc các ô giá trị nhập từ giao diện, tiến hành lưu lại cấu hình trên PC
        và đóng gói thành chuỗi chuẩn gồm 27 tham số phân tách bởi dấu phẩy để gửi xuống Drone.
        """
        values = {}
        axes = [
            "ROLL_ANGLE", "PITCH_ANGLE", "YAW_ANGLE",
            "ROLL_RATE", "PITCH_RATE", "YAW_RATE",
            "ALT_POSITION", "ALT_VELOCITY",
            "POS_POSITION", "POS_VELOCITY"
        ]
        
        # Đọc hệ số PID
        for axis in axes:
            for param in ['P', 'I', 'D']:
                text = self.pid_inputs[axis][param].text().strip()
                values[f"{axis}_{param}"] = float(text) if text else 0.0

        # Đọc 4 thông số PosHold Tuning
        max_accel_xy = float(self.txt_max_accel_xy.text().strip() or "2.0")
        max_vel_xy = float(self.txt_max_vel_xy.text().strip() or "2.0")
        max_vel_xy_stick = float(self.txt_max_vel_xy_stick.text().strip() or "6.0")
        max_lean_angle = float(self.txt_max_lean_angle.text().strip() or "30.0")

        pos_tuning_values = {
            "MAX_ACCEL_XY": max_accel_xy,
            "MAX_VEL_XY": max_vel_xy,
            "MAX_VEL_XY_STICK": max_vel_xy_stick,
            "MAX_LEAN_ANGLE_POSHOLD": max_lean_angle
        }

        # Đọc 3 hệ số bộ lọc tần số cắt
        gyro_lpf = float(self.txt_gyro_lpf.text().strip() or "80.0")
        accel_lpf = float(self.txt_accel_lpf.text().strip() or "55.0")
        dterm_lpf = float(self.txt_dterm_lpf.text().strip() or "5.4")

        filter_values = {
            "GYRO_LPF": gyro_lpf,
            "ACCEL_LPF": accel_lpf,
            "DTERM_LPF": dterm_lpf
        }

        # Tự động lưu cấu hình
        self.save_pid_to_file(values, pos_tuning_values, filter_values)

        # Định dạng chuỗi lệnh chuẩn SET_PID gồm 27 tham số gửi xuống MCU
        payload = (
            f"SET_PID,"
            f"{values['ROLL_ANGLE_P']},{values['PITCH_ANGLE_P']},{values['YAW_ANGLE_P']},"
            f"{values['ROLL_RATE_P']},{values['ROLL_RATE_I']},{values['ROLL_RATE_D']},"
            f"{values['PITCH_RATE_P']},{values['PITCH_RATE_I']},{values['PITCH_RATE_D']},"
            f"{values['YAW_RATE_P']},{values['YAW_RATE_I']},{values['YAW_RATE_D']},"
            f"{values['ALT_POSITION_P']},"
            f"{values['ALT_VELOCITY_P']},{values['ALT_VELOCITY_I']},{values['ALT_VELOCITY_D']},"
            f"{values['POS_POSITION_P']},"
            f"{values['POS_VELOCITY_P']},{values['POS_VELOCITY_I']},{values['POS_VELOCITY_D']},"
            f"{max_accel_xy},{max_vel_xy},{max_vel_xy_stick},{max_lean_angle},"
            f"{gyro_lpf},{accel_lpf},{dterm_lpf}"
        )
        return payload

    def on_send_pid(self):
        """Xử lý sự kiện khi nhấn nút gửi PID."""
        try:
            payload = self.get_payload()
            self.pid_send_requested.emit(payload, "PID")
        except ValueError:
            QMessageBox.warning(self, "Lỗi Nhập Liệu", "Vui lòng chỉ nhập số hợp lệ.")

    def on_send_filters(self):
        """Xử lý sự kiện khi nhấn nút gửi thông số bộ lọc tần số cắt."""
        try:
            payload = self.get_payload()
            self.pid_send_requested.emit(payload, "BỘ LỌC")
        except ValueError:
            QMessageBox.warning(self, "Lỗi Nhập Liệu", "Vui lòng chỉ nhập số hợp lệ.")
