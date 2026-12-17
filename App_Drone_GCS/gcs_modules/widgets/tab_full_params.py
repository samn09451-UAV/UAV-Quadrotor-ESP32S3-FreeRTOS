"""
==============================================================================
tab_full_params.py — Tab 4: FULL PARAMETER LIST
Widget quản lý toàn bộ tham số hệ thống bay ESP32-S3 kiểu ArduPilot.
==============================================================================
"""

import json
import math
import os
from PyQt5.QtCore import Qt, pyqtSignal, QTimer
from PyQt5.QtGui import QFont, QColor
from PyQt5.QtWidgets import (
    QWidget, QHBoxLayout, QVBoxLayout, QSplitter,
    QListWidget, QListWidgetItem, QTableWidget, QTableWidgetItem,
    QHeaderView, QLabel, QLineEdit, QPushButton,
    QCheckBox, QMessageBox, QFileDialog, QAbstractItemView
)

# ===========================================================================
# ĐỊNH NGHĨA METADATA THAM SỐ — Đồng bộ với Config.h & Controller.cpp
# Format: (name, group, default_value, unit, min, max, reboot_req, description)
# ===========================================================================
PARAMETER_GROUPS = [
    "🔍 TẤT CẢ",
    "📐 EKF ATTITUDE (Roll/Pitch)",
    "🔼 KALMAN ALTITUDE (Z)",
    "📍 KALMAN POSITION (XY/GPS)",
    "🧭 COMPASS & YAW",
    "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",
    "🛰️ GPS & SERIAL",
    "⚙️ PHẦN CỨNG / CHÂN GPIO",
]

# (name, group, default, unit, min, max, reboot_req, description)
# Lưu ý: reboot_req=True đánh dấu thông tin phần cứng CHỈ ĐỌC (không có trong ParamManager firmware)
ALL_PARAMETERS = [
    # ── EKF ATTITUDE (6-State Error-State EKF: Roll/Pitch/Yaw + Gyro Bias) ──
    ("EKF_GYRO_NOISE",   "📐 EKF ATTITUDE (Roll/Pitch)",  0.50,    "deg/√s",    0.001,  5.0,   False, "Sigma nhiễu Gyro trong ESEKF 6-State (đơn vị deg/√s). Tăng → tin Accel hơn (phản ứng mềm). Giảm → tin Gyro hơn."),
    ("EKF_ACCEL_NOISE",  "📐 EKF ATTITUDE (Roll/Pitch)",  0.10,    "g",         0.001,  2.0,   False, "Sigma nhiễu Gia tốc kế trong ESEKF 6-State (đơn vị g). Tăng → giảm ảnh hưởng rung động motor, nhưng phản ứng chậm hơn."),
    ("EKF_BIAS_NOISE",   "📐 EKF ATTITUDE (Roll/Pitch)",  0.003,   "deg/s/√s",  0.0001, 0.5,   False, "Tốc độ trôi Gyro bias trong ESEKF 6-State (deg/s/√s). Tăng → học bias nhanh hơn nhưng kém ổn định khi nhiễu cơ học lớn."),
    # ── KALMAN ALTITUDE ───────────────────────────────────────────────────
    ("Z_ACCEL_NOISE",    "🔼 KALMAN ALTITUDE (Z)",         0.0150,  "m/s²",      0.001,  1.0,   False, "Phương sai nhiễu gia tốc đứng Z. Tăng → bám sát áp kế BMP388 hơn. Giảm → bám sát IMU hơn."),
    ("Z_BARO_NOISE",     "🔼 KALMAN ALTITUDE (Z)",         0.1200,  "m",         0.005,  5.0,   False, "Phương sai nhiễu áp kế BMP388. Tăng → tin IMU hơn khi áp kế bị nhiễu gió hoặc rung."),
    # ── KALMAN POSITION ───────────────────────────────────────────────────
    ("XY_ACCEL_NOISE",   "📍 KALMAN POSITION (XY/GPS)",    0.50,    "m/s²",      0.01,   5.0,   False, "Phương sai nhiễu gia tốc ngang. Tăng → theo GPS nhiều hơn. Giảm → theo IMU nhiều hơn."),
    ("XY_GPS_POS_NOISE", "📍 KALMAN POSITION (XY/GPS)",    4.00,    "m",         0.1,    20.0,  False, "Phương sai nhiễu vị trí GPS. Cao → bộ lọc không tin hoàn toàn vào GPS thô nhiễu."),
    ("XY_GPS_VEL_NOISE", "📍 KALMAN POSITION (XY/GPS)",    0.50,    "m/s",       0.01,   5.0,   False, "Phương sai nhiễu vận tốc Doppler GPS. Nhỏ → tin vận tốc GPS nhiều hơn IMU."),
    ("XY_GPS_GATE_M",    "📍 KALMAN POSITION (XY/GPS)",    5.00,    "m",         0.5,    50.0,  False, "Ngưỡng cổng lọc gai vị trí GPS. Điểm GPS lệch quá ngưỡng này sẽ bị từ chối hoàn toàn."),
    # ── COMPASS & YAW ─────────────────────────────────────────────────────
    ("MAG_DECLINATION",  "🧭 COMPASS & YAW",              -1.70,    "deg",      -30.0,  30.0,  False, "Độ lệch từ thiên địa phương (Magnetic Declination). Việt Nam ≈ -1.7°. Căn chỉnh True North với GPS."),
    ("YAW_MAG_NOISE",    "🧭 COMPASS & YAW",               2.00,    "deg",       0.1,   20.0,  False, "Sigma nhiễu La bàn QMC5883P. Tăng → ít tin la bàn (phù hợp khi nhiễu từ động cơ/pin cao)."),
    # ── DYNAMICS ──────────────────────────────────────────────────────────
    ("MAX_VERT_SPEED",   "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",      2.00,   "m/s",       0.1, 10.0,  False, "Vận tốc leo/hạ tối đa chế độ AltHold khi kéo ga lên/xuống hết."),
    ("HOVER_THROTTLE",   "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",   1450.00,   "us",     1100.0,1800.0, False, "Điểm ga lơ lửng mặc định. Tự học và cập nhật sau mỗi chuyến bay AltHold."),
    ("MAX_THROTTLE",     "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",   2000.00,   "us",     1500.0,2100.0, False, "Xung PWM ga tối đa (Controller clamp). Không vượt quá giới hạn calib ESC."),
    ("MOTOR_MIN_PWM",    "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",   1100.00,   "us",     1000.0,1300.0, False, "PWM tối thiểu khi ARMED và quay idle. Điều chỉnh để motor không tắt đột ngột."),
    ("MOTOR_MAX_PWM",    "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",   1800.00,   "us",     1500.0,2000.0, False, "PWM tối đa cấp vào ESC. Giữ headroom nhỏ dưới MAX_THROTTLE."),
    ("MIS_FENCE_M",      "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",    300.00,   "m",        20.0,2000.0, False, "Bán kính hàng rào địa lý Auto Mission tối đa tính từ Home (chống bay nhầm lộ trình sân cũ trong Flash NVS)."),
    ("MIS_MAX_ALT_M",    "🚀 ĐỘNG LỰC HỌC & ĐỘNG CƠ",    120.00,   "m",         5.0, 500.0, False, "Trần độ cao tối đa cho phép của mỗi Waypoint trong Auto Mission."),
    # ── GPS (CHỈ ĐỌC) ─────────────────────────────────────────────────────
    # ⚠️ Các tham số GPS và GPIO bên dưới là THÔNG TIN PHẦN CỨNG CHỈ ĐỌC (Hardware Info).
    # Chúng KHÔNG được quản lý trong PARAM_TABLE của firmware (ParamManager.cpp)
    # nên bảng khóa chỉ đọc. Muốn thay đổi cần sửa Config.h và nạp lại firmware.
    ("GPS_BAUDRATE",     "🛰️ GPS & SERIAL",             115200.0,   "baud",   9600.0,921600.0,True, "🔒 Chỉ đọc — Baudrate UART GPS BZ-251. Phải sửa Config.h và nạp lại firmware!"),
    # ── GPIO PINS (CHỈ ĐỌC) ───────────────────────────────────────────────
    ("PIN_ICM_CS",       "⚙️ PHẦN CỨNG / CHÂN GPIO",        15.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân SPI CS IMU ICM-20602. Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_SPI_MOSI",     "⚙️ PHẦN CỨNG / CHÂN GPIO",        17.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân SPI MOSI. Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_SPI_MISO",     "⚙️ PHẦN CỨNG / CHÂN GPIO",        18.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân SPI MISO. Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_SPI_SCLK",     "⚙️ PHẦN CỨNG / CHÂN GPIO",        16.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân SPI Clock. Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_I2C_SDA",      "⚙️ PHẦN CỨNG / CHÂN GPIO",        21.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân I2C SDA (BMP388 & QMC5883P). Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_I2C_SCL",      "⚙️ PHẦN CỨNG / CHÂN GPIO",        36.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân I2C SCL. Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_MOTOR1",       "⚙️ PHẦN CỨNG / CHÂN GPIO",         6.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân PWM Motor 1 (Trước-Phải). Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_MOTOR2",       "⚙️ PHẦN CỨNG / CHÂN GPIO",         4.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân PWM Motor 2 (Sau-Phải). Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_MOTOR3",       "⚙️ PHẦN CỨNG / CHÂN GPIO",         5.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân PWM Motor 3 (Sau-Trái). Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_MOTOR4",       "⚙️ PHẦN CỨNG / CHÂN GPIO",         7.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân PWM Motor 4 (Trước-Trái). Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_RC",           "⚙️ PHẦN CỨNG / CHÂN GPIO",        48.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân UART RX CRSF tay cầm RC (RC_RX_PIN=48). Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_GPS_RX",       "⚙️ PHẦN CỨNG / CHÂN GPIO",        12.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân UART RX đọc GPS. Phải sửa Config.h và nạp lại firmware!"),
    ("PIN_GPS_TX",       "⚙️ PHẦN CỨNG / CHÂN GPIO",        13.0,   "GPIO",      0.0,  48.0,  True,  "🔒 Chỉ đọc — Chân UART TX gửi cấu hình GPS. Phải sửa Config.h và nạp lại firmware!"),
]

# Tạo dict metadata để tra cứu nhanh
_PARAM_META = {p[0]: p for p in ALL_PARAMETERS}


def format_param_val(val, param_name=""):
    """
    Định dạng hiển thị tham số chuẩn ArduPilot GCS:
    - Nếu là số nguyên hoặc các thông số phần cứng/cổng/baud/RC/GPIO (giá trị nguyên): hiển thị số nguyên (%d).
    - Nếu là số thực: định dạng gọn gàng, không bao giờ dùng ký hiệu số mũ khoa học (1.152e+05).
    """
    if val is None:
        return ""
    if isinstance(val, (int, float)):
        if float(val).is_integer():
            return str(int(round(val)))
        s = f"{val:.5f}".rstrip('0').rstrip('.')
        return s if s else "0"
    return str(val)


# ===========================================================================
# WIDGET CHÍNH
# ===========================================================================
class TabFullParams(QWidget):
    """
    Tab 4: FULL PARAMETER LIST — quản lý toàn bộ tham số hệ thống bay.
    Giao tiếp với drone qua signal param_send_requested(str).
    """
    # Tín hiệu gửi lệnh xuống Drone qua chuỗi Serial
    # Ví dụ: "GET_PARAMS", "SET_PARAM,EKF_GYRO_NOISE,4.5"
    param_send_requested = pyqtSignal(str)
    # Tín hiệu thông báo giá trị tham số vừa được thay đổi hoặc nạp từ Drone: (param_name, val)
    param_value_changed = pyqtSignal(str, float)

    # Cột
    COL_STATUS  = 0
    COL_NAME    = 1
    COL_VALUE   = 2
    COL_DEFAULT = 3
    COL_UNIT    = 4
    COL_RANGE   = 5
    COL_DESC    = 6

    def __init__(self, parent=None):
        super().__init__(parent)
        # Đường dẫn file lưu cấu hình tham số cục bộ trên PC (cạnh pid_config.json)
        base_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self.config_file = os.path.join(base_dir, "params_config.json")
        # Giá trị hiện tại: {name: float}
        self._params = {p[0]: p[2] for p in ALL_PARAMETERS}
        # Tham số đã sửa chưa ghi
        self._modified = set()
        # Nhóm đang hiển thị
        self._active_group = "🔍 TẤT CẢ"
        # Khoá event cellChanged tránh đệ quy
        self._updating = False
        # Trạng thái kết nối & hàng đợi gửi giãn nhịp (15ms/lệnh)
        self._is_connected = False
        self._is_loading = False
        self._load_count = 0
        self._write_queue = []
        self._write_total = 0

        self.load_params_from_file()
        self._build_ui()
        self.set_connected(False)
        self._populate_table("🔍 TẤT CẢ")
        self._update_stats()

    # ──────────────────────────────────────────────────────────────────── #
    #  BUILD UI                                                             #
    # ──────────────────────────────────────────────────────────────────── #
    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # ── Thanh tiêu đề ──────────────────────────────────────────────
        title_bar = QWidget()
        title_bar.setStyleSheet("background-color: #0d1117; border-bottom: 2px solid #007acc;")
        title_bar.setFixedHeight(46)
        tb_l = QHBoxLayout(title_bar)
        tb_l.setContentsMargins(14, 0, 14, 0)

        lbl_title = QLabel("📑  FULL PARAMETER LIST — Toàn bộ tham số hệ thống")
        lbl_title.setFont(QFont("Segoe UI", 13, QFont.Bold))
        lbl_title.setStyleSheet("color: #00ffcc; background: transparent; border: none;")

        self.lbl_stats = QLabel("Hiển thị: 0 / 0 | Đã sửa: 0")
        self.lbl_stats.setStyleSheet("color: #667788; font-size: 11px; background: transparent; border: none;")
        self.lbl_stats.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

        tb_l.addWidget(lbl_title)
        tb_l.addStretch()
        tb_l.addWidget(self.lbl_stats)
        root.addWidget(title_bar)

        # ── Splitter: Sidebar | Bảng | Panel ───────────────────────────
        splitter = QSplitter(Qt.Horizontal)
        splitter.setHandleWidth(1)
        splitter.setStyleSheet("QSplitter::handle { background: #2a2a3a; }")

        # ─ Sidebar ─────────────────────────────────────────────────────
        sidebar_w = QWidget()
        sidebar_w.setStyleSheet("background-color: #141922;")
        sidebar_w.setFixedWidth(225)
        sl = QVBoxLayout(sidebar_w)
        sl.setContentsMargins(0, 0, 0, 0)
        sl.setSpacing(0)

        sl_hdr = QLabel("  NHÓM THAM SỐ")
        sl_hdr.setFixedHeight(30)
        sl_hdr.setStyleSheet("background:#1a2233; color:#007acc; font-weight:bold; font-size:10px; border-bottom:1px solid #2a3a50;")

        self.sidebar = QListWidget()
        self.sidebar.setStyleSheet("""
            QListWidget { background:#141922; border:none; font-size:12px; }
            QListWidget::item { padding:9px 12px; color:#8090a0; border-bottom:1px solid #1e2a38; }
            QListWidget::item:selected { background:#0d3a6e; color:#00d4ff; border-left:3px solid #007acc; font-weight:bold; }
            QListWidget::item:hover { background:#1e2a3a; color:#c0d0e0; }
        """)
        for grp in PARAMETER_GROUPS:
            self.sidebar.addItem(QListWidgetItem(grp))
        self.sidebar.setCurrentRow(0)
        self.sidebar.currentRowChanged.connect(self._on_group_changed)

        sl.addWidget(sl_hdr)
        sl.addWidget(self.sidebar, stretch=1)
        splitter.addWidget(sidebar_w)

        # ─ Bảng ────────────────────────────────────────────────────────
        table_w = QWidget()
        table_w.setStyleSheet("background:#1a1a2a;")
        tl = QVBoxLayout(table_w)
        tl.setContentsMargins(0, 0, 0, 0)
        tl.setSpacing(0)

        # Thanh tìm kiếm
        search_bar = QWidget()
        search_bar.setStyleSheet("background:#1e2030; border-bottom:1px solid #2a2a3a;")
        search_bar.setFixedHeight(40)
        sb_l = QHBoxLayout(search_bar)
        sb_l.setContentsMargins(10, 4, 10, 4)

        self.search_box = QLineEdit()
        self.search_box.setPlaceholderText("🔍  Tìm kiếm tham số... (VD: kalman, hover, pid, decl)")
        self.search_box.setStyleSheet("""
            QLineEdit { background:#252535; color:#e0e8f0; border:1px solid #3a4a6a;
                        border-radius:4px; padding:3px 10px; font-size:12px; }
            QLineEdit:focus { border:1px solid #007acc; }
        """)
        self.search_box.textChanged.connect(self._on_search)

        self.chk_modified = QCheckBox("Chỉ hiện đã sửa")
        self.chk_modified.setStyleSheet("color:#ffaa44; font-size:11px; background:transparent; border:none;")
        self.chk_modified.toggled.connect(self._on_search)

        sb_l.addWidget(self.search_box, stretch=1)
        sb_l.addSpacing(10)
        sb_l.addWidget(self.chk_modified)
        tl.addWidget(search_bar)

        # Bảng chính
        self.table = QTableWidget()
        self.table.setColumnCount(7)
        self.table.setHorizontalHeaderLabels(
            ["", "Tên Tham Số", "Giá Trị Hiện Tại", "Mặc Định", "Đơn Vị", "Giới Hạn", "Mô Tả Chức Năng"]
        )
        self.table.setStyleSheet("""
            QTableWidget { 
                background-color: #141922; 
                alternate-background-color: #1a2233; 
                color: #d0d8e8; 
                gridline-color: #222e3d; 
                border: none; 
                font-size: 12px; 
            }
            QTableWidget::item { 
                padding: 3px 8px; 
                border-bottom: 1px solid #222e3d; 
            }
            QTableWidget::item:selected { 
                background-color: #0d4a8a; 
                color: #ffffff; 
            }
            QTableWidget::item:hover { 
                background-color: #223045; 
            }
            QHeaderView::section { 
                background: #111827; 
                color: #6a9abd; 
                padding: 5px 8px; 
                border: none;
                border-right: 1px solid #2a3a50; 
                border-bottom: 2px solid #007acc;
                font-weight: bold; 
                font-size: 11px; 
            }
            QTableWidget QLineEdit {
                background-color: #0e1626;
                color: #00f0ff;
                border: 1px solid #00a8ff;
                border-radius: 2px;
                padding: 2px 4px;
                font-weight: bold;
            }
        """)
        hdr = self.table.horizontalHeader()
        hdr.setSectionResizeMode(self.COL_STATUS,  QHeaderView.Fixed)
        hdr.setSectionResizeMode(self.COL_NAME,    QHeaderView.ResizeToContents)
        hdr.setSectionResizeMode(self.COL_VALUE,   QHeaderView.Fixed)
        hdr.setSectionResizeMode(self.COL_DEFAULT, QHeaderView.Fixed)
        hdr.setSectionResizeMode(self.COL_UNIT,    QHeaderView.Fixed)
        hdr.setSectionResizeMode(self.COL_RANGE,   QHeaderView.ResizeToContents)
        hdr.setSectionResizeMode(self.COL_DESC,    QHeaderView.Stretch)
        self.table.setColumnWidth(self.COL_STATUS,  26)
        self.table.setColumnWidth(self.COL_VALUE,  110)
        self.table.setColumnWidth(self.COL_DEFAULT, 95)
        self.table.setColumnWidth(self.COL_UNIT,    62)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.DoubleClicked | QAbstractItemView.SelectedClicked)
        self.table.setAlternatingRowColors(True)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(28)
        self.table.setWordWrap(False)
        self.table.cellChanged.connect(self._on_cell_changed)
        self.table.itemSelectionChanged.connect(self._on_row_selected)

        tl.addWidget(self.table, stretch=1)

        # Thanh mô tả
        desc_bar = QWidget()
        desc_bar.setStyleSheet("background:#0e131c; border-top:1px solid #252535;")
        desc_bar.setFixedHeight(50)
        dl = QHBoxLayout(desc_bar)
        dl.setContentsMargins(12, 4, 12, 4)
        self.lbl_desc = QLabel("→ Chọn một tham số để xem mô tả chi tiết...")
        self.lbl_desc.setStyleSheet("color:#7a8a9a; font-size:12px; background:transparent; border:none;")
        self.lbl_desc.setWordWrap(True)
        dl.addWidget(self.lbl_desc)
        tl.addWidget(desc_bar)

        splitter.addWidget(table_w)

        # ─ Panel thao tác ───────────────────────────────────────────────
        action_panel = QWidget()
        action_panel.setFixedWidth(190)
        action_panel.setStyleSheet("background:#0d1117; border-left:1px solid #1e2030;")
        al = QVBoxLayout(action_panel)
        al.setContentsMargins(8, 12, 8, 12)
        al.setSpacing(6)

        def _sec(txt):
            lb = QLabel(txt)
            lb.setStyleSheet("color:#3a5a7a; font-size:10px; font-weight:bold; background:transparent; border:none; padding-top:6px;")
            return lb

        def _btn(txt, color, tip=""):
            b = QPushButton(txt)
            b.setFixedHeight(34)
            b.setToolTip(tip)
            b.setStyleSheet(f"""
                QPushButton {{ background:{color}; color:white; border:none; border-radius:4px; font-weight:bold; font-size:12px; }}
                QPushButton:hover {{ background:{color}bb; }}
                QPushButton:pressed {{ background:{color}77; }}
                QPushButton:disabled {{ background:#333344; color:#555566; }}
            """)
            return b

        # Kết nối
        al.addWidget(_sec("── KẾT NỐI ──────"))
        self.btn_refresh = _btn("🔄  Refresh Params", "#1a4a7a", "Đọc tất cả tham số thực tế từ Drone")
        self.btn_refresh.clicked.connect(self._on_refresh)
        al.addWidget(self.btn_refresh)

        # Loading progress
        self.lbl_loading = QLabel("")
        self.lbl_loading.setStyleSheet("color:#ffaa00; font-size:10px; background:transparent; border:none;")
        self.lbl_loading.setAlignment(Qt.AlignCenter)
        al.addWidget(self.lbl_loading)

        # Ghi
        al.addWidget(_sec("── GHI THAM SỐ ──"))
        self.btn_write = _btn("🚀  Write Params", "#1a5a33", "Ghi tất cả tham số đã sửa xuống Drone và lưu Flash NVS")
        self.btn_write.setFixedHeight(42)
        self.btn_write.clicked.connect(self._on_write_params)
        al.addWidget(self.btn_write)

        self.btn_write_sel = _btn("✏️  Write Selected", "#153a22", "Chỉ ghi tham số đang chọn")
        self.btn_write_sel.clicked.connect(self._on_write_selected)
        al.addWidget(self.btn_write_sel)

        # File
        al.addWidget(_sec("── FILE .PARAM ───"))
        self.btn_load = _btn("📥  Load from File", "#1e2a55", "Nạp cấu hình từ file .param hoặc .json")
        self.btn_load.clicked.connect(self._on_load_file)
        al.addWidget(self.btn_load)

        self.btn_save = _btn("💾  Save to File", "#1e2a55", "Lưu tất cả tham số ra file .param")
        self.btn_save.clicked.connect(self._on_save_file)
        al.addWidget(self.btn_save)

        # Reset
        al.addWidget(_sec("── KHÔI PHỤC ─────"))
        self.btn_reset = _btn("↩️  Reset Defaults", "#4a1a00", "Đặt lại tất cả về giá trị mặc định gốc của firmware")
        self.btn_reset.clicked.connect(self._on_reset_defaults)
        al.addWidget(self.btn_reset)

        self.btn_reset_sel = _btn("↪️  Reset Selected", "#2e1200", "Chỉ khôi phục tham số đang chọn")
        self.btn_reset_sel.clicked.connect(self._on_reset_selected)
        al.addWidget(self.btn_reset_sel)

        al.addStretch()

        # Badge trạng thái
        al.addWidget(_sec("── TRẠNG THÁI ────"))
        self.lbl_conn_status = QLabel("● Chưa kết nối")
        self.lbl_conn_status.setStyleSheet("color:#ff6633; font-size:11px; font-weight:bold; background:transparent; border:none;")
        self.lbl_conn_status.setAlignment(Qt.AlignCenter)
        al.addWidget(self.lbl_conn_status)

        self.lbl_mod_count = QLabel("Đã sửa: 0 tham số")
        self.lbl_mod_count.setStyleSheet("color:#778899; font-size:11px; background:transparent; border:none;")
        self.lbl_mod_count.setAlignment(Qt.AlignCenter)
        al.addWidget(self.lbl_mod_count)

        splitter.addWidget(action_panel)
        splitter.setSizes([225, 880, 190])
        root.addWidget(splitter, stretch=1)

    # ──────────────────────────────────────────────────────────────────── #
    #  POPULATE TABLE                                                       #
    # ──────────────────────────────────────────────────────────────────── #
    def _populate_table(self, group: str, search: str = "", only_mod: bool = False):
        self._updating = True
        self.table.setRowCount(0)
        filtered = []
        for p in ALL_PARAMETERS:
            name, grp, default, unit, mn, mx, reboot, desc = p
            if group != "🔍 TẤT CẢ" and grp != group:
                continue
            if search:
                q = search.lower()
                if not (q in name.lower() or q in desc.lower() or q in unit.lower()):
                    continue
            if only_mod and name not in self._modified:
                continue
            filtered.append(p)

        self.table.setRowCount(len(filtered))
        for row, p in enumerate(filtered):
            name, grp, default, unit, mn, mx, reboot, desc = p
            cur = self._params[name]
            is_mod = name in self._modified

            # Status
            st = QTableWidgetItem()
            st.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            st.setTextAlignment(Qt.AlignCenter)
            if reboot:
                st.setText("🔒"); st.setForeground(QColor("#cc6666"))
                st.setToolTip("🔒 Chỉ đọc — Thông tin phần cứng (phải sửa Config.h và nạp lại firmware)")
            elif is_mod:
                st.setText("●"); st.setForeground(QColor("#ff8800"))
                st.setToolTip("✏️ Đã sửa — chưa ghi xuống Drone")
            else:
                st.setText("●"); st.setForeground(QColor("#22cc66"))
                st.setToolTip("✅ Đồng bộ với Drone")
            self.table.setItem(row, self.COL_STATUS, st)

            # Name
            ni = QTableWidgetItem(name)
            ni.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            ni.setFont(QFont("Consolas", 11, QFont.Bold if is_mod else QFont.Normal))
            ni.setForeground(QColor("#ffcc44" if is_mod else ("#8a7a7a" if reboot else "#77aadd")))
            ni.setData(Qt.UserRole, name)
            self.table.setItem(row, self.COL_NAME, ni)

            # Value (chỉ cho sửa tham số firmware thực sự; khóa chỉ đọc với thông tin phần cứng reboot=True)
            vs = format_param_val(cur, name)
            vi = QTableWidgetItem(vs)
            vi.setTextAlignment(Qt.AlignCenter)
            vi.setFont(QFont("Segoe UI", 12, QFont.Normal if reboot else QFont.Bold))
            if reboot:
                vi.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
                vi.setForeground(QColor("#8899aa"))
                vi.setToolTip("🔒 Tham số phần cứng chỉ đọc — sửa trong Config.h và nạp lại firmware")
            else:
                vi.setForeground(QColor("#ff8800" if is_mod else "#ffffff"))
                if is_mod: vi.setBackground(QColor("#2a1a00"))
            vi.setData(Qt.UserRole, name)
            self.table.setItem(row, self.COL_VALUE, vi)

            # Default (read-only)
            ds = format_param_val(default, name)
            di = QTableWidgetItem(ds)
            di.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            di.setTextAlignment(Qt.AlignCenter)
            di.setForeground(QColor("#445566"))
            self.table.setItem(row, self.COL_DEFAULT, di)

            # Unit
            ui_item = QTableWidgetItem(unit)
            ui_item.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            ui_item.setTextAlignment(Qt.AlignCenter)
            ui_item.setForeground(QColor("#5588aa"))
            self.table.setItem(row, self.COL_UNIT, ui_item)

            # Range
            ri = QTableWidgetItem(f"{format_param_val(mn, name)} – {format_param_val(mx, name)}")
            ri.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            ri.setTextAlignment(Qt.AlignCenter)
            ri.setForeground(QColor("#3a5544"))
            self.table.setItem(row, self.COL_RANGE, ri)

            # Desc
            di2 = QTableWidgetItem(desc)
            di2.setFlags(Qt.ItemIsSelectable | Qt.ItemIsEnabled)
            di2.setForeground(QColor("#6a7a8a"))
            di2.setFont(QFont("Segoe UI", 11))
            self.table.setItem(row, self.COL_DESC, di2)

            # Tô nền hàng reboot
            if reboot:
                for c in range(self.table.columnCount()):
                    it = self.table.item(row, c)
                    if it: it.setBackground(QColor("#1a0808"))

        self._updating = False
        self._update_stats(len(filtered))

    # ──────────────────────────────────────────────────────────────────── #
    #  SLOTS TỪ SERIAL WORKER (Drone → GCS)                                #
    # ──────────────────────────────────────────────────────────────────── #
    def update_param_from_drone(self, name: str, value_str: str):
        """Nhận giá trị tham số từ Drone, cập nhật bảng. Gọi từ luong_doc_serial."""
        try:
            val = float(value_str)
        except ValueError:
            return
        if name not in self._params:
            return

        self._params[name] = val
        self._modified.discard(name)  # Vừa load từ Drone → không coi là sửa
        self._load_count += 1
        self.lbl_loading.setText(f"⬇ Đang tải: {self._load_count} params...")
        self.param_value_changed.emit(name, val)

    def get_param_value(self, name: str):
        """Lấy giá trị hiện tại của một tham số (trả về None nếu không tồn tại)."""
        return self._params.get(name)

    def load_params_from_file(self):
        """Nạp giá trị tham số Tab 5 đã lưu cục bộ từ params_config.json (nếu có)."""
        if not os.path.exists(self.config_file):
            return
        try:
            with open(self.config_file, "r", encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                return

            raw_params = data.get("params", data) if "params" in data else data
            if isinstance(raw_params, dict):
                for name, val in raw_params.items():
                    if name not in self._params or _PARAM_META[name][6]:
                        continue
                    if isinstance(val, bool) or not isinstance(val, (int, float)):
                        continue
                    fval = float(val)
                    if not math.isfinite(fval):
                        continue
                    mn, mx = _PARAM_META[name][4], _PARAM_META[name][5]
                    if mn <= fval <= mx:
                        self._params[name] = fval

            pending = data.get("pending_write", [])
            self._modified.clear()
            if isinstance(pending, list):
                for name in pending:
                    if isinstance(name, str) and name in self._params and not _PARAM_META[name][6]:
                        self._modified.add(name)
        except Exception as e:
            print(f"[TabFullParams] Lỗi nạp {self.config_file}: {e}")

    def save_params_to_file(self):
        """Lưu toàn bộ giá trị tham số Tab 5 ra file params_config.json cạnh app."""
        try:
            payload = {
                "version": 1,
                "params": {p[0]: self._params[p[0]] for p in ALL_PARAMETERS},
                "pending_write": sorted(self._modified),
            }
            tmp_file = f"{self.config_file}.tmp"
            with open(tmp_file, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=4, ensure_ascii=False)
            os.replace(tmp_file, self.config_file)
        except Exception as e:
            print(f"[TabFullParams] Lỗi lưu {self.config_file}: {e}")

    def set_param_value(self, name: str, val: float, mark_modified: bool = False):
        """Cập nhật giá trị tham số từ bên ngoài (VD: từ Tab 2 EKF Tuning Dock)."""
        if name not in self._params:
            return
        self._params[name] = val
        if mark_modified:
            self._modified.add(name)
        else:
            self._modified.discard(name)

        # Cập nhật hiển thị dòng trên bảng nếu đang hiển thị
        for row in range(self.table.rowCount()):
            ni = self.table.item(row, self.COL_NAME)
            if ni and ni.data(Qt.UserRole) == name:
                self._refresh_row(row, name, val)
                break
        self._update_stats()
        self.save_params_to_file()

    def on_params_loading_complete(self):
        """Gọi khi nhận PARAM_END từ Drone — hoàn tất việc tải."""
        self._is_loading = False
        total = self._load_count
        self._load_count = 0
        self.lbl_loading.setText(f"✅ Đã tải {total} params từ Drone")
        self.btn_refresh.setEnabled(True)
        self.lbl_conn_status.setText(f"● Đã đồng bộ ({total})")
        self.lbl_conn_status.setStyleSheet("color:#00cc66; font-size:11px; font-weight:bold; background:transparent; border:none;")
        # Làm mới bảng & lưu lại snapshot vừa đồng bộ từ Drone
        self._populate_table(self._active_group, self.search_box.text(), self.chk_modified.isChecked())
        self.save_params_to_file()
        QTimer.singleShot(3000, lambda: self.lbl_loading.setText(""))

    def set_connected(self, connected: bool):
        """Cập nhật badge trạng thái kết nối và khóa nút Ghi khi chưa kết nối."""
        self._is_connected = bool(connected)
        if self._is_connected:
            self.lbl_conn_status.setText("● Đã kết nối")
            self.lbl_conn_status.setStyleSheet("color:#00cc66; font-size:11px; font-weight:bold; background:transparent; border:none;")
            self.btn_refresh.setEnabled(True)
            self.btn_write.setEnabled(True)
            self.btn_write_sel.setEnabled(True)
        else:
            self._write_queue.clear()
            self.lbl_conn_status.setText("● Chưa kết nối")
            self.lbl_conn_status.setStyleSheet("color:#ff6633; font-size:11px; font-weight:bold; background:transparent; border:none;")
            self.btn_refresh.setEnabled(False)
            self.btn_write.setEnabled(False)
            self.btn_write_sel.setEnabled(False)
            self.lbl_loading.setText("")

    # ──────────────────────────────────────────────────────────────────── #
    #  EVENTS                                                               #
    # ──────────────────────────────────────────────────────────────────── #
    def _on_group_changed(self, idx):
        if 0 <= idx < len(PARAMETER_GROUPS):
            self._active_group = PARAMETER_GROUPS[idx]
            self.search_box.clear()
            self._populate_table(self._active_group, "", self.chk_modified.isChecked())

    def _on_search(self):
        self._populate_table(self._active_group, self.search_box.text().strip(), self.chk_modified.isChecked())

    def _on_row_selected(self):
        row = self.table.currentRow()
        ni = self.table.item(row, self.COL_NAME)
        if ni is None: return
        name = ni.data(Qt.UserRole)
        if name not in _PARAM_META: return
        p = _PARAM_META[name]
        _, grp, default, unit, mn, mx, reboot, desc = p
        reboot_tag = "  <b style='color:#ff4444'>⚠ REBOOT Required</b>" if reboot else ""
        self.lbl_desc.setText(
            f"<b style='color:#77aadd'>{name}</b>  |  {grp}{reboot_tag}"
            f"<br><span style='color:#7a8a9a'>{desc}</span>"
        )

    def _on_cell_changed(self, row, col):
        if self._updating or col != self.COL_VALUE:
            return
        ni = self.table.item(row, self.COL_NAME)
        vi = self.table.item(row, self.COL_VALUE)
        if ni is None or vi is None: return
        name = ni.data(Qt.UserRole)
        text = vi.text().strip()

        try:
            new_val = float(text)
            p = _PARAM_META[name]
            if p[6]:
                # Khóa bảo vệ bổ sung cho hàng chỉ đọc phần cứng
                old = self._params[name]
                self._updating = True
                vi.setText(format_param_val(old, name))
                self._updating = False
                return
            mn, mx = p[4], p[5]
            if not (mn <= new_val <= mx):
                QMessageBox.warning(self, "Giá Trị Ngoài Giới Hạn",
                    f"<b>{name}</b><br>Giá trị <b>{new_val}</b> nằm ngoài dải cho phép "
                    f"<b>[{mn} – {mx}]</b>.<br>Vui lòng nhập lại.")
                old = self._params[name]
                self._updating = True
                vi.setText(format_param_val(old, name))
                self._updating = False
                return

            self._params[name] = new_val
            default_val = _PARAM_META[name][2]
            if abs(new_val - default_val) > 1e-9:
                self._modified.add(name)
            else:
                self._modified.discard(name)
            self._refresh_row(row, name, new_val)
            self._update_stats()
            self.save_params_to_file()
            self.param_value_changed.emit(name, new_val)

        except ValueError:
            old = self._params[name]
            self._updating = True
            vi.setText(format_param_val(old, name))
            self._updating = False

    def _refresh_row(self, row, name, val):
        is_mod = name in self._modified
        reboot = _PARAM_META[name][6]
        ni = self.table.item(row, self.COL_NAME)
        vi = self.table.item(row, self.COL_VALUE)
        si = self.table.item(row, self.COL_STATUS)

        prev_updating = self._updating
        self._updating = True
        try:
            if ni:
                ni.setFont(QFont("Consolas", 11, QFont.Bold if is_mod else QFont.Normal))
                ni.setForeground(QColor("#ffcc44" if is_mod else "#77aadd"))
            if vi:
                vi.setText(format_param_val(val, name))
                vi.setForeground(QColor("#ff8800" if is_mod else "#ffffff"))
                if is_mod:
                    vi.setBackground(QColor("#2a1a00"))
                else:
                    vi.setData(Qt.BackgroundRole, None)
            if si:
                if reboot:
                    si.setText("⚠"); si.setForeground(QColor("#ff4444"))
                elif is_mod:
                    si.setText("●"); si.setForeground(QColor("#ff8800"))
                else:
                    si.setText("●"); si.setForeground(QColor("#22cc66"))
        finally:
            self._updating = prev_updating

    def _update_stats(self, visible=None):
        if visible is None:
            visible = self.table.rowCount()
        mod = len(self._modified)
        self.lbl_stats.setText(f"Hiển thị: {visible} / {len(ALL_PARAMETERS)} | Đã sửa: {mod}")
        self.lbl_mod_count.setText(f"Đã sửa: {mod} tham số")
        label = f"🚀  Write Params ({mod})" if mod > 0 else "🚀  Write Params"
        self.btn_write.setText(label)

    # ──────────────────────────────────────────────────────────────────── #
    #  HANDLERS NÚT                                                         #
    # ──────────────────────────────────────────────────────────────────── #
    def _on_refresh(self):
        """Gửi lệnh GET_PARAMS xuống Drone."""
        self._is_loading = True
        self._load_count = 0
        self.btn_refresh.setEnabled(False)
        self.lbl_loading.setText("⬇ Đang gửi yêu cầu...")
        self.param_send_requested.emit("GET_PARAMS")
        # Timeout nếu Drone không phản hồi sau 8 giây
        QTimer.singleShot(8000, self._on_refresh_timeout)

    def _on_refresh_timeout(self):
        if self._is_loading:
            self._is_loading = False
            self.btn_refresh.setEnabled(True)
            self.lbl_loading.setText("⚠ Timeout — Drone không phản hồi")
            QTimer.singleShot(3000, lambda: self.lbl_loading.setText(""))

    def _on_write_params(self):
        if not self._is_connected:
            QMessageBox.warning(self, "Chưa Kết Nối Drone",
                "Không thể ghi tham số khi chưa kết nối cổng COM với Drone!\n"
                "Các thay đổi vẫn được lưu tạm cục bộ trên máy tính.")
            return

        # Lọc chắc chắn không bao giờ gửi các tham số chỉ đọc phần cứng (reboot=True)
        writable_mods = [n for n in sorted(self._modified) if n in _PARAM_META and not _PARAM_META[n][6]]
        if not writable_mods:
            QMessageBox.information(self, "Write Params",
                "Không có tham số nào cần ghi.\nHãy sửa ít nhất một giá trị tham số khả ghi trước.")
            return

        mod_list = "\n".join(f"  • {n} = {self._params[n]}" for n in writable_mods)
        ret = QMessageBox.question(self, "Xác nhận Write Params",
            f"Sẽ ghi {len(writable_mods)} tham số xuống Drone (giãn nhịp 15ms/lệnh) và lưu Flash NVS:\n\n{mod_list}",
            QMessageBox.Ok | QMessageBox.Cancel)
        if ret != QMessageBox.Ok:
            return

        # Xếp hàng gửi từng lệnh SET_PARAM cách nhau 15ms để tránh tràn bộ đệm UART/ESP-NOW
        self._write_queue = [(n, self._params[n]) for n in writable_mods]
        self._write_total = len(self._write_queue)
        self.btn_write.setEnabled(False)
        self.btn_write_sel.setEnabled(False)
        self._send_next_write_param()

    def _send_next_write_param(self):
        """Gửi tuần tự từng lệnh SET_PARAM cách nhau 15ms qua QTimer (không đóng băng GUI)."""
        if not self._is_connected:
            self._write_queue.clear()
            self.lbl_loading.setText("⚠ Đã hủy ghi do mất kết nối")
            return

        if not self._write_queue:
            total = self._write_total
            self._write_total = 0
            self.btn_write.setEnabled(self._is_connected)
            self.btn_write_sel.setEnabled(self._is_connected)
            self.lbl_loading.setText(f"✅ Đã ghi {total} tham số")
            self._populate_table(self._active_group, self.search_box.text(), self.chk_modified.isChecked())
            self.save_params_to_file()
            QMessageBox.information(self, "Thành Công",
                f"✅ Đã gửi {total} lệnh SET_PARAM xuống Drone (15ms/gói).\n"
                f"Drone sẽ cập nhật RAM ngay lập tức và lưu Flash NVS trong nền.")
            QTimer.singleShot(3000, lambda: self.lbl_loading.setText(""))
            return

        name, val = self._write_queue.pop(0)
        sent_idx = self._write_total - len(self._write_queue)
        self.lbl_loading.setText(f"⬆ Đang ghi {sent_idx}/{self._write_total}: {name}")
        self.param_send_requested.emit(f"SET_PARAM,{name},{val}")
        self._modified.discard(name)
        QTimer.singleShot(15, self._send_next_write_param)

    def _on_write_selected(self):
        if not self._is_connected:
            QMessageBox.warning(self, "Chưa Kết Nối Drone",
                "Không thể ghi tham số khi chưa kết nối cổng COM với Drone!")
            return
        row = self.table.currentRow()
        if row < 0:
            QMessageBox.information(self, "Write Selected", "Chọn một hàng tham số trước.")
            return
        ni = self.table.item(row, self.COL_NAME)
        if ni is None: return
        name = ni.data(Qt.UserRole)
        if _PARAM_META[name][6]:
            QMessageBox.information(self, "Tham Số Chỉ Đọc",
                f"<b>{name}</b> là thông tin phần cứng chỉ đọc (không có trong ParamManager firmware).\n"
                f"Để thay đổi, vui lòng sửa trong file <b>Config.h</b> và nạp lại firmware.")
            return
        val  = self._params[name]
        ret = QMessageBox.question(self, "Write Selected",
            f"Ghi tham số <b>{name}</b> = <b>{val}</b> xuống Drone?",
            QMessageBox.Ok | QMessageBox.Cancel)
        if ret == QMessageBox.Ok:
            self.param_send_requested.emit(f"SET_PARAM,{name},{val}")
            self._modified.discard(name)
            self._refresh_row(row, name, val)
            self._update_stats()
            self.save_params_to_file()

    def _on_load_file(self):
        path, _ = QFileDialog.getOpenFileName(self, "Mở file tham số", "",
            "Param Files (*.param *.json);;All Files (*)")
        if not path: return
        try:
            loaded = {}
            if path.endswith(".json"):
                with open(path, "r", encoding="utf-8") as f:
                    raw = json.load(f)
                if isinstance(raw, dict) and isinstance(raw.get("params"), dict):
                    loaded = raw["params"]
                elif isinstance(raw, dict):
                    loaded = raw
            else:
                with open(path, "r", encoding="utf-8") as f:
                    for line in f:
                        line = line.strip()
                        if not line or line.startswith("#"): continue
                        parts = line.split(",")
                        if len(parts) == 2:
                            try: loaded[parts[0].strip()] = float(parts[1].strip())
                            except ValueError: pass

            count = 0
            for name, val in loaded.items():
                if name in self._params and not _PARAM_META[name][6]:
                    self._params[name] = val
                    default_val = _PARAM_META[name][2]
                    if abs(val - default_val) > 1e-9:
                        self._modified.add(name)
                    count += 1

            self._populate_table(self._active_group, self.search_box.text(), self.chk_modified.isChecked())
            self.save_params_to_file()
            QMessageBox.information(self, "Load File", f"✅ Đã nạp {count} tham số từ file:\n{path}")
        except Exception as e:
            QMessageBox.warning(self, "Lỗi Load File", f"Không thể đọc file:\n{e}")

    def _on_save_file(self):
        path, _ = QFileDialog.getSaveFileName(self, "Lưu file tham số", "drone_params.param",
            "Param Files (*.param);;JSON Files (*.json);;All Files (*)")
        if not path: return
        try:
            if path.endswith(".json"):
                with open(path, "w") as f:
                    json.dump(self._params, f, indent=4)
            else:
                with open(path, "w", encoding="utf-8") as f:
                    f.write("# Drone FC ESP32-S3 — Parameter File\n")
                    f.write(f"# Total: {len(self._params)} parameters\n#\n")
                    for p in ALL_PARAMETERS:
                        f.write(f"{p[0]},{self._params[p[0]]}\n")
            QMessageBox.information(self, "Save File",
                f"✅ Đã lưu {len(self._params)} tham số vào:\n{path}")
        except Exception as e:
            QMessageBox.warning(self, "Lỗi Save File", f"Không thể lưu file:\n{e}")

    def _on_reset_defaults(self):
        ret = QMessageBox.question(self, "Reset Defaults",
            "↩️ Đặt lại TẤT CẢ tham số về giá trị mặc định gốc của firmware?\n\n"
            "Thao tác này không ghi xuống Drone ngay. Nhấn 'Write Params' sau đó.",
            QMessageBox.Yes | QMessageBox.No)
        if ret == QMessageBox.Yes:
            for p in ALL_PARAMETERS:
                self._params[p[0]] = p[2]
            self._modified.clear()
            self.chk_modified.setChecked(False)
            self._populate_table(self._active_group, self.search_box.text(), False)
            self.save_params_to_file()

    def _on_reset_selected(self):
        row = self.table.currentRow()
        if row < 0: return
        ni = self.table.item(row, self.COL_NAME)
        if ni is None: return
        name = ni.data(Qt.UserRole)
        default_val = _PARAM_META[name][2]
        self._params[name] = default_val
        self._modified.discard(name)
        self._refresh_row(row, name, default_val)
        self._update_stats()
        self.save_params_to_file()
