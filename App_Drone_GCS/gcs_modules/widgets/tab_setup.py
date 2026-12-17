import os
from PyQt5.QtCore import Qt, pyqtSignal, QTimer
from PyQt5.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
                             QListWidget, QStackedWidget, QGroupBox, QLabel,
                             QPushButton, QProgressBar, QMessageBox)
from gcs_modules.widgets.tab_pid import TabPid

# =============================================================================
# HẰNG SỐ NHẬN DẠNG BẢN TIN TỪ DRONE
# Các chuỗi này phải khớp chính xác với lệnh sendGCSMessage() trong firmware.
# Nếu sửa bên Drone thì phải sửa cả đây và ngược lại.
# =============================================================================
MSG_ACCEL_WAIT      = "Calib Accel: Dat Drone yen tren mat phang!"
MSG_ACCEL_SAMPLING  = "Calib Accel: Dang lay mau (5000 mau)..."
MSG_ACCEL_OFFSETS   = "AccelCalib:Offsets:"      # Theo sau là "bx,by,bz"
MSG_ACCEL_DONE      = "Calib Accel: THANH CONG"

MSG_MAG_START       = "Calib Mag: Hay xoay Drone"
MSG_MAG_COUNTDOWN   = "Calib Mag: Con lai"        # Theo sau là "N giay..."
MSG_MAG_OFFSETS     = "MagCalib:Offsets:"         # Theo sau là "ox,oy,oz"
MSG_MAG_SCALES      = "MagCalib:Scales:"          # Theo sau là "sx,sy,sz"
MSG_MAG_DONE        = "Calib Mag: THANH CONG"

MSG_RC_COUNTDOWN    = "Calib CRSF: Con lai"       # Khớp RC_Receiver.cpp: "Calib CRSF: Con lai N giay..."
MSG_RC_FAIL         = "Calib RC: THAT BAI"
MSG_RC_DONE         = "Calib RC CRSF: THANH CONG" # Khớp RC_Receiver.cpp: "Calib RC CRSF: THANH CONG (Da luu Flash)"


# =============================================================================
# TRANG HIỆU CHUẨN GIA TỐC KẾ
# =============================================================================
class TabAccelCalib(QWidget):
    """Giao diện hiệu chuẩn gia tốc kế (Accel Level Calibration)."""

    def __init__(self, parent_tab):
        super().__init__()
        self.parent_tab = parent_tab
        self._build_ui()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        group = QGroupBox("HIỆU CHUẨN GIA TỐC KẾ (ACCEL LEVEL)")
        g_layout = QVBoxLayout()

        # Hướng dẫn
        desc = QLabel(
            "Đặt Drone cố định trên mặt phẳng ngang thăng bằng tuyệt đối trước khi nhấn hiệu chuẩn.\n"
            "Không di chuyển hay chạm vào Drone trong quá trình lấy mẫu (khoảng 3 giây)."
        )
        desc.setStyleSheet("color: #ccc; font-size: 13px;")
        desc.setWordWrap(True)
        g_layout.addWidget(desc)
        g_layout.addSpacing(20)

        # Nhóm hiển thị kết quả offset
        result_group = QGroupBox("Giá trị bù gia tốc (Accel Offsets)")
        result_layout = QGridLayout()
        self.lbl_offset_x = QLabel("Offset X: --")
        self.lbl_offset_y = QLabel("Offset Y: --")
        self.lbl_offset_z = QLabel("Offset Z: --")
        for lbl in [self.lbl_offset_x, self.lbl_offset_y, self.lbl_offset_z]:
            lbl.setStyleSheet("font-size: 14px; color: #ff9900;")
        result_layout.addWidget(self.lbl_offset_x, 0, 0)
        result_layout.addWidget(self.lbl_offset_y, 0, 1)
        result_layout.addWidget(self.lbl_offset_z, 0, 2)
        result_group.setLayout(result_layout)
        g_layout.addWidget(result_group)
        g_layout.addSpacing(30)

        # Nút bắt đầu
        self.btn_calib = QPushButton("🚀 BẮT ĐẦU HIỆU CHUẨN GIA TỐC")
        self.btn_calib.setStyleSheet("""
            QPushButton { background-color: #d35400; color: white; font-size: 14px; font-weight: bold; border-radius: 4px; padding: 12px; }
            QPushButton:hover { background-color: #e67e22; }
        """)
        self.btn_calib.clicked.connect(self._on_start_calib)
        g_layout.addWidget(self.btn_calib)

        # Nhãn trạng thái
        self.lbl_status = QLabel("Trạng thái: Sẵn sàng")
        self.lbl_status.setStyleSheet("color: #00ffcc; font-size: 13px; font-style: italic;")
        g_layout.addWidget(self.lbl_status)

        g_layout.addStretch()
        group.setLayout(g_layout)
        layout.addWidget(group)

    def _on_start_calib(self):
        reply = QMessageBox.question(
            self, "Xác nhận Hiệu chuẩn",
            "Đảm bảo Drone nằm ngang và tĩnh lặng.\nBắt đầu hiệu chuẩn gia tốc kế?",
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            self.lbl_status.setText("Trạng thái: Đã gửi lệnh, chờ Drone phản hồi...")
            self.lbl_offset_x.setText("Offset X: --")
            self.lbl_offset_y.setText("Offset Y: --")
            self.lbl_offset_z.setText("Offset Z: --")
            self.parent_tab.setup_command_requested.emit("c")

    def parse_log(self, text):
        """
        Bóc tách bản tin từ Drone và cập nhật UI.
        Các keyword được định nghĩa ở đầu file để dễ bảo trì.
        """
        if "Calib Gyro: Phat hien rung lac" in text:
            self.lbl_status.setText("Trạng thái: ⚠️ Phát hiện rung lắc! Đang chờ Drone đứng yên...")

        elif "Calib Gyro: Dang thuc hien" in text:
            self.lbl_status.setText("Trạng thái: Đang kiểm tra bất động & lấy mẫu Gyro (3000 mẫu)...")

        elif "Calib Gyro: Hoan tat" in text:
            self.lbl_status.setText("Trạng thái: ✅ Gyro hoàn tất! Chuyển sang lấy mẫu gia tốc...")

        elif MSG_ACCEL_WAIT in text:
            self.lbl_status.setText("Trạng thái: Đặt Drone thăng bằng, tĩnh lặng...")

        elif MSG_ACCEL_SAMPLING in text:
            self.lbl_status.setText("Trạng thái: Đang lấy mẫu (5000 mẫu)...")

        elif text.startswith(MSG_ACCEL_OFFSETS):
            # Định dạng: "AccelCalib:Offsets:bx,by,bz"
            try:
                values = text[len(MSG_ACCEL_OFFSETS):].split(",")
                bx, by, bz = float(values[0]), float(values[1]), float(values[2])
                self.lbl_offset_x.setText(f"Offset X: {bx:.4f}")
                self.lbl_offset_y.setText(f"Offset Y: {by:.4f}")
                self.lbl_offset_z.setText(f"Offset Z: {bz:.4f}")
            except (ValueError, IndexError):
                self.lbl_status.setText("Trạng thái: Lỗi đọc offset (dữ liệu bị hỏng)")

        elif MSG_ACCEL_DONE in text:
            self.lbl_status.setText("Trạng thái: ✅ Hiệu chuẩn THÀNH CÔNG và đã lưu Flash!")
            QMessageBox.information(self, "Thành Công", "Hiệu chuẩn gia tốc kế thành công!\nDữ liệu đã được ghi nhớ vào Flash NVS.")


# =============================================================================
# TRANG HIỆU CHUẨN LA BÀN
# =============================================================================
class TabCompassCalib(QWidget):
    """Giao diện hiệu chuẩn la bàn (Compass / Magnetometer Calibration)."""

    CALIB_DURATION_MS = 30000  # Thời gian thu mẫu tối đa: 30 giây (khớp với firmware Sphere Fit)

    def __init__(self, parent_tab):
        super().__init__()
        self.parent_tab = parent_tab
        self._timer_elapsed_ms = 0
        self._build_ui()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        group = QGroupBox("HIỆU CHUẨN LA BÀN (COMPASS CALIBRATION)")
        g_layout = QVBoxLayout()

        # Hướng dẫn
        desc = QLabel(
            "Sau khi nhấn nút bắt đầu, hãy nâng Drone lên cách xa các vật thể kim loại,\n"
            "và xoay liên tục Drone quanh cả 3 trục (nhào lộn lật úp, xoay tròn ngang dọc)\n"
            "trong vòng 30 giây để vẽ đầy đủ quả cầu từ trường."
        )
        desc.setStyleSheet("color: #ccc; font-size: 13px;")
        desc.setWordWrap(True)
        g_layout.addWidget(desc)
        g_layout.addSpacing(20)

        # Thanh tiến trình đếm ngược
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        self.progress_bar.setFixedHeight(30)
        self.progress_bar.setStyleSheet("""
            QProgressBar { border: 1px solid #444; border-radius: 4px; text-align: center; color: white; background: #333; }
            QProgressBar::chunk { background-color: #007acc; }
        """)
        g_layout.addWidget(self.progress_bar)

        # Nhóm hiển thị tham số kết quả
        result_group = QGroupBox("Thông số hiệu chỉnh từ trường la bàn (Magnetometer Calibration Parameters)")
        result_layout = QGridLayout()
        self.lbl_off_x = QLabel("Offset X: --")
        self.lbl_off_y = QLabel("Offset Y: --")
        self.lbl_off_z = QLabel("Offset Z: --")
        self.lbl_scl_x = QLabel("Scale X: --")
        self.lbl_scl_y = QLabel("Scale Y: --")
        self.lbl_scl_z = QLabel("Scale Z: --")
        for lbl in [self.lbl_off_x, self.lbl_off_y, self.lbl_off_z,
                    self.lbl_scl_x, self.lbl_scl_y, self.lbl_scl_z]:
            lbl.setStyleSheet("font-size: 13px; color: #00ffcc;")
        result_layout.addWidget(self.lbl_off_x, 0, 0)
        result_layout.addWidget(self.lbl_off_y, 0, 1)
        result_layout.addWidget(self.lbl_off_z, 0, 2)
        result_layout.addWidget(self.lbl_scl_x, 1, 0)
        result_layout.addWidget(self.lbl_scl_y, 1, 1)
        result_layout.addWidget(self.lbl_scl_z, 1, 2)
        result_group.setLayout(result_layout)
        g_layout.addWidget(result_group)
        g_layout.addSpacing(20)

        # Nút bắt đầu
        self.btn_calib = QPushButton("🧭 BẮT ĐẦU HIỆU CHUẨN LA BÀN")
        self.btn_calib.setStyleSheet("""
            QPushButton { background-color: #27ae60; color: white; font-size: 14px; font-weight: bold; border-radius: 4px; padding: 12px; }
            QPushButton:hover { background-color: #2ecc71; }
        """)
        self.btn_calib.clicked.connect(self._on_start_calib)
        g_layout.addWidget(self.btn_calib)

        # Nhãn trạng thái
        self.lbl_status = QLabel("Trạng thái: Sẵn sàng")
        self.lbl_status.setStyleSheet("color: #ff9900; font-size: 13px; font-style: italic;")
        g_layout.addWidget(self.lbl_status)

        # Timer nội bộ để kéo thanh tiến trình mượt mà trong 15 giây
        self._timer = QTimer()
        self._timer.setInterval(100)  # Cập nhật mỗi 100ms
        self._timer.timeout.connect(self._on_timer_tick)

        g_layout.addStretch()
        group.setLayout(g_layout)
        layout.addWidget(group)

    def _on_start_calib(self):
        reply = QMessageBox.question(
            self, "Xác nhận Hiệu chuẩn",
            "Đảm bảo Drone không gần vật nhiễu kim loại.\nBắt đầu xoay ngay sau khi nhấn OK. Tiến hành?",
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            # Đặt lại UI
            self._timer_elapsed_ms = 0
            self.progress_bar.setValue(0)
            self.progress_bar.setStyleSheet("""
                QProgressBar { border: 1px solid #444; border-radius: 4px; text-align: center; color: white; background: #333; }
                QProgressBar::chunk { background-color: #d35400; }
            """)
            self.lbl_off_x.setText("Offset X: --")
            self.lbl_off_y.setText("Offset Y: --")
            self.lbl_off_z.setText("Offset Z: --")
            self.lbl_scl_x.setText("Scale X: --")
            self.lbl_scl_y.setText("Scale Y: --")
            self.lbl_scl_z.setText("Scale Z: --")
            self.lbl_status.setText("Trạng thái: Đã gửi lệnh, hãy bắt đầu xoay Drone!")
            self.parent_tab.setup_command_requested.emit("m")
            # Kích hoạt timer sau 2 giây (Drone cần delay để khởi động routine)
            QTimer.singleShot(2000, self._timer.start)

    def _on_timer_tick(self):
        """Cập nhật thanh tiến trình mỗi 100ms."""
        self._timer_elapsed_ms += 100
        progress = int((self._timer_elapsed_ms / self.CALIB_DURATION_MS) * 100)
        if progress >= 100:
            self.progress_bar.setValue(100)
            self._timer.stop()
            self.lbl_status.setText("Trạng thái: Chờ Drone tính toán và gửi tham số...")
        else:
            self.progress_bar.setValue(progress)

    def parse_log(self, text):
        """
        Bóc tách bản tin từ Drone và cập nhật UI.
        Các keyword được định nghĩa ở đầu file để dễ bảo trì.
        """
        if MSG_MAG_COUNTDOWN in text:
            self.lbl_status.setText(f"Trạng thái: {text.strip()}")

        elif text.startswith(MSG_MAG_OFFSETS):
            # Định dạng: "MagCalib:Offsets:ox,oy,oz"
            try:
                values = text[len(MSG_MAG_OFFSETS):].split(",")
                ox, oy, oz = float(values[0]), float(values[1]), float(values[2])
                self.lbl_off_x.setText(f"Offset X: {ox:.2f}")
                self.lbl_off_y.setText(f"Offset Y: {oy:.2f}")
                self.lbl_off_z.setText(f"Offset Z: {oz:.2f}")
            except (ValueError, IndexError):
                self.lbl_status.setText("Trạng thái: Lỗi đọc Offsets (dữ liệu bị hỏng)")

        elif text.startswith(MSG_MAG_SCALES):
            # Định dạng: "MagCalib:Scales:sx,sy,sz"
            try:
                values = text[len(MSG_MAG_SCALES):].split(",")
                sx, sy, sz = float(values[0]), float(values[1]), float(values[2])
                self.lbl_scl_x.setText(f"Scale X: {sx:.4f}")
                self.lbl_scl_y.setText(f"Scale Y: {sy:.4f}")
                self.lbl_scl_z.setText(f"Scale Z: {sz:.4f}")
            except (ValueError, IndexError):
                self.lbl_status.setText("Trạng thái: Lỗi đọc Scales (dữ liệu bị hỏng)")

        elif MSG_MAG_DONE in text:
            self.progress_bar.setStyleSheet("""
                QProgressBar { border: 1px solid #444; border-radius: 4px; text-align: center; color: white; background: #333; }
                QProgressBar::chunk { background-color: #2ecc71; }
            """)
            self.lbl_status.setText("Trạng thái: ✅ Hiệu chuẩn la bàn THÀNH CÔNG và đã lưu Flash!")
            QMessageBox.information(self, "Thành Công",
                                    "Hiệu chuẩn la bàn thành công!\nOffsets & Scales đã được nạp trực tiếp.")

        elif "Calib Mag: THAT BAI" in text:
            self.progress_bar.setStyleSheet("""
                QProgressBar { border: 1px solid #444; border-radius: 4px; text-align: center; color: white; background: #333; }
                QProgressBar::chunk { background-color: #e74c3c; }
            """)
            self.lbl_status.setText(f"Trạng thái: ❌ {text.strip()}")
            QMessageBox.warning(self, "Hiệu Chuẩn Thất Bại",
                                f"{text.strip()}\n\nVui lòng thử lại và xoay đủ 3 trục (Nằm ngang, Dựng mũi 90°, Nghiêng cánh 90°)!")


# =============================================================================
# TRANG HIỆU CHUẨN TAY CẦM (RADIO / RC)
# =============================================================================
class TabRadioCalib(QWidget):
    """Giao diện hiệu chuẩn tay cầm điều khiển (Radio Calibration)."""

    def __init__(self, parent_tab):
        super().__init__()
        self.parent_tab = parent_tab
        self._build_ui()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        group = QGroupBox("HIỆU CHUẨN TAY CẦM (RADIO CALIBRATION)")
        g_layout = QVBoxLayout()

        # Hướng dẫn
        desc = QLabel(
            "Di chuyển tất cả các cần gạt (Roll, Pitch, Throttle, Yaw) hết biên độ\n"
            "và gạt qua lại các công tắc, xoay núm vặn phụ trợ (Arm, Tuning Ch6, Flight Mode) để tìm giá trị tối đa/tối thiểu."
        )
        desc.setStyleSheet("color: #ccc; font-size: 13px;")
        g_layout.addWidget(desc)
        g_layout.addSpacing(20)

        # 7 thanh trượt hiển thị dải xung trực quan cho từng kênh
        channels_info = [
            ("Roll (Ch1)",        "rcRoll"),
            ("Pitch (Ch2)",       "rcPitch"),
            ("Throttle (Ch3)",    "rcThrottle"),
            ("Yaw (Ch4)",         "rcYaw"),
            ("Arm (Ch5)",         "rcArm"),
            ("Tuning (Ch6)",      "rcCh6"),
            ("Flight Mode (Ch7)", "rcMode"),
        ]
        self._channel_bars = {}
        grid = QGridLayout()
        grid.setSpacing(10)
        for row, (ch_name, ch_key) in enumerate(channels_info):
            lbl = QLabel(ch_name)
            lbl.setStyleSheet("font-size: 13px; color: #fff;")
            grid.addWidget(lbl, row, 0)

            pb = QProgressBar()
            pb.setRange(1000, 2000)
            pb.setValue(1500)
            pb.setFixedHeight(22)
            pb.setAlignment(Qt.AlignCenter)
            pb.setTextVisible(True)
            pb.setFormat(" %v us")
            if ch_key == "rcCh6":
                # Nổi bật riêng cho núm xoay Tuning CH6 (màu cam hổ phách)
                pb.setStyleSheet("""
                    QProgressBar { border: 1px solid #444; border-radius: 3px; text-align: center; color: white; background: #222; }
                    QProgressBar::chunk { background-color: #f39c12; }
                """)
            else:
                pb.setStyleSheet("""
                    QProgressBar { border: 1px solid #444; border-radius: 3px; text-align: center; color: white; background: #222; }
                    QProgressBar::chunk { background-color: #2ecc71; }
                """)
            grid.addWidget(pb, row, 1)
            self._channel_bars[ch_key] = pb

        g_layout.addLayout(grid)
        g_layout.addSpacing(25)

        # Nút bắt đầu
        self.btn_calib = QPushButton("🎮 BẮT ĐẦU HIỆU CHUẨN TAY CẦM (8 giây)")
        self.btn_calib.setStyleSheet("""
            QPushButton { background-color: #2980b9; color: white; font-size: 14px; font-weight: bold; border-radius: 4px; padding: 12px; }
            QPushButton:hover { background-color: #3498db; }
        """)
        self.btn_calib.clicked.connect(self._on_start_calib)
        g_layout.addWidget(self.btn_calib)

        # Nhãn trạng thái
        self.lbl_status = QLabel("Trạng thái: Di chuyển các stick để xem dải xung.")
        self.lbl_status.setStyleSheet("color: #ff9900; font-size: 13px; font-style: italic;")
        g_layout.addWidget(self.lbl_status)

        g_layout.addStretch()
        group.setLayout(g_layout)
        layout.addWidget(group)

    def _on_start_calib(self):
        reply = QMessageBox.question(
            self, "Xác nhận Hiệu chuẩn tay cầm",
            "Drone sẽ thu thập biên độ các kênh trong 8 giây.\n"
            "Hãy gạt hết biên độ TẤT CẢ các cần gạt ngay sau khi nhấn OK. Tiến hành?",
            QMessageBox.Yes | QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            self.lbl_status.setText("Trạng thái: Đã gửi lệnh! Hãy gạt tất cả các stick...")
            self.parent_tab.setup_command_requested.emit("r")

    def update_channels(self, r, p, t, y, a, ch6, m):
        """Cập nhật 7 thanh trượt với dải xung thô nhận từ Drone (1000-2000 us)."""
        self._channel_bars["rcRoll"].setValue(    max(1000, min(2000, r)))
        self._channel_bars["rcPitch"].setValue(   max(1000, min(2000, p)))
        self._channel_bars["rcThrottle"].setValue(max(1000, min(2000, t)))
        self._channel_bars["rcYaw"].setValue(     max(1000, min(2000, y)))
        self._channel_bars["rcArm"].setValue(     max(1000, min(2000, a)))
        self._channel_bars["rcCh6"].setValue(     max(1000, min(2000, ch6)))
        self._channel_bars["rcMode"].setValue(    max(1000, min(2000, m)))

    def parse_log(self, text):
        """
        Bóc tách bản tin từ Drone và cập nhật UI.
        Các keyword được định nghĩa ở đầu file để dễ bảo trì.
        """
        if MSG_RC_COUNTDOWN in text or "Calib RC: Con lai" in text:
            self.lbl_status.setText(f"Trạng thái: {text.strip()}")

        elif MSG_RC_FAIL in text:
            self.lbl_status.setText("Trạng thái: ❌ Hiệu chuẩn THẤT BẠI!")
            QMessageBox.warning(self, "Lỗi Hiệu chuẩn",
                                "Hiệu chuẩn tay cầm thất bại!\n\n"
                                "Nguyên nhân: Tay phát chưa bật hoặc chưa gạt hết biên độ các stick.")

        elif MSG_RC_DONE in text or "Calib RC: THANH CONG" in text:
            self.lbl_status.setText("Trạng thái: ✅ Hiệu chuẩn THÀNH CÔNG và đã lưu Flash!")
            QMessageBox.information(self, "Thành Công",
                                    "Hiệu chuẩn tay cầm thành công!\nDữ liệu đã được lưu vào Flash NVS.")


# =============================================================================
# TRANG CHA: SETUP & CONFIG (Sidebar + StackedWidget)
# =============================================================================
class TabSetup(QWidget):
    """
    Giao diện cha quản lý phần Cài đặt và Hiệu chuẩn.
    Bao gồm sidebar điều hướng và vùng nội dung thay đổi theo trang con.
    """
    # Tín hiệu phát ra khi người dùng nhấn nút gửi lệnh hiệu chuẩn ('c', 'm', 'r')
    setup_command_requested = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self._build_ui()

    def _build_ui(self):
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(0, 0, 0, 0)

        # --- Sidebar điều hướng trái ---
        self.sidebar = QListWidget()
        self.sidebar.setFixedWidth(175)
        self.sidebar.setStyleSheet("""
            QListWidget { background-color: #1a1a2e; border: none; font-size: 13px; }
            QListWidget::item { padding: 14px 10px; color: #ccc; border-bottom: 1px solid #333; }
            QListWidget::item:selected { background-color: #007acc; color: white; font-weight: bold; }
            QListWidget::item:hover { background-color: #2c2c4e; }
        """)
        self.sidebar.addItem("⚙️  Tinh chỉnh PID")
        self.sidebar.addItem("📐  Hiệu chuẩn Accel")
        self.sidebar.addItem("🧭  Hiệu chuẩn La bàn")
        self.sidebar.addItem("🎮  Hiệu chuẩn Tay cầm")
        main_layout.addWidget(self.sidebar)

        # --- Vùng nội dung trang con ---
        self.stacked_pages = QStackedWidget()
        main_layout.addWidget(self.stacked_pages, stretch=1)

        # Khởi tạo 4 trang con và thêm vào stacked widget
        self.page_pid     = TabPid()
        self.page_accel   = TabAccelCalib(self)
        self.page_compass = TabCompassCalib(self)
        self.page_radio   = TabRadioCalib(self)

        self.stacked_pages.addWidget(self.page_pid)        # index 0
        self.stacked_pages.addWidget(self.page_accel)      # index 1
        self.stacked_pages.addWidget(self.page_compass)    # index 2
        self.stacked_pages.addWidget(self.page_radio)      # index 3

        # Kết nối sidebar với stacked widget
        self.sidebar.currentRowChanged.connect(self.stacked_pages.setCurrentIndex)
        self.sidebar.setCurrentRow(0)

    def update_rc_channels(self, r, p, t, y, a, ch6, m):
        """Nhận dữ liệu kênh RC từ Serial và đẩy vào trang hiệu chuẩn tay cầm."""
        self.page_radio.update_channels(r, p, t, y, a, ch6, m)

    def parse_console_log(self, text):
        """
        Nhận bản tin log từ Drone (đã lọc trùng ở giao_dien_chinh.py).
        Phân phối đến từng trang con để mỗi trang tự bóc tách phần việc của mình.
        """
        self.page_accel.parse_log(text)
        self.page_compass.parse_log(text)
        self.page_radio.parse_log(text)
        if text.startswith("TUNE:") or "[TUNE]" in text:
            self.page_pid.lbl_tune_status.setText(text.strip())
