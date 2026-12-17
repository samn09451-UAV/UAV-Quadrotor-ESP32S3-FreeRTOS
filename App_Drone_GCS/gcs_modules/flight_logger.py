"""
==============================================================================
flight_logger.py — MODULE GHI VÀ PHÂN TÍCH NHẬT KÝ CHUYẾN BAY ĐA CHẾ ĐỘ
==============================================================================
Chức năng:
1. Tự động ghi lại toàn bộ thông số chuyến bay vào file .csv ở TẤT CẢ 4 CHẾ ĐỘ
   (STABILIZE, ALT_HOLD, POS_HOLD, AUTO_MISSION) ngay khi Drone ARMED
   và kết thúc khi Drone DISARMED (hoặc ngắt kết nối).
2. Đồng bộ hóa toàn diện giữa Telemetry (20Hz ghi mẫu), GPS/Kalman (10Hz) và RC.
3. Tự chốt mốc Home cố định ngay tại khoảnh khắc ARM (khớp 100% với Firmware),
   đảm bảo tọa độ NED (North/East) trong file log không bị lệch khi reset biểu đồ.
4. Tự động đặt tên file theo chế độ bay chính (flight_stab_, flight_althold_,
   flight_poshold_, flight_auto_) và phân tích chuyên sâu theo từng chế độ:
   - Tư thế & Ổn định (Roll/Pitch Std, Max Tilt, Yaw).
   - Giữ độ cao (Cruise Alt RMSE, Max Error, Baro drift).
   - Giữ vị trí 2D PosHold trên không (2D RMSE, Max Drift, Góc bù gió, GPS).
   - Bay tự hành Auto Mission (Tổng quãng đường, Khoảng cách xa Home, Sai số hạ cánh).
5. Tự động sinh báo cáo (.summary.txt) & hiển thị hộp thoại tóm tắt sau các chuyến bay thật.
==============================================================================
"""

import os
import csv
import math
import time
from datetime import datetime
from PyQt5.QtCore import QObject, pyqtSignal, Qt, QUrl
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (
    QDialog, QVBoxLayout, QHBoxLayout, QTextEdit, QPushButton,
    QLabel, QApplication, QMessageBox
)


class FlightSummaryDialog(QDialog):
    """
    Hộp thoại giao diện hiển thị báo cáo tóm tắt chuyến bay Position Hold.
    Cho phép phi công đọc nhanh đánh giá và bấm 1 nút sao chép toàn bộ để gửi AI.
    """
    def __init__(self, summary_text: str, csv_path: str, parent=None):
        super().__init__(parent)
        self.summary_text = summary_text
        self.csv_path = csv_path
        self.init_ui()

    def init_ui(self):
        self.setWindowTitle("📊 Báo Cáo Phân Tích Chuyến Bay Đa Chế Độ")
        self.resize(760, 620)
        self.setStyleSheet("""
            QDialog {
                background-color: #111827;
                color: #e2e8f0;
            }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(12)

        # Tiêu đề
        lbl_title = QLabel("🛬 BÁO CÁO TỔNG KẾT & PHÂN TÍCH CHUYẾN BAY")
        lbl_title.setStyleSheet("font-size: 16px; font-weight: bold; color: #00ffcc;")
        layout.addWidget(lbl_title)

        # Nhãn đường dẫn file
        lbl_path = QLabel(f"Tệp nhật ký: <font color='#ffaa00'>{os.path.basename(self.csv_path)}</font>")
        lbl_path.setStyleSheet("font-size: 11px; color: #94a3b8;")
        layout.addWidget(lbl_path)

        # Khung văn bản hiển thị nội dung tóm tắt
        self.txt_summary = QTextEdit()
        self.txt_summary.setReadOnly(True)
        self.txt_summary.setPlainText(self.summary_text)
        self.txt_summary.setStyleSheet("""
            QTextEdit {
                background-color: #1a2234;
                color: #f1f5f9;
                font-family: 'Consolas', 'Courier New', monospace;
                font-size: 12px;
                border: 1px solid #334155;
                border-radius: 6px;
                padding: 10px;
                line-height: 1.4;
            }
        """)
        layout.addWidget(self.txt_summary, stretch=1)

        # Hàng nút tác vụ
        btn_layout = QHBoxLayout()

        self.btn_copy = QPushButton("📋 SAO CHÉP TÓM TẮT ĐỂ GỬI AI")
        self.btn_copy.setStyleSheet("""
            QPushButton {
                background-color: #0284c7;
                color: white;
                font-weight: bold;
                padding: 10px 16px;
                border-radius: 4px;
                font-size: 13px;
            }
            QPushButton:hover { background-color: #0369a1; }
        """)
        self.btn_copy.clicked.connect(self.on_copy_clicked)
        btn_layout.addWidget(self.btn_copy)

        self.btn_open_folder = QPushButton("📂 Mở Thư Mục Chứa Log")
        self.btn_open_folder.setStyleSheet("""
            QPushButton {
                background-color: #334155;
                color: white;
                font-weight: bold;
                padding: 10px 16px;
                border-radius: 4px;
                font-size: 13px;
            }
            QPushButton:hover { background-color: #475569; }
        """)
        self.btn_open_folder.clicked.connect(self.on_open_folder_clicked)
        btn_layout.addWidget(self.btn_open_folder)

        btn_close = QPushButton("Đóng")
        btn_close.setStyleSheet("""
            QPushButton {
                background-color: #1e293b;
                color: #94a3b8;
                padding: 10px 16px;
                border-radius: 4px;
                font-size: 13px;
            }
            QPushButton:hover { background-color: #334155; color: white; }
        """)
        btn_close.clicked.connect(self.accept)
        btn_layout.addWidget(btn_close)

        layout.addLayout(btn_layout)

    def on_copy_clicked(self):
        """Sao chép toàn bộ nội dung phân tích vào clipboard máy tính."""
        clipboard = QApplication.clipboard()
        clipboard.setText(self.summary_text)
        self.btn_copy.setText("✅ ĐÃ SAO CHÉP VÀO BỘ NHỚ TẠM!")
        self.btn_copy.setStyleSheet("""
            QPushButton {
                background-color: #16a34a;
                color: white;
                font-weight: bold;
                padding: 10px 16px;
                border-radius: 4px;
                font-size: 13px;
            }
        """)

    def on_open_folder_clicked(self):
        """Mở thư mục chứa file log trong Windows Explorer."""
        folder = os.path.dirname(os.path.abspath(self.csv_path))
        if os.path.exists(folder):
            QDesktopServices.openUrl(QUrl.fromLocalFile(folder))


class FlightLogger(QObject):
    """
    Quản lý luồng ghi dữ liệu chuyến bay, theo dõi vòng đời chuyến bay (Arm -> Disarm),
    và tự động tổng hợp phân tích hiệu năng Position Hold sau mỗi chuyến bay.
    """
    # Tín hiệu cập nhật trạng thái hiển thị trên GUI: (is_logging, status_text, sample_count, elapsed_sec)
    status_updated = pyqtSignal(bool, str, int, float)
    # Tín hiệu khi kết thúc chuyến bay và hoàn thành báo cáo: (summary_text, csv_path, stats_dict)
    flight_summary_ready = pyqtSignal(str, str, dict)

    CSV_HEADERS = [
        "time_s", "timestamp_ms", "datetime", "armed", "flight_mode", "mode_name",
        "roll_deg", "pitch_deg", "yaw_deg",
        "alt_m", "raw_alt_m", "target_alt_m", "alt_error_m",
        "lat", "lon", "kalman_lat", "kalman_lon",
        "pos_north_m", "pos_east_m", "dist_home_m",
        "vel_north_mps", "vel_east_mps", "speed_2d_mps", "pos_error_2d_m",
        "gps_sats", "gps_fix", "gps_hdop", "gps_hacc_m",
        "rc_roll_us", "rc_pitch_us", "rc_throttle_us", "rc_yaw_us", "rc_arm_us", "rc_ch6_us", "rc_mode_us"
    ]

    MODE_NAMES = {
        0: "STABILIZE",
        1: "ALT_HOLD",
        2: "POS_HOLD",
        3: "AUTO_MISSION"
    }

    MODE_PREFIXES = {
        0: "flight_stab_",
        1: "flight_althold_",
        2: "flight_poshold_",
        3: "flight_auto_"
    }

    METERS_PER_DEG_LAT = 111320.0
    LOG_INTERVAL_S = 0.048  # ~20Hz: thấy rõ cả đáp ứng PID góc, Lidar độ cao và quỹ đạo GPS

    def __init__(self, log_dir=None, parent=None):
        super().__init__(parent)

        if log_dir is None:
            base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            self.log_dir = os.path.join(base_dir, "flight_logs")
        else:
            self.log_dir = log_dir

        if not os.path.exists(self.log_dir):
            os.makedirs(self.log_dir, exist_ok=True)

        # Cờ điều khiển
        self.auto_logging_enabled = True
        self.is_logging = False
        self.was_armed = False

        # Quản lý file
        self.file_handle = None
        self.csv_writer = None
        self.current_csv_path = None
        self.session_start_wall_time = 0.0
        self.last_log_write_time = 0.0
        self.last_flush_time = 0.0

        # Mốc Home cố định khóa riêng cho từng phiên bay tại khoảnh khắc ARM (khớp 100% Firmware)
        self.session_home_lat = None
        self.session_home_lon = None

        # Bộ nhớ đệm dữ liệu tức thời
        self.latest_telemetry = {
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
            "alt": 0.0, "raw_alt": 0.0, "target_alt": 0.0,
            "armed": 0, "flight_mode": 0, "timestamp": 0
        }

        self.latest_gps = {
            "lat": 0.0, "lon": 0.0, "sats": 0, "hdop": 0.0,
            "speed": 0.0, "vel_n": 0.0, "vel_e": 0.0, "alt": 0.0,
            "fix": 0, "hacc": 0.0, "pos_err": 0.0,
            "kalman_lat": 0.0, "kalman_lon": 0.0
        }

        self.latest_rc = {
            "roll": 1500, "pitch": 1500, "throttle": 1000,
            "yaw": 1500, "arm": 1000, "ch6": 1500, "mode": 1000
        }

        self.latest_pos = {
            "pos_north": 0.0,
            "pos_east": 0.0,
            "home_lat": None,
            "home_lon": None
        }

        # Lưu dữ liệu chuyến bay hiện tại phục vụ thống kê phân tích đa chế độ sau khi Disarm
        self.session_rows = []
        self.mode_sample_counts = {0: 0, 1: 0, 2: 0, 3: 0}
        self.poshold_sample_count = 0
        self.last_summary_text = ""
        self.last_summary_path = ""

    def set_auto_logging(self, enabled: bool):
        """Bật/tắt chế độ tự động ghi log khi ARM/DISARM."""
        self.auto_logging_enabled = enabled

    def get_log_dir(self) -> str:
        """Lấy đường dẫn thư mục chứa log."""
        return self.log_dir

    def get_last_summary(self) -> str:
        """Lấy nội dung tóm tắt phân tích của chuyến bay gần nhất."""
        return self.last_summary_text

    def get_last_csv_path(self) -> str:
        """Lấy đường dẫn file CSV của chuyến bay gần nhất."""
        return self.current_csv_path or self.last_summary_path

    # =========================================================================
    # CẬP NHẬT DỮ LIỆU TỪ SERIAL STREAM
    # =========================================================================
    def update_telemetry(self, roll, pitch, yaw, alt, raw_alt, target_alt, armed, flight_mode, timestamp=0):
        """Nhận telemetry 40Hz, tự động ghi log ở TẤT CẢ các chế độ khi ARM -> DISARM."""
        self.latest_telemetry["roll"] = roll
        self.latest_telemetry["pitch"] = pitch
        self.latest_telemetry["yaw"] = yaw
        self.latest_telemetry["alt"] = alt
        self.latest_telemetry["raw_alt"] = raw_alt
        self.latest_telemetry["target_alt"] = target_alt
        self.latest_telemetry["armed"] = armed
        self.latest_telemetry["flight_mode"] = flight_mode
        self.latest_telemetry["timestamp"] = timestamp

        is_armed_now = (armed == 1)

        # Xử lý tự động kích hoạt / kết thúc phiên ghi log cho MỌI CHẾ ĐỘ BAY (0, 1, 2, 3)
        if self.auto_logging_enabled:
            if is_armed_now and not self.is_logging:
                mode_str = self.MODE_NAMES.get(flight_mode, f"MODE_{flight_mode}")
                self.start_session(reason=f"Tự động ({mode_str})")
            elif not is_armed_now and self.is_logging:
                self.stop_session(reason="Tự động (DISARMED)")

        self.was_armed = is_armed_now

        # Nếu đang ghi log, ghi mẫu định kỳ ở nhịp ~20Hz (50ms)
        if self.is_logging:
            now = time.time()
            if (now - self.last_log_write_time) >= self.LOG_INTERVAL_S:
                self._record_sample(now)

    def update_gps(self, lat, lon, sats, hdop, speed, vel_n, vel_e, alt, fix, hacc, pos_err, kalman_lat, kalman_lon):
        """Nhận gói định vị GPS và Kalman 2D (10Hz)."""
        self.latest_gps["lat"] = lat
        self.latest_gps["lon"] = lon
        self.latest_gps["sats"] = sats
        self.latest_gps["hdop"] = hdop
        self.latest_gps["speed"] = speed
        self.latest_gps["vel_n"] = vel_n
        self.latest_gps["vel_e"] = vel_e
        self.latest_gps["alt"] = alt
        self.latest_gps["fix"] = fix
        self.latest_gps["hacc"] = hacc
        self.latest_gps["pos_err"] = pos_err
        self.latest_gps["kalman_lat"] = kalman_lat
        self.latest_gps["kalman_lon"] = kalman_lon

        # Nếu đang ghi log mà lúc ARM chưa có tọa độ GPS hợp lệ -> Khóa Home ngay khi có gói GPS hợp lệ đầu tiên
        if self.is_logging and self.session_home_lat is None:
            ref_lat = kalman_lat if kalman_lat != 0.0 else lat
            ref_lon = kalman_lon if kalman_lon != 0.0 else lon
            if ref_lat != 0.0 and ref_lon != 0.0:
                self.session_home_lat = ref_lat
                self.session_home_lon = ref_lon

    def update_rc(self, r, p, t, y, a, ch6, m):
        """Nhận các kênh điều khiển RC."""
        self.latest_rc["roll"] = r
        self.latest_rc["pitch"] = p
        self.latest_rc["throttle"] = t
        self.latest_rc["yaw"] = y
        self.latest_rc["arm"] = a
        self.latest_rc["ch6"] = ch6
        self.latest_rc["mode"] = m

    def update_relative_position(self, pos_n: float, pos_e: float, home_lat=None, home_lon=None):
        """Lưu tọa độ tương đối dự phòng từ TabPosHoldMonitor (khi chưa có tọa độ GPS trực tiếp)."""
        self.latest_pos["pos_north"] = pos_n
        self.latest_pos["pos_east"] = pos_e
        if home_lat is not None:
            self.latest_pos["home_lat"] = home_lat
        if home_lon is not None:
            self.latest_pos["home_lon"] = home_lon

    # =========================================================================
    # QUẢN LÝ PHIÊN GHI LOG (SESSION LIFECYCLE)
    # =========================================================================
    def start_session(self, reason="Thủ công"):
        """Bắt đầu một phiên ghi log mới và chốt cứng mốc Home cố định tại thời điểm ARM."""
        if self.is_logging:
            return

        self.session_start_wall_time = time.time()
        self.last_log_write_time = 0.0
        self.last_flush_time = self.session_start_wall_time
        self.session_rows = []
        self.mode_sample_counts = {0: 0, 1: 0, 2: 0, 3: 0}
        self.poshold_sample_count = 0

        # Chốt cứng gốc tọa độ Home của riêng phiên bay ngay lúc ARM (khớp 100% logic Firmware ESP32-S3)
        ref_lat = self.latest_gps["kalman_lat"] if self.latest_gps["kalman_lat"] != 0.0 else self.latest_gps["lat"]
        ref_lon = self.latest_gps["kalman_lon"] if self.latest_gps["kalman_lon"] != 0.0 else self.latest_gps["lon"]
        if ref_lat != 0.0 and ref_lon != 0.0:
            self.session_home_lat = ref_lat
            self.session_home_lon = ref_lon
        else:
            self.session_home_lat = None
            self.session_home_lon = None

        dt_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"flight_log_{dt_str}.csv"
        self.current_csv_path = os.path.join(self.log_dir, filename)

        try:
            self.file_handle = open(self.current_csv_path, mode="w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.file_handle)
            self.csv_writer.writerow(self.CSV_HEADERS)
            self.is_logging = True

            status_msg = f"🔴 Đang ghi log ({reason})"
            self.status_updated.emit(True, status_msg, 0, 0.0)
            print(f"[FLIGHT_LOGGER] Khoi tao file log: {self.current_csv_path}")
        except Exception as e:
            print(f"[FLIGHT_LOGGER ERROR] Khong the mo file log: {e}")
            self.is_logging = False

    def _detect_dominant_mode(self) -> int:
        """Xác định chế độ bay chủ đạo của phiên (ưu tiên các mẫu đang bay trên không)."""
        air_counts = {0: 0, 1: 0, 2: 0, 3: 0}
        for r in self.session_rows:
            if r["rc_throttle"] > 1120 or r["alt"] > 0.30:
                m = r["flight_mode"]
                if m in air_counts:
                    air_counts[m] += 1
        if sum(air_counts.values()) > 0:
            return max(air_counts, key=air_counts.get)
        return max(self.mode_sample_counts, key=self.mode_sample_counts.get)

    def stop_session(self, reason="DISARMED"):
        """Kết thúc phiên ghi log, đặt tên file theo chế độ bay chính và tổng hợp phân tích đa chế độ."""
        if not self.is_logging:
            return

        self.is_logging = False

        if self.file_handle:
            try:
                self.file_handle.flush()
                self.file_handle.close()
            except Exception as e:
                print(f"[FLIGHT_LOGGER ERROR] Loi dong file log: {e}")
            finally:
                self.file_handle = None
                self.csv_writer = None

        total_samples = len(self.session_rows)
        elapsed_sec = time.time() - self.session_start_wall_time

        # Không tự ý xóa file log; vẫn giữ nguyên cả các phiên ngắt máy cực ngắn (< 0.5s)
        if total_samples < 5 or elapsed_sec < 0.5:
            status_msg = f"Đã lưu phiên ngắn: {os.path.basename(self.current_csv_path) if self.current_csv_path else 'log'} ({elapsed_sec:.1f}s, {total_samples} mẫu)"
            self.status_updated.emit(False, status_msg, total_samples, elapsed_sec)
            return

        # Đặt tên file thông minh theo chế độ bay chủ đạo của chuyến bay
        dominant_mode = self._detect_dominant_mode()
        if self.current_csv_path:
            prefix = self.MODE_PREFIXES.get(dominant_mode, "flight_log_")
            dirname = os.path.dirname(self.current_csv_path)
            basename = os.path.basename(self.current_csv_path)
            if basename.startswith("flight_log_"):
                new_basename = basename.replace("flight_log_", prefix, 1)
                new_path = os.path.join(dirname, new_basename)
                try:
                    os.rename(self.current_csv_path, new_path)
                    self.current_csv_path = new_path
                except Exception:
                    pass

        # Tính toán bộ phân tích đa chế độ và sinh báo cáo tóm tắt
        summary_text, stats_dict = self._compute_session_analysis(elapsed_sec, dominant_mode)
        self.last_summary_text = summary_text
        self.last_summary_path = self.current_csv_path

        # Lưu báo cáo text cùng tên vào đĩa
        if self.current_csv_path:
            summary_file_path = self.current_csv_path.replace(".csv", ".summary.txt")
            try:
                with open(summary_file_path, "w", encoding="utf-8") as f:
                    f.write(summary_text)
            except Exception as e:
                print(f"[FLIGHT_LOGGER] Loi luu summary text: {e}")

        status_msg = f"Đã lưu: {os.path.basename(self.current_csv_path)} ({total_samples} mẫu)"
        self.status_updated.emit(False, status_msg, total_samples, elapsed_sec)
        self.flight_summary_ready.emit(summary_text, self.current_csv_path, stats_dict)

    # =========================================================================
    # GHI MẪU DỮ LIỆU ĐỊNH KỲ (~20Hz)
    # =========================================================================
    def _record_sample(self, now: float):
        """Ghi một dòng dữ liệu tổng hợp vào file CSV."""
        self.last_log_write_time = now
        elapsed_sec = round(now - self.session_start_wall_time, 3)
        dt_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

        tele = self.latest_telemetry
        gps = self.latest_gps
        rc = self.latest_rc
        pos = self.latest_pos

        mode = tele["flight_mode"]
        mode_name = self.MODE_NAMES.get(mode, f"MODE_{mode}")
        if mode in self.mode_sample_counts:
            self.mode_sample_counts[mode] += 1
        if mode == 2:
            self.poshold_sample_count += 1

        alt_err = round(tele["target_alt"] - tele["alt"], 3) if mode in (1, 2, 3) else 0.0

        # Tính tọa độ NED tương đối theo mốc Home cố định lúc ARM của riêng phiên bay
        cur_lat = gps["kalman_lat"] if gps["kalman_lat"] != 0.0 else gps["lat"]
        cur_lon = gps["kalman_lon"] if gps["kalman_lon"] != 0.0 else gps["lon"]
        if self.session_home_lat is not None and cur_lat != 0.0 and cur_lon != 0.0:
            pos_n = (cur_lat - self.session_home_lat) * self.METERS_PER_DEG_LAT
            pos_e = (cur_lon - self.session_home_lon) * self.METERS_PER_DEG_LAT * math.cos(math.radians(self.session_home_lat))
        else:
            pos_n = pos["pos_north"]
            pos_e = pos["pos_east"]

        dist_home = round(math.sqrt(pos_n * pos_n + pos_e * pos_e), 3)

        row_data = [
            elapsed_sec,
            tele["timestamp"],
            dt_str,
            tele["armed"],
            mode,
            mode_name,
            round(tele["roll"], 2),
            round(tele["pitch"], 2),
            round(tele["yaw"], 2),
            round(tele["alt"], 3),
            round(tele["raw_alt"], 3),
            round(tele["target_alt"], 3),
            alt_err,
            f"{gps['lat']:.7f}",
            f"{gps['lon']:.7f}",
            f"{gps['kalman_lat']:.7f}",
            f"{gps['kalman_lon']:.7f}",
            round(pos_n, 3),
            round(pos_e, 3),
            dist_home,
            round(gps["vel_n"], 3),
            round(gps["vel_e"], 3),
            round(gps["speed"], 3),
            round(gps["pos_err"], 3),
            gps["sats"],
            gps["fix"],
            round(gps["hdop"], 2),
            round(gps["hacc"], 2),
            rc["roll"],
            rc["pitch"],
            rc["throttle"],
            rc["yaw"],
            rc["arm"],
            rc["ch6"],
            rc["mode"]
        ]

        try:
            self.csv_writer.writerow(row_data)
            # Lưu vào RAM phục vụ tính toán tóm tắt đa chế độ sau khi đáp
            self.session_rows.append({
                "time_s": elapsed_sec,
                "flight_mode": mode,
                "roll": tele["roll"],
                "pitch": tele["pitch"],
                "yaw": tele["yaw"],
                "alt": tele["alt"],
                "raw_alt": tele["raw_alt"],
                "target_alt": tele["target_alt"],
                "alt_error": alt_err,
                "pos_n": pos_n,
                "pos_e": pos_e,
                "dist_home": dist_home,
                "vel_n": gps["vel_n"],
                "vel_e": gps["vel_e"],
                "speed": gps["speed"],
                "pos_error_2d": gps["pos_err"],
                "sats": gps["sats"],
                "hdop": gps["hdop"],
                "fix": gps["fix"],
                "rc_pitch": rc["pitch"],
                "rc_roll": rc["roll"],
                "rc_throttle": rc["throttle"]
            })

            # Xả đệm ra đĩa định kỳ mỗi 5 giây
            if now - self.last_flush_time >= 5.0:
                self.file_handle.flush()
                self.last_flush_time = now

            self.status_updated.emit(True, f"🔴 Đang ghi ({mode_name})", len(self.session_rows), elapsed_sec)
        except Exception as e:
            print(f"[FLIGHT_LOGGER ERROR] Loi ghi hang du lieu: {e}")

    # =========================================================================
    # BỘ TOÁN PHÂN TÍCH ĐA CHẾ ĐỘ (STABILIZE / ALTHOLD / POSHOLD / AUTO)
    # =========================================================================
    @staticmethod
    def _std_dev(vals) -> float:
        n = len(vals)
        if n < 2:
            return 0.0
        mean_v = sum(vals) / n
        return math.sqrt(sum((x - mean_v) ** 2 for x in vals) / n)

    def _compute_session_analysis(self, elapsed_sec: float, dominant_mode: int) -> tuple:
        """
        Phân tích toàn diện chuyến bay ở tất cả các chế độ đã sử dụng trong phiên,
        lọc bỏ mẫu nằm dưới đất để kết quả phản ánh trung thực hiệu năng bay trên không.
        """
        total_samples = len(self.session_rows)
        dt_avg = elapsed_sec / max(1, total_samples)
        rate_hz = total_samples / max(0.01, elapsed_sec)
        dominant_mode_name = self.MODE_NAMES.get(dominant_mode, f"MODE_{dominant_mode}")

        # Nhận diện các mẫu thực sự đang bay trên không (ga > 1120us hoặc độ cao > 0.30m)
        air_rows = [r for r in self.session_rows if (r["rc_throttle"] > 1120 or r["alt"] > 0.30)]
        max_thr = max((r["rc_throttle"] for r in self.session_rows), default=1000)
        max_alt = max((r["alt"] for r in self.session_rows), default=0.0)
        is_real_flight = (elapsed_sec >= 3.0) and (max_thr > 1120 or max_alt > 0.25)

        poshold_air_rows = [r for r in air_rows if r["flight_mode"] == 2]
        # Tính mọi mẫu đang bay trên không (alt > 0.25m) đã khóa độ cao mục tiêu (> 0.05m),
        # tránh bỏ sót lỗi chốt target_alt thấp (0.10-0.20m) khỏi thống kê RMSE Z
        althold_locked_rows = [
            r for r in air_rows
            if r["flight_mode"] in (1, 2) and r["alt"] > 0.25 and r["target_alt"] > 0.05
        ]
        auto_rows = [r for r in self.session_rows if r["flight_mode"] == 3]

        stats = {
            "total_time_s": elapsed_sec,
            "total_samples": total_samples,
            "sample_rate_hz": rate_hz,
            "dominant_mode": dominant_mode,
            "dominant_mode_name": dominant_mode_name,
            "is_real_flight": is_real_flight,
            "air_samples": len(air_rows),
            "poshold_samples": len(poshold_air_rows),
            "auto_samples": len(auto_rows),
            "max_alt_m": max_alt,
            "csv_file": os.path.basename(self.current_csv_path) if self.current_csv_path else ""
        }

        dt_now_str = datetime.now().strftime("%d/%m/%Y %H:%M:%S")
        mode_breakdown = " | ".join(
            f"{self.MODE_NAMES[m]}: {cnt * dt_avg:.1f}s"
            for m, cnt in self.mode_sample_counts.items() if cnt > 0
        )

        report_lines = [
            "=" * 72,
            f"        BÁO CÁO PHÂN TÍCH CHUYẾN BAY ĐA CHẾ ĐỘ [{dominant_mode_name}]",
            f"        Thời gian tạo: {dt_now_str}",
            "=" * 72,
            f"📁 Tệp dữ liệu CSV   : {stats['csv_file']}",
            f"⏱️ Tổng thời gian    : {elapsed_sec:.1f} giây ({elapsed_sec/60.0:.2f} phút) | {total_samples} mẫu (~{rate_hz:.1f} Hz)",
            f"🧭 Chế độ đã bay     : {mode_breakdown}",
            f"✈️ Phân loại phiên   : {'Bay thực tế trên không' if is_real_flight else 'Kiểm tra tĩnh / Nổ máy trên mặt đất'}",
            "-" * 72,
        ]

        # --- 1. PHÂN TÍCH TƯ THẾ & ỔN ĐỊNH GÓC (TOÀN CHUYẾN BAY) ---
        eval_rows = air_rows if len(air_rows) >= 5 else self.session_rows
        rolls = [r["roll"] for r in eval_rows]
        pitches = [r["pitch"] for r in eval_rows]
        yaws = [r["yaw"] for r in eval_rows]
        y0 = yaws[0]
        yaws_unw = [((y - y0 + 180.0) % 360.0) - 180.0 for y in yaws]

        avg_roll = sum(rolls) / len(rolls)
        avg_pitch = sum(pitches) / len(pitches)
        std_roll = self._std_dev(rolls)
        std_pitch = self._std_dev(pitches)
        std_yaw = self._std_dev(yaws_unw)
        max_tilt = max(math.sqrt(r["roll"]**2 + r["pitch"]**2) for r in eval_rows)

        stats.update({
            "avg_roll_deg": avg_roll,
            "avg_pitch_deg": avg_pitch,
            "std_roll_deg": std_roll,
            "std_pitch_deg": std_pitch,
            "max_tilt_deg": max_tilt,
        })

        report_lines.extend([
            "1. ĐỘ ỔN ĐỊNH TƯ THẾ & HƯỚNG MŨI (ATTITUDE & ESEKF YAW):",
            f"   • Roll  TB / Dao động (Std) : {avg_roll:+.2f}° / ±{std_roll:.2f}°",
            f"   • Pitch TB / Dao động (Std) : {avg_pitch:+.2f}° / ±{std_pitch:.2f}°",
            f"   • Góc nghiêng cực đại       : {max_tilt:.2f}° | Độ lệch hướng Yaw (Std): ±{std_yaw:.2f}°",
            f"   • Độ cao cực đại đạt được   : {max_alt:.2f} m",
            ""
        ])

        recommendations = []

        # --- 2. PHÂN TÍCH ĐỘ CAO (ALT_HOLD / POS_HOLD KHI KHÓA TARGET) ---
        if len(althold_locked_rows) >= 10:
            alt_errs = [r["target_alt"] - r["alt"] for r in althold_locked_rows]
            rmse_alt = math.sqrt(sum(e * e for e in alt_errs) / len(alt_errs))
            max_alt_err = max(abs(e) for e in alt_errs)
            baro_diffs = [abs(r["alt"] - r["raw_alt"]) for r in althold_locked_rows]
            max_baro_drift = max(baro_diffs) if baro_diffs else 0.0
            stats.update({"rmse_alt_m": rmse_alt, "max_alt_err_m": max_alt_err})

            report_lines.extend([
                f"2. HIỆU NĂNG GIỮ ĐỘ CAO ({len(althold_locked_rows) * dt_avg:.1f}s khóa mục tiêu):",
                f"   • Sai số độ cao hiệu dụng (RMSE Z) : {rmse_alt:.3f} m ({rmse_alt*100:.1f} cm)",
                f"   • Sai lệch độ cao lớn nhất         : {max_alt_err:.3f} m",
                f"   • Độ lệch tối đa Baro thô vs Lọc   : {max_baro_drift:.2f} m",
                ""
            ])
            if rmse_alt > 0.45:
                recommendations.append("💡 AltHold: Sai số độ cao > 0.45m. Kiểm tra mút chắn gió BMP388 hoặc kiểm tra chuyển vùng Lidar/Baro.")

        # --- 3. PHÂN TÍCH GIỮ VỊ TRÍ 2D (POS_HOLD TRÊN KHÔNG) ---
        if len(poshold_air_rows) >= 15:
            n_ph = len(poshold_air_rows)
            avg_n = sum(r["pos_n"] for r in poshold_air_rows) / n_ph
            avg_e = sum(r["pos_e"] for r in poshold_air_rows) / n_ph
            radial_drifts = [math.hypot(r["pos_n"] - avg_n, r["pos_e"] - avg_e) for r in poshold_air_rows]
            rmse_radial = math.sqrt(sum(d * d for d in radial_drifts) / n_ph)
            max_radial_drift = max(radial_drifts)

            speeds = [r["speed"] for r in poshold_air_rows]
            mean_speed = sum(speeds) / n_ph
            max_speed = max(speeds)
            rmse_speed = math.sqrt(sum(s * s for s in speeds) / n_ph)

            sats_list = [r["sats"] for r in poshold_air_rows]
            hdop_list = [r["hdop"] for r in poshold_air_rows]
            avg_sats = sum(sats_list) / n_ph
            min_sats = min(sats_list)
            avg_hdop = sum(hdop_list) / n_ph
            fix3d_rate = (sum(1 for r in poshold_air_rows if r["fix"] >= 3) / n_ph) * 100.0

            stick_active = sum(1 for r in poshold_air_rows if abs(r["rc_pitch"] - 1500) > 60 or abs(r["rc_roll"] - 1500) > 60)
            is_hands_off = (stick_active / n_ph) < 0.15

            stats.update({
                "rmse_radial_drift_m": rmse_radial,
                "max_radial_drift_m": max_radial_drift,
                "mean_speed_mps": mean_speed,
                "max_speed_mps": max_speed,
                "rmse_speed_mps": rmse_speed,
                "avg_sats": avg_sats,
                "min_sats": min_sats,
                "avg_hdop": avg_hdop,
                "fix3d_rate": fix3d_rate,
                "is_hands_off": is_hands_off
            })

            report_lines.extend([
                f"3. HIỆU NĂNG GIỮ VỊ TRÍ POS_HOLD TRÊN KHÔNG ({n_ph * dt_avg:.1f}s):",
                f"   • Sai số hiệu dụng 2D (RMSE)  : {rmse_radial:.3f} m | Trôi tối đa: {max_radial_drift:.3f} m",
                f"   • Vận tốc TB / Tối đa / RMSE  : {mean_speed:.2f} / {max_speed:.2f} / {rmse_speed:.2f} m/s",
                f"   • GPS Sats (TB/Min) & HDOP TB : {avg_sats:.1f} / {min_sats} sats | HDOP: {avg_hdop:.2f} | 3D-Fix: {fix3d_rate:.0f}%",
                f"   • Kiểu bay PosHold            : {'Buông tay giữ vị trí (Hands-off)' if is_hands_off else 'Có gạt cần di chuyển (Pilot Stick)'}",
                ""
            ])
            if avg_hdop > 1.8 or min_sats < 10:
                recommendations.append("⚠️ GPS: HDOP cao (>1.8) hoặc ít vệ tinh (<10). Nên bay nơi thoáng trời hơn.")
            if is_hands_off and rmse_radial > 1.0:
                recommendations.append("💡 PosHold: Sai số 2D > 1.0m khi buông tay. Cân nhắc tinh chỉnh PID_VEL_XY_P/I/D.")

        # --- 4. PHÂN TÍCH BAY TỰ HÀNH (AUTO_MISSION) ---
        if len(auto_rows) >= 15:
            path_len = 0.0
            for i in range(1, len(auto_rows)):
                path_len += math.hypot(auto_rows[i]["pos_n"] - auto_rows[i-1]["pos_n"],
                                       auto_rows[i]["pos_e"] - auto_rows[i-1]["pos_e"])
            max_dist_home = max(r["dist_home"] for r in auto_rows)
            max_auto_spd = max(r["speed"] for r in auto_rows)
            cruise_rows = [r for r in auto_rows if r["target_alt"] > 0.5 and r["alt"] > (r["target_alt"] - 0.40)]
            cruise_alt_rmse = (
                math.sqrt(sum((r["target_alt"] - r["alt"])**2 for r in cruise_rows) / len(cruise_rows))
                if cruise_rows else 0.0
            )
            end_dist_home = auto_rows[-1]["dist_home"]

            stats.update({
                "auto_path_m": path_len,
                "auto_max_dist_home_m": max_dist_home,
                "auto_max_speed_mps": max_auto_spd,
                "auto_cruise_alt_rmse_m": cruise_alt_rmse,
                "auto_end_dist_home_m": end_dist_home
            })

            report_lines.extend([
                f"4. HIỆU NĂNG BAY TỰ HÀNH AUTO_MISSION ({len(auto_rows) * dt_avg:.1f}s):",
                f"   • Tổng quãng đường đã bay     : {path_len:.1f} m | Xa Home tối đa: {max_dist_home:.2f} m",
                f"   • Tốc độ hành trình cực đại   : {max_auto_spd:.2f} m/s",
                f"   • Sai số độ cao hành trình    : RMSE = {cruise_alt_rmse:.3f} m ({cruise_alt_rmse*100:.1f} cm)",
                f"   • Khoảng cách kết thúc / Home : {end_dist_home:.2f} m",
                ""
            ])
            if cruise_alt_rmse > 0.35:
                recommendations.append("💡 AutoMission: Độ cao hành trình dao động > 0.35m, cần kiểm tra hover_throttle và vùng chuyển Lidar/Baro.")

        # --- KẾT LUẬN TỔNG HỢP ---
        if not is_real_flight:
            verdict = "ℹ️ PHIÊN KIỂM TRA TĨNH (Bench/Idle) — Đã lưu đầy đủ CSV để đối chiếu cảm biến."
        elif dominant_mode == 3 and "auto_cruise_alt_rmse_m" in stats:
            c_rmse = stats["auto_cruise_alt_rmse_m"]
            verdict = "⭐⭐⭐⭐⭐ AUTO MISSION XUẤT SẮC — Bám độ cao chuẩn xác và hoàn thành hành trình êm ái." if c_rmse < 0.15 else "⭐⭐⭐⭐ AUTO MISSION TỐT — Quỹ đạo ổn định."
        elif "rmse_radial_drift_m" in stats:
            r2d = stats["rmse_radial_drift_m"]
            if r2d < 0.5:
                verdict = "⭐⭐⭐⭐⭐ POSHOLD XUẤT SẮC — Giữ vị trí cực vững (RMSE < 0.5m)."
            elif r2d < 1.0:
                verdict = "⭐⭐⭐⭐ POSHOLD TỐT — Đạt chuẩn bay ngoài trời ổn định (< 1.0m)."
            else:
                verdict = "⭐⭐⭐ POSHOLD TRUNG BÌNH — Có trôi dạt nhẹ, cần tinh chỉnh thêm."
        elif "rmse_alt_m" in stats:
            rz = stats["rmse_alt_m"]
            verdict = "⭐⭐⭐⭐⭐ ALTHOLD XUẤT SẮC — Khóa độ cao rất êm (RMSE < 15cm)." if rz < 0.15 else "⭐⭐⭐⭐ ALTHOLD ỔN ĐỊNH."
        else:
            verdict = "⭐⭐⭐⭐ STABILIZE ỔN ĐỊNH — Tư thế mượt mà, ít rung động." if (std_roll < 3.0 and std_pitch < 3.0) else "⭐⭐⭐ STABILIZE CƠ ĐỘNG — Góc nghiêng biến thiên lớn."

        if not recommendations:
            recommendations.append("✅ Toàn bộ thông số bay trong phiên này hoạt động rất ổn định!")

        report_lines.extend([
            "-" * 72,
            "5. KẾT LUẬN & ĐÁNH GIÁ TỔNG HỢP:",
            f"   {verdict}",
            "",
            "6. GỢI Ý TINH CHỈNH (TUNING ADVICE):",
        ])
        for rec in recommendations:
            report_lines.append(f"   {rec}")

        report_lines.extend([
            "=" * 72,
            "👉 Bấm '📋 SAO CHÉP TÓM TẮT' để gửi nhanh báo cáo phân tích cho AI!",
            "=" * 72
        ])

        return "\n".join(report_lines), stats
