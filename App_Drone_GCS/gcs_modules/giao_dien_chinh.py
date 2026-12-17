import os
from PyQt5.QtCore import Qt, QUrl
from PyQt5.QtWidgets import QMainWindow, QWidget, QVBoxLayout, QTabWidget, QMessageBox
from PyQt5.QtGui import QFont, QDesktopServices

# Nhập các mô-đun chức năng đã được tách biệt
from gcs_modules.luong_doc_serial import LuongDocSerial
from gcs_modules.dinh_dang_giao_dien import QSS_STYLESHEET
from gcs_modules.flight_logger import FlightLogger, FlightSummaryDialog
from gcs_modules.widgets.thanh_trang_thai import ThanhTrangThai
from gcs_modules.widgets.tab_flight_display import TabFlightDisplay
from gcs_modules.widgets.tab_plan_mission import TabPlanMission
from gcs_modules.widgets.tab_do_thi import TabDoThi
from gcs_modules.widgets.tab_setup import TabSetup
from gcs_modules.widgets.tab_full_params import TabFullParams
from gcs_modules.widgets.tab_poshold_monitor import TabPosHoldMonitor

class GiaoDienChinhGCS(QMainWindow):
    """
    Cửa sổ chính (MainWindow) của ứng dụng Ground Control Station (GCS).
    Đóng vai trò điều phối trung tâm: khởi chạy luồng đọc Serial, nhận dữ liệu 
    và phân phối thông số cập nhật đến các widget giao diện tương ứng ở các tab.
    """
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Drone GCS - Multi Tab V2.0 ")
        self.resize(1100, 800)
        # Nạp bộ CSS tùy biến cho ứng dụng
        self.setStyleSheet(QSS_STYLESHEET)

        self.serial_worker = None         # Luồng đọc Serial chạy ngầm
        self.is_drone_linked = False      # Cờ trạng thái đã liên kết dữ liệu với Drone thành công
        self.last_received_msg_id = 0     # Bộ lưu trữ ID tin nhắn hệ thống gần nhất để lọc trùng lặp
        self.current_yaw = 0.0            # Hướng xoay (Yaw) hiện tại của máy bay, dùng để xoay icon trên bản đồ

        # Bộ ghi và phân tích nhật ký chuyến bay (Position Hold Flight Logger)
        self.flight_logger = FlightLogger()

        self.init_ui()

    def init_ui(self):
        # Thiết lập Widget trung tâm và Layout chính dọc
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        # 1. Khởi tạo thanh trạng thái kết nối & HUD đầu trang
        self.header_widget = ThanhTrangThai()
        # Lắng nghe tín hiệu yêu cầu kết nối phát ra từ ThanhTrangThai
        self.header_widget.connect_toggled.connect(self.toggle_connection)
        main_layout.addWidget(self.header_widget)

        # 2. Khởi tạo bộ chứa Tab và các trang Tab chức năng chuẩn ArduPilot
        self.tabs = QTabWidget()
        self.tab_flight = TabFlightDisplay()   # Tab 1: Màn hình bay HUD + QuickData + Bản đồ GPS
        self.tab_plan = TabPlanMission()       # Tab 2: Lập kế hoạch bay (Plan Mission)
        self.tab_graphs = TabDoThi()           # Tab 3: Đồ thị Telemetry & Console Log
        self.tab_setup = TabSetup()            # Tab 4: Setup & Cấu hình hiệu chuẩn
        self.tab_params = TabFullParams()      # Tab 5: Danh sách toàn bộ tham số
        self.tab_poshold = TabPosHoldMonitor() # Tab 6: Giám sát vị trí & vận tốc PosHold

        # Thêm các trang Widget con vào TabWidget
        self.tabs.addTab(self.tab_flight, "🖥️ 1. FLIGHT DISPLAY")
        self.tabs.addTab(self.tab_plan,   "🗺️ 2. PLAN MISSION")
        self.tabs.addTab(self.tab_graphs, "📈 3. ĐỒ THỊ TELEMETRY")
        self.tabs.addTab(self.tab_setup,  "🛠️ 4. SETUP & CONFIG")
        self.tabs.addTab(self.tab_params, "📑 5. FULL PARAMETER LIST")
        self.tabs.addTab(self.tab_poshold, "📍 6. POSHOLD MONITOR")
        main_layout.addWidget(self.tabs)

        # 3. Kết nối các tín hiệu truyền lệnh đi ra từ các tab con về giao diện chính
        # Kết nối sự kiện gửi lệnh console chat từ Tab Flight Display và Tab Do Thi
        self.tab_flight.command_sent.connect(self.send_console_command)
        self.tab_graphs.command_sent.connect(self.send_console_command)
        # Kết nối sự kiện yêu cầu cập nhật PID
        self.tab_setup.page_pid.pid_send_requested.connect(self.send_pid_data)
        self.tab_setup.page_pid.command_sent.connect(self.send_console_command)
        # Kết nối yêu cầu gửi lệnh hiệu chuẩn (c, m, r)
        self.tab_setup.setup_command_requested.connect(self.send_setup_command)
        # Kết nối tín hiệu gửi lệnh SET_PARAM / GET_PARAMS từ Tab Full Params
        self.tab_params.param_send_requested.connect(self.send_console_command)
        # Đồng bộ 2 chiều giữa Tab 2 (Tuning Dock) và Tab 4 (Full Params)
        self.tab_graphs.param_set_requested.connect(self.on_graph_param_set_requested)
        self.tab_params.param_value_changed.connect(self.on_param_table_value_changed)

        # Đồng bộ EKF đã nạp từ params_config.json sang Tab 3 lúc khởi động
        for _ekf_name in ("EKF_GYRO_NOISE", "EKF_ACCEL_NOISE", "EKF_BIAS_NOISE"):
            _ekf_val = self.tab_params.get_param_value(_ekf_name)
            if _ekf_val is not None:
                self.tab_graphs.set_param_value(_ekf_name, _ekf_val)
        # Kết nối sự kiện ghi log chuyến bay PosHold
        self.tab_poshold.pos_calculated.connect(self.flight_logger.update_relative_position)
        self.tab_poshold.log_start_requested.connect(lambda: self.flight_logger.start_session("Thủ công"))
        self.tab_poshold.log_stop_requested.connect(lambda: self.flight_logger.stop_session("Thủ công"))
        self.tab_poshold.auto_log_toggled.connect(self.flight_logger.set_auto_logging)
        self.tab_poshold.view_summary_requested.connect(self.show_last_flight_summary)
        self.tab_poshold.open_folder_requested.connect(self.open_flight_logs_folder)

        self.flight_logger.status_updated.connect(self.tab_poshold.update_log_status)
        self.flight_logger.flight_summary_ready.connect(self.on_flight_summary_ready)

        # Đồng bộ kịch bản nhiệm vụ từ Tab 2 (Plan Mission) sang Tab 1 (Flight Display) chuẩn ArduPilot
        self.tab_plan.mission_changed.connect(self.tab_flight.set_mission_data)
        # Kết nối sự kiện nạp / đọc lộ trình bay không dây từ Tab 2 (Plan Mission)
        self.tab_plan.mission_clear_requested.connect(self.send_mission_clear)
        self.tab_plan.mission_wp_send_requested.connect(self.send_mission_wp)
        self.tab_plan.mission_read_requested.connect(self.send_mission_read)

        # Tự động bật/tắt stream IMU khi chuyển Tab
        self.tabs.currentChanged.connect(self.on_tab_changed)

    def toggle_connection(self):
        """Bật / tắt kết nối cổng Serial với Drone."""
        # Nếu chưa mở luồng đọc cổng nối tiếp
        if self.serial_worker is None or not self.serial_worker.is_running:
            port = self.header_widget.get_selected_port()

            if not port:
                QMessageBox.warning(self, "Lỗi", "Không tìm thấy cổng Serial!\nHãy cắm thiết bị và nhấn 🔄 để quét lại.")
                return

            # Khởi tạo luồng giao tiếp Serial mới với baudrate mặc định 115200
            self.serial_worker = LuongDocSerial(port, 115200)
            
            # Kết nối các luồng dữ liệu phát ra từ cổng Serial UART về các phương thức cập nhật UI tương ứng
            self.serial_worker.data_received.connect(self.update_telemetry)
            self.serial_worker.gps_received.connect(self.update_gps)
            self.serial_worker.rc_received.connect(self.tab_setup.update_rc_channels)
            self.serial_worker.rc_received.connect(self.flight_logger.update_rc)
            self.serial_worker.connection_error.connect(self.handle_connection_error)
            # Kết nối tín hiệu Full Parameter List
            self.serial_worker.param_received.connect(self.tab_params.update_param_from_drone)
            self.serial_worker.params_end.connect(self.tab_params.on_params_loading_complete)
            # Kết nối tín hiệu dữ liệu cảm biến IMU thô
            self.serial_worker.imu_received.connect(self.update_imu_raw)
            # Kết nối tín hiệu phản hồi Tuning CH6 thời gian thực
            self.serial_worker.tune_feedback_received.connect(self.tab_setup.page_pid.on_tune_feedback)
            # Kết nối tín hiệu Auto Mission (100% không dây ESP-NOW)
            self.serial_worker.mission_ack_received.connect(self.tab_plan.on_mission_ack)
            self.serial_worker.mission_wp_received.connect(self.tab_plan.on_mission_wp_received)
            
            # Bắt đầu chạy luồng phụ đọc serial ngầm
            self.serial_worker.start()

            self.is_drone_linked = False
            self.header_widget.set_connection_status("ĐANG TÌM KIẾM DRONE...", "color: #ffff00;")
            self.header_widget.set_connect_button_text("NGẮT KẾT NỐI", "background-color: #cc0000;")
            # Cập nhật trạng thái kết nối cho Tab Full Params
            self.tab_params.set_connected(True)
        else:
            # Ngắt kết nối nếu cổng đang mở
            self.disconnect_serial()

    def disconnect_serial(self):
        """Ngắt kết nối Serial an toàn, dừng luồng chạy ngầm và đặt lại trạng thái UI về mặc định."""
        if self.flight_logger and self.flight_logger.is_logging:
            self.flight_logger.stop_session("Ngắt kết nối Serial")

        if self.serial_worker:
            self.serial_worker.stop()
            self.serial_worker.wait() # Đợi luồng ngầm dừng lại hoàn toàn
            self.serial_worker = None

        self.is_drone_linked = False
        # Đặt lại nhãn trạng thái về trạng thái ban đầu
        self.header_widget.set_connection_status("ĐÃ NGẮT KẾT NỐI", "color: #aaaaaa;")
        self.header_widget.set_arm_status("DISARMED (ĐÃ KHÓA)", "background-color: #252525; color: #555555; border: 1px solid #444; padding: 5px; border-radius: 5px;")
        self.header_widget.set_flight_mode("STABILIZE", "background-color: #252525; color: #00ffcc; border: 1px solid #444; padding: 5px; border-radius: 5px;")
        self.header_widget.set_connect_button_text("KẾT NỐI", "background-color: #007acc;")
        # Cập nhật trạng thái ngắt kết nối cho Tab Full Params & Tab Flight Display
        self.tab_params.set_connected(False)
        self.tab_flight.reset_display()

    def handle_connection_error(self, err_msg):
        """Callback kích hoạt khi xảy ra lỗi cổng kết nối Serial (Ví dụ: rút nhầm cáp USB)."""
        QMessageBox.critical(self, "Lỗi Kết Nối", f"Không thể mở cổng Serial:\n{err_msg}")
        self.disconnect_serial()

    def update_telemetry(self, roll, pitch, yaw, alt, raw_alt, target_alt, armed, flight_mode, msg_id, msg_severity, msg_text, timestamp_ms=0):
        """
        Nhận gói tin TELEMETRY từ luồng Serial.
        Phân phối dữ liệu để cập nhật nhãn trạng thái đầu trang, cập nhật nét vẽ trên tab đồ thị
        và in các bản tin gỡ lỗi log console.
        """
        # Nếu là gói tin thông báo nội bộ từ GCS Bridge, chỉ đẩy tin nhắn log, không ghi đè dữ liệu bay
        is_dummy_gcs_msg = msg_text.startswith("GCS Bridge:")

        if not is_dummy_gcs_msg:
            # Nếu nhận được gói tin telemetry thật đầu tiên, chuyển đổi trạng thái kết nối thành công
            if not self.is_drone_linked:
                self.is_drone_linked = True
                self.header_widget.set_connection_status("✅ ĐÃ KẾT NỐI DRONE!", "color: #00ff00;")

            # Cập nhật nhãn báo kích hoạt động cơ (Armed / Disarmed)
            if armed == 1:
                self.header_widget.set_arm_status("ARMED (KÍCH HOẠT)", "background-color: #003300; color: #00ff00; border: 2px solid #00ff00; padding: 5px; border-radius: 5px;")
            else:
                self.header_widget.set_arm_status("DISARMED (ĐÃ KHÓA)", "background-color: #330000; color: #ff3333; border: 2px solid #ff3333; padding: 5px; border-radius: 5px;")

            # Cập nhật nhãn báo chế độ bay (Flight Mode)
            if flight_mode == 3:
                self.header_widget.set_flight_mode("AUTO MISSION", "background-color: #3b0764; color: #d8b4fe; border: 2px solid #a855f7; padding: 5px; border-radius: 5px;")
            elif flight_mode == 2:
                self.header_widget.set_flight_mode("POS HOLD 3D", "background-color: #332200; color: #ffaa00; border: 2px solid #ffaa00; padding: 5px; border-radius: 5px;")
            elif flight_mode == 1:
                self.header_widget.set_flight_mode("ALTITUDE HOLD", "background-color: #002233; color: #00aaff; border: 2px solid #00aaff; padding: 5px; border-radius: 5px;")
            else:
                self.header_widget.set_flight_mode("STABILIZE", "background-color: #252525; color: #00ffcc; border: 1px solid #444; padding: 5px; border-radius: 5px;")

            # Cập nhật dữ liệu vào Tab 1: FLIGHT DISPLAY (HUD + Quick Data)
            self.tab_flight.update_telemetry(roll, pitch, yaw, alt, raw_alt, target_alt, armed, flight_mode)

            # Cập nhật trạng thái Armed sang Tab 2 (Plan Mission) để tự động khóa mốc Home khi bay
            self.tab_plan.set_armed_status(armed == 1)

            # Cập nhật chế độ bay sang Tab 6 (PosHold Monitor) để tự động chốt mốc neo khi gạt PosHold
            self.tab_poshold.set_flight_mode(flight_mode)

            # Truyền thông số telemetry xuống Tab 2: TabDoThi để cuộn mảng vẽ đồ thị
            self.tab_graphs.update_telemetry(roll, pitch, yaw, alt, raw_alt, target_alt)
            # Lưu lại góc hướng bay hiện tại của drone
            self.current_yaw = yaw

            # Cập nhật dữ liệu vào bộ ghi log chuyến bay PosHold (truyền đầy đủ timestamp_ms từ ESP32-S3)
            self.flight_logger.update_telemetry(
                roll, pitch, yaw, alt, raw_alt, target_alt, armed, flight_mode, timestamp=timestamp_ms
            )

        # Lọc trùng tin nhắn thông báo hệ thống qua ID bản tin và hiển thị lên log console
        if msg_id != self.last_received_msg_id and msg_text.strip():
            self.last_received_msg_id = msg_id
            self.tab_flight.add_console_message(msg_severity, msg_text)
            self.tab_graphs.add_console_message(msg_severity, msg_text)
            # Đẩy tin nhắn log vào tab_setup để bóc tách thông số calib tự động
            self.tab_setup.parse_console_log(msg_text)

    def update_gps(self, lat, lon, sats, hdop, speed, vel_n, vel_e, alt, fix, hacc, pos_err_kalman, kalman_lat, kalman_lon):
        """Nhận gói dữ liệu định vị GPS và truyền xuống Tab 1 (FLIGHT), Tab 2 (PLAN) & Tab 6 (POSHOLD)."""
        k_lat = kalman_lat if kalman_lat != 0.0 else lat
        k_lon = kalman_lon if kalman_lon != 0.0 else lon

        self.tab_flight.update_gps(lat, lon, sats, hdop, speed, alt, fix, hacc,
                                   pos_err_kalman, kalman_lat, kalman_lon, self.current_yaw)
        self.tab_plan.update_gps(k_lat, k_lon, sats, hdop, speed, alt, fix, self.current_yaw)
        self.tab_poshold.update_poshold(vel_n, vel_e, kalman_lat, kalman_lon,
                                        pos_err_kalman, fix, sats, hdop)

        # Cập nhật dữ liệu GPS vào bộ ghi log chuyến bay PosHold
        self.flight_logger.update_gps(
            lat, lon, sats, hdop, speed, vel_n, vel_e, alt, fix, hacc,
            pos_err_kalman, kalman_lat, kalman_lon
        )

    def send_console_command(self, cmd):
        """Truyền gửi lệnh gõ tay từ khung Console xuống Drone thông qua luồng Serial."""
        if (self.serial_worker is None 
                or not self.serial_worker.is_running 
                or self.serial_worker.serial_port is None 
                or not self.serial_worker.serial_port.is_open):
            self.tab_flight.add_console_message(2, "Lỗi: GCS chưa kết nối!")
            self.tab_graphs.add_console_message(2, "Lỗi: GCS chưa kết nối!")
            return
            
        self.serial_worker.send_command(cmd)
        self.tab_flight.add_console_message(0, f"Đã gửi lệnh: '{cmd}'")
        self.tab_graphs.add_console_message(0, f"Đã gửi lệnh: '{cmd}'")

    def on_graph_param_set_requested(self, name: str, val: float):
        """Đồng bộ khi người dùng chỉnh tham số trên Tab 3 (Tuning Dock): gửi Serial và cập nhật bảng Tab 5."""
        cmd = f"SET_PARAM,{name},{val}"
        self.send_console_command(cmd)
        self.tab_params.set_param_value(name, val, mark_modified=False)

    def on_param_table_value_changed(self, name: str, val: float):
        """Đồng bộ khi tham số được tải từ Drone hoặc sửa trên bảng Tab 5: cập nhật slider Tab 3."""
        if name in ("EKF_GYRO_NOISE", "EKF_ACCEL_NOISE", "EKF_BIAS_NOISE"):
            self.tab_graphs.set_param_value(name, val)

    def on_tab_changed(self, index: int):
        """Xử lý sự kiện khi chuyển Tab: cập nhật bản đồ và quản lý stream IMU."""
        if index == 0:
            self.tab_flight.on_tab_activated()
        elif index == 1:
            self.tab_plan.on_tab_activated()

        if index == 2:
            self.send_console_command("STREAM_IMU_ON")
        else:
            self.send_console_command("STREAM_IMU_OFF")

    def update_imu_raw(self, ax: float, ay: float, az: float, gx: float, gy: float, gz: float, ts: int):
        """Nhận gói IMU thô và đẩy vào Tab 2 để vẽ đồ thị sóng."""
        self.tab_graphs.update_imu_raw(ax, ay, az, gx, gy, gz)

    def send_pid_data(self, payload, type_name):
        """Gửi chuỗi dữ liệu cập nhật hệ số PID hoặc cấu hình bộ lọc tần số cắt xuống Drone."""
        if (self.serial_worker is None
                or not self.serial_worker.is_running
                or self.serial_worker.serial_port is None
                or not self.serial_worker.serial_port.is_open):
            QMessageBox.warning(self, "Lỗi", f"Kết Nối GCS trước đêiii rồi mới gửi thông số {type_name}!")
            return
        
        self.serial_worker.send_command(payload)
        QMessageBox.information(self, "Thành công", f"Đã gửi thông số {type_name} xuống Drone và lưu file!")

    def send_setup_command(self, cmd):
        """Gửi lệnh hiệu chuẩn xuống Drone qua Serial."""
        if (self.serial_worker is None
                or not self.serial_worker.is_running
                or self.serial_worker.serial_port is None
                or not self.serial_worker.serial_port.is_open):
            QMessageBox.warning(self, "Lỗi", "Hãy kết nối GCS trước khi gửi lệnh hiệu chuẩn!")
            return
        self.serial_worker.send_command(cmd)

    def send_mission_clear(self):
        """Gửi lệnh xóa kịch bản xuống Drone qua ESP-NOW."""
        if self.serial_worker and self.serial_worker.is_running:
            self.serial_worker.send_mission_clear()
            self.tab_flight.add_console_message(0, "[GCS] Đã gửi lệnh WP_CLEAR qua ESP-NOW")
            self.tab_graphs.add_console_message(0, "[GCS] Đã gửi lệnh WP_CLEAR qua ESP-NOW")
        else:
            QMessageBox.warning(self, "Lỗi", "GCS chưa kết nối Serial tới Dongle ESP-NOW!")

    def send_mission_wp(self, wp_idx, total_wps, action, lat_e7, lon_e7, alt_m, stay_time_s, acceptance_radius_m):
        """Gửi 1 điểm Waypoint WGS-84 (* 1e7) xuống Drone qua ESP-NOW."""
        if self.serial_worker and self.serial_worker.is_running:
            self.serial_worker.send_mission_wp(wp_idx, total_wps, action, lat_e7, lon_e7, alt_m, stay_time_s, acceptance_radius_m)
        else:
            QMessageBox.warning(self, "Lỗi", "GCS chưa kết nối Serial tới Dongle ESP-NOW!")

    def send_mission_read(self, wp_idx=0):
        """Kéo 1 điểm Waypoint theo chỉ số wp_idx từ Drone qua ESP-NOW."""
        if self.serial_worker and self.serial_worker.is_running:
            self.serial_worker.send_mission_read(wp_idx)
            if wp_idx == 0:
                self.tab_flight.add_console_message(0, "[GCS] Đang kéo lộ trình từ Flash Drone (WP_READ,0..N)...")
                self.tab_graphs.add_console_message(0, "[GCS] Đang kéo lộ trình từ Flash Drone (WP_READ,0..N)...")
        else:
            QMessageBox.warning(self, "Lỗi", "GCS chưa kết nối Serial tới Dongle ESP-NOW!")

    def on_flight_summary_ready(self, summary_text: str, csv_path: str, stats_dict: dict):
        """Kích hoạt khi chuyến bay kết thúc và báo cáo tổng kết đa chế độ đã sẵn sàng."""
        csv_name = os.path.basename(csv_path)
        dominant_mode = stats_dict.get("dominant_mode_name", "FLIGHT")
        total_samples = stats_dict.get("total_samples", 0)
        total_time_s = stats_dict.get("total_time_s", 0.0)
        is_real_flight = stats_dict.get("is_real_flight", False)

        if is_real_flight:
            msg = f"✅ Đã lưu nhật ký bay [{dominant_mode}]: {csv_name} ({total_time_s:.1f}s, {total_samples} mẫu)"
            self.tab_flight.add_console_message(0, msg)
            self.tab_graphs.add_console_message(0, msg)
            # Tự động mở hộp thoại tổng kết chuyến bay để phi công xem ngay
            dialog = FlightSummaryDialog(summary_text, csv_path, self)
            dialog.exec_()
        else:
            msg = f"💾 Đã lưu log kiểm tra tĩnh [{dominant_mode}]: {csv_name} ({total_time_s:.1f}s, {total_samples} mẫu)"
            self.tab_flight.add_console_message(0, msg)
            self.tab_graphs.add_console_message(0, msg)

    def show_last_flight_summary(self):
        """Hiển thị hộp thoại tóm tắt của chuyến bay gần nhất."""
        summary = self.flight_logger.get_last_summary()
        csv_path = self.flight_logger.get_last_csv_path()
        if summary and csv_path:
            dialog = FlightSummaryDialog(summary, csv_path, self)
            dialog.exec_()
        else:
            QMessageBox.information(
                self, "Chưa Có Dữ Liệu",
                "Chưa có nhật ký chuyến bay nào được ghi nhận!\nHãy thực hiện một chuyến bay (ARM và DISARM) để xem báo cáo."
            )

    def open_flight_logs_folder(self):
        """Mở thư mục chứa file log trong trình duyệt tệp tin của hệ điều hành."""
        folder = self.flight_logger.get_log_dir()
        if os.path.exists(folder):
            QDesktopServices.openUrl(QUrl.fromLocalFile(folder))

    def closeEvent(self, event):
        """Callback kích hoạt tự động khi người dùng tắt cửa sổ ứng dụng."""
        try:
            if hasattr(self, 'tab_plan'):
                self.tab_plan.flush_autosave_now()
        except Exception:
            pass
        try:
            if hasattr(self, 'tab_params'):
                self.tab_params.save_params_to_file()
        except Exception:
            pass
        self.disconnect_serial() # Tắt luồng và giải phóng kết nối Serial UART an toàn
        event.accept()
