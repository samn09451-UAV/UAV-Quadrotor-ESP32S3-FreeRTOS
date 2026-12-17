import threading
import serial
import serial.tools.list_ports
from PyQt5.QtCore import QThread, pyqtSignal

class LuongDocSerial(QThread):
    """
    Luồng chạy ngầm (QThread) chuyên trách việc đọc/ghi dữ liệu từ cổng Serial (UART/USB COM Port).
    Sử dụng luồng riêng biệt để tránh làm đóng băng giao diện người dùng (GUI) khi giao tiếp Serial bị trễ.
    """
    # Các tín hiệu (Signals) phát ra để gửi dữ liệu nhận được về luồng giao diện chính
    # Gói dữ liệu Telemetry: roll, pitch, yaw, alt, rawAlt, targetAlt, armed, flightMode, msgId, severity, msgText, timestampMs
    data_received    = pyqtSignal(float, float, float, float, float, float, int, int, int, int, str, int)
    # Gói dữ liệu GPS: lat, lon, sats, hdop, speed, velN, velE, alt, fix, hacc, pos_err_kalman, kalman_lat, kalman_lon
    gps_received     = pyqtSignal(float, float, int, float, float, float, float, float, int, float, float, float, float)
    # Tín hiệu kênh RC: roll, pitch, throttle, yaw, arm, ch6, mode
    rc_received      = pyqtSignal(int, int, int, int, int, int, int)
    # Tín hiệu thông báo lỗi kết nối vật lý hoặc phần mềm
    connection_error = pyqtSignal(str)
    # ── FULL PARAMETER LIST ──────────────────────────────────────────────
    # Tín hiệu nhận một tham số từ Drone: (tên_tham_số, giá_trị_chuỗi)
    param_received   = pyqtSignal(str, str)
    # Tín hiệu Drone đã gửi xong toàn bộ tham số (nhận PARAM_END)
    params_end       = pyqtSignal()
    # Tín hiệu gói IMU thô: ax, ay, az (m/s²), gx, gy, gz (deg/s), timestamp (ms)
    imu_received     = pyqtSignal(float, float, float, float, float, float, int)
    # ── PHẢN HỒI TUNING NÚM XOAY CH6 (ARDUPILOT STYLE) ───────────────────
    # Tín hiệu nhận phản hồi Tuning: (param_id, giá_trị_float, ch6_pwm)
    tune_feedback_received = pyqtSignal(int, float, int)
    # ── AUTO MISSION (100% WIRELESS ESP-NOW) ──────────────────────────────
    # Tín hiệu nhận phản hồi ACK nạp điểm: (received_index, total_stored, status)
    mission_ack_received   = pyqtSignal(int, int, int)
    # Tín hiệu nhận 1 điểm khi đọc lộ trình từ Drone: (wp_index, total_wps, action, lat_e7, lon_e7, alt_m, stay_time_s, acceptance_radius_m, is_last)
    mission_wp_received    = pyqtSignal(int, int, int, int, int, float, float, float, int)

    def __init__(self, port, baudrate):
        super().__init__()
        self.port        = port          # Tên cổng COM (Ví dụ: "COM3" trên Windows hoặc "/dev/ttyUSB0" trên Linux)
        self.baudrate    = baudrate      # Tốc độ truyền baudrate (Thường là 115200)
        self.serial_port = None          # Đối tượng Serial của thư viện pyserial
        self._serial_lock = threading.Lock()  # Khóa đồng bộ thao tác write/close giữa GUI thread và worker thread
        self.is_running  = True          # Cờ kiểm soát vòng lặp đọc dữ liệu
        self.gcs_msg_id  = 10000         # ID tin nhắn tự tăng cho tin nhắn từ mạch GCS Bridge
        self._last_tele_state = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0) # Lưu trạng thái thật gần nhất để không phát armed=0 giả

    def run(self):
        """Mã chạy trong luồng phụ khi gọi phương thức start()."""
        try:
            # Khởi tạo và mở cổng kết nối Serial
            self.serial_port          = serial.Serial()
            self.serial_port.port     = self.port
            self.serial_port.baudrate = self.baudrate
            self.serial_port.setDTR(False) # Tắt chân DTR/RTS để tránh tự động reset ESP32 khi kết nối
            self.serial_port.setRTS(False)
            self.serial_port.timeout  = 0.1 # Đặt timeout đọc dòng là 100ms
            self.serial_port.open()
        except Exception as e:
            # Nếu xảy ra lỗi khi mở cổng (ví dụ: cổng đang bận), phát tín hiệu lỗi và kết thúc luồng
            self.connection_error.emit(str(e))
            self.is_running = False
            return

        # Vòng lặp liên tục đọc dữ liệu từ cổng Serial (dùng timeout=0.1s trong nhân OS, triệt tiêu 100% busy-wait CPU)
        while self.is_running:
            try:
                raw_bytes = self.serial_port.readline()
                if raw_bytes:
                    # Giải mã UTF-8 và loại bỏ ký tự khoảng trắng thừa ở hai đầu
                    line = raw_bytes.decode('utf-8', errors='ignore').strip()
                    if not line:
                        continue

                    # 1. Xử lý Gói TELEMETRY
                    # Định dạng mới: TELE,roll,pitch,yaw,alt,rawAlt,targetAlt,timestamp,armed,flightMode,msgId,severity,rcRoll,rcPitch,rcThrottle,rcYaw,rcArm,rcCh6,rcMode,msgText
                    if line.startswith("TELE,"):
                        parts = line.split(',')
                        if len(parts) >= 19:
                            roll         = float(parts[1])
                            pitch        = float(parts[2])
                            yaw          = float(parts[3])
                            alt          = float(parts[4])
                            rawAlt       = float(parts[5])
                            targetAlt    = float(parts[6])
                            timestamp_ms = int(parts[7])
                            armed        = int(parts[8])
                            flightMode   = int(parts[9])
                            msg_id       = int(parts[10])
                            severity     = int(parts[11])
                            
                            rcRoll       = int(parts[12])
                            rcPitch      = int(parts[13])
                            rcThrottle   = int(parts[14])
                            rcYaw        = int(parts[15])
                            rcArm        = int(parts[16])
                            rcCh6        = int(parts[17])
                            rcMode       = int(parts[18])
                            
                            msg_text     = ",".join(parts[19:])
                            self._last_tele_state = (
                                roll, pitch, yaw, alt, rawAlt, targetAlt, armed, flightMode, timestamp_ms
                            )
                            
                            self.data_received.emit(
                                roll, pitch, yaw, alt, rawAlt, targetAlt, 
                                armed, flightMode, msg_id, severity, msg_text, timestamp_ms
                            )
                            self.rc_received.emit(rcRoll, rcPitch, rcThrottle, rcYaw, rcArm, rcCh6, rcMode)

                            if "[TUNE]," in msg_text:
                                tune_idx = msg_text.find("[TUNE],")
                                t_parts = msg_text[tune_idx:].split(",")
                                if len(t_parts) >= 4:
                                    try:
                                        p_id  = int(t_parts[1].strip())
                                        p_val = float(t_parts[2].strip())
                                        p_pwm = int(t_parts[3].strip())
                                        self.tune_feedback_received.emit(p_id, p_val, p_pwm)
                                    except ValueError:
                                        pass
                        elif len(parts) >= 18:
                            # Tương thích ngược phiên bản cũ (chưa có trường rcCh6)
                            roll         = float(parts[1])
                            pitch        = float(parts[2])
                            yaw          = float(parts[3])
                            alt          = float(parts[4])
                            rawAlt       = float(parts[5])
                            targetAlt    = float(parts[6])
                            timestamp_ms = int(parts[7])
                            armed        = int(parts[8])
                            flightMode   = int(parts[9])
                            msg_id       = int(parts[10])
                            severity     = int(parts[11])
                            
                            rcRoll       = int(parts[12])
                            rcPitch      = int(parts[13])
                            rcThrottle   = int(parts[14])
                            rcYaw        = int(parts[15])
                            rcArm        = int(parts[16])
                            rcCh6        = 1500
                            rcMode       = int(parts[17])
                            
                            msg_text     = ",".join(parts[18:])
                            self._last_tele_state = (
                                roll, pitch, yaw, alt, rawAlt, targetAlt, armed, flightMode, timestamp_ms
                            )
                            
                            self.data_received.emit(
                                roll, pitch, yaw, alt, rawAlt, targetAlt, 
                                armed, flightMode, msg_id, severity, msg_text, timestamp_ms
                            )
                            self.rc_received.emit(rcRoll, rcPitch, rcThrottle, rcYaw, rcArm, rcCh6, rcMode)

                            if "[TUNE]," in msg_text:
                                tune_idx = msg_text.find("[TUNE],")
                                t_parts = msg_text[tune_idx:].split(",")
                                if len(t_parts) >= 4:
                                    try:
                                        p_id  = int(t_parts[1].strip())
                                        p_val = float(t_parts[2].strip())
                                        p_pwm = int(t_parts[3].strip())
                                        self.tune_feedback_received.emit(p_id, p_val, p_pwm)
                                    except ValueError:
                                        pass
                        else:
                            # Dòng TELE không đủ 18/19 phần — có thể bị cắt bởi nhiễu Serial
                            # Bỏ qua và in cảnh báo debug (không parse để tránh nhầm lẫn)
                            print(f"[WARN] TELE thieu truong: {len(parts)} phan, bo qua. Raw: {line[:60]}")

                    # 2. Xử lý Gói GPS
                    # Định dạng mẫu: GPS,lat,lon,sats,hdop,speed,velN,velE,alt,fix,hAcc,posError2D,kalmanLat,kalmanLon
                    elif line.startswith("GPS,"):
                        parts = line.split(',')
                        if len(parts) >= 14:
                            lat        = float(parts[1])
                            lon        = float(parts[2])
                            sats       = int(parts[3])
                            hdop       = float(parts[4])
                            speed      = float(parts[5])
                            vel_n      = float(parts[6])
                            vel_e      = float(parts[7])
                            alt        = float(parts[8])
                            fix        = int(parts[9])
                            hacc       = float(parts[10])
                            pos_err    = float(parts[11])
                            kalman_lat = float(parts[12])
                            kalman_lon = float(parts[13])
                            
                            # Phát tín hiệu cập nhật GPS về luồng chính (13 giá trị)
                            self.gps_received.emit(lat, lon, sats, hdop, speed, vel_n, vel_e, alt, fix, hacc, pos_err, kalman_lat, kalman_lon)

                    # 3. Bản tin FULL PARAMETER LIST từ Drone
                    # Định dạng một tham số: PARAM,tên,giá_trị  (VD: PARAM,EKF_GYRO_NOISE,4.5)
                    # Định dạng kết thúc   : PARAM_END
                    elif line.startswith("PARAM,"):
                        parts = line.split(",")
                        if len(parts) == 3:
                            param_name  = parts[1].strip()
                            param_value = parts[2].strip()
                            self.param_received.emit(param_name, param_value)

                    elif line == "PARAM_END":
                        # Drone đã gửi hết toàn bộ tham số
                        self.params_end.emit()

                    # 5. Bản tin dữ liệu IMU thô (Streaming khi mở Tab 2)
                    # Định dạng: IMU,ax,ay,az,gx,gy,gz,timestamp
                    elif line.startswith("IMU,"):
                        parts = line.split(",")
                        if len(parts) >= 8:
                            ax = float(parts[1])
                            ay = float(parts[2])
                            az = float(parts[3])
                            gx = float(parts[4])
                            gy = float(parts[5])
                            gz = float(parts[6])
                            ts = int(parts[7])
                            self.imu_received.emit(ax, ay, az, gx, gy, gz, ts)

                    # 4. Tin nhắn hệ thống phản hồi từ mạch thu phát mặt đất (GCS Bridge)
                    # Định dạng: [GCS] Nội dung tin nhắn...
                    elif line.startswith("[GCS]"):
                        severity = 1 if ("LOI" in line or "that bai" in line) else 0
                        msg_text = line.replace("[GCS]", "").strip()
                        self.gcs_msg_id += 1
                        # Giữ nguyên trạng thái bay gần nhất (tránh phát armed=0 giả làm cắt đứt file Flight Log khi đang bay!)
                        r, p, y, a, ra, ta, arm_st, fm, ts_ms = self._last_tele_state
                        self.data_received.emit(
                            r, p, y, a, ra, ta, arm_st, fm, self.gcs_msg_id, 
                            severity, f"GCS Bridge: {msg_text}", ts_ms
                        )

                    # 6. Bản tin phản hồi Live Tuning CH6 từ Drone
                    # Định dạng: [TUNE],param_id,val,pwm
                    elif line.startswith("[TUNE],"):
                        parts = line.split(",")
                        if len(parts) >= 4:
                            try:
                                p_id  = int(parts[1].strip())
                                p_val = float(parts[2].strip())
                                p_pwm = int(parts[3].strip())
                                self.tune_feedback_received.emit(p_id, p_val, p_pwm)
                            except ValueError:
                                pass

                    # 7. Phản hồi xác nhận nạp Waypoint (MISSION_ACK)
                    # Định dạng: MISSION_ACK,receivedIndex,totalStored,status
                    elif line.startswith("MISSION_ACK,"):
                        parts = line.split(",")
                        if len(parts) >= 4:
                            try:
                                r_idx   = int(parts[1].strip())
                                total_s = int(parts[2].strip())
                                status  = int(parts[3].strip())
                                self.mission_ack_received.emit(r_idx, total_s, status)
                            except ValueError:
                                pass

                    # 8. Dữ liệu điểm Waypoint khi đọc từ Drone (MISSION_WP)
                    # Định dạng: MISSION_WP,wpIndex,totalWps,action,lat_e7,lon_e7,alt,stayTime,radius,isLast
                    elif line.startswith("MISSION_WP,"):
                        parts = line.split(",")
                        if len(parts) >= 10:
                            try:
                                wp_idx   = int(parts[1].strip())
                                total_wp = int(parts[2].strip())
                                act      = int(parts[3].strip())
                                lat_e7   = int(parts[4].strip())
                                lon_e7   = int(parts[5].strip())
                                alt      = float(parts[6].strip())
                                stay     = float(parts[7].strip())
                                rad      = float(parts[8].strip())
                                is_last  = int(parts[9].strip())
                                self.mission_wp_received.emit(wp_idx, total_wp, act, lat_e7, lon_e7, alt, stay, rad, is_last)
                            except ValueError:
                                pass

            except ValueError:
                # Bỏ qua dòng dữ liệu bị lỗi chuyển đổi kiểu dữ liệu do nhiễu đường truyền Serial
                pass
            except (serial.SerialException, OSError) as e:
                # Rút cáp USB trên Windows ném SerialException/OSError dù is_open vẫn True -> phải đóng và thoát ngay (chống treo CPU 100%)
                was_running = self.is_running
                self.is_running = False
                with self._serial_lock:
                    try:
                        if self.serial_port and self.serial_port.is_open:
                            self.serial_port.close()
                    except Exception:
                        pass
                if was_running:
                    self.connection_error.emit(f"Mất kết nối cổng USB: {e}")
                break
            except Exception as e:
                if not self.is_running or (self.serial_port and not self.serial_port.is_open):
                    was_running = self.is_running
                    self.is_running = False
                    if was_running:
                        self.connection_error.emit(f"Mất kết nối cổng USB: {e}")
                    break

    def send_command(self, cmd_string):
        """Gửi chuỗi lệnh xuống Drone thông qua cổng Serial (an toàn đa luồng với lock)."""
        with self._serial_lock:
            if self.serial_port and self.serial_port.is_open:
                try:
                    # Thêm ký tự xuống dòng '\n' để báo hiệu kết thúc lệnh gửi và encode sang bytes
                    self.serial_port.write((cmd_string + '\n').encode('utf-8'))
                except (serial.SerialException, OSError) as e:
                    was_running = self.is_running
                    self.is_running = False
                    try:
                        self.serial_port.close()
                    except Exception:
                        pass
                    if was_running:
                        self.connection_error.emit(f"Lỗi ghi cổng USB: {e}")
                except Exception:
                    pass

    def send_mission_clear(self):
        """Gửi lệnh xóa toàn bộ nhiệm vụ bay trên Drone qua ESP-NOW."""
        self.send_command("WP_CLEAR")

    def send_mission_wp(self, wp_idx, total_wps, action, lat_e7, lon_e7, alt_m, stay_time_s, acceptance_radius_m):
        """Gửi 1 điểm Waypoint WGS-84 (* 1e7) xuống Drone qua ESP-NOW."""
        cmd = f"WP_SET,{wp_idx},{total_wps},{action},{lat_e7},{lon_e7},{alt_m:.2f},{stay_time_s:.1f},{acceptance_radius_m:.1f}"
        self.send_command(cmd)

    def send_mission_read(self, wp_idx=0):
        """Kéo 1 điểm Waypoint theo chỉ số wp_idx từ Drone qua ESP-NOW (chuẩn MAVLink/INAV)."""
        self.send_command(f"WP_READ,{int(wp_idx)}")

    def stop(self):
        """Dừng vòng lặp đọc dữ liệu và đóng kết nối Serial một cách an toàn."""
        self.is_running = False
        with self._serial_lock:
            if self.serial_port and self.serial_port.is_open:
                try:
                    self.serial_port.close()
                except Exception:
                    pass
