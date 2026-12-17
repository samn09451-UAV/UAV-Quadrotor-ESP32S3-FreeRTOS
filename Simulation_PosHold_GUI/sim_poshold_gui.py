import sys
import os
import math
import random
import numpy as np
from collections import deque

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QSlider, QComboBox, QGroupBox,
    QTabWidget, QCheckBox, QFrame, QSplitter
)
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont, QColor, QPen, QBrush

import pyqtgraph as pg

# =============================================================================
# 1. CÁC HẰNG SỐ VẬT LÝ & THUẬT TOÁN (KHỚP 100% C++ FIRMWARE)
# =============================================================================
GRAVITY = 9.80665
RAD2DEG = 57.29577951308232
DEG2RAD = 0.017453292519943295

PID_POS_P = 1.0
PID_VEL_XY_P = 0.80
PID_VEL_XY_I = 0.10
PID_VEL_XY_D = 0.02
PID_VEL_XY_I_MAX = 2.0

MAX_ACCEL_XY = 5.0
MAX_VEL_XY = 6.0
MAX_VEL_XY_STICK = 6.0
MAX_LEAN_ANGLE_POSHOLD = 25.0

# Trạng thái máy FSM
STATE_DEGRADED = 0
STATE_PILOT    = 1
STATE_BRAKE    = 2
STATE_HOLD     = 3
STATE_NAMES    = ["DEGRADED (Lái tay)", "PILOT (Đang lái)", "BRAKE (Phanh đón đầu)", "HOLD (Khóa vị trí)"]
STATE_COLORS   = ["#ff5555", "#55aaff", "#ffaa00", "#55ff7f"]

# =============================================================================
# 2. BỘ LỌC KALMAN 2D v1.5 (3 TRẠNG THÁI: Pos, Vel, Bias)
# =============================================================================
class Kalman2D1Axis:
    def __init__(self, q_accel=0.5, r_pos=4.0, r_vel=0.5, q_bias=0.001):
        self.q_accel = q_accel
        self.r_pos = r_pos
        self.r_vel = r_vel
        self.q_bias = q_bias

        self.p = 0.0
        self.v = 0.0
        self.b = 0.0  # Bias gia tốc

        self.P = np.array([
            [10.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.1]
        ], dtype=float)

        self.last_jump = 0.0
        self.has_jump = False

    def predict(self, accel_measured, dt):
        a_net = accel_measured - self.b
        dt2_2 = 0.5 * dt * dt

        # Cập nhật trạng thái
        self.p += self.v * dt + a_net * dt2_2
        self.v += a_net * dt

        # Ma trận F
        F = np.array([
            [1.0, dt, -dt2_2],
            [0.0, 1.0, -dt],
            [0.0, 0.0, 1.0]
        ], dtype=float)

        # Ma trận Q
        q = self.q_accel
        dt3_3 = q * (dt**3) / 3.0
        dt2_half = q * (dt**2) / 2.0
        dt_q = q * dt

        Q = np.array([
            [dt3_3, dt2_half, 0.0],
            [dt2_half, dt_q, 0.0],
            [0.0, 0.0, self.q_bias * dt]
        ], dtype=float)

        self.P = F @ self.P @ F.T + Q

    def update(self, gps_pos, gps_vel, h_acc=1.5, s_acc=0.15):
        # 1. Update Vị trí (Scalar)
        innov_p = gps_pos - self.p
        r_p = max(self.r_pos, h_acc * h_acc)
        s_p = self.P[0, 0] + r_p

        # Outlier / Jump rejection: nếu lệch quá 4 sigma
        if abs(innov_p) > 4.0 * math.sqrt(s_p) and abs(innov_p) > 2.0:
            # Snap về GPS và phát cờ jump
            self.last_jump = innov_p * 0.8
            self.has_jump = True
            self.p += self.last_jump
            return

        K_p = self.P[:, 0] / s_p
        self.p += K_p[0] * innov_p
        self.v += K_p[1] * innov_p
        self.b += K_p[2] * innov_p
        self.P -= np.outer(K_p, self.P[0, :])

        # 2. Update Vận tốc (Scalar)
        innov_v = gps_vel - self.v
        r_v = max(self.r_vel, s_acc * s_acc)
        s_v = self.P[1, 1] + r_v
        K_v = self.P[:, 1] / s_v
        self.p += K_v[0] * innov_v
        self.v += K_v[1] * innov_v
        self.b += K_v[2] * innov_v
        self.P -= np.outer(K_v, self.P[1, :])

    def get_pos_sigma(self):
        return math.sqrt(max(0.0, self.P[0, 0]))

    def consume_jump(self):
        if self.has_jump:
            self.has_jump = False
            return True, self.last_jump
        return False, 0.0

# =============================================================================
# 3. MÔ PHỎNG ĐỘNG LỰC HỌC DRONE (QUADROTOR PLANT DYNAMICS)
# =============================================================================
class DronePlant:
    def __init__(self):
        self.pos_n = 0.0
        self.pos_e = 0.0
        self.vel_n = 0.0
        self.vel_e = 0.0

        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0

        # Độ trễ góc nghiêng (Actuator lag & Rate PID response)
        self.target_roll_deg = 0.0
        self.target_pitch_deg = 0.0
        self.rate_roll = 0.0
        self.rate_pitch = 0.0

        # Gió và cản không khí
        self.wind_n = 0.0
        self.wind_e = 0.0
        self.drag_coeff = 0.15

        # Lệch cảm biến gia tốc thực tế (Accel Bias)
        self.bias_accel_n = 0.12
        self.bias_accel_e = -0.08

    def step(self, target_roll_deg, target_pitch_deg, dt):
        self.target_roll_deg = target_roll_deg
        self.target_pitch_deg = target_pitch_deg

        # Mô phỏng phản hồi vòng góc (Angle loop 300 deg/s^2)
        kp_angle = 6.0
        err_r = self.target_roll_deg - self.roll_deg
        err_p = self.target_pitch_deg - self.pitch_deg

        cmd_rate_r = kp_angle * err_r
        cmd_rate_p = kp_angle * err_p

        tau = 0.04
        self.rate_roll += (cmd_rate_r - self.rate_roll) * dt / tau
        self.rate_pitch += (cmd_rate_p - self.rate_pitch) * dt / tau

        self.roll_deg += self.rate_roll * dt
        self.pitch_deg += self.rate_pitch * dt

        self.roll_deg = np.clip(self.roll_deg, -45.0, 45.0)
        self.pitch_deg = np.clip(self.pitch_deg, -45.0, 45.0)

        # Tính gia tốc tịnh tiến từ góc nghiêng hệ Thân
        # Chúi mũi (Pitch âm) -> Gia tốc Forward dương
        pitch_rad = self.pitch_deg * DEG2RAD
        roll_rad  = self.roll_deg  * DEG2RAD
        yaw_rad   = self.yaw_deg   * DEG2RAD

        accel_fwd   = -GRAVITY * math.tan(pitch_rad)
        accel_right =  GRAVITY * math.tan(roll_rad)

        cy = math.cos(yaw_rad)
        sy = math.sin(yaw_rad)

        # Xoay gia tốc sang Trái Đất (NED) + Gió - Cản không khí
        accel_n = accel_fwd * cy - accel_right * sy + self.wind_n - self.drag_coeff * self.vel_n
        accel_e = accel_fwd * sy + accel_right * cy + self.wind_e - self.drag_coeff * self.vel_e

        self.vel_n += accel_n * dt
        self.vel_e += accel_e * dt
        self.pos_n += self.vel_n * dt
        self.pos_e += self.vel_e * dt

        # Đo gia tốc thực tế (thêm bias + nhiễu)
        measured_accel_n = accel_n + self.bias_accel_n + random.gauss(0, 0.25)
        measured_accel_e = accel_e + self.bias_accel_e + random.gauss(0, 0.25)

        return measured_accel_n, measured_accel_e

# =============================================================================
# 4. BỘ ĐIỀU KHIỂN POSHOLD v2 (CORE + GUARD + SUPERVISOR)
# =============================================================================
class PosHoldControllerV2:
    def __init__(self):
        self.state = STATE_DEGRADED

        self.target_n = 0.0
        self.target_e = 0.0
        self.is_locked = False

        self.cmd_vel_n = 0.0
        self.cmd_vel_e = 0.0
        self.stick_active = False

        self.integral_n = 0.0
        self.integral_e = 0.0

        self.prev_vel_n = 0.0
        self.prev_vel_e = 0.0
        self.filtered_accel_n = 0.0
        self.filtered_accel_e = 0.0
        self.prev_vel_valid = False

        self.relock_count = 0
        self.pos_error_2d = 0.0

        # Debug fields
        self.desired_vel_n = 0.0
        self.desired_vel_e = 0.0
        self.accel_n = 0.0
        self.accel_e = 0.0
        self.i_acc_n = 0.0
        self.i_acc_e = 0.0
        self.is_saturated = False

        # Tuning
        self.stick_on_mps   = 0.20
        self.stick_off_mps  = 0.08
        self.brake_ratio    = 0.85
        self.pilot_ratio    = 0.70
        self.settle_dist    = 0.30
        self.settle_speed   = 0.30
        self.max_pos_error  = 10.0
        self.min_stop_speed = 0.05
        self.d_lpf_hz       = 5.0
        self.i_err_clip     = 2.0
        self.use_brake_ff   = True

    def reset(self):
        self.target_n = 0.0
        self.target_e = 0.0
        self.is_locked = False
        self.state = STATE_DEGRADED
        self.cmd_vel_n = 0.0
        self.cmd_vel_e = 0.0
        self.stick_active = False
        self.integral_n = 0.0
        self.integral_e = 0.0
        self.i_acc_n = 0.0
        self.i_acc_e = 0.0
        self.prev_vel_n = 0.0
        self.prev_vel_e = 0.0
        self.filtered_accel_n = 0.0
        self.filtered_accel_e = 0.0
        self.prev_vel_valid = False
        self.relock_count = 0

    def shift_target(self, dn, de):
        self.target_n += dn
        self.target_e += de

    def sqrt_controller(self, error, kp, max_accel):
        if kp <= 0 or max_accel <= 0:
            return 0.0
        th = max_accel / (kp * kp)
        if error > th:
            return math.sqrt(2.0 * max_accel * (error - 0.5 * th))
        elif error < -th:
            return -math.sqrt(2.0 * max_accel * (-error - 0.5 * th))
        return kp * error

    def calculate_stopping_distance(self, speed, kp, max_accel):
        if kp <= 0 or max_accel <= 0:
            return 0.0
        v_lin = max_accel / kp
        if speed <= v_lin:
            return speed / kp
        else:
            return (speed * speed) / (2.0 * max_accel) + max_accel / (2.0 * kp * kp)

    def lock_at_stopping_point(self, cur_n, cur_e, cur_vn, cur_ve):
        max_tilt_accel = GRAVITY * math.tan(MAX_LEAN_ANGLE_POSHOLD * DEG2RAD)
        a_brake = self.brake_ratio * min(MAX_ACCEL_XY, max_tilt_accel)
        speed = math.hypot(cur_vn, cur_ve)

        if speed > self.min_stop_speed and a_brake > 0.1:
            dist = self.calculate_stopping_distance(speed, PID_POS_P, a_brake)
            ratio = dist / speed
            self.target_n = cur_n + cur_vn * ratio
            self.target_e = cur_e + cur_ve * ratio
        else:
            self.target_n = cur_n
            self.target_e = cur_e
        self.is_locked = True

    def update(self, cur_n, cur_e, cur_vn, cur_ve, stick_vn, stick_ve, yaw_deg, dt, is_healthy):
        if not is_healthy:
            self.state = STATE_DEGRADED
            self.is_locked = False
            return 0.0, 0.0

        max_tilt_accel = GRAVITY * math.tan(MAX_LEAN_ANGLE_POSHOLD * DEG2RAD)
        max_eff_accel  = max(0.5, min(MAX_ACCEL_XY, max_tilt_accel))
        max_brake_accel= self.brake_ratio * max_eff_accel
        max_pilot_accel= self.pilot_ratio * max_eff_accel

        # Bước 1: Quản lý tay lái & FSM
        stick_mag = math.hypot(stick_vn, stick_ve)
        self.stick_active = (stick_mag > self.stick_off_mps) if self.stick_active else (stick_mag > self.stick_on_mps)

        if self.stick_active:
            if self.state != STATE_PILOT:
                self.cmd_vel_n = cur_vn
                self.cmd_vel_e = cur_ve
                self.state = STATE_PILOT
                self.is_locked = False
        elif not self.is_locked:
            self.lock_at_stopping_point(cur_n, cur_e, cur_vn, cur_ve)
            self.state = STATE_BRAKE

        if not self.prev_vel_valid:
            self.prev_vel_n = cur_vn
            self.prev_vel_e = cur_ve
            self.filtered_accel_n = 0.0
            self.filtered_accel_e = 0.0
            self.prev_vel_valid = True

        # Bước 2: Vận tốc mong muốn & Feedforward
        ff_accel_n, ff_accel_e = 0.0, 0.0
        des_vel_n, des_vel_e = 0.0, 0.0

        if self.state == STATE_PILOT:
            # Slew rate limiter cho phi công
            target_vn = np.clip(stick_vn, -MAX_VEL_XY, MAX_VEL_XY)
            target_ve = np.clip(stick_ve, -MAX_VEL_XY, MAX_VEL_XY)

            diff_n = target_vn - self.cmd_vel_n
            diff_e = target_ve - self.cmd_vel_e
            diff_mag = math.hypot(diff_n, diff_e)
            max_dv = max_pilot_accel * dt
            if diff_mag > max_dv and diff_mag > 1e-6:
                diff_n *= max_dv / diff_mag
                diff_e *= max_dv / diff_mag

            ff_accel_n = diff_n / dt
            ff_accel_e = diff_e / dt
            self.cmd_vel_n += diff_n
            self.cmd_vel_e += diff_e
            des_vel_n = self.cmd_vel_n
            des_vel_e = self.cmd_vel_e
            self.target_n = cur_n
            self.target_e = cur_e
            self.pos_error_2d = 0.0
        else:
            err_n = self.target_n - cur_n
            err_e = self.target_e - cur_e
            err_dist = math.hypot(err_n, err_e)

            # Cầu chì an toàn 10m
            if err_dist > self.max_pos_error:
                self.lock_at_stopping_point(cur_n, cur_e, cur_vn, cur_ve)
                self.relock_count += 1
                self.state = STATE_BRAKE
                err_n = self.target_n - cur_n
                err_e = self.target_e - cur_e
                err_dist = math.hypot(err_n, err_e)

            self.pos_error_2d = err_dist

            if err_dist > 0.001:
                speed = self.sqrt_controller(err_dist, PID_POS_P, max_brake_accel)
                dv_de = PID_POS_P
                if speed >= MAX_VEL_XY:
                    speed = MAX_VEL_XY
                    dv_de = 0.0
                elif PID_POS_P > 0 and err_dist > max_brake_accel / (PID_POS_P * PID_POS_P):
                    dv_de = max_brake_accel / max(speed, 0.1)

                u_n = err_n / err_dist
                u_e = err_e / err_dist
                des_vel_n = u_n * speed
                des_vel_e = u_e * speed

                if self.use_brake_ff:
                    closing = cur_vn * u_n + cur_ve * u_e
                    ff_mag = np.clip(-dv_de * closing, -max_brake_accel, max_brake_accel)
                    ff_accel_n = u_n * ff_mag
                    ff_accel_e = u_e * ff_mag

            cur_speed = math.hypot(cur_vn, cur_ve)
            if self.state == STATE_BRAKE and self.pos_error_2d < self.settle_dist and cur_speed < self.settle_speed:
                self.state = STATE_HOLD

        # Bước 3: PID Vận tốc
        vel_err_n = des_vel_n - cur_vn
        vel_err_e = des_vel_e - cur_ve

        # Lọc LPF 5Hz cho khâu D
        raw_acc_n = (cur_vn - self.prev_vel_n) / dt
        raw_acc_e = (cur_ve - self.prev_vel_e) / dt
        self.prev_vel_n = cur_vn
        self.prev_vel_e = cur_ve

        rc = 1.0 / (6.28318531 * self.d_lpf_hz)
        alpha = dt / (rc + dt)
        self.filtered_accel_n += alpha * (raw_acc_n - self.filtered_accel_n)
        self.filtered_accel_e += alpha * (raw_acc_e - self.filtered_accel_e)

        # PD + Feedforward
        accel_pd_n = PID_VEL_XY_P * vel_err_n + ff_accel_n - PID_VEL_XY_D * self.filtered_accel_n
        accel_pd_e = PID_VEL_XY_P * vel_err_e + ff_accel_e - PID_VEL_XY_D * self.filtered_accel_e

        total_u_n = accel_pd_n + self.i_acc_n
        total_u_e = accel_pd_e + self.i_acc_e
        tot_mag = math.hypot(total_u_n, total_u_e)
        self.is_saturated = (tot_mag > max_eff_accel)

        # Anti-windup clamping (khớp 100% firmware C++ PositionControllerCore.cpp mới)
        # Khâu P nhận trực tiếp sai số thật để cản gió tối đa, Khâu I kẹp độc lập theo IMAX
        dot = vel_err_n * total_u_n + vel_err_e * total_u_e
        if PID_VEL_XY_I > 0 and (not self.is_saturated or dot < 0):
            self.i_acc_n += PID_VEL_XY_I * vel_err_n * dt
            self.i_acc_n = float(np.clip(self.i_acc_n, -PID_VEL_XY_I_MAX, PID_VEL_XY_I_MAX))

            self.i_acc_e += PID_VEL_XY_I * vel_err_e * dt
            self.i_acc_e = float(np.clip(self.i_acc_e, -PID_VEL_XY_I_MAX, PID_VEL_XY_I_MAX))

        final_acc_n = accel_pd_n + self.i_acc_n
        final_acc_e = accel_pd_e + self.i_acc_e
        final_mag = math.hypot(final_acc_n, final_acc_e)
        if final_mag > max_eff_accel and final_mag > 1e-6:
            s = max_eff_accel / final_mag
            final_acc_n *= s
            final_acc_e *= s

        # Bước 4: Chuyển sang Roll / Pitch
        yaw_rad = yaw_deg * DEG2RAD
        cy = math.cos(yaw_rad)
        sy = math.sin(yaw_rad)

        acc_fwd   =  final_acc_n * cy + final_acc_e * sy
        acc_right = -final_acc_n * sy + final_acc_e * cy

        max_lean_rad = MAX_LEAN_ANGLE_POSHOLD * DEG2RAD
        # Nose down là Pitch âm
        pitch_rad = np.clip(-math.atan2(acc_fwd, GRAVITY), -max_lean_rad, max_lean_rad)
        roll_rad  = np.clip( math.atan2(acc_right * math.cos(pitch_rad), GRAVITY), -max_lean_rad, max_lean_rad)

        # Lưu debug
        self.desired_vel_n = des_vel_n
        self.desired_vel_e = des_vel_e
        self.accel_n = final_acc_n
        self.accel_e = final_acc_e

        return roll_rad * RAD2DEG, pitch_rad * RAD2DEG

# =============================================================================
# 5. GIAO DIỆN KIỂM THỬ ĐỒ HOẠ (TEST & SIMULATION GUI)
# =============================================================================
class PosHoldSimulatorGUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PosHold v2 — Hệ Thống Kiểm Thử & Mô Phỏng Thuật Toán Giữ Vị Trí Drone (DATN)")
        self.resize(1380, 850)

        # Khởi tạo Drone, Kalman và PosHold
        self.drone = DronePlant()
        self.kf_n = Kalman2D1Axis()
        self.kf_e = Kalman2D1Axis()
        self.pos_ctrl = PosHoldControllerV2()

        # GPS & Cảm biến
        self.num_sats = 14
        self.hdop = 0.8
        self.gps_kill = False
        self.gps_timer_cnt = 0
        self.gps_history = deque(maxlen=200) # Mô phỏng trễ GPS 150ms

        # Supervisor Hysteresis
        self.gps_stable_timer_s = 0.0
        self.gps_bad_timer_s = 0.0
        self.is_pos_active = False

        # Thống kê kịch bản
        self.sim_time = 0.0
        self.current_scenario = 0
        self.scenario_timer = 0.0
        self.scenario_name = "Thử nghiệm tự do (Manual)"

        # Bộ đệm vẽ đồ thị (1500 điểm = 30 giây @ 50Hz)
        self.history_len = 1500
        self.buf_time = deque(maxlen=self.history_len)
        self.buf_pos_true_n = deque(maxlen=self.history_len)
        self.buf_pos_true_e = deque(maxlen=self.history_len)
        self.buf_pos_kf_n   = deque(maxlen=self.history_len)
        self.buf_pos_kf_e   = deque(maxlen=self.history_len)
        self.buf_target_n   = deque(maxlen=self.history_len)
        self.buf_target_e   = deque(maxlen=self.history_len)

        self.buf_vel_true_n = deque(maxlen=self.history_len)
        self.buf_vel_kf_n   = deque(maxlen=self.history_len)
        self.buf_vel_des_n  = deque(maxlen=self.history_len)

        self.buf_tilt_pitch = deque(maxlen=self.history_len)
        self.buf_tilt_roll  = deque(maxlen=self.history_len)
        self.buf_integral_n = deque(maxlen=self.history_len)
        self.buf_wind_n     = deque(maxlen=self.history_len)

        self.init_ui()

        # Timer vòng lặp 50Hz cập nhật giao diện & tính toán (bước lặp 2ms x 10 = 500Hz physics)
        self.timer = QTimer()
        self.timer.timeout.connect(self.physics_step)
        self.timer.start(20) # 50Hz GUI update

    def init_ui(self):
        pg.setConfigOption('background', '#15171e')
        pg.setConfigOption('foreground', '#d0d4dc')
        pg.setConfigOptions(antialias=True)

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setSpacing(10)

        # ==================== CỘT TRÁI: ĐIỀU KHIỂN & KỊCH BẢN ====================
        left_panel = QWidget()
        left_panel.setFixedWidth(380)
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(8)

        # 1. Thẻ trạng thái hiện tại
        status_box = QGroupBox("TRẠNG THÁI HỆ THỐNG")
        status_box.setStyleSheet("QGroupBox { font-weight: bold; color: #4ade80; border: 1px solid #334155; border-radius: 6px; margin-top: 6px; padding-top: 10px; }")
        status_layout = QGridLayout(status_box)

        self.lbl_state = QLabel("HOLD (Khóa vị trí)")
        self.lbl_state.setFont(QFont("Arial", 11, QFont.Bold))
        self.lbl_state.setStyleSheet("color: #55ff7f; background: #1e293b; padding: 4px; border-radius: 4px;")

        self.lbl_gps_status = QLabel("GPS: 14 Sats (3D-Fix) HDOP: 0.85")
        self.lbl_gps_status.setStyleSheet("color: #38bdf8;")

        self.lbl_err = QLabel("Sai số 2D: 0.00 m")
        self.lbl_speed = QLabel("Tốc độ: 0.00 m/s")

        status_layout.addWidget(QLabel("FSM State:"), 0, 0)
        status_layout.addWidget(self.lbl_state, 0, 1)
        status_layout.addWidget(QLabel("Chất lượng:"), 1, 0)
        status_layout.addWidget(self.lbl_gps_status, 1, 1)
        status_layout.addWidget(self.lbl_err, 2, 0)
        status_layout.addWidget(self.lbl_speed, 2, 1)
        left_layout.addWidget(status_box)

        # 2. Các kịch bản kiểm thử tự động (Test Scenarios)
        scen_box = QGroupBox("BÀI TEST KIỂM CHỨNG TỰ ĐỘNG")
        scen_box.setStyleSheet("QGroupBox { font-weight: bold; color: #f59e0b; border: 1px solid #334155; border-radius: 6px; margin-top: 6px; padding-top: 10px; }")
        scen_layout = QVBoxLayout(scen_box)

        btn_scen1 = QPushButton("1. Test Đứng yên / Giữ vị trí (Hover)")
        btn_scen1.clicked.connect(lambda: self.start_scenario(1))

        btn_scen2 = QPushButton("2. Test Nghiêng góc chống gió giật 1.8 m/s")
        btn_scen2.clicked.connect(lambda: self.start_scenario(2))

        btn_scen3 = QPushButton("3. Test Trục Dọc: Tiến 2m -> Phanh -> Lùi 0m")
        btn_scen3.clicked.connect(lambda: self.start_scenario(3))

        btn_scen4 = QPushButton("4. Test Trục Ngang: Phải 2m -> Phanh -> Trái 0m")
        btn_scen4.clicked.connect(lambda: self.start_scenario(4))

        btn_scen5 = QPushButton("5. Test Mất GPS 3s rồi hồi phục")
        btn_scen5.clicked.connect(lambda: self.start_scenario(5))

        btn_scen6 = QPushButton("6. Test Cầu chì khẩn cấp lệch > 10m")
        btn_scen6.clicked.connect(lambda: self.start_scenario(6))

        for btn in [btn_scen1, btn_scen2, btn_scen3, btn_scen4, btn_scen5, btn_scen6]:
            btn.setStyleSheet("QPushButton { background: #1e293b; color: #f1f5f9; padding: 6px; border: 1px solid #475569; border-radius: 4px; text-align: left; font-size: 11px; } QPushButton:hover { background: #334155; border-color: #38bdf8; }")
            scen_layout.addWidget(btn)

        left_layout.addWidget(scen_box)

        # 3. Điều khiển thủ công (Manual Stick & Environment)
        manual_box = QGroupBox("ĐIỀU KHIỂN THỦ CÔNG & MÔI TRƯỜNG")
        manual_box.setStyleSheet("QGroupBox { font-weight: bold; color: #a78bfa; border: 1px solid #334155; border-radius: 6px; margin-top: 6px; padding-top: 10px; }")
        man_layout = QGridLayout(manual_box)

        man_layout.addWidget(QLabel("Cần Pitch (Tiến/Lùi):"), 0, 0)
        self.slider_pitch = QSlider(Qt.Horizontal)
        self.slider_pitch.setRange(-100, 100)
        self.slider_pitch.setValue(0)
        man_layout.addWidget(self.slider_pitch, 0, 1)

        man_layout.addWidget(QLabel("Cần Roll (Trái/Phải):"), 1, 0)
        self.slider_roll = QSlider(Qt.Horizontal)
        self.slider_roll.setRange(-100, 100)
        self.slider_roll.setValue(0)
        man_layout.addWidget(self.slider_roll, 1, 1)

        man_layout.addWidget(QLabel("Tốc độ gió N (m/s):"), 2, 0)
        self.slider_wind = QSlider(Qt.Horizontal)
        self.slider_wind.setRange(-30, 30) # -3m/s đến +3m/s
        self.slider_wind.setValue(0)
        man_layout.addWidget(self.slider_wind, 2, 1)

        man_layout.addWidget(QLabel("Số vệ tinh GPS:"), 3, 0)
        self.slider_sats = QSlider(Qt.Horizontal)
        self.slider_sats.setRange(0, 20)
        self.slider_sats.setValue(14)
        man_layout.addWidget(self.slider_sats, 3, 1)

        self.btn_kill_gps = QPushButton("MẤT GPS TỨC THÌ (Drop)")
        self.btn_kill_gps.setCheckable(True)
        self.btn_kill_gps.setStyleSheet("QPushButton { background: #b91c1c; color: white; padding: 6px; font-weight: bold; border-radius: 4px; } QPushButton:checked { background: #dc2626; border: 2px solid white; }")
        man_layout.addWidget(self.btn_kill_gps, 4, 0, 1, 2)

        btn_reset = QPushButton("RESET TẤT CẢ VỀ 0")
        btn_reset.setStyleSheet("background: #374151; color: white; padding: 5px;")
        btn_reset.clicked.connect(self.reset_simulation)
        man_layout.addWidget(btn_reset, 5, 0, 1, 2)

        left_layout.addWidget(manual_box)
        left_layout.addStretch()
        main_layout.addWidget(left_panel)

        # ==================== CỘT PHẢI: BẢN ĐỒ 2D & CÁC ĐỒ THỊ ====================
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)

        splitter = QSplitter(Qt.Vertical)

        # 1. Bản đồ quỹ đạo 2D mặt phẳng ngang (Top-down trajectory)
        map_widget = QWidget()
        map_layout = QVBoxLayout(map_widget)
        map_layout.setContentsMargins(0, 0, 0, 0)

        self.plot_map = pg.PlotWidget(title="<b>BẢN ĐỒ QUỸ ĐẠO MẶT PHẲNG NGANG (NORTH - EAST)</b>")
        self.plot_map.showGrid(x=True, y=True, alpha=0.3)
        self.plot_map.setAspectLocked(True)
        self.plot_map.setLabel('left', 'Bắc - North (m)')
        self.plot_map.setLabel('bottom', 'Đông - East (m)')

        # Quỹ đạo thực tế & Điểm mục tiêu
        self.curve_drone_trail = self.plot_map.plot(pen=pg.mkPen('#38bdf8', width=2), name="Quỹ đạo thực tế")
        self.scatter_drone = pg.ScatterPlotItem(size=14, brush=pg.mkBrush('#38bdf8'), symbol='t1')
        self.scatter_target = pg.ScatterPlotItem(size=14, brush=pg.mkBrush('#f43f5e'), symbol='x')
        self.scatter_home = pg.ScatterPlotItem(size=14, brush=pg.mkBrush('#4ade80'), symbol='star')

        self.plot_map.addItem(self.scatter_drone)
        self.plot_map.addItem(self.scatter_target)
        self.plot_map.addItem(self.scatter_home)
        self.scatter_home.setData([0], [0])

        map_layout.addWidget(self.plot_map)
        splitter.addWidget(map_widget)

        # 2. Các tab đồ thị phân tích chi tiết
        tab_widget = QTabWidget()

        # Tab 1: Vị trí theo thời gian
        self.plot_pos = pg.PlotWidget(title="Vị trí Trục Bắc (Truth vs Kalman vs Target)")
        self.plot_pos.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pos.addLegend()
        self.curve_pos_truth = self.plot_pos.plot(pen=pg.mkPen('#38bdf8', width=2), name="Vị trí thực tế")
        self.curve_pos_kf    = self.plot_pos.plot(pen=pg.mkPen('#4ade80', width=2), name="Kalman ước lượng")
        self.curve_pos_tgt   = self.plot_pos.plot(pen=pg.mkPen('#f43f5e', width=2, style=Qt.DashLine), name="Mục tiêu Target")
        tab_widget.addTab(self.plot_pos, "Vị trí X/Y (m)")

        # Tab 2: Vận tốc theo thời gian
        self.plot_vel = pg.PlotWidget(title="Vận tốc Trục Bắc (Truth vs Kalman vs Lệnh mong muốn)")
        self.plot_vel.showGrid(x=True, y=True, alpha=0.3)
        self.plot_vel.addLegend()
        self.curve_vel_truth = self.plot_vel.plot(pen=pg.mkPen('#38bdf8', width=2), name="Vận tốc thực")
        self.curve_vel_kf    = self.plot_vel.plot(pen=pg.mkPen('#4ade80', width=2), name="Kalman vận tốc")
        self.curve_vel_des   = self.plot_vel.plot(pen=pg.mkPen('#f59e0b', width=2, style=Qt.DashLine), name="Lệnh mong muốn (Desired)")
        tab_widget.addTab(self.plot_vel, "Vận tốc (m/s)")

        # Tab 3: Tín hiệu điều khiển & Chống gió
        self.plot_ctrl = pg.PlotWidget(title="Góc nghiêng Pitch & Lực chống gió khâu I")
        self.plot_ctrl.showGrid(x=True, y=True, alpha=0.3)
        self.plot_ctrl.addLegend()
        self.curve_pitch = self.plot_ctrl.plot(pen=pg.mkPen('#ec4899', width=2), name="Góc Pitch (độ)")
        self.curve_integ = self.plot_ctrl.plot(pen=pg.mkPen('#f59e0b', width=2), name="Lực khâu I chống gió (m/s²)")
        self.curve_wind  = self.plot_ctrl.plot(pen=pg.mkPen('#64748b', width=1, style=Qt.DotLine), name="Gió tác động (m/s)")
        tab_widget.addTab(self.plot_ctrl, "Góc nghiêng & Chống gió")

        splitter.addWidget(tab_widget)
        splitter.setSizes([350, 450])

        right_layout.addWidget(splitter)
        main_layout.addWidget(right_panel)

    def start_scenario(self, scen_id):
        self.reset_simulation()
        self.current_scenario = scen_id
        self.scenario_timer = 0.0

        names = {
            1: "BÀI TEST 1: Đứng yên / Giữ vị trí lơ lửng (Zero-drift Hover)",
            2: "BÀI TEST 2: Nghiêng góc chống gió giật 1.8 m/s (Tilt & Wind Rejection)",
            3: "BÀI TEST 3: Trục Dọc (Tiến 2m -> Phanh dừng -> Lùi về 0m)",
            4: "BÀI TEST 4: Trục Ngang (Dạt Phải 2m -> Phanh dừng -> Dạt Trái về 0m)",
            5: "BÀI TEST 5: Mất GPS 3 giây rồi hồi phục (Dead-Reckoning IMU)",
            6: "BÀI TEST 6: Cầu chì khẩn cấp khi bị trôi dạt > 10m"
        }
        self.scenario_name = names.get(scen_id, "")
        self.setWindowTitle(f"PosHold v2 Test GUI — [ĐANG CHẠY: {self.scenario_name}]")

    def reset_simulation(self):
        self.current_scenario = 0
        self.scenario_timer = 0.0
        self.sim_time = 0.0

        self.drone = DronePlant()
        self.kf_n = Kalman2D1Axis()
        self.kf_e = Kalman2D1Axis()
        self.pos_ctrl = PosHoldControllerV2()

        self.slider_pitch.setValue(0)
        self.slider_roll.setValue(0)
        self.slider_wind.setValue(0)
        self.slider_sats.setValue(14)
        self.btn_kill_gps.setChecked(False)

        for b in [self.buf_time, self.buf_pos_true_n, self.buf_pos_true_e,
                  self.buf_pos_kf_n, self.buf_pos_kf_e, self.buf_target_n, self.buf_target_e,
                  self.buf_vel_true_n, self.buf_vel_kf_n, self.buf_vel_des_n,
                  self.buf_tilt_pitch, self.buf_tilt_roll, self.buf_integral_n, self.buf_wind_n]:
            b.clear()

        self.setWindowTitle("PosHold v2 — Hệ Thống Kiểm Thử & Mô Phỏng Thuật Toán Giữ Vị Trí Drone (DATN)")

    # =========================================================================
    # VÒNG LẶP CHÍNH MÔ PHỎNG (MỖI 20ms GỒM 10 BƯỚC 500Hz)
    # =========================================================================
    def physics_step(self):
        dt_physics = 0.002 # 500Hz
        stick_pitch = self.slider_pitch.value() / 100.0 * 25.0
        stick_roll  = self.slider_roll.value()  / 100.0 * 25.0

        # Quản lý 4 bài test tự động chuẩn
        if self.current_scenario > 0:
            self.scenario_timer += 0.02
            t = self.scenario_timer

            if self.current_scenario == 1:
                # BÀI TEST 1: Đứng yên / Giữ vị trí tĩnh lơ lửng tại (0,0), không gió, không can thiệp cần lái
                self.drone.wind_n = 0.0
                self.drone.wind_e = 0.0
                stick_pitch = 0.0
                stick_roll  = 0.0

            elif self.current_scenario == 2:
                # BÀI TEST 2: Nghiêng góc chống gió giật 1.8 m/s (t=2s đến t=7s)
                stick_pitch = 0.0
                stick_roll  = 0.0
                if 2.0 <= t <= 7.0:
                    self.drone.wind_n = 1.8 # Gió giật 1.8 m/s thổi lùi
                else:
                    self.drone.wind_n = 0.0

            elif self.current_scenario == 3:
                # BÀI TEST 3: Trục Dọc (Tiến 2m -> Phanh dừng -> Lùi về 0m)
                stick_roll = 0.0
                if 1.0 <= t < 3.5:
                    stick_pitch = 20.0  # Đẩy cần Pitch tiến tới
                elif 3.5 <= t < 6.5:
                    stick_pitch = 0.0   # Buông cần -> Phanh dừng & Khóa vị trí 2m
                elif 6.5 <= t < 9.0:
                    stick_pitch = -20.0 # Kéo cần Pitch lùi về
                else:
                    stick_pitch = 0.0   # Buông cần -> Phanh dừng về 0m

            elif self.current_scenario == 4:
                # BÀI TEST 4: Trục Ngang (Dạt Phải 2m -> Phanh dừng -> Dạt Trái về 0m)
                stick_pitch = 0.0
                if 1.0 <= t < 3.5:
                    stick_roll = 20.0   # Đẩy cần Roll dạt sang Phải
                elif 3.5 <= t < 6.5:
                    stick_roll = 0.0    # Buông cần -> Phanh dừng & Khóa vị trí 2m
                elif 6.5 <= t < 9.0:
                    stick_roll = -20.0  # Kéo cần Roll dạt ngược sang Trái
                else:
                    stick_roll = 0.0    # Buông cần -> Phanh dừng về 0m

            elif self.current_scenario == 5:
                # BÀI TEST 5: Mất GPS từ t=3s đến t=6s
                self.gps_kill = (3.0 <= t <= 6.0)

            elif self.current_scenario == 6:
                # BÀI TEST 6: Thổi trôi cưỡng bức > 10m kiểm tra cầu chì Relock
                if 2.0 <= t < 5.0:
                    self.drone.vel_n += 3.5 * 0.02

        else:
            self.drone.wind_n = self.slider_wind.value() / 10.0
            self.gps_kill = self.btn_kill_gps.isChecked()

        # Thực thi 10 bước physics 500Hz
        for _ in range(10):
            self.sim_time += dt_physics
            self.gps_timer_cnt += 1

            # 1. Đo lường cảm biến gia tốc
            raw_acc_n, raw_acc_e = self.drone.step(self.drone.target_roll_deg, self.drone.target_pitch_deg, dt_physics)

            # 2. Kalman Predict (500Hz)
            self.kf_n.predict(raw_acc_n, dt_physics)
            self.kf_e.predict(raw_acc_e, dt_physics)

            # 3. GPS Update (10Hz = 50 chu kỳ physics)
            self.gps_history.append((self.drone.pos_n, self.drone.pos_e, self.drone.vel_n, self.drone.vel_e))

            if self.gps_timer_cnt >= 50:
                self.gps_timer_cnt = 0
                if len(self.gps_history) >= 40 and not self.gps_kill: # Trễ GPS ~80-100ms
                    delayed_truth = self.gps_history[0]
                    gps_noise_p = 0.5
                    gps_noise_v = 0.08

                    gps_bias_n = 0.0
                    if self.current_scenario == 5 and 3.0 <= self.scenario_timer <= 5.0:
                        gps_bias_n = 5.0 # GPS nhảy cóc 5m

                    meas_gps_n = delayed_truth[0] + random.gauss(0, gps_noise_p) + gps_bias_n
                    meas_gps_e = delayed_truth[1] + random.gauss(0, gps_noise_p)
                    meas_vel_n = delayed_truth[2] + random.gauss(0, gps_noise_v)
                    meas_vel_e = delayed_truth[3] + random.gauss(0, gps_noise_v)

                    self.kf_n.update(meas_gps_n, meas_vel_n)
                    self.kf_e.update(meas_gps_e, meas_vel_e)

            # 4. Supervisor ModePosHold (20Hz = mỗi 25 chu kỳ physics)
            sats = 0 if self.gps_kill else self.slider_sats.value()
            gps_good = (sats >= 6 and not self.gps_kill)

            if gps_good:
                self.gps_stable_timer_s += dt_physics
                self.gps_bad_timer_s = 0.0
            else:
                self.gps_bad_timer_s += dt_physics
                self.gps_stable_timer_s = 0.0

            kf_converged = (self.kf_n.get_pos_sigma() < 1.5 and self.kf_e.get_pos_sigma() < 1.5)

            if not self.is_pos_active:
                if self.gps_stable_timer_s >= 1.0 and kf_converged:
                    self.is_pos_active = True
                    self.pos_ctrl.lock_at_stopping_point(self.kf_n.p, self.kf_e.p, self.kf_n.v, self.kf_e.v)
            else:
                if self.gps_bad_timer_s >= 0.5:
                    self.is_pos_active = False

            # Xử lý bước nhảy Kalman Jump (Multipath)
            has_j_n, dn = self.kf_n.consume_jump()
            has_j_e, de = self.kf_e.consume_jump()
            if has_j_n or has_j_e:
                self.pos_ctrl.shift_target(dn if has_j_n else 0, de if has_j_e else 0)

            # 5. Quy đổi cần lái sang vận tốc NED
            stick_vel_n = (stick_pitch / 25.0) * MAX_VEL_XY_STICK
            stick_vel_e = (stick_roll  / 25.0) * MAX_VEL_XY_STICK

            # 6. PosHold Update
            tgt_roll, tgt_pitch = self.pos_ctrl.update(
                self.kf_n.p, self.kf_e.p,
                self.kf_n.v, self.kf_e.v,
                stick_vel_n, stick_vel_e,
                self.drone.yaw_deg, dt_physics,
                self.is_pos_active
            )

            # Nạp góc cho drone
            self.drone.target_roll_deg = tgt_roll
            self.drone.target_pitch_deg = tgt_pitch

        # Cập nhật buffer hiển thị
        self.buf_time.append(self.sim_time)
        self.buf_pos_true_n.append(self.drone.pos_n)
        self.buf_pos_true_e.append(self.drone.pos_e)
        self.buf_pos_kf_n.append(self.kf_n.p)
        self.buf_pos_kf_e.append(self.kf_e.p)
        self.buf_target_n.append(self.pos_ctrl.target_n)
        self.buf_target_e.append(self.pos_ctrl.target_e)

        self.buf_vel_true_n.append(self.drone.vel_n)
        self.buf_vel_kf_n.append(self.kf_n.v)
        self.buf_vel_des_n.append(self.pos_ctrl.desired_vel_n)

        self.buf_tilt_pitch.append(self.drone.pitch_deg)
        self.buf_tilt_roll.append(self.drone.roll_deg)
        self.buf_integral_n.append(self.pos_ctrl.i_acc_n)
        self.buf_wind_n.append(self.drone.wind_n)

        # Cập nhật đồ thị (50Hz)
        self.update_plots()

    def update_plots(self):
        # 1. Map 2D
        if len(self.buf_pos_true_n) > 0:
            self.curve_drone_trail.setData(list(self.buf_pos_true_e), list(self.buf_pos_true_n))
            self.scatter_drone.setData([self.drone.pos_e], [self.drone.pos_n])
            self.scatter_target.setData([self.pos_ctrl.target_e], [self.pos_ctrl.target_n])

        # 2. Đồ thị vị trí
        t = list(self.buf_time)
        self.curve_pos_truth.setData(t, list(self.buf_pos_true_n))
        self.curve_pos_kf.setData(t, list(self.buf_pos_kf_n))
        self.curve_pos_tgt.setData(t, list(self.buf_target_n))

        # 3. Đồ thị vận tốc
        self.curve_vel_truth.setData(t, list(self.buf_vel_true_n))
        self.curve_vel_kf.setData(t, list(self.buf_vel_kf_n))
        self.curve_vel_des.setData(t, list(self.buf_vel_des_n))

        # 4. Đồ thị điều khiển & chống gió
        self.curve_pitch.setData(t, list(self.buf_tilt_pitch))
        self.curve_integ.setData(t, list(self.buf_integral_n))
        self.curve_wind.setData(t, list(self.buf_wind_n))

        # 5. Cập nhật thẻ trạng thái
        st = self.pos_ctrl.state
        self.lbl_state.setText(STATE_NAMES[st])
        self.lbl_state.setStyleSheet(f"color: {STATE_COLORS[st]}; background: #1e293b; padding: 4px; border-radius: 4px; font-weight: bold;")

        sats = 0 if self.gps_kill else self.slider_sats.value()
        if sats >= 6 and not self.gps_kill:
            self.lbl_gps_status.setText(f"GPS: {sats} Sats (3D-Fix) HDOP: 0.85")
            self.lbl_gps_status.setStyleSheet("color: #38bdf8;")
        else:
            self.lbl_gps_status.setText(f"MẤT GPS! ({sats} Sats) -> Phi công lái tay")
            self.lbl_gps_status.setStyleSheet("color: #ef4444; font-weight: bold;")

        err = self.pos_ctrl.pos_error_2d
        spd = math.hypot(self.drone.vel_n, self.drone.vel_e)
        self.lbl_err.setText(f"Sai số 2D: {err:.2f} m")
        self.lbl_speed.setText(f"Tốc độ: {spd:.2f} m/s")

# =============================================================================
# CHƯƠNG TRÌNH CHÍNH
# =============================================================================
if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    gui = PosHoldSimulatorGUI()
    gui.show()
    sys.exit(app.exec_())
