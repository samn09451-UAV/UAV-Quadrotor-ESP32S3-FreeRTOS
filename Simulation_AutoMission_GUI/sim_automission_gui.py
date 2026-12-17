"""
=============================================================================
   HỆ THỐNG MÔ PHỎNG & KIỂM ĐỊNH TOÀN DIỆN V&V SUITE v2.1 (ESP32-S3 AVIONICS)
                     ĐỒ ÁN TỐT NGHIỆP KỸ SƯ MECHATRONICS
=============================================================================
Kiến trúc Thẩm định 5 File Thuật toán:
  - File 1: MissionTypes.h       -> Bảng quản lý Waypoints tương tác 2 chiều (Editable Live Table)
  - File 2: MissionMath.h        -> Soi trực tiếp 5 hàm toán: wrap180, bearing, deadzone, anti-spin, sqrt-braking
  - File 3: MissionGuard.h       -> Bảng 5 cổng an toàn & tiến trình tiếp đất 800ms
  - File 4: ModeAutoMission.h    -> Quản lý giao diện, getters/setters, cờ chốt hạ cánh
  - File 5: ModeAutoMission.cpp  -> Máy trạng thái FSM 8 State khép kín 500Hz
  - Bảng Tinh Chỉnh Sống (Live Tuning Panel): Tương tác thời gian thực 10 thông số động học & an toàn
=============================================================================
"""

import sys
import os
import math
import subprocess
import numpy as np
from collections import deque

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QSlider, QComboBox, QGroupBox,
    QTabWidget, QCheckBox, QFrame, QSplitter, QTextEdit, QProgressBar,
    QDoubleSpinBox, QSpinBox, QTableWidget, QTableWidgetItem, QHeaderView
)
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont, QColor, QPen, QBrush

import pyqtgraph as pg

# =============================================================================
# HẰNG SỐ & ĐỊNH NGHĨA HỆ THỐNG
# =============================================================================
DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi
GRAVITY = 9.80665

# 8 Trạng thái FSM
STATE_STANDBY       = 0
STATE_TAKEOFF       = 1
STATE_ALIGN_HEADING = 2
STATE_FLY_TO_WP     = 3
STATE_HOLD_AT_WP    = 4
STATE_RETURN_HOME   = 5
STATE_LANDING       = 6
STATE_LANDED        = 7

STATE_NAMES = [
    "0: STANDBY (Chờ dưới đất)",
    "1: TAKEOFF (Cất cánh leo cao)",
    "2: ALIGN_HEADING (Xoay mũi hướng WP)",
    "3: FLY_TO_WP (Bay hành trình)",
    "4: HOLD_AT_WP (Giữ điểm đếm ngược)",
    "5: RETURN_HOME (Về điểm xuất phát)",
    "6: LANDING (Hạ cánh êm ái)",
    "7: LANDED [LOCKED] (Tiếp đất khóa ga)"
]

# =============================================================================
# 1. BẢNG THAM SỐ TOÀN DIỆN CÓ THỂ TUNING TRỰC TIẾP (LIVE PARAMETERS)
# =============================================================================
class MissionParameters:
    def __init__(self):
        # Nhóm 1: Vận tốc & Động lực học (Kinematic Limits)
        self.max_vel_xy = 2.0               # m/s (Trần vận tốc ngang hành trình)
        self.max_accel_xy = 1.8             # m/s^2 (Gia tốc ngang tối đa)
        self.target_vz_takeoff = 0.50       # m/s (Vận tốc leo cất cánh)
        self.target_vz_landing = -0.30      # m/s (Vận tốc hạ cánh)
        self.max_yaw_rate = 45.0            # deg/s (Tốc độ quay đầu tối đa)
        self.kp_yaw = 1.2                   # Hệ số tỷ lệ P điều khiển Yaw
        self.deadzone_deg = 2.0             # deg (Vùng chết chống rung lắc mũi)
        self.max_lean_angle = 20.0          # deg (Giới hạn góc nghiêng tối đa)
        self.motor_idle_speed = 1060        # us (Ga sàn an toàn)
        self.rtl_alt = 2.0                  # m (Độ cao bay về điểm gốc)

        # Nhóm 2: Cổng An toàn & Điều kiện Chuyển trạng thái (MissionGuard)
        self.pos_sigma_max = 0.80           # m (Độ lệch chuẩn Kalman tối đa để cất cánh)
        self.takeoff_alt_err_max = 0.30     # m (Sai số độ cao hoàn thành cất cánh)
        self.takeoff_vz_max = 0.25          # m/s (Vận tốc dọc tối đa khi hoàn thành cất cánh)
        self.heading_err_max = 5.0          # deg (Sai số góc mũi tối đa để bắt đầu bay)
        self.approach_dist_anti_spin = 1.5  # m (Khoảng cách bắt đầu khóa cứng YawRate = 0)
        self.arrival_ground_speed_max = 0.40# m/s (Vận tốc mặt đất tối đa để công nhận đến điểm)
        self.acceptance_radius_default = 1.0# m (Bán kính vòng tròn công nhận đến điểm)
        self.touchdown_alt_max = 0.25       # m (Độ cao phát hiện chạm đất)
        self.touchdown_vz_max = 0.12        # m/s (Vận tốc dọc khi chạm đất)
        self.touchdown_time_required = 0.80 # s (Thời gian liên tục xác thực tiếp đất)

params = MissionParameters()

# =============================================================================
# 2. TOÁN HỌC ĐIỀU HƯỚNG THUẦN TÚY (MissionMath.h Engine)
# =============================================================================
class MissionMathEngine:
    @staticmethod
    def wrap180(ang_deg):
        while ang_deg > 180.0:
            ang_deg -= 360.0
        while ang_deg < -180.0:
            ang_deg += 360.0
        return ang_deg

    @staticmethod
    def getDistance2D(cur_n, cur_e, tgt_n, tgt_e):
        return math.hypot(tgt_n - cur_n, tgt_e - cur_e)

    @staticmethod
    def getGroundSpeed(vn, ve):
        return math.hypot(vn, ve)

    @staticmethod
    def getBearingDeg(cur_n, cur_e, tgt_n, tgt_e):
        dn = tgt_n - cur_n
        de = tgt_e - cur_e
        return math.atan2(de, dn) * RAD2DEG

    @staticmethod
    def calculateTargetYawRate(tgt_heading, cur_yaw, kp, deadzone, max_rate):
        err = MissionMathEngine.wrap180(tgt_heading - cur_yaw)
        status_str = ""
        if abs(err) <= deadzone:
            rate = 0.0
            status_str = f"VÙNG CHẾT ({abs(err):.1f}° <= {deadzone:.1f}°) -> Rate = 0.0°/s"
        else:
            raw_rate = err * kp
            rate = max(-max_rate, min(max_rate, raw_rate))
            if abs(raw_rate) >= max_rate:
                status_str = f"BÃO HÒA GÓC LỚN -> Kẹp trần ±{max_rate:.1f}°/s"
            else:
                status_str = f"ĐIỀU KHIỂN P (Kp={kp:.1f}) -> Rate = {rate:+.1f}°/s"
        return rate, err, status_str

    @staticmethod
    def sqrtVelocityController(err_m, kp=0.8, max_accel=1.8):
        if kp <= 0.0 or max_accel <= 0.0:
            return 0.0
        linear_threshold = max_accel / (kp * kp)
        if err_m > linear_threshold:
            return math.sqrt(2.0 * max_accel * (err_m - 0.5 * linear_threshold))
        elif err_m < -linear_threshold:
            return -math.sqrt(2.0 * max_accel * (-err_m - 0.5 * linear_threshold))
        else:
            return kp * err_m

# =============================================================================
# 3. MÔ HÌNH ĐỘNG HỌC DRONE CHUẨN NED (6-DOF QUADROTOR PLANT DYNAMICS)
# =============================================================================
class QuadrotorPlantNED:
    def __init__(self):
        self.reset()

    def reset(self):
        self.pos_n = 0.0
        self.pos_e = 0.0
        self.alt_z = 0.0

        self.vel_n = 0.0
        self.vel_e = 0.0
        self.vel_z = 0.0

        self.roll_deg  = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg   = 0.0

        self.target_roll_deg  = 0.0
        self.target_pitch_deg = 0.0
        self.target_yaw_rate  = 0.0
        self.target_vz_mps    = 0.0

        self.wind_n = 0.0
        self.wind_e = 0.0
        self.drag_coeff = 0.18

    def step(self, tgt_roll, tgt_pitch, tgt_yaw_rate, tgt_vz, dt):
        self.target_roll_deg  = tgt_roll
        self.target_pitch_deg = tgt_pitch
        self.target_yaw_rate  = tgt_yaw_rate
        self.target_vz_mps    = tgt_vz

        # Đáp ứng góc nghiêng (Actuator lag tau = 0.05s)
        tau_att = 0.05
        self.roll_deg  += (self.target_roll_deg  - self.roll_deg)  * (dt / tau_att)
        self.pitch_deg += (self.target_pitch_deg - self.pitch_deg) * (dt / tau_att)
        self.yaw_deg   += self.target_yaw_rate * dt
        self.yaw_deg    = MissionMathEngine.wrap180(self.yaw_deg)

        # ĐỘNG HỌC CHUẨN HỆ TỌA ĐỘ BẮC - ĐÔNG (NED):
        # Khi Yaw = 0 (Hướng Bắc):
        #   Pitch dương (chúi mũi) -> Tạo gia tốc tiến về phía trước (Bắc: North)
        #   Roll dương (nghiêng phải) -> Tạo gia tốc dạt sang phải (Đông: East)
        pitch_rad = self.pitch_deg * DEG2RAD
        roll_rad  = self.roll_deg  * DEG2RAD
        yaw_rad   = self.yaw_deg   * DEG2RAD

        # Gia tốc hệ Thân (Body)
        acc_forward =  math.sin(pitch_rad) * GRAVITY
        acc_right   =  math.sin(roll_rad)  * GRAVITY

        # Xoay vector gia tốc thân sang hệ Trái Đất (NED)
        acc_n =  math.cos(yaw_rad) * acc_forward - math.sin(yaw_rad) * acc_right
        acc_e =  math.sin(yaw_rad) * acc_forward + math.cos(yaw_rad) * acc_right

        # Lực cản không khí & gió
        rel_vel_n = self.vel_n - self.wind_n
        rel_vel_e = self.vel_e - self.wind_e
        acc_n -= self.drag_coeff * rel_vel_n
        acc_e -= self.drag_coeff * rel_vel_e

        self.vel_n += acc_n * dt
        self.vel_e += acc_e * dt
        self.pos_n += self.vel_n * dt
        self.pos_e += self.vel_e * dt

        # Trục thẳng đứng Z (AltHold Loop)
        tau_z = 0.08
        acc_z = (self.target_vz_mps - self.vel_z) / tau_z
        self.vel_z += acc_z * dt
        self.alt_z += self.vel_z * dt

        if self.alt_z < 0.0:
            self.alt_z = 0.0
            self.vel_z = 0.0

# =============================================================================
# 4. MÁY TRẠNG THÁI FSM 8-STATE & QUẢN LÝ CỔNG AN TOÀN (ModeAutoMission.cpp)
# =============================================================================
class AutoMissionOrchestrator:
    def __init__(self, plant):
        self.plant = plant
        self.state = STATE_STANDBY
        self.waypoints = []
        self.current_wp_idx = 0
        self.is_landed_locked = False

        self.hold_timer = 0.0
        self.touchdown_timer = 0.0

        # Cần lái phi công Override
        self.pilot_roll  = 0.0
        self.pilot_pitch = 0.0
        self.pilot_yaw   = 0.0

        # Dữ liệu phục vụ Inspector
        self.current_bearing = 0.0
        self.heading_error = 0.0
        self.yaw_calc_status = ""
        self.is_anti_spin_active = False

        # Trạng thái 5 Cổng An Toàn (True = ĐẠT / MỞ, False = CHƯA ĐẠT / KHÓA)
        self.gate1_takeoff_ready = False
        self.gate2_takeoff_complete = False
        self.gate3_heading_aligned = False
        self.gate4_waypoint_reached = False
        self.gate5_touchdown_complete = False

        # Output lệnh
        self.cmd_target_roll  = 0.0
        self.cmd_target_pitch = 0.0
        self.cmd_target_yaw_rate = 0.0
        self.cmd_target_vz    = 0.0

    def load_preset(self, preset_name):
        self.waypoints = []
        if preset_name == "Square (Vuong 10x10m)":
            self.waypoints = [
                {"action": 1, "n": 10.0, "e": 0.0,  "alt": 2.0, "stay": 3.0, "rad": params.acceptance_radius_default},
                {"action": 1, "n": 10.0, "e": 10.0, "alt": 2.5, "stay": 3.0, "rad": params.acceptance_radius_default},
                {"action": 1, "n": 0.0,  "e": 10.0, "alt": 2.0, "stay": 3.0, "rad": params.acceptance_radius_default},
            ]
        elif preset_name == "Triangle (Tam giac 12m)":
            self.waypoints = [
                {"action": 1, "n": 12.0, "e": 0.0,  "alt": 2.0, "stay": 4.0, "rad": params.acceptance_radius_default},
                {"action": 1, "n": 6.0,  "e": 10.4, "alt": 2.5, "stay": 4.0, "rad": params.acceptance_radius_default},
            ]
        elif preset_name == "Long Flight (Duong dai 30m)":
            self.waypoints = [
                {"action": 1, "n": 30.0, "e": 0.0,  "alt": 5.0, "stay": 3.0, "rad": params.acceptance_radius_default},
                {"action": 1, "n": 30.0, "e": 30.0, "alt": 10.0, "stay": 3.0, "rad": params.acceptance_radius_default},
                {"action": 1, "n": 0.0,  "e": 30.0, "alt": 5.0, "stay": 3.0, "rad": params.acceptance_radius_default},
            ]
        else: # Straight Line 15m
            self.waypoints = [
                {"action": 1, "n": 15.0, "e": 0.0,  "alt": 2.0, "stay": 4.0, "rad": params.acceptance_radius_default},
            ]
        self.current_wp_idx = 0

    def step(self, dt):
        # 1. Đánh giá Cổng 1 (Pre-takeoff Gate)
        self.gate1_takeoff_ready = (len(self.waypoints) > 0 and params.pos_sigma_max <= 0.80)

        # --- STATE 0: STANDBY ---
        if self.state == STATE_STANDBY:
            self.cmd_target_vz = 0.0
            self.cmd_target_roll = 0.0
            self.cmd_target_pitch = 0.0
            self.cmd_target_yaw_rate = 0.0

        # --- STATE 1: TAKEOFF ---
        elif self.state == STATE_TAKEOFF:
            target_alt = self.waypoints[0]["alt"] if self.waypoints else 1.5
            alt_err = target_alt - self.plant.alt_z

            # Vận tốc leo cất cánh theo tham số params.target_vz_takeoff, hãm êm ái khi gần tới đỉnh
            self.cmd_target_vz = max(0.0, min(params.target_vz_takeoff, alt_err * 1.0))
            self.cmd_target_yaw_rate = 0.0
            self.cmd_target_roll = 0.0
            self.cmd_target_pitch = 0.0

            # Cổng 2 (Takeoff Complete Gate)
            err_alt_ok = (abs(alt_err) <= params.takeoff_alt_err_max)
            vz_ok = (abs(self.plant.vel_z) <= params.takeoff_vz_max)
            self.gate2_takeoff_complete = (err_alt_ok and vz_ok)

            if self.gate2_takeoff_complete:
                self.state = STATE_ALIGN_HEADING

        # --- STATE 2: ALIGN_HEADING ---
        elif self.state == STATE_ALIGN_HEADING:
            if self.current_wp_idx >= len(self.waypoints):
                self.state = STATE_RETURN_HOME
                return

            wp = self.waypoints[self.current_wp_idx]
            target_alt = wp["alt"]
            alt_err = target_alt - self.plant.alt_z
            self.cmd_target_vz = max(-params.target_vz_takeoff, min(params.target_vz_takeoff, alt_err * 1.0))
            self.cmd_target_roll = 0.0
            self.cmd_target_pitch = 0.0

            # Tính góc phương vị mục tiêu
            self.current_bearing = MissionMathEngine.getBearingDeg(
                self.plant.pos_n, self.plant.pos_e, wp["n"], wp["e"]
            )
            rate, err_hd, status_str = MissionMathEngine.calculateTargetYawRate(
                self.current_bearing, self.plant.yaw_deg,
                params.kp_yaw, params.deadzone_deg, params.max_yaw_rate
            )
            self.cmd_target_yaw_rate = rate
            self.heading_error = err_hd
            self.yaw_calc_status = status_str

            # Cổng 3 (Heading Alignment Gate)
            self.gate3_heading_aligned = (abs(err_hd) <= params.heading_err_max)
            if self.gate3_heading_aligned:
                self.state = STATE_FLY_TO_WP

        # --- STATE 3: FLY_TO_WP ---
        elif self.state == STATE_FLY_TO_WP:
            if self.current_wp_idx >= len(self.waypoints):
                self.state = STATE_RETURN_HOME
                return

            wp = self.waypoints[self.current_wp_idx]
            target_n = wp["n"]
            target_e = wp["e"]
            target_alt = wp["alt"]

            # Vòng Z
            alt_err = target_alt - self.plant.alt_z
            self.cmd_target_vz = max(-params.target_vz_takeoff, min(params.target_vz_takeoff, alt_err * 1.0))

            # Vòng ngang XY: Thuật toán Sqrt Controller thích ứng gia tốc
            err_n = target_n - self.plant.pos_n
            err_e = target_e - self.plant.pos_e
            dist_2d = math.hypot(err_n, err_e)

            desired_speed = MissionMathEngine.sqrtVelocityController(
                dist_2d, kp=0.8, max_accel=params.max_accel_xy
            )
            desired_speed = min(desired_speed, params.max_vel_xy)

            if dist_2d > 0.05:
                v_des_n = (err_n / dist_2d) * desired_speed
                v_des_e = (err_e / dist_2d) * desired_speed
            else:
                v_des_n = 0.0
                v_des_e = 0.0

            # Vòng vận tốc (Velocity PID -> Gia tốc -> Góc nghiêng NED)
            kp_vel = 2.0
            acc_n_cmd = kp_vel * (v_des_n - self.plant.vel_n)
            acc_e_cmd = kp_vel * (v_des_e - self.plant.vel_e)

            # Chiếu sang khung thân Drone (Body Frame)
            yaw_rad = self.plant.yaw_deg * DEG2RAD
            cos_y = math.cos(yaw_rad)
            sin_y = math.sin(yaw_rad)

            acc_fwd_cmd   =  cos_y * acc_n_cmd + sin_y * acc_e_cmd
            acc_right_cmd = -sin_y * acc_n_cmd + cos_y * acc_e_cmd

            # Chuyển gia tốc sang góc nghiêng Pitch/Roll (NED chuẩn)
            tilt_pitch = (acc_fwd_cmd / GRAVITY) * RAD2DEG
            tilt_roll  = (acc_right_cmd / GRAVITY) * RAD2DEG

            tilt_pitch = max(-params.max_lean_angle, min(params.max_lean_angle, tilt_pitch))
            tilt_roll  = max(-params.max_lean_angle, min(params.max_lean_angle, tilt_roll))

            # Trộn góc Joop Brokking + Pilot Override
            self.cmd_target_pitch = tilt_pitch + self.pilot_pitch
            self.cmd_target_roll  = tilt_roll  + self.pilot_roll

            # Cơ chế chống vặn đầu 180° khi cách mốc <= approach_dist_anti_spin
            if dist_2d <= params.approach_dist_anti_spin:
                self.cmd_target_yaw_rate = 0.0
                self.is_anti_spin_active = True
                self.yaw_calc_status = f"CHỐNG VẶN ĐẦU (Cự ly {dist_2d:.2f}m <= {params.approach_dist_anti_spin:.1f}m) -> Khóa YawRate = 0.0"
            else:
                self.is_anti_spin_active = False
                self.current_bearing = math.atan2(err_e, err_n) * RAD2DEG
                rate, err_hd, status_str = MissionMathEngine.calculateTargetYawRate(
                    self.current_bearing, self.plant.yaw_deg,
                    params.kp_yaw, params.deadzone_deg, params.max_yaw_rate
                )
                self.cmd_target_yaw_rate = rate
                self.heading_error = err_hd
                self.yaw_calc_status = status_str

            if abs(self.pilot_yaw) > 5.0:
                self.cmd_target_yaw_rate = self.pilot_yaw

            # Cổng 4: Tiêu chuẩn kép chạm điểm (Double Arrival Gate)
            cur_speed = math.hypot(self.plant.vel_n, self.plant.vel_e)
            rad_target = wp.get("rad", params.acceptance_radius_default)
            dist_ok = (dist_2d <= rad_target)
            spd_ok  = (cur_speed <= params.arrival_ground_speed_max)
            self.gate4_waypoint_reached = (dist_ok and spd_ok)

            if self.gate4_waypoint_reached:
                self.state = STATE_HOLD_AT_WP
                self.hold_timer = wp["stay"]

        # --- STATE 4: HOLD_AT_WP ---
        elif self.state == STATE_HOLD_AT_WP:
            if self.current_wp_idx >= len(self.waypoints):
                self.state = STATE_RETURN_HOME
                return

            wp = self.waypoints[self.current_wp_idx]
            alt_err = wp["alt"] - self.plant.alt_z
            self.cmd_target_vz = max(-params.target_vz_takeoff, min(params.target_vz_takeoff, alt_err * 1.0))

            err_n = wp["n"] - self.plant.pos_n
            err_e = wp["e"] - self.plant.pos_e
            acc_n = 1.8 * (0.0 - self.plant.vel_n) + 1.2 * err_n
            acc_e = 1.8 * (0.0 - self.plant.vel_e) + 1.2 * err_e

            yaw_rad = self.plant.yaw_deg * DEG2RAD
            cos_y = math.cos(yaw_rad)
            sin_y = math.sin(yaw_rad)
            acc_fwd   =  cos_y * acc_n + sin_y * acc_e
            acc_right = -sin_y * acc_n + cos_y * acc_e

            self.cmd_target_pitch = max(-params.max_lean_angle, min(params.max_lean_angle, (acc_fwd / GRAVITY) * RAD2DEG))
            self.cmd_target_roll  = max(-params.max_lean_angle, min(params.max_lean_angle, (acc_right / GRAVITY) * RAD2DEG))
            self.cmd_target_yaw_rate = 0.0

            self.hold_timer -= dt
            if self.hold_timer <= 0.0:
                self.current_wp_idx += 1
                if self.current_wp_idx < len(self.waypoints):
                    self.state = STATE_ALIGN_HEADING
                else:
                    self.state = STATE_RETURN_HOME

        # --- STATE 5: RETURN_HOME ---
        elif self.state == STATE_RETURN_HOME:
            target_alt = params.rtl_alt
            alt_err = target_alt - self.plant.alt_z
            self.cmd_target_vz = max(-params.target_vz_takeoff, min(params.target_vz_takeoff, alt_err * 1.0))

            err_n = 0.0 - self.plant.pos_n
            err_e = 0.0 - self.plant.pos_e
            dist_home = math.hypot(err_n, err_e)

            desired_speed = MissionMathEngine.sqrtVelocityController(
                dist_home, kp=0.8, max_accel=params.max_accel_xy
            )
            desired_speed = min(desired_speed, params.max_vel_xy)

            if dist_home > 0.05:
                v_des_n = (err_n / dist_home) * desired_speed
                v_des_e = (err_e / dist_home) * desired_speed
            else:
                v_des_n = 0.0
                v_des_e = 0.0

            acc_n = 1.8 * (v_des_n - self.plant.vel_n)
            acc_e = 1.8 * (v_des_e - self.plant.vel_e)

            yaw_rad = self.plant.yaw_deg * DEG2RAD
            cos_y = math.cos(yaw_rad)
            sin_y = math.sin(yaw_rad)
            acc_fwd   =  cos_y * acc_n + sin_y * acc_e
            acc_right = -sin_y * acc_n + cos_y * acc_e

            self.cmd_target_pitch = max(-params.max_lean_angle, min(params.max_lean_angle, (acc_fwd / GRAVITY) * RAD2DEG))
            self.cmd_target_roll  = max(-params.max_lean_angle, min(params.max_lean_angle, (acc_right / GRAVITY) * RAD2DEG))

            if dist_home <= params.approach_dist_anti_spin:
                self.cmd_target_yaw_rate = 0.0
                self.is_anti_spin_active = True
            else:
                self.is_anti_spin_active = False
                self.current_bearing = math.atan2(err_e, err_n) * RAD2DEG
                rate, err_hd, _ = MissionMathEngine.calculateTargetYawRate(
                    self.current_bearing, self.plant.yaw_deg,
                    params.kp_yaw, params.deadzone_deg, params.max_yaw_rate
                )
                self.cmd_target_yaw_rate = rate

            cur_speed = math.hypot(self.plant.vel_n, self.plant.vel_e)
            if dist_home <= params.acceptance_radius_default and cur_speed <= params.arrival_ground_speed_max:
                self.state = STATE_LANDING
                self.touchdown_timer = 0.0

        # --- STATE 6: LANDING ---
        elif self.state == STATE_LANDING:
            self.cmd_target_vz = -abs(params.target_vz_landing)
            self.cmd_target_yaw_rate = 0.0

            # KHÓA CHẶT MỎ NEO VỊ TRÍ TẠI HOME (0, 0) ĐỂ CHỐNG GIÓ GIẬT & GROUND EFFECT
            # Vòng PosHold điều khiển mặt phẳng ngang XY:
            target_land_n = 0.0
            target_land_e = 0.0
            err_n = target_land_n - self.plant.pos_n
            err_e = target_land_e - self.plant.pos_e
            dist_land = math.hypot(err_n, err_e)

            # Thuật toán Sqrt Velocity Controller kéo về tâm bãi đáp Home
            desired_speed = MissionMathEngine.sqrtVelocityController(
                dist_land, kp=0.8, max_accel=params.max_accel_xy
            )
            desired_speed = min(desired_speed, 1.5) # Giới hạn tốc độ tiếp cận khi hạ cánh <= 1.5 m/s

            if dist_land > 0.05:
                v_des_n = (err_n / dist_land) * desired_speed
                v_des_e = (err_e / dist_land) * desired_speed
            else:
                v_des_n = 0.0
                v_des_e = 0.0

            kp_vel = 2.0
            acc_n = kp_vel * (v_des_n - self.plant.vel_n)
            acc_e = kp_vel * (v_des_e - self.plant.vel_e)

            yaw_rad = self.plant.yaw_deg * DEG2RAD
            cos_y = math.cos(yaw_rad)
            sin_y = math.sin(yaw_rad)
            acc_fwd   =  cos_y * acc_n + sin_y * acc_e
            acc_right = -sin_y * acc_n + cos_y * acc_e

            # Nghiêng thân máy bay chống gió và giữ chặt tâm Home
            tilt_pitch = max(-params.max_lean_angle, min(params.max_lean_angle, (acc_fwd / GRAVITY) * RAD2DEG))
            tilt_roll  = max(-params.max_lean_angle, min(params.max_lean_angle, (acc_right / GRAVITY) * RAD2DEG))

            self.cmd_target_pitch = tilt_pitch + self.pilot_pitch
            self.cmd_target_roll  = tilt_roll  + self.pilot_roll

            # Cổng 5: Double Touchdown Detector
            if self.plant.alt_z <= params.touchdown_alt_max and abs(self.plant.vel_z) <= params.touchdown_vz_max:
                self.touchdown_timer += dt
                if self.touchdown_timer >= params.touchdown_time_required:
                    self.gate5_touchdown_complete = True
                    self.state = STATE_LANDED
                    self.is_landed_locked = True
            else:
                self.touchdown_timer = 0.0
                self.gate5_touchdown_complete = False

        # --- STATE 7: LANDED ---
        elif self.state == STATE_LANDED:
            self.cmd_target_vz = 0.0
            self.cmd_target_roll = 0.0
            self.cmd_target_pitch = 0.0
            self.cmd_target_yaw_rate = 0.0
            self.plant.vel_n = 0.0
            self.plant.vel_e = 0.0
            self.plant.vel_z = 0.0

# =============================================================================
# 5. GIAO DIỆN KIỂM ĐỊNH NÂNG CẤP V&V SUITE v2.1 (PYQT5 DASHBOARD)
# =============================================================================
class AutoMissionVnVSuite(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("AutoMission 8-State Autonomous Flight V&V Testing Suite v2.1 - ESP32-S3")
        self.resize(1560, 940)

        # Mô hình & Điều khiển
        self.plant = QuadrotorPlantNED()
        self.fsm = AutoMissionOrchestrator(self.plant)
        self.fsm.load_preset("Square (Vuong 10x10m)")

        # Cờ chống lặp vô hạn khi cập nhật bảng Waypoint
        self._is_updating_table = False

        # Lịch sử vẽ đồ thị
        self.trail_n = deque(maxlen=1000)
        self.trail_e = deque(maxlen=1000)
        self.time_hist  = deque(maxlen=500)
        self.alt_hist   = deque(maxlen=500)
        self.tgt_alt_hist = deque(maxlen=500)
        self.speed_hist = deque(maxlen=500)
        self.yaw_hist   = deque(maxlen=500)
        self.bearing_hist = deque(maxlen=500)

        self.sim_time = 0.0
        self.is_running = False

        self.last_highlighted_row = -1
        self.init_ui()

        # Timer vòng lặp 50Hz (dt = 0.02s)
        self.timer = QTimer()
        self.timer.timeout.connect(self.sim_loop)
        self.timer.start(20)

    def init_ui(self):
        # Thiết lập giao diện Sáng - Tương phản cao - Dễ đọc (Clean Light Theme)
        self.setStyleSheet("""
            QMainWindow {
                background-color: #f4f6f9;
            }
            QWidget {
                font-family: 'Segoe UI', Arial, sans-serif;
                color: #212529;
                font-size: 12px;
            }
            QGroupBox {
                background-color: #ffffff;
                border: 1.5px solid #ced4da;
                border-radius: 6px;
                margin-top: 10px;
                font-weight: bold;
                font-size: 12px;
                color: #0d6efd;
                padding-top: 14px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                subcontrol-position: top left;
                padding: 0 6px;
                color: #0d6efd;
            }
            QTabWidget::pane {
                border: 1.5px solid #ced4da;
                background: #ffffff;
                border-radius: 5px;
            }
            QTabBar::tab {
                background: #e9ecef;
                color: #495057;
                padding: 8px 16px;
                border-top-left-radius: 5px;
                border-top-right-radius: 5px;
                font-weight: bold;
                margin-right: 2px;
            }
            QTabBar::tab:selected {
                background: #ffffff;
                color: #0d6efd;
                border-top: 2.5px solid #0d6efd;
            }
            QTableWidget {
                background-color: #ffffff;
                color: #000000;
                gridline-color: #dee2e6;
                font-size: 13px;
                border: 1.5px solid #ced4da;
                selection-background-color: #cfe2ff;
                selection-color: #084298;
            }
            QHeaderView::section {
                background-color: #e9ecef;
                color: #000000;
                font-weight: bold;
                padding: 6px;
                border: 1px solid #ced4da;
                font-size: 12px;
            }
            QDoubleSpinBox, QSpinBox, QComboBox {
                background-color: #ffffff;
                color: #000000;
                border: 1.5px solid #ced4da;
                border-radius: 4px;
                padding: 3px 6px;
                font-weight: bold;
            }
            QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus {
                border: 1.5px solid #0d6efd;
            }
            QPushButton {
                background-color: #e9ecef;
                color: #212529;
                border: 1.5px solid #ced4da;
                border-radius: 5px;
                padding: 6px 12px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #dee2e6;
            }
        """)

        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout(main_widget)

        # Header tổng thể hiển thị 5 file đang kiểm định
        header_bar = QFrame()
        header_bar.setStyleSheet("background-color: #ffffff; border: 1.5px solid #ced4da; border-radius: 6px; padding: 4px 10px;")
        header_layout = QHBoxLayout(header_bar)
        header_layout.setContentsMargins(5, 4, 5, 4)

        lbl_title = QLabel("🚁 BỘ KIỂM ĐỊNH TOÀN DIỆN V&V SUITE (ESP32-S3 AVIONICS) - 5 FILE THUẬT TOÁN")
        lbl_title.setStyleSheet("font-size: 13px; font-weight: bold; color: #0d6efd;")
        header_layout.addWidget(lbl_title)

        header_layout.addStretch()

        self.lbl_vnv_status = QLabel("● ĐANG TEST: 5/5 File Thuật toán [Types, Math, Guard, ModeAuto.h, ModeAuto.cpp]")
        self.lbl_vnv_status.setStyleSheet("font-weight: bold; color: #198754; font-size: 12px;")
        header_layout.addWidget(self.lbl_vnv_status)

        main_layout.addWidget(header_bar)

        splitter = QSplitter(Qt.Horizontal)
        main_layout.addWidget(splitter)

        # =====================================================================
        # KHU VỰC TRÁI: BẢN ĐỒ QUỸ ĐẠO 2D & ĐỒ THỊ LIVE
        # =====================================================================
        left_widget = QWidget()
        left_layout = QVBoxLayout(left_widget)

        # 1. Bản đồ Quỹ đạo 2D
        self.plot_map = pg.PlotWidget(title="<b>BẢN ĐỒ QUỸ ĐẠO BAY 2D (NORTH - EAST) & VÒNG BÁN KÍNH R_ACCEPT</b>")
        self.plot_map.showGrid(x=True, y=True, alpha=0.3)
        self.plot_map.setLabel('left', 'North (Bắc)', units='m')
        self.plot_map.setLabel('bottom', 'East (Đông)', units='m')
        self.plot_map.setAspectLocked(True)

        # Đường bay dự kiến nối các WP
        self.curve_plan_path = self.plot_map.plot(pen=pg.mkPen('#00aa44', width=1.5, style=Qt.DashLine))

        # Vòng tròn bán kính nhận diện R_accept
        self.curve_rings = self.plot_map.plot(pen=pg.mkPen('#00d2ff', width=1.2, style=Qt.DotLine))

        # Vệt bay thực tế của Drone
        self.curve_trail = self.plot_map.plot(pen=pg.mkPen('#ffaa00', width=2.5))

        # Điểm vị trí Drone
        self.scatter_drone = pg.ScatterPlotItem(size=14, pen=pg.mkPen('w'), brush=pg.mkBrush('#ffcc00'))
        self.plot_map.addItem(self.scatter_drone)

        # Tia chỉ hướng mũi Drone (Heading)
        self.heading_line = self.plot_map.plot(pen=pg.mkPen('#ff3333', width=3))

        # Điểm mốc Waypoints
        self.scatter_wps = pg.ScatterPlotItem(size=14)
        self.plot_map.addItem(self.scatter_wps)

        left_layout.addWidget(self.plot_map, stretch=4)

        # 2. Đồ thị Thời gian thực (3 Tab đồ thị)
        graph_tabs = QTabWidget()

        # Đồ thị Độ cao
        self.plot_alt = pg.PlotWidget(title="<b>ĐỘ CAO: MỤC TIÊU (VÀNG) VS THỰC TẾ (XANH LÁ)</b>")
        self.plot_alt.showGrid(x=True, y=True, alpha=0.3)
        self.plot_alt.setLabel('left', 'Độ cao', units='m')
        self.curve_alt = self.plot_alt.plot(pen=pg.mkPen('#00ff66', width=2))
        self.curve_tgt_alt = self.plot_alt.plot(pen=pg.mkPen('#ffcc00', width=1.5, style=Qt.DashLine))
        graph_tabs.addTab(self.plot_alt, "📈 Độ cao (Z)")

        # Đồ thị Vận tốc mặt đất
        self.plot_speed = pg.PlotWidget(title="<b>VẬN TỐC MẶT ĐẤT (m/s) & GIỚI HẠN MAX_VEL_XY</b>")
        self.plot_speed.showGrid(x=True, y=True, alpha=0.3)
        self.plot_speed.setLabel('left', 'Vận tốc', units='m/s')
        self.curve_speed = self.plot_speed.plot(pen=pg.mkPen('#ff9900', width=2))
        self.line_max_vel = pg.InfiniteLine(pos=params.max_vel_xy, angle=0, pen=pg.mkPen('#ff3333', width=2, style=Qt.DashLine))
        self.plot_speed.addItem(self.line_max_vel)
        graph_tabs.addTab(self.plot_speed, "⚡ Vận tốc (XY)")

        # Đồ thị Góc hướng mũi
        self.plot_yaw = pg.PlotWidget(title="<b>HƯỚNG MŨI: YAW THỰC TẾ (CYAN) VS BEARING MỤC TIÊU (ĐỎ)</b>")
        self.plot_yaw.showGrid(x=True, y=True, alpha=0.3)
        self.plot_yaw.setLabel('left', 'Góc hướng', units='°')
        self.curve_yaw = self.plot_yaw.plot(pen=pg.mkPen('#00d2ff', width=2))
        self.curve_bearing = self.plot_yaw.plot(pen=pg.mkPen('#ff3333', width=1.5, style=Qt.DashLine))
        graph_tabs.addTab(self.plot_yaw, "🧭 Góc mũi (Yaw)")

        left_layout.addWidget(graph_tabs, stretch=3)
        splitter.addWidget(left_widget)

        # =====================================================================
        # KHU VỰC PHẢI: BẢNG SOI DỮ LIỆU 5 FILE THUẬT TOÁN & BẢNG TUNING LIVE
        # =====================================================================
        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)

        # 1. BẢNG 8 STATE FSM
        fsm_frame = QGroupBox("MÁY TRẠNG THÁI FSM 8-STATE (ModeAutoMission.cpp)")
        fsm_grid = QGridLayout(fsm_frame)
        self.state_labels = []
        for i, name in enumerate(STATE_NAMES):
            lbl = QLabel(name)
            lbl.setStyleSheet("padding: 3px 6px; border-radius: 4px; background-color: #222; color: #777; font-size: 11px;")
            self.state_labels.append(lbl)
            fsm_grid.addWidget(lbl, i // 2, i % 2)
        right_layout.addWidget(fsm_frame)

        # 2. HỆ THỐNG TAB SOI SÂU TỪNG FILE THUẬT TOÁN (ALGORITHM INSPECTOR)
        self.tabs_inspector = QTabWidget()

        # --- TAB A: MissionGuard.h (BẢNG 5 CỔNG AN TOÀN) ---
        tab_guard = QWidget()
        layout_guard = QVBoxLayout(tab_guard)

        self.lbl_gate1 = QLabel("Gate 1: isReadyForTakeoff() [GPS Khỏe, Sigma <= 0.80m, TotalWP > 0]")
        self.lbl_gate2 = QLabel("Gate 2: isTakeoffComplete() [|AltErr| <= 0.30m & |Vz| <= 0.25 m/s]")
        self.lbl_gate3 = QLabel("Gate 3: isHeadingAligned() [Sai lệch góc mũi <= 5.0 deg]")
        self.lbl_gate4 = QLabel("Gate 4: isWaypointReached() [Tiêu chuẩn kép dist2D <= R_accept & Speed <= 0.40 m/s]")
        self.lbl_gate5 = QLabel("Gate 5: isTouchdown() [Alt <= 0.25m & |Vz| <= 0.12 m/s trong 800ms]")

        self.gate_labels = [self.lbl_gate1, self.lbl_gate2, self.lbl_gate3, self.lbl_gate4, self.lbl_gate5]
        for lbl in self.gate_labels:
            lbl.setStyleSheet("padding: 6px; border-radius: 4px; background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; font-weight: bold;")
            layout_guard.addWidget(lbl)

        # Progress bar thời gian chạm đất 800ms
        layout_touch = QHBoxLayout()
        layout_touch.addWidget(QLabel("Tiến trình xác thực tiếp đất liên tục (Ground Effect Filter):"))
        self.lbl_touch_ms = QLabel("0 / 800 ms")
        self.lbl_touch_ms.setStyleSheet("font-weight: bold; color: #0d6efd;")
        layout_touch.addWidget(self.lbl_touch_ms)
        layout_guard.addLayout(layout_touch)

        self.bar_touchdown = QProgressBar()
        self.bar_touchdown.setRange(0, 800)
        self.bar_touchdown.setValue(0)
        self.bar_touchdown.setStyleSheet("QProgressBar::chunk { background-color: #0d6efd; }")
        layout_guard.addWidget(self.bar_touchdown)

        self.tabs_inspector.addTab(tab_guard, "🛡️ MissionGuard.h")

        # --- TAB B: MissionMath.h (TOÁN ĐIỀU HƯỚNG LIVE) ---
        tab_math = QWidget()
        layout_math = QGridLayout(tab_math)

        self.lbl_math_bearing = QLabel("getBearingDeg(): 0.0°")
        self.lbl_math_dist    = QLabel("getDistance2D(): 0.0 m")
        self.lbl_math_speed   = QLabel("getGroundSpeed(): 0.0 m/s")
        self.lbl_math_yaw_act = QLabel("wrap180(curYaw): 0.0°")
        self.lbl_math_sqrt    = QLabel("sqrtVelocityController(): 0.0 m/s")
        self.lbl_math_status  = QLabel("calculateTargetYawRate(): STANDBY")

        layout_math.addWidget(self.lbl_math_bearing, 0, 0)
        layout_math.addWidget(self.lbl_math_dist,    0, 1)
        layout_math.addWidget(self.lbl_math_speed,   1, 0)
        layout_math.addWidget(self.lbl_math_yaw_act, 1, 1)
        layout_math.addWidget(self.lbl_math_sqrt,    2, 0, 1, 2)
        layout_math.addWidget(self.lbl_math_status,  3, 0, 1, 2)

        self.tabs_inspector.addTab(tab_math, "📐 MissionMath.h")

        # --- TAB C: MissionTypes.h (BẢNG DANH SÁCH WAYPOINTS TƯƠNG TÁC 2 CHIỀU) ---
        tab_types = QWidget()
        layout_types = QVBoxLayout(tab_types)

        # Thanh công cụ thêm/xóa/nạp Waypoints
        wp_toolbar = QHBoxLayout()
        btn_add_wp = QPushButton("➕ Thêm Waypoint")
        btn_add_wp.clicked.connect(self.add_waypoint)
        wp_toolbar.addWidget(btn_add_wp)

        btn_del_wp = QPushButton("➖ Xóa WP Cuối")
        btn_del_wp.clicked.connect(self.remove_last_waypoint)
        wp_toolbar.addWidget(btn_del_wp)

        btn_apply_mission = QPushButton("💾 ÁP DỤNG VÀO DRONE")
        btn_apply_mission.setStyleSheet("background-color: #0d6efd; color: white; font-weight: bold; padding: 5px 10px;")
        btn_apply_mission.clicked.connect(self.apply_mission_table)
        wp_toolbar.addWidget(btn_apply_mission)

        layout_types.addLayout(wp_toolbar)

        # Bảng dữ liệu Waypoints (Editable)
        self.table_wps = QTableWidget(4, 6)
        self.table_wps.setHorizontalHeaderLabels(["WP #", "North (m)", "East (m)", "Alt (m)", "Stay (s)", "Radius (m)"])
        self.table_wps.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        layout_types.addWidget(self.table_wps)

        # Nhãn thông báo kết quả cập nhật trực tiếp bảng
        self.lbl_table_status = QLabel("💡 Hướng dẫn: Bạn có thể click trực tiếp vào ô Alt, North, East để sửa độ cao/tọa độ bất kỳ lúc nào!")
        self.lbl_table_status.setStyleSheet("color: #0a58ca; font-weight: 500; padding: 4px; background-color: #cfe2ff; border-radius: 4px;")
        layout_types.addWidget(self.lbl_table_status)

        self.tabs_inspector.addTab(tab_types, "📋 MissionTypes.h")

        # --- TAB D: C++ UNIT TEST CONSOLE ---
        tab_unit = QWidget()
        layout_unit = QVBoxLayout(tab_unit)
        self.console_output = QTextEdit()
        self.console_output.setReadOnly(True)
        self.console_output.setStyleSheet("background-color: #111; color: #00ff66; font-family: Consolas; font-size: 11px;")
        layout_unit.addWidget(self.console_output)

        btn_run_tests = QPushButton("⚡ CHẠY LẠI C++ UNIT TESTS (test_mission_core.exe)")
        btn_run_tests.setStyleSheet("background-color: #0066cc; color: white; font-weight: bold; padding: 6px;")
        btn_run_tests.clicked.connect(self.run_cpp_tests)
        layout_unit.addWidget(btn_run_tests)

        self.tabs_inspector.addTab(tab_unit, "⚙️ Unit Test C++")

        right_layout.addWidget(self.tabs_inspector, stretch=3)

        # 3. BẢNG TINH CHỈNH THÔNG SỐ TRỰC TIẾP (LIVE TUNING PANEL)
        tuning_group = QGroupBox("BẢNG TINH CHỈNH THÔNG SỐ TRỰC TIẾP (LIVE TUNING PANEL)")
        tuning_layout = QGridLayout(tuning_group)

        # Cột 1: Nhóm Vận tốc & Động lực học
        tuning_layout.addWidget(QLabel("MAX_VEL_XY (m/s):"), 0, 0)
        self.spin_max_vel = QDoubleSpinBox()
        self.spin_max_vel.setRange(0.5, 8.0)
        self.spin_max_vel.setSingleStep(0.2)
        self.spin_max_vel.setValue(params.max_vel_xy)
        self.spin_max_vel.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_max_vel, 0, 1)

        tuning_layout.addWidget(QLabel("Vz Leo Cất Cánh (m/s):"), 1, 0)
        self.spin_vz_takeoff = QDoubleSpinBox()
        self.spin_vz_takeoff.setRange(0.2, 3.0)
        self.spin_vz_takeoff.setSingleStep(0.1)
        self.spin_vz_takeoff.setValue(params.target_vz_takeoff)
        self.spin_vz_takeoff.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_vz_takeoff, 1, 1)

        tuning_layout.addWidget(QLabel("Vz Hạ Cánh (m/s):"), 2, 0)
        self.spin_vz_landing = QDoubleSpinBox()
        self.spin_vz_landing.setRange(0.1, 1.5)
        self.spin_vz_landing.setSingleStep(0.05)
        self.spin_vz_landing.setValue(abs(params.target_vz_landing))
        self.spin_vz_landing.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_vz_landing, 2, 1)

        tuning_layout.addWidget(QLabel("Góc Nghiêng Max Lean (°):"), 3, 0)
        self.spin_lean_angle = QDoubleSpinBox()
        self.spin_lean_angle.setRange(10.0, 40.0)
        self.spin_lean_angle.setSingleStep(2.0)
        self.spin_lean_angle.setValue(params.max_lean_angle)
        self.spin_lean_angle.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_lean_angle, 3, 1)

        tuning_layout.addWidget(QLabel("Vùng Chết Deadzone (°):"), 4, 0)
        self.spin_deadzone = QDoubleSpinBox()
        self.spin_deadzone.setRange(0.5, 10.0)
        self.spin_deadzone.setSingleStep(0.5)
        self.spin_deadzone.setValue(params.deadzone_deg)
        self.spin_deadzone.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_deadzone, 4, 1)

        # Cột 2: Nhóm Cổng An toàn & Tiêu chuẩn
        tuning_layout.addWidget(QLabel("Bán Kính R_accept (m):"), 0, 2)
        self.spin_radius = QDoubleSpinBox()
        self.spin_radius.setRange(0.3, 5.0)
        self.spin_radius.setSingleStep(0.2)
        self.spin_radius.setValue(params.acceptance_radius_default)
        self.spin_radius.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_radius, 0, 3)

        tuning_layout.addWidget(QLabel("Vận Tốc Phanh Đích (m/s):"), 1, 2)
        self.spin_arr_spd = QDoubleSpinBox()
        self.spin_arr_spd.setRange(0.10, 1.5)
        self.spin_arr_spd.setSingleStep(0.05)
        self.spin_arr_spd.setValue(params.arrival_ground_speed_max)
        self.spin_arr_spd.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_arr_spd, 1, 3)

        tuning_layout.addWidget(QLabel("Chống Vặn Đầu Cự Ly (m):"), 2, 2)
        self.spin_anti_spin = QDoubleSpinBox()
        self.spin_anti_spin.setRange(0.5, 4.0)
        self.spin_anti_spin.setSingleStep(0.2)
        self.spin_anti_spin.setValue(params.approach_dist_anti_spin)
        self.spin_anti_spin.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_anti_spin, 2, 3)

        tuning_layout.addWidget(QLabel("Thời Gian Chạm Đất (s):"), 3, 2)
        self.spin_touch_time = QDoubleSpinBox()
        self.spin_touch_time.setRange(0.3, 2.5)
        self.spin_touch_time.setSingleStep(0.1)
        self.spin_touch_time.setValue(params.touchdown_time_required)
        self.spin_touch_time.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_touch_time, 3, 3)

        tuning_layout.addWidget(QLabel("Tốc Độ Quay max YawRate (°/s):"), 4, 2)
        self.spin_max_yaw = QDoubleSpinBox()
        self.spin_max_yaw.setRange(10.0, 90.0)
        self.spin_max_yaw.setSingleStep(5.0)
        self.spin_max_yaw.setValue(params.max_yaw_rate)
        self.spin_max_yaw.valueChanged.connect(self.on_param_changed)
        tuning_layout.addWidget(self.spin_max_yaw, 4, 3)

        # Nhãn thông báo kết quả tuning live
        self.lbl_tuning_status = QLabel(
            f"⚡ Đang áp dụng Live: V_max={params.max_vel_xy:.1f}m/s | Vz_leo={params.target_vz_takeoff:.2f}m/s | "
            f"Vz_hạ={abs(params.target_vz_landing):.2f}m/s | LeanMax={params.max_lean_angle:.0f}° | R_acc={params.acceptance_radius_default:.1f}m"
        )
        self.lbl_tuning_status.setStyleSheet("color: #0f5132; font-weight: bold; padding: 4px; background-color: #d1e7dd; border-radius: 4px;")
        tuning_layout.addWidget(self.lbl_tuning_status, 5, 0, 1, 4)

        right_layout.addWidget(tuning_group, stretch=2)

        # 4. THANH NÚT BẤM ĐIỀU KHIỂN & BƠM NHIỄU
        ctrl_bar = QHBoxLayout()

        self.combo_presets = QComboBox()
        self.combo_presets.addItems([
            "Square (Vuong 10x10m)",
            "Triangle (Tam giac 12m)",
            "Long Flight (Duong dai 30m)",
            "Straight Line (Thang 15m)"
        ])
        self.combo_presets.currentTextChanged.connect(self.on_preset_selected)
        ctrl_bar.addWidget(self.combo_presets)

        self.btn_toggle = QPushButton("▶ BẮT ĐẦU AUTO MISSION (Ch8 ON)")
        self.btn_toggle.setStyleSheet("background-color: #00aa44; color: white; font-weight: bold; font-size: 13px; padding: 6px;")
        self.btn_toggle.clicked.connect(self.toggle_mission)
        ctrl_bar.addWidget(self.btn_toggle)

        btn_wind = QPushButton("💨 Bơm Gió Giật 3.5 m/s")
        btn_wind.clicked.connect(self.inject_wind)
        ctrl_bar.addWidget(btn_wind)

        btn_reset = QPushButton("🔄 Reset")
        btn_reset.clicked.connect(self.reset_all)
        ctrl_bar.addWidget(btn_reset)

        right_layout.addLayout(ctrl_bar)

        splitter.addWidget(right_widget)
        splitter.setSizes([850, 710])

        self.update_waypoint_table()
        self.table_wps.cellChanged.connect(self.on_table_cell_changed)
        self.redraw_map()
        self.run_cpp_tests()

    # =========================================================================
    # XỬ LÝ SỰ KIỆN TƯƠNG TÁC BẢNG WAYPOINTS (TAB C)
    # =========================================================================
    def on_table_cell_changed(self, row, col):
        if self._is_updating_table or row == 0:
            return  # Home row (row 0) is fixed on ground

        wp_idx = row - 1
        if wp_idx >= len(self.fsm.waypoints):
            return

        try:
            item_n = self.table_wps.item(row, 1)
            item_e = self.table_wps.item(row, 2)
            item_alt = self.table_wps.item(row, 3)
            item_stay = self.table_wps.item(row, 4)
            item_rad = self.table_wps.item(row, 5)

            if item_n and item_e and item_alt and item_stay and item_rad:
                n = float(item_n.text())
                e = float(item_e.text())
                alt = max(0.5, float(item_alt.text()))
                stay = max(0.0, float(item_stay.text()))
                rad = max(0.2, float(item_rad.text()))

                self.fsm.waypoints[wp_idx]["n"] = n
                self.fsm.waypoints[wp_idx]["e"] = e
                self.fsm.waypoints[wp_idx]["alt"] = alt
                self.fsm.waypoints[wp_idx]["stay"] = stay
                self.fsm.waypoints[wp_idx]["rad"] = rad

                self.redraw_map()
                self.lbl_table_status.setText(
                    f"✅ Đã đồng bộ WP #{row}: North={n:.1f}m, East={e:.1f}m, Alt={alt:.1f}m, Stay={stay:.1f}s, Radius={rad:.1f}m"
                )
                self.lbl_table_status.setStyleSheet("color: #0f5132; font-weight: bold; padding: 4px; background-color: #d1e7dd; border-radius: 4px;")
        except (ValueError, AttributeError) as err:
            self.lbl_table_status.setText(f"⚠️ Giá trị nhập không hợp lệ: {str(err)}")
            self.lbl_table_status.setStyleSheet("color: #842029; font-weight: bold; padding: 4px; background-color: #f8d7da; border-radius: 4px;")

    def add_waypoint(self):
        last_wp = self.fsm.waypoints[-1] if self.fsm.waypoints else {"n": 0.0, "e": 0.0, "alt": 2.0, "stay": 3.0, "rad": params.acceptance_radius_default}
        new_wp = {
            "action": 1,
            "n": last_wp["n"] + 5.0,
            "e": last_wp["e"] + 5.0,
            "alt": last_wp["alt"],
            "stay": 3.0,
            "rad": params.acceptance_radius_default
        }
        self.fsm.waypoints.append(new_wp)
        self.update_waypoint_table()
        self.redraw_map()
        self.lbl_table_status.setText(f"➕ Đã thêm WP #{len(self.fsm.waypoints)}: N={new_wp['n']:.1f}m, E={new_wp['e']:.1f}m, Alt={new_wp['alt']:.1f}m")
        self.lbl_table_status.setStyleSheet("color: #0f5132; font-weight: bold; padding: 4px; background-color: #d1e7dd; border-radius: 4px;")

    def remove_last_waypoint(self):
        if len(self.fsm.waypoints) > 1:
            self.fsm.waypoints.pop()
            self.update_waypoint_table()
            self.redraw_map()
            self.lbl_table_status.setText(f"➖ Đã xóa WP cuối cùng. Còn lại {len(self.fsm.waypoints)} điểm.")
            self.lbl_table_status.setStyleSheet("color: #0f5132; font-weight: bold; padding: 4px; background-color: #d1e7dd; border-radius: 4px;")

    def apply_mission_table(self):
        self._is_updating_table = True
        count = 0
        for r in range(1, self.table_wps.rowCount()):
            wp_idx = r - 1
            if wp_idx < len(self.fsm.waypoints):
                try:
                    n = float(self.table_wps.item(r, 1).text())
                    e = float(self.table_wps.item(r, 2).text())
                    alt = max(0.5, float(self.table_wps.item(r, 3).text()))
                    stay = max(0.0, float(self.table_wps.item(r, 4).text()))
                    rad = max(0.2, float(self.table_wps.item(r, 5).text()))

                    self.fsm.waypoints[wp_idx]["n"] = n
                    self.fsm.waypoints[wp_idx]["e"] = e
                    self.fsm.waypoints[wp_idx]["alt"] = alt
                    self.fsm.waypoints[wp_idx]["stay"] = stay
                    self.fsm.waypoints[wp_idx]["rad"] = rad
                    count += 1
                except Exception:
                    pass
        self._is_updating_table = False
        self.redraw_map()
        self.lbl_table_status.setText(f"🚀 ĐÃ NẠP THÀNH CÔNG {count} WAYPOINTS VÀO BỘ ĐIỀU KHIỂN FSM DRONE!")
        self.lbl_table_status.setStyleSheet("color: #0f5132; font-weight: bold; padding: 6px; background-color: #d1e7dd; border: 1.5px solid #198754; border-radius: 4px;")

    # =========================================================================
    # XỬ LÝ SỰ KIỆN LIVE TUNING PANEL
    # =========================================================================
    def on_param_changed(self):
        params.max_vel_xy = self.spin_max_vel.value()
        params.target_vz_takeoff = self.spin_vz_takeoff.value()
        params.target_vz_landing = -abs(self.spin_vz_landing.value())
        params.max_lean_angle = self.spin_lean_angle.value()
        params.deadzone_deg = self.spin_deadzone.value()
        params.max_yaw_rate = self.spin_max_yaw.value()
        params.acceptance_radius_default = self.spin_radius.value()
        params.arrival_ground_speed_max = self.spin_arr_spd.value()
        params.approach_dist_anti_spin = self.spin_anti_spin.value()
        params.touchdown_time_required = self.spin_touch_time.value()

        # Gia tốc thích ứng: khi người dùng tăng max_vel_xy thì tăng khả năng tăng tốc
        params.max_accel_xy = max(1.8, params.max_vel_xy * 0.75)

        # Cập nhật đường ngưỡng trên đồ thị
        self.line_max_vel.setPos(params.max_vel_xy)

        # Đồng bộ bán kính mặc định vào các điểm WP trong bảng nếu chưa bị chỉnh riêng
        self._is_updating_table = True
        self.table_wps.blockSignals(True)
        for i, wp in enumerate(self.fsm.waypoints):
            wp["rad"] = params.acceptance_radius_default
            row = i + 1
            if row < self.table_wps.rowCount():
                item = self.table_wps.item(row, 5)
                if item:
                    item.setText(f"{params.acceptance_radius_default:.1f}")
        self.table_wps.blockSignals(False)
        self._is_updating_table = False

        self.redraw_map()
        self.lbl_tuning_status.setText(
            f"⚡ Đã cập nhật Live: V_max={params.max_vel_xy:.1f}m/s | Vz_leo={params.target_vz_takeoff:.2f}m/s | "
            f"Vz_hạ={abs(params.target_vz_landing):.2f}m/s | LeanMax={params.max_lean_angle:.0f}° | "
            f"R_acc={params.acceptance_radius_default:.1f}m | Deadzone={params.deadzone_deg:.1f}°"
        )

    def update_waypoint_table(self):
        self._is_updating_table = True
        self.table_wps.blockSignals(True)
        self.table_wps.setRowCount(len(self.fsm.waypoints) + 1)

        # Hàng 0: Home (Read-only WP# và Stay)
        item_h0 = QTableWidgetItem("Home (0)")
        item_h0.setFlags(item_h0.flags() & ~Qt.ItemIsEditable)
        self.table_wps.setItem(0, 0, item_h0)
        self.table_wps.setItem(0, 1, QTableWidgetItem("0.0"))
        self.table_wps.setItem(0, 2, QTableWidgetItem("0.0"))
        item_alt0 = QTableWidgetItem("0.0")
        item_alt0.setFlags(item_alt0.flags() & ~Qt.ItemIsEditable)
        self.table_wps.setItem(0, 3, item_alt0)
        item_stay0 = QTableWidgetItem("---")
        item_stay0.setFlags(item_stay0.flags() & ~Qt.ItemIsEditable)
        self.table_wps.setItem(0, 4, item_stay0)
        self.table_wps.setItem(0, 5, QTableWidgetItem("1.0"))

        for i, wp in enumerate(self.fsm.waypoints):
            row = i + 1
            item_wp = QTableWidgetItem(f"WP {row}")
            item_wp.setFlags(item_wp.flags() & ~Qt.ItemIsEditable)
            self.table_wps.setItem(row, 0, item_wp)
            self.table_wps.setItem(row, 1, QTableWidgetItem(f"{wp['n']:.1f}"))
            self.table_wps.setItem(row, 2, QTableWidgetItem(f"{wp['e']:.1f}"))
            self.table_wps.setItem(row, 3, QTableWidgetItem(f"{wp['alt']:.1f}"))
            self.table_wps.setItem(row, 4, QTableWidgetItem(f"{wp['stay']:.1f}"))
            self.table_wps.setItem(row, 5, QTableWidgetItem(f"{wp['rad']:.1f}"))

        self.table_wps.blockSignals(False)
        self._is_updating_table = False

    def redraw_map(self):
        # 1. Danh sách điểm Waypoints
        pts = [{'pos': (0.0, 0.0), 'brush': pg.mkBrush('#ff3333'), 'size': 16, 'symbol': 's'}]
        for i, wp in enumerate(self.fsm.waypoints):
            pts.append({'pos': (wp['e'], wp['n']), 'brush': pg.mkBrush('#00ff66'), 'size': 14, 'symbol': 't1'})
        self.scatter_wps.setData(pts)

        # 2. Đường bay dự kiến (Planned Path) nối Home -> WP1 -> WP2 -> ... -> Home
        if self.fsm.waypoints:
            path_e = [0.0] + [wp['e'] for wp in self.fsm.waypoints] + [0.0]
            path_n = [0.0] + [wp['n'] for wp in self.fsm.waypoints] + [0.0]
            self.curve_plan_path.setData(path_e, path_n)
        else:
            self.curve_plan_path.clear()

        # 3. Vẽ vòng tròn bán kính nhận diện R_accept xung quanh từng Waypoint
        ring_e = []
        ring_n = []
        theta = np.linspace(0, 2 * math.pi, 25)
        for wp in self.fsm.waypoints:
            r = wp.get("rad", params.acceptance_radius_default)
            ce = wp['e'] + r * np.cos(theta)
            cn = wp['n'] + r * np.sin(theta)
            ring_e.extend(ce.tolist())
            ring_e.append(np.nan)
            ring_n.extend(cn.tolist())
            ring_n.append(np.nan)
        self.curve_rings.setData(ring_e, ring_n, connect='finite')

    def on_preset_selected(self, text):
        self.fsm.load_preset(text)
        self.update_waypoint_table()
        self.redraw_map()
        self.reset_all()

    def toggle_mission(self):
        if not self.is_running:
            if self.fsm.is_landed_locked:
                self.fsm.is_landed_locked = False
            self.is_running = True
            self.fsm.state = STATE_TAKEOFF
            self.btn_toggle.setText("⏸ DỪNG KHẨN CẤP (Ch8 OFF / PosHold)")
            self.btn_toggle.setStyleSheet("background-color: #cc2200; color: white; font-weight: bold; font-size: 13px; padding: 6px;")
        else:
            self.is_running = False
            self.fsm.state = STATE_STANDBY
            self.btn_toggle.setText("▶ BẮT ĐẦU AUTO MISSION (Ch8 ON)")
            self.btn_toggle.setStyleSheet("background-color: #00aa44; color: white; font-weight: bold; font-size: 13px; padding: 6px;")

    def inject_wind(self):
        self.plant.wind_e = 3.5
        QTimer.singleShot(2500, lambda: setattr(self.plant, 'wind_e', 0.0))

    def reset_all(self):
        self.is_running = False
        self.plant.reset()
        self.fsm.state = STATE_STANDBY
        self.fsm.current_wp_idx = 0
        self.fsm.is_landed_locked = False
        self.sim_time = 0.0
        self.trail_n.clear()
        self.trail_e.clear()
        self.time_hist.clear()
        self.alt_hist.clear()
        self.tgt_alt_hist.clear()
        self.speed_hist.clear()
        self.yaw_hist.clear()
        self.bearing_hist.clear()
        self.btn_toggle.setText("▶ BẮT ĐẦU AUTO MISSION (Ch8 ON)")
        self.btn_toggle.setStyleSheet("background-color: #00aa44; color: white; font-weight: bold; font-size: 13px; padding: 6px;")

    def run_cpp_tests(self):
        exe_path = os.path.join(os.path.dirname(__file__), "test_mission_core.exe")
        if os.path.exists(exe_path):
            try:
                res = subprocess.run([exe_path], capture_output=True, text=True, timeout=5)
                self.console_output.setText(res.stdout)
            except Exception as e:
                self.console_output.setText(f"Lỗi chạy test: {str(e)}")

    def sim_loop(self):
        dt = 0.02
        if self.is_running or self.fsm.state != STATE_STANDBY:
            self.fsm.step(dt)
            self.plant.step(
                self.fsm.cmd_target_roll, self.fsm.cmd_target_pitch,
                self.fsm.cmd_target_yaw_rate, self.fsm.cmd_target_vz, dt
            )
            self.sim_time += dt

            self.trail_n.append(self.plant.pos_n)
            self.trail_e.append(self.plant.pos_e)

            self.time_hist.append(self.sim_time)
            self.alt_hist.append(self.plant.alt_z)

            # Cập nhật mục tiêu độ cao theo WP đang bay
            tgt_z = 0.0
            if self.fsm.state in [STATE_TAKEOFF, STATE_ALIGN_HEADING, STATE_FLY_TO_WP, STATE_HOLD_AT_WP]:
                idx = min(self.fsm.current_wp_idx, len(self.fsm.waypoints) - 1)
                tgt_z = self.fsm.waypoints[idx]["alt"]
            elif self.fsm.state == STATE_RETURN_HOME:
                tgt_z = params.rtl_alt
            elif self.fsm.state in [STATE_LANDING, STATE_LANDED]:
                tgt_z = 0.0
            self.tgt_alt_hist.append(tgt_z)

            spd = math.hypot(self.plant.vel_n, self.plant.vel_e)
            self.speed_hist.append(spd)
            self.yaw_hist.append(self.plant.yaw_deg)
            self.bearing_hist.append(self.fsm.current_bearing)

        self.update_gui_displays()

    def update_gui_displays(self):
        # 1. Update Bản đồ 2D
        if self.trail_e:
            self.curve_trail.setData(list(self.trail_e), list(self.trail_n))

        self.scatter_drone.setData([{'pos': (self.plant.pos_e, self.plant.pos_n), 'size': 14}])

        yaw_rad = self.plant.yaw_deg * DEG2RAD
        head_e = self.plant.pos_e + 2.0 * math.sin(yaw_rad)
        head_n = self.plant.pos_n + 2.0 * math.cos(yaw_rad)
        self.heading_line.setData([self.plant.pos_e, head_e], [self.plant.pos_n, head_n])

        # 2. Update Đồ thị
        if self.time_hist:
            self.curve_alt.setData(list(self.time_hist), list(self.alt_hist))
            self.curve_tgt_alt.setData(list(self.time_hist), list(self.tgt_alt_hist))
            self.curve_speed.setData(list(self.time_hist), list(self.speed_hist))
            self.curve_yaw.setData(list(self.time_hist), list(self.yaw_hist))
            self.curve_bearing.setData(list(self.time_hist), list(self.bearing_hist))

        # 3. Update 8 State FSM
        STATE_STYLES_ACTIVE = [
            "background-color: #6c757d; color: #ffffff;",
            "background-color: #0dcaf0; color: #000000;",
            "background-color: #d63384; color: #ffffff;",
            "background-color: #198754; color: #ffffff;",
            "background-color: #ffc107; color: #000000;",
            "background-color: #fd7e14; color: #ffffff;",
            "background-color: #0d6efd; color: #ffffff;",
            "background-color: #dc3545; color: #ffffff;",
        ]
        for i, lbl in enumerate(self.state_labels):
            if i == self.fsm.state:
                style = STATE_STYLES_ACTIVE[i]
                lbl.setStyleSheet(f"padding: 5px 8px; border-radius: 4px; {style} font-weight: bold; font-size: 11px; border: 1.5px solid #000000;")
            else:
                lbl.setStyleSheet("padding: 5px 8px; border-radius: 4px; background-color: #e9ecef; color: #212529; font-weight: 500; font-size: 11px; border: 1px solid #ced4da;")

        # 4. Update Tab MissionGuard.h (Bảng Cổng An Toàn & Giá trị đo Live)
        self.update_guard_tab()

        # 5. Update Tab MissionMath.h
        self.update_math_tab()

        # 6. Highlight hàng Waypoint đang bay trong Table (Chỉ cập nhật khi đổi hàng)
        active_row = self.fsm.current_wp_idx + 1 if self.fsm.state in [STATE_ALIGN_HEADING, STATE_FLY_TO_WP, STATE_HOLD_AT_WP] else 0
        if active_row != self.last_highlighted_row:
            self.last_highlighted_row = active_row
            for r in range(self.table_wps.rowCount()):
                is_active = (r == active_row and self.fsm.state not in [STATE_STANDBY, STATE_LANDED])
                for c in range(self.table_wps.columnCount()):
                    try:
                        item = self.table_wps.item(r, c)
                        if item:
                            font = item.font()
                            if is_active:
                                item.setBackground(QBrush(QColor("#d1e7dd"))) # Xanh lá cây tươi sáng
                                item.setForeground(QBrush(QColor("#0f5132"))) # Chữ xanh đậm rõ nét
                                font.setBold(True)
                            else:
                                bg_col = QColor("#ffffff") if r % 2 == 0 else QColor("#f8f9fa")
                                item.setBackground(QBrush(bg_col))           # Trắng sáng
                                item.setForeground(QBrush(QColor("#000000"))) # Chữ đen đậm rõ nét
                                font.setBold(False)
                            item.setFont(font)
                    except RuntimeError:
                        pass

    def update_guard_tab(self):
        # Gate 1
        if self.fsm.gate1_takeoff_ready:
            self.lbl_gate1.setText(f"Gate 1 (Pre-Takeoff): [MỞ] GPS Khỏe | Sigma=0.42m <= {params.pos_sigma_max:.2f}m | WP={len(self.fsm.waypoints)}")
            self.lbl_gate1.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #d1e7dd; color: #0f5132; border: 1.5px solid #198754; font-weight: bold; font-size: 12px;")
        else:
            self.lbl_gate1.setText(f"Gate 1 (Pre-Takeoff): [ĐÓNG] Cần GPS Khỏe & Sigma <= {params.pos_sigma_max:.2f}m")
            self.lbl_gate1.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; font-weight: normal; font-size: 12px;")

        # Gate 2
        tgt_z = self.fsm.waypoints[0]["alt"] if self.fsm.waypoints else 1.5
        alt_err = abs(tgt_z - self.plant.alt_z)
        vz_act = abs(self.plant.vel_z)
        if self.fsm.gate2_takeoff_complete:
            self.lbl_gate2.setText(f"Gate 2 (Takeoff Done): [ĐẠT] AltErr={alt_err:.2f}m <= {params.takeoff_alt_err_max:.2f}m | |Vz|={vz_act:.2f} <= {params.takeoff_vz_max:.2f} m/s")
            self.lbl_gate2.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #d1e7dd; color: #0f5132; border: 1.5px solid #198754; font-weight: bold; font-size: 12px;")
        elif self.fsm.state == STATE_TAKEOFF:
            self.lbl_gate2.setText(f"Gate 2 (Takeoff Done): [ĐANG LEO] AltErr={alt_err:.2f}m (Y/c <={params.takeoff_alt_err_max:.2f}m) | |Vz|={vz_act:.2f} <= {params.takeoff_vz_max:.2f} m/s")
            self.lbl_gate2.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #fff3cd; color: #664d03; border: 1.5px solid #ffc107; font-weight: bold; font-size: 12px;")
        else:
            self.lbl_gate2.setText(f"Gate 2 (Takeoff Done): [CHỜ] Tiêu chuẩn kép AltErr <= {params.takeoff_alt_err_max:.2f}m & |Vz| <= {params.takeoff_vz_max:.2f} m/s")
            self.lbl_gate2.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; font-weight: normal; font-size: 12px;")

        # Gate 3
        if self.fsm.gate3_heading_aligned:
            self.lbl_gate3.setText(f"Gate 3 (Heading Align): [ĐỒNG TRỤC] Sai lệch góc={abs(self.fsm.heading_error):.1f}° <= {params.heading_err_max:.1f}°")
            self.lbl_gate3.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #d1e7dd; color: #0f5132; border: 1.5px solid #198754; font-weight: bold; font-size: 12px;")
        elif self.fsm.state == STATE_ALIGN_HEADING:
            self.lbl_gate3.setText(f"Gate 3 (Heading Align): [ĐANG XOAY] Sai lệch góc={abs(self.fsm.heading_error):.1f}° (Yêu cầu <= {params.heading_err_max:.1f}°)")
            self.lbl_gate3.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #fff3cd; color: #664d03; border: 1.5px solid #ffc107; font-weight: bold; font-size: 12px;")
        else:
            self.lbl_gate3.setText(f"Gate 3 (Heading Align): [CHỜ] Ngưỡng sai lệch góc mũi <= {params.heading_err_max:.1f}°")
            self.lbl_gate3.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; font-weight: normal; font-size: 12px;")

        # Gate 4
        cur_spd = math.hypot(self.plant.vel_n, self.plant.vel_e)
        d_tgt = 0.0
        rad_curr = params.acceptance_radius_default
        if self.fsm.current_wp_idx < len(self.fsm.waypoints):
            wp = self.fsm.waypoints[self.fsm.current_wp_idx]
            d_tgt = math.hypot(wp["n"] - self.plant.pos_n, wp["e"] - self.plant.pos_e)
            rad_curr = wp.get("rad", params.acceptance_radius_default)

        if self.fsm.gate4_waypoint_reached:
            self.lbl_gate4.setText(f"Gate 4 (Arrival Criteria): [ĐÃ ĐẾN] Dist={d_tgt:.2f}m <= {rad_curr:.1f}m | Speed={cur_spd:.2f} <= {params.arrival_ground_speed_max:.2f} m/s")
            self.lbl_gate4.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #d1e7dd; color: #0f5132; border: 1.5px solid #198754; font-weight: bold; font-size: 12px;")
        elif self.fsm.state == STATE_FLY_TO_WP:
            self.lbl_gate4.setText(f"Gate 4 (Arrival Criteria): [ĐANG TIẾP CẬN] Dist={d_tgt:.2f}m (Y/c <={rad_curr:.1f}m) | Speed={cur_spd:.2f} (Y/c <={params.arrival_ground_speed_max:.2f} m/s)")
            self.lbl_gate4.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #fff3cd; color: #664d03; border: 1.5px solid #ffc107; font-weight: bold; font-size: 12px;")
        else:
            self.lbl_gate4.setText(f"Gate 4 (Arrival Criteria): [CHỜ] Tiêu chuẩn kép dist2D <= {rad_curr:.1f}m & Speed <= {params.arrival_ground_speed_max:.2f} m/s")
            self.lbl_gate4.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; font-weight: normal; font-size: 12px;")

        # Gate 5
        if self.fsm.gate5_touchdown_complete:
            self.lbl_gate5.setText(f"Gate 5 (Touchdown): [ĐÃ TIẾP ĐẤT] Alt={self.plant.alt_z:.2f}m <= {params.touchdown_alt_max:.2f}m | Vz={abs(self.plant.vel_z):.2f} <= {params.touchdown_vz_max:.2f} m/s")
            self.lbl_gate5.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #d1e7dd; color: #0f5132; border: 1.5px solid #198754; font-weight: bold; font-size: 12px;")
        elif self.fsm.state == STATE_LANDING:
            self.lbl_gate5.setText(f"Gate 5 (Touchdown): [ĐANG ĐẾM LÙI] Alt={self.plant.alt_z:.2f}m <= {params.touchdown_alt_max:.2f}m | Vz={abs(self.plant.vel_z):.2f} <= {params.touchdown_vz_max:.2f} m/s")
            self.lbl_gate5.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #fff3cd; color: #664d03; border: 1.5px solid #ffc107; font-weight: bold; font-size: 12px;")
        else:
            self.lbl_gate5.setText(f"Gate 5 (Touchdown): [CHỜ] Alt <= {params.touchdown_alt_max:.2f}m & |Vz| <= {params.touchdown_vz_max:.2f} m/s trong {params.touchdown_time_required*1000:.0f}ms")
            self.lbl_gate5.setStyleSheet("padding: 7px; border-radius: 5px; background-color: #f8f9fa; color: #495057; border: 1px solid #ced4da; font-weight: normal; font-size: 12px;")

        progress_val = int(min(800, (self.fsm.touchdown_timer / params.touchdown_time_required) * 800))
        self.bar_touchdown.setValue(progress_val)
        self.lbl_touch_ms.setText(f"{int(self.fsm.touchdown_timer * 1000)} / {int(params.touchdown_time_required * 1000)} ms")

    def update_math_tab(self):
        self.lbl_math_bearing.setText(f"🧭 getBearingDeg() mục tiêu: {self.fsm.current_bearing:+.1f}°")
        self.lbl_math_bearing.setStyleSheet("padding: 8px; background-color: #ffffff; border: 1px solid #ced4da; border-radius: 5px; font-weight: bold; color: #0d6efd; font-size: 12px;")

        cur_spd = math.hypot(self.plant.vel_n, self.plant.vel_e)
        self.lbl_math_speed.setText(f"⚡ getGroundSpeed() thực tế: {cur_spd:.2f} m/s (Trần: {params.max_vel_xy:.1f} m/s)")
        self.lbl_math_speed.setStyleSheet("padding: 8px; background-color: #ffffff; border: 1px solid #ced4da; border-radius: 5px; font-weight: bold; color: #fd7e14; font-size: 12px;")

        self.lbl_math_yaw_act.setText(f"🔄 wrap180(curYaw): {self.plant.yaw_deg:+.1f}°")
        self.lbl_math_yaw_act.setStyleSheet("padding: 8px; background-color: #ffffff; border: 1px solid #ced4da; border-radius: 5px; font-weight: bold; color: #6f42c1; font-size: 12px;")

        d_tgt = 0.0
        if self.fsm.current_wp_idx < len(self.fsm.waypoints):
            wp = self.fsm.waypoints[self.fsm.current_wp_idx]
            d_tgt = math.hypot(wp["n"] - self.plant.pos_n, wp["e"] - self.plant.pos_e)
        self.lbl_math_dist.setText(f"📏 getDistance2D() tới đích: {d_tgt:.2f} m")
        self.lbl_math_dist.setStyleSheet("padding: 8px; background-color: #ffffff; border: 1px solid #ced4da; border-radius: 5px; font-weight: bold; color: #198754; font-size: 12px;")

        # Sqrt Velocity Controller
        v_sqrt = MissionMathEngine.sqrtVelocityController(d_tgt, kp=0.8, max_accel=params.max_accel_xy)
        v_sqrt_clamped = min(v_sqrt, params.max_vel_xy)
        lin_thresh = params.max_accel_xy / (0.8 * 0.8)
        sqrt_status = "BÃO HÒA TRẦN MAX_VEL" if v_sqrt >= params.max_vel_xy else ("HÃM PHANH SQRT" if d_tgt > lin_thresh else "TUYẾN TÍNH P")
        self.lbl_math_sqrt.setText(f"📉 sqrtVelocityController(): V_cmd = {v_sqrt_clamped:.2f} m/s | Trạng thái: {sqrt_status} (Ngưỡng lin: {lin_thresh:.2f}m)")
        self.lbl_math_sqrt.setStyleSheet("padding: 8px; background-color: #ffffff; border: 1px solid #ced4da; border-radius: 5px; font-weight: bold; color: #d63384; font-size: 12px;")

        self.lbl_math_status.setText(f"🎯 Trạng thái calculateTargetYawRate(): {self.fsm.yaw_calc_status}")
        self.lbl_math_status.setStyleSheet("padding: 10px; background-color: #e7f1ff; border: 1.5px solid #0d6efd; border-radius: 5px; font-weight: bold; color: #0a58ca; font-size: 13px;")

# =============================================================================
# KHỞI CHẠY ỨNG DỤNG V&V SUITE
# =============================================================================
if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    suite = AutoMissionVnVSuite()
    suite.show()
    sys.exit(app.exec_())
