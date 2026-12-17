"""
==============================================================================
hud_widget.py — HUD Widget Chuẩn Phong Cách ArduPilot Mission Planner
Vẽ hoàn toàn bằng QPainter, mô phỏng 100% Artificial Horizon & Heading của ArduPilot.
==============================================================================
"""
import math
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import (
    QPainter, QColor, QPen, QBrush, QFont,
    QLinearGradient, QPolygonF, QTransform, QFontMetrics, QPainterPath
)
from PyQt5.QtWidgets import QWidget, QSizePolicy


class HUDWidget(QWidget):
    """
    HUD Widget mô phỏng màn hình bay chính (Primary Flight Display - HUD) của Mission Planner.
    Bao gồm:
      1. Dải la bàn (Heading tape) trên đỉnh với hộp hiển thị số độ trung tâm
      2. Chân trời nhân tạo (Sky xanh da trời / Ground xanh cỏ lá cây)
      3. Cung Roll arc ở nửa trên với tam giác đỏ ở đỉnh 0°
      4. Vạch chân trời màu xanh lá và đỏ
      5. Biểu tượng máy bay chữ V ngược màu đỏ kiểu Mission Planner
      6. Thước đo Pitch (Pitch ladder) vạch trắng và số
      7. Thước tốc độ (Speed tape) bên trái kèm hộp giá trị
      8. Thước độ cao (Altitude tape) bên phải kèm hộp giá trị
      9. Nhãn trạng thái ARMED / DISARMED to rõ ở trung tâm
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self._roll = 0.0        # Độ (-90 đến 90)
        self._pitch = 0.0       # Độ (-45 đến 45)
        self._yaw = 0.0         # Độ (0 đến 360)
        self._alt = 0.0         # Mét
        self._spd = 0.0         # m/s (Ground speed)
        self._armed = False     # Trạng thái Armed / Disarmed
        self._mode = "STABILIZE"# Chế độ bay

        self.setMinimumSize(320, 260)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setAttribute(Qt.WA_OpaquePaintEvent)

    def update_attitude(self, roll: float, pitch: float, yaw: float,
                        alt: float = 0.0, spd: float = 0.0, armed: bool = None, mode: str = None):
        """Cập nhật toàn bộ thông số bay cho HUD."""
        # Đồng bộ góc nghiêng với tiêu chuẩn hàng không và góc nhìn trực quan HUD:
        # - Roll: Đảo dấu đầu vào (-float) để khớp với ma trận xoay tf.rotate(-self._roll)
        # - Pitch: Chúc mũi (-) / Ngửa mũi (+)
        self._roll = max(-90.0, min(90.0, -float(roll)))
        self._pitch = max(-45.0, min(45.0, -float(pitch)))
        self._yaw = float(yaw) % 360.0
        self._alt = float(alt)
        self._spd = max(0.0, float(spd))
        if armed is not None:
            self._armed = bool(armed)
        if mode is not None:
            self._mode = str(mode)
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setRenderHint(QPainter.TextAntialiasing, True)

        W = self.width()
        H = self.height()

        # Kích thước phân vùng
        TAPE_TOP_H = max(26, int(H * 0.09)) # Dải la bàn phía trên
        SIDE_TAPE_W = max(45, int(W * 0.12))# Thước đo tốc độ và độ cao 2 bên

        # Vùng chân trời nhân tạo (chiếm toàn bộ màn hình phía dưới dải la bàn)
        horizon_y = TAPE_TOP_H
        horizon_h = H - TAPE_TOP_H

        # 1. Vẽ Chân trời nhân tạo (Sky & Ground)
        self._draw_horizon_background(p, 0, horizon_y, W, horizon_h)

        # 2. Vẽ Thước đo Pitch (Pitch Ladder) & Vạch chân trời
        self._draw_pitch_ladder_and_horizon(p, 0, horizon_y, W, horizon_h)

        # 3. Vẽ Cung đo góc nghiêng Roll (Roll Arc) với tam giác đỏ ở đỉnh
        self._draw_roll_arc(p, 0, horizon_y, W, horizon_h)

        # 4. Vẽ biểu tượng máy bay trung tâm (Crosshair chữ V đỏ ArduPilot)
        self._draw_aircraft_symbol(p, 0, horizon_y, W, horizon_h)

        # 5. Vẽ chữ cảnh báo DISARMED / ARMED và chế độ bay
        self._draw_flight_status_text(p, 0, horizon_y, W, horizon_h)

        # 6. Vẽ Thước đo Tốc độ bên TRÁI (Speed Tape)
        self._draw_speed_tape(p, 0, horizon_y, SIDE_TAPE_W, horizon_h)

        # 7. Vẽ Thước đo Độ cao bên PHẢI (Altitude Tape)
        self._draw_altitude_tape(p, W - SIDE_TAPE_W, horizon_y, SIDE_TAPE_W, horizon_h)

        # 8. Vẽ Dải La bàn trên cùng (Heading Ribbon Tape)
        self._draw_heading_tape(p, 0, 0, W, TAPE_TOP_H)

        p.end()

    # =========================================================================
    # 1. NỀN CHÂN TRỜI (SKY & GROUND)
    # =========================================================================
    def _draw_horizon_background(self, p: QPainter, x, y, w, h):
        p.save()
        p.setClipRect(x, y, w, h)

        cx = x + w / 2.0
        cy = y + h / 2.0
        
        # Hệ số dịch chuyển theo góc Pitch (20 độ = 1/3 chiều cao)
        px_per_pitch = (h / 3.0) / 20.0
        pitch_offset = self._pitch * px_per_pitch

        # Xoay toàn bộ khung nền theo góc Roll quanh tâm
        tf = QTransform()
        tf.translate(cx, cy)
        tf.rotate(-self._roll)
        tf.translate(-cx, -cy)
        p.setTransform(tf)

        line_y = cy + pitch_offset
        diag = math.hypot(w, h) * 2.0

        # Sky Gradient (Xanh da trời Mission Planner)
        sky_grad = QLinearGradient(0, line_y - diag, 0, line_y)
        sky_grad.setColorAt(0.0, QColor(70, 130, 225))   # Xanh trên cao
        sky_grad.setColorAt(0.7, QColor(125, 180, 240))  # Xanh vừa
        sky_grad.setColorAt(1.0, QColor(180, 215, 250))  # Gần chân trời sáng
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(sky_grad))
        p.drawRect(QRectF(cx - diag, line_y - diag, diag * 2, diag))

        # Ground (Xanh olive/cỏ Mission Planner)
        gnd_grad = QLinearGradient(0, line_y, 0, line_y + diag)
        gnd_grad.setColorAt(0.0, QColor(135, 170, 30))   # Xanh cỏ sát chân trời
        gnd_grad.setColorAt(1.0, QColor(95, 125, 15))    # Xanh đậm hơn phía dưới
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(gnd_grad))
        p.drawRect(QRectF(cx - diag, line_y, diag * 2, diag))

        p.restore()

    # =========================================================================
    # 2. THƯỚC PITCH (PITCH LADDER) & VẠCH CHÂN TRỜI
    # =========================================================================
    def _draw_pitch_ladder_and_horizon(self, p: QPainter, x, y, w, h):
        p.save()
        p.setClipRect(x, y, w, h)

        cx = x + w / 2.0
        cy = y + h / 2.0
        px_per_pitch = (h / 3.0) / 20.0
        pitch_offset = self._pitch * px_per_pitch

        tf = QTransform()
        tf.translate(cx, cy)
        tf.rotate(-self._roll)
        tf.translate(-cx, -cy)
        p.setTransform(tf)

        horizon_y = cy + pitch_offset
        span = w * 0.45

        # Vạch chân trời: 2 vạch đỏ 2 bên và vạch xanh lá ở giữa (chuẩn Mission Planner)
        gap_center = w * 0.08
        pen_red = QPen(QColor(220, 20, 20), 3)
        pen_green = QPen(QColor(0, 180, 0), 3)

        p.setPen(pen_red)
        p.drawLine(QPointF(cx - span, horizon_y), QPointF(cx - gap_center, horizon_y))
        p.drawLine(QPointF(cx + gap_center, horizon_y), QPointF(cx + span, horizon_y))

        p.setPen(pen_green)
        p.drawLine(QPointF(cx - gap_center, horizon_y), QPointF(cx + gap_center, horizon_y))

        # Thước pitch ladder
        font_ladder = QFont("Arial", 8, QFont.Bold)
        p.setFont(font_ladder)
        fm = QFontMetrics(font_ladder)

        for deg in [-30, -25, -20, -15, -10, -5, 5, 10, 15, 20, 25, 30]:
            y_line = horizon_y - deg * px_per_pitch
            is_major = (deg % 10 == 0)
            lw = w * 0.16 if is_major else w * 0.09
            gap = w * 0.05

            p.setPen(QPen(QColor(255, 255, 255, 220), 2 if is_major else 1))
            # Vạch trái & phải
            p.drawLine(QPointF(cx - lw, y_line), QPointF(cx - gap, y_line))
            p.drawLine(QPointF(cx + gap, y_line), QPointF(cx + lw, y_line))

            # Số độ pitch hai bên
            if is_major:
                lbl = str(deg)
                p.setPen(QColor(255, 255, 255))
                # Số bên trái
                p.drawText(int(cx - lw - fm.width(lbl) - 4), int(y_line + fm.height() / 2 - 2), lbl)
                # Số bên phải
                p.drawText(int(cx + lw + 4), int(y_line + fm.height() / 2 - 2), lbl)

        p.restore()

    # =========================================================================
    # 3. CUNG ĐO GÓC ROLL (ROLL ARC)
    # =========================================================================
    def _draw_roll_arc(self, p: QPainter, x, y, w, h):
        p.save()
        p.setClipRect(x, y, w, h)

        cx = x + w / 2.0
        cy = y + h * 0.55 # Tâm cung đặt thấp hơn để cung nằm đẹp ở nửa trên
        radius = min(w, h) * 0.42

        # Cung tròn màu trắng mờ ở nửa trên (từ 30° đến 150° hình học)
        rect = QRectF(cx - radius, cy - radius, radius * 2, radius * 2)
        p.setPen(QPen(QColor(255, 255, 255, 160), 2))
        p.setBrush(Qt.NoBrush)
        # Qt drawArc: 0 là 3h, góc vẽ tính theo đơn vị 1/16 độ.
        # Nửa trên từ 30° đến 150°: start = 30 * 16, span = 120 * 16
        p.drawArc(rect, int(30 * 16), int(120 * 16))

        # Các vạch chia góc Roll: 0, ±10, ±20, ±30, ±45, ±60
        TICKS = [
            (0, 10, True),
            (-10, 6, False), (10, 6, False),
            (-20, 6, False), (20, 6, False),
            (-30, 9, True),  (30, 9, True),
            (-45, 9, True),  (45, 9, True),
            (-60, 9, True),  (60, 9, True)
        ]

        font_tick = QFont("Arial", 7, QFont.Bold)
        p.setFont(font_tick)
        fm = QFontMetrics(font_tick)

        for deg, tick_len, has_label in TICKS:
            # 0° roll là đỉnh (90° trong tọa độ cực toán học)
            rad = math.radians(90 - deg)
            r_in = radius
            r_out = radius + tick_len

            p1 = QPointF(cx + r_in * math.cos(rad), cy - r_in * math.sin(rad))
            p2 = QPointF(cx + r_out * math.cos(rad), cy - r_out * math.sin(rad))

            p.setPen(QPen(QColor(255, 255, 255, 220), 2 if has_label else 1))
            p.drawLine(p1, p2)

            if has_label and deg != 0:
                lbl = str(abs(deg))
                r_lbl = radius + tick_len + 10
                lx = cx + r_lbl * math.cos(rad) - fm.width(lbl) / 2
                ly = cy - r_lbl * math.sin(rad) + fm.height() / 2 - 1
                p.setPen(QColor(255, 255, 255))
                p.drawText(int(lx), int(ly), lbl)

        # Mũi tên tam giác đỏ rỗng chỉ đỉnh 0° (đặc trưng của Mission Planner)
        p.setPen(QPen(QColor(255, 30, 30), 2))
        p.setBrush(Qt.NoBrush)
        tri_top_y = cy - radius - 1
        tri = QPolygonF([
            QPointF(cx, tri_top_y),
            QPointF(cx - 7, tri_top_y + 11),
            QPointF(cx + 7, tri_top_y + 11),
            QPointF(cx, tri_top_y)
        ])
        p.drawPolyline(tri)

        # Kim/vạch tam giác trắng xoay theo góc Roll của Drone
        p.save()
        tf = QTransform()
        tf.translate(cx, cy)
        tf.rotate(-self._roll)
        tf.translate(-cx, -cy)
        p.setTransform(tf)

        p.setPen(Qt.NoPen)
        p.setBrush(QColor(255, 255, 255))
        roll_pointer = QPolygonF([
            QPointF(cx, cy - radius),
            QPointF(cx - 6, cy - radius + 10),
            QPointF(cx + 6, cy - radius + 10)
        ])
        p.drawPolygon(roll_pointer)
        p.restore()

        p.restore()

    # =========================================================================
    # 4. BIỂU TƯỢNG MÁY BAY CHỮ V ĐỎ (AIRCRAFT SYMBOL)
    # =========================================================================
    def _draw_aircraft_symbol(self, p: QPainter, x, y, w, h):
        cx = x + w / 2.0
        cy = y + h / 2.0

        # Cánh chữ V ngược đỏ viền đen dày (chuẩn 100% ArduPilot)
        wing_w = min(w, h) * 0.16
        wing_h = wing_w * 0.45
        wing_thick = 4

        p.setPen(QPen(QColor(230, 30, 30), wing_thick, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        # Cánh trái
        p.drawLine(QPointF(cx - wing_w, cy + wing_h), QPointF(cx, cy))
        # Cánh phải
        p.drawLine(QPointF(cx + wing_w, cy + wing_h), QPointF(cx, cy))

        # Điểm chấm tâm màu xanh lá cây hoặc trắng
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(0, 255, 0))
        p.drawEllipse(QPointF(cx, cy), 3, 3)

    # =========================================================================
    # 5. CHỮ TRẠNG THÁI DISARMED / ARMED
    # =========================================================================
    def _draw_flight_status_text(self, p: QPainter, x, y, w, h):
        cx = x + w / 2.0
        cy = y + h / 2.0

        # Chữ DISARMED to ở phía trên tâm máy bay (màu đỏ viền đen)
        text = "ARMED" if self._armed else "DISARMED"
        color = QColor(0, 255, 0) if self._armed else QColor(240, 20, 20)

        font_status = QFont("Arial", 16, QFont.Black)
        p.setFont(font_status)
        fm = QFontMetrics(font_status)

        tw = fm.width(text)
        th = fm.height()
        tx = cx - tw / 2.0
        ty = cy - h * 0.18

        # Vẽ viền bóng đen xung quanh chữ để nổi trên nền trời
        p.setPen(QColor(0, 0, 0, 220))
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                p.drawText(int(tx + dx), int(ty + dy), text)

        p.setPen(color)
        p.drawText(int(tx), int(ty), text)

        # Chế độ bay và vận tốc ở góc dưới trái của HUD (Chữ to, màu đỏ nổi bật)
        fnt_sub = QFont("Arial", 11, QFont.Bold)
        p.setFont(fnt_sub)

        mode_text = f"Mode: {self._mode}"
        gs_text = f"GS: {self._spd:.1f} m/s"

        tx = int(x + w * 0.13 + 4)
        ty_mode = int(y + h - 24)
        ty_gs = int(y + h - 8)

        # Viền bóng đen giúp chữ màu đỏ cực kỳ sắc nét trên cả nền xanh cỏ và nền trời
        p.setPen(QColor(0, 0, 0, 240))
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                p.drawText(tx + dx, ty_mode + dy, mode_text)
                p.drawText(tx + dx, ty_gs + dy, gs_text)

        # Chữ màu đỏ tươi dễ nhận diện
        p.setPen(QColor(255, 45, 45))
        p.drawText(tx, ty_mode, mode_text)
        p.drawText(tx, ty_gs, gs_text)

    # =========================================================================
    # 6. THƯỚC ĐO TỐC ĐỘ BÊN TRÁI (SPEED TAPE)
    # =========================================================================
    def _draw_speed_tape(self, p: QPainter, x, y, w, h):
        p.save()
        p.setClipRect(x, y, w, h)

        # Nền kính mờ bán trong suốt (cho phép nhìn thấy màu trời & màu đất phía sau)
        p.fillRect(QRectF(x, y, w, h), QColor(255, 255, 255, 30))
        # Viền khung màu trắng mờ chuẩn phong cách Mission Planner
        p.setPen(QPen(QColor(255, 255, 255, 140), 1.5))
        p.setBrush(Qt.NoBrush)
        p.drawRect(QRectF(x + 1, y + 1, w - 2, h - 2))

        cy = y + h / 2.0
        px_per_unit = h / 22.0 # 22 m/s trải đều chiều cao

        font_t = QFont("Arial", 9, QFont.Bold)
        p.setFont(font_t)
        fm = QFontMetrics(font_t)

        current_spd = self._spd

        # Vẽ các vạch chia theo giá trị nguyên thế giới thực -> cuộn liên tục mượt, không giật nấc ở mốc .5
        v_start = max(0, int(math.floor(current_spd)) - 15)
        v_end   = int(math.ceil(current_spd)) + 15
        for v in range(v_start, v_end + 1):
            y_pos = cy - (v - current_spd) * px_per_unit
            if y_pos < y + 15 or y_pos > y + h - 10:
                continue

            is_major = (v % 5 == 0)
            tick_len = w * 0.35 if is_major else w * 0.20

            p.setPen(QPen(QColor(255, 255, 255, 220) if is_major else QColor(255, 255, 255, 150), 2 if is_major else 1))
            # Vạch chia từ mép phải hướng vào trong
            p.drawLine(QPointF(x + w, y_pos), QPointF(x + w - tick_len, y_pos))

            if is_major:
                lbl = str(v)
                tw = fm.width(lbl)
                th = fm.height()
                tx = x + 5.0
                ty = y_pos + th / 2.0 - 2.0

                # Ô bóng đen mờ phía sau chữ số giúp đọc rõ cả khi qua nền sáng
                p.fillRect(QRectF(tx - 2.0, y_pos - th / 2.0 + 1.0, tw + 4.0, th - 2.0), QColor(0, 0, 0, 150))
                p.setPen(QColor(255, 255, 255))
                p.drawText(QPointF(tx, ty), lbl)

        # ── Hộp hiển thị giá trị hiện tại (Màu đen đậm, viền trắng, mũi tên chỉ sang phải) ──
        box_h = 28
        box_w = w
        box_y = cy - box_h / 2.0
        arrow_w = 10

        p.setPen(QPen(QColor(255, 255, 255), 2))
        p.setBrush(QColor(0, 0, 0, 245)) # Nền đen đậm đặc trưng ArduPilot
        path = QPainterPath()
        path.moveTo(x, box_y)
        path.lineTo(x + box_w - arrow_w, box_y)
        path.lineTo(x + box_w, cy) # Mũi nhọn hướng sang phải
        path.lineTo(x + box_w - arrow_w, box_y + box_h)
        path.lineTo(x, box_y + box_h)
        path.closeSubpath()
        p.drawPath(path)

        # Chữ giá trị màu trắng to rõ nét (có kèm đơn vị m/s)
        val_str = f"{current_spd:.1f} m/s" if w > 55 else f"{current_spd:.1f}"
        font_box = QFont("Arial", 10, QFont.Bold)
        p.setFont(font_box)
        p.setPen(QColor(255, 255, 255))
        p.drawText(QRectF(x + 2, box_y, box_w - arrow_w, box_h), Qt.AlignCenter, val_str)

        # Nhãn đơn vị ở trên cùng
        p.setFont(QFont("Arial", 8, QFont.Bold))
        p.setPen(QColor(255, 255, 255))
        p.drawText(int(x + 5), int(y + 16), "m/s")

        p.restore()

    # =========================================================================
    # 7. THƯỚC ĐO ĐỘ CAO BÊN PHẢI (ALTITUDE TAPE)
    # =========================================================================
    def _draw_altitude_tape(self, p: QPainter, x, y, w, h):
        p.save()
        p.setClipRect(x, y, w, h)

        # Nền kính mờ bán trong suốt (hòa cùng nền trời & đất)
        p.fillRect(QRectF(x, y, w, h), QColor(255, 255, 255, 30))
        # Viền khung màu trắng mờ
        p.setPen(QPen(QColor(255, 255, 255, 140), 1.5))
        p.setBrush(Qt.NoBrush)
        p.drawRect(QRectF(x, y + 1, w - 2, h - 2))

        cy = y + h / 2.0
        px_per_unit = h / 20.0 # 20 mét trải đều chiều cao

        font_t = QFont("Arial", 9, QFont.Bold)
        p.setFont(font_t)
        fm = QFontMetrics(font_t)

        current_alt = self._alt

        # Vẽ các vạch chia theo giá trị nguyên thế giới thực -> cuộn liên tục mượt, không giật nấc ở mốc .5
        v_start = int(math.floor(current_alt)) - 15
        v_end   = int(math.ceil(current_alt)) + 15
        for v in range(v_start, v_end + 1):
            y_pos = cy - (v - current_alt) * px_per_unit
            if y_pos < y + 15 or y_pos > y + h - 10:
                continue

            is_major = (v % 5 == 0)
            tick_len = w * 0.35 if is_major else w * 0.20

            p.setPen(QPen(QColor(255, 255, 255, 220) if is_major else QColor(255, 255, 255, 150), 2 if is_major else 1))
            # Vạch chia từ mép trái hướng vào trong
            p.drawLine(QPointF(x, y_pos), QPointF(x + tick_len, y_pos))

            if is_major:
                lbl = str(v)
                tw = fm.width(lbl)
                th = fm.height()
                tx = x + tick_len + 4.0
                ty = y_pos + th / 2.0 - 2.0

                # Ô bóng đen mờ phía sau chữ số giúp đọc rõ cả khi trượt qua nền sáng
                p.fillRect(QRectF(tx - 2.0, y_pos - th / 2.0 + 1.0, tw + 4.0, th - 2.0), QColor(0, 0, 0, 150))
                p.setPen(QColor(255, 255, 255))
                p.drawText(QPointF(tx, ty), lbl)

        # ── Hộp hiển thị độ cao hiện tại (Màu đen đậm, viền trắng, mũi tên chỉ sang trái) ──
        box_h = 28
        box_w = w
        box_y = cy - box_h / 2.0
        arrow_w = 10

        p.setPen(QPen(QColor(255, 255, 255), 2))
        p.setBrush(QColor(0, 0, 0, 245)) # Nền đen đậm đặc trưng ArduPilot
        path = QPainterPath()
        path.moveTo(x + arrow_w, box_y)
        path.lineTo(x + box_w, box_y)
        path.lineTo(x + box_w, box_y + box_h)
        path.lineTo(x + arrow_w, box_y + box_h)
        path.lineTo(x, cy) # Mũi tên nhọn hướng sang trái
        path.closeSubpath()
        p.drawPath(path)

        # Chữ giá trị màu trắng to rõ nét (kèm khoảng trắng và chữ m)
        alt_str = f"{current_alt:.1f} m" if w > 55 else f"{current_alt:.1f}"
        font_box = QFont("Arial", 10, QFont.Bold)
        p.setFont(font_box)
        p.setPen(QColor(255, 255, 255))
        p.drawText(QRectF(x + arrow_w, box_y, box_w - arrow_w - 2, box_h), Qt.AlignCenter, alt_str)

        # Nhãn đơn vị ở trên cùng
        p.setFont(QFont("Arial", 8, QFont.Bold))
        p.setPen(QColor(255, 255, 255))
        p.drawText(int(x + w - 18), int(y + 16), "m")

        p.restore()



    # =========================================================================
    # 8. DẢI LA BÀN TRÊN CÙNG (HEADING RIBBON TAPE)
    # =========================================================================
    def _draw_heading_tape(self, p: QPainter, x, y, w, h):
        p.save()
        p.setClipRect(x, y, w, h)

        # Nền xanh xám bán trong suốt
        p.fillRect(QRectF(x, y, w, h), QColor(15, 25, 45, 230))
        p.setPen(QPen(QColor(255, 255, 255, 100), 1))
        p.drawLine(x, y + h - 1, x + w, y + h - 1)

        cx = x + w / 2.0
        px_per_deg = 3.5 # Độ dãn của dải la bàn

        CARDINALS = {
            0: "N", 45: "NE", 90: "E", 135: "SE",
            180: "S", 225: "SW", 270: "W", 315: "NW"
        }

        font_card = QFont("Arial", 8, QFont.Bold)
        font_deg = QFont("Arial", 7)

        # Vẽ theo góc nguyên thực tế trong phạm vi ±65° -> cuộn dải la bàn mượt liên tục
        yaw_norm = self._yaw % 360.0
        deg_start = int(math.floor(yaw_norm)) - 65
        deg_end   = int(math.ceil(yaw_norm)) + 65
        for deg_raw in range(deg_start, deg_end + 1):
            deg_int = deg_raw % 360
            if deg_int % 5 != 0:
                continue
            px = cx + (deg_raw - yaw_norm) * px_per_deg

            if px < x or px > x + w:
                continue

            if deg_int in CARDINALS:
                p.setPen(QPen(QColor(255, 255, 255), 2))
                p.drawLine(QPointF(px, y + 2), QPointF(px, y + h - 8))
                lbl = CARDINALS[deg_int]
                p.setFont(font_card)
                fm = QFontMetrics(font_card)
                p.setPen(QColor(255, 255, 255))
                p.drawText(QPointF(px - fm.width(lbl) / 2.0, y + h - 2.0), lbl)
            elif deg_int % 15 == 0:
                p.setPen(QPen(QColor(200, 220, 240), 1.5))
                p.drawLine(QPointF(px, y + 4), QPointF(px, y + h - 9))
                lbl = str(deg_int)
                p.setFont(font_deg)
                fm = QFontMetrics(font_deg)
                p.setPen(QColor(180, 205, 230))
                p.drawText(QPointF(px - fm.width(lbl) / 2.0, y + h - 2.0), lbl)
            else:
                p.setPen(QPen(QColor(120, 145, 180), 1))
                p.drawLine(QPointF(px, y + 8), QPointF(px, y + h - 11))

        # Khung chữ nhật màu trắng ở chính giữa hiển thị góc độ hiện tại (như Mission Planner)
        box_w = 34
        box_h = h - 4
        bx = cx - box_w / 2.0
        by = y + 2

        p.setPen(QPen(QColor(0, 0, 0), 1))
        p.setBrush(QColor(255, 255, 255))
        p.drawRoundedRect(QRectF(bx, by, box_w, box_h), 2, 2)

        p.setFont(QFont("Arial", 9, QFont.Bold))
        p.setPen(QColor(0, 0, 0))
        p.drawText(QRectF(bx, by, box_w, box_h), Qt.AlignCenter, f"{int(round(yaw_norm)) % 360}")

        p.restore()
