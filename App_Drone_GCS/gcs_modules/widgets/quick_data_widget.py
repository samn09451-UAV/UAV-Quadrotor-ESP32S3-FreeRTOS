"""
==============================================================================
quick_data_widget.py — Bảng thông số bay nhanh (Quick Data Panel)
Mô phỏng 100% bảng hiển thị 6 ô số to kiểu ArduPilot Mission Planner (Hình 4).
==============================================================================
"""
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QGridLayout, QLabel, QFrame
)


class QuickDataBox(QFrame):
    """Một ô hiển thị thông số: Nhãn nhỏ ở trên, số to ở dưới."""
    def __init__(self, title: str, color_hex: str, parent=None):
        super().__init__(parent)
        self.setFrameShape(QFrame.StyledPanel)
        self.setStyleSheet("""
            QFrame {
                background-color: #212328;
                border: 1px solid #2d3139;
                border-radius: 4px;
            }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(2)

        # Nhãn tên thông số (Màu trắng sáng, chữ to hơn và in đậm rõ nét)
        self.lbl_title = QLabel(title)
        self.lbl_title.setAlignment(Qt.AlignCenter)
        self.lbl_title.setStyleSheet("""
            color: #ffffff;
            font-size: 13px;
            font-weight: bold;
            font-family: 'Segoe UI', Arial, sans-serif;
            background: transparent;
            border: none;
        """)

        # Giá trị số to nổi bật (màu sắc đặc trưng của Mission Planner)
        self.lbl_val = QLabel("0.00")
        self.lbl_val.setAlignment(Qt.AlignCenter)
        self.lbl_val.setStyleSheet(f"""
            color: {color_hex};
            font-size: 28px;
            font-weight: bold;
            font-family: 'Segoe UI', Arial, sans-serif;
            background: transparent;
            border: none;
        """)

        layout.addWidget(self.lbl_title)
        layout.addWidget(self.lbl_val)

    def set_value(self, val_str: str):
        self.lbl_val.setText(val_str)


class QuickDataWidget(QWidget):
    """
    Bảng 6 ô thông số bay nhanh (2 cột x 3 hàng) chuẩn Mission Planner:
      - Hàng 1: Altitude (m)          | GroundSpeed (m/s)
      - Hàng 2: Roll (deg)            | Yaw (deg)
      - Hàng 3: Vertical Speed (m/s)  | Pitch (deg)
    """
    def __init__(self, parent=None):
        super().__init__(parent)
        self.init_ui()

    def init_ui(self):
        grid = QGridLayout(self)
        grid.setContentsMargins(2, 2, 2, 2)
        grid.setSpacing(6)

        # 6 Ô số liệu với màu sắc lấy chuẩn từ ảnh 4 Mission Planner của bạn
        # 1. Altitude: Tím nhạt #c3a6ff
        self.box_alt = QuickDataBox("Altitude (m)", "#c3a6ff")
        # 2. GroundSpeed: Cam đất #f6ad7b
        self.box_speed = QuickDataBox("GroundSpeed (m/s)", "#f6ad7b")
        # 3. Roll: Hồng đào #f68b88
        self.box_roll = QuickDataBox("Roll (deg)", "#f68b88")
        # 4. Yaw: Xanh ngọc lục bảo #54e38e
        self.box_yaw = QuickDataBox("Yaw (deg)", "#54e38e")
        # 5. Vertical Speed: Vàng chanh #fff176
        self.box_vspeed = QuickDataBox("Vertical Speed (m/s)", "#fff176")
        # 6. Pitch: Xanh lơ cyan #4dd0e1
        self.box_pitch = QuickDataBox("Pitch (deg)", "#4dd0e1")

        # Bố trí vào lưới 2 cột x 3 hàng
        grid.addWidget(self.box_alt,    0, 0)
        grid.addWidget(self.box_speed,  0, 1)

        grid.addWidget(self.box_roll,   1, 0)
        grid.addWidget(self.box_yaw,    1, 1)

        grid.addWidget(self.box_vspeed, 2, 0)
        grid.addWidget(self.box_pitch,  2, 1)

    def update_data(self, alt: float = 0.0, speed: float = 0.0,
                    roll: float = 0.0, yaw: float = 0.0,
                    vspeed: float = 0.0, pitch: float = 0.0):
        """Cập nhật giá trị hiển thị dạng 0.00 chuẩn xác."""
        self.box_alt.set_value(f"{alt:.2f}")
        self.box_speed.set_value(f"{speed:.2f}")
        self.box_roll.set_value(f"{roll:.2f}")
        self.box_yaw.set_value(f"{yaw:.2f}")
        self.box_vspeed.set_value(f"{vspeed:.2f}")
        self.box_pitch.set_value(f"{pitch:.2f}")
