import serial.tools.list_ports
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import QWidget, QHBoxLayout, QVBoxLayout, QGroupBox, QComboBox, QPushButton, QLabel, QMessageBox
from PyQt5.QtGui import QFont

class ThanhTrangThai(QWidget):
    """
    Thành phần giao diện quản lý Kết Nối Serial (GCS Connection)
    và hiển thị Trạng Thái Hệ Thống (Trực quan hóa chế độ ARM, Chế độ bay, kết nối).
    """
    # Tín hiệu phát đi khi nút KẾT NỐI/NGẮT KẾT NỐI được nhấn
    connect_toggled = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.init_ui()
        self.refresh_ports()

    def init_ui(self):
        # Layout dàn hàng ngang cho thanh trạng thái đầu trang
        main_layout = QHBoxLayout(self)
        main_layout.setContentsMargins(0, 0, 0, 0)

        # =====================================================================
        # 1. KHU VỰC ĐIỀU KHIỂN KẾT NỐI (COM Port & Kết Nối)
        # =====================================================================
        conn_group = QGroupBox("KẾT NỐI GCS")
        conn_layout = QHBoxLayout()
        
        # Hộp chọn cổng COM
        self.port_combo = QComboBox()
        
        # Nút quét lại danh sách cổng COM (refresh)
        self.btn_refresh = QPushButton("🔄")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        
        # Nút kết nối / ngắt kết nối chính
        self.btn_connect = QPushButton("KẾT NỐI")
        self.btn_connect.clicked.connect(self.connect_toggled.emit)
        
        conn_layout.addWidget(self.port_combo)
        conn_layout.addWidget(self.btn_refresh)
        conn_layout.addWidget(self.btn_connect)
        conn_group.setLayout(conn_layout)

        # =====================================================================
        # 2. KHU VỰC HIỂN THỊ TRẠNG THÁI DRONE (HUD Trạng Thái)
        # =====================================================================
        status_group = QGroupBox("TRẠNG THÁI HỆ THỐNG")
        status_layout = QHBoxLayout()
        
        # Trạng thái kết nối Serial (Kết nối thành công hay chưa)
        conn_status_widget = QWidget()
        conn_status_layout = QVBoxLayout(conn_status_widget)
        conn_status_layout.setContentsMargins(0, 0, 0, 0)
        self.lbl_status = QLabel("CHƯA KẾT NỐI")
        self.lbl_status.setFont(QFont("Arial", 11, QFont.Bold))
        self.lbl_status.setAlignment(Qt.AlignCenter)
        self.lbl_status.setStyleSheet("color: #aaaaaa;")
        conn_status_layout.addWidget(self.lbl_status)
        
        # Trạng thái khóa động cơ (ARMED / DISARMED)
        self.lbl_arm = QLabel("DISARMED (ĐÃ KHÓA)")
        self.lbl_arm.setFont(QFont("Arial", 12, QFont.Bold))
        self.lbl_arm.setAlignment(Qt.AlignCenter)
        self.lbl_arm.setStyleSheet("background-color: #252525; color: #555555; border: 1px solid #444; padding: 5px; border-radius: 5px;")
        
        # Chế độ bay hiện tại (STABILIZE, ALTITUDE HOLD,...)
        self.lbl_mode = QLabel("STABILIZE")
        self.lbl_mode.setFont(QFont("Arial", 12, QFont.Bold))
        self.lbl_mode.setAlignment(Qt.AlignCenter)
        self.lbl_mode.setStyleSheet("background-color: #252525; color: #00ffcc; border: 1px solid #444; padding: 5px; border-radius: 5px;")
        
        status_layout.addWidget(conn_status_widget, 1)
        status_layout.addWidget(self.lbl_arm, 1)
        status_layout.addWidget(self.lbl_mode, 1)
        status_group.setLayout(status_layout)

        # Dàn tỷ lệ rộng 1:2 giữa cụm Kết nối và cụm Trạng thái hệ thống
        main_layout.addWidget(conn_group, 1)
        main_layout.addWidget(status_group, 2)

    def refresh_ports(self):
        """Quét lại tất cả các cổng COM có sẵn trên PC và cập nhật vào Combobox."""
        self.port_combo.clear()
        ports = serial.tools.list_ports.comports()
        for port in ports:
            self.port_combo.addItem(port.device)

    def get_selected_port(self):
        """Trả về cổng COM đang được chọn."""
        return self.port_combo.currentText()

    def set_connection_status(self, text, style):
        """Cập nhật văn bản hiển thị và kiểu CSS cho nhãn Trạng thái kết nối."""
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet(style)

    def set_arm_status(self, text, style):
        """Cập nhật văn bản hiển thị và kiểu CSS cho nhãn ARMED/DISARMED."""
        self.lbl_arm.setText(text)
        self.lbl_arm.setStyleSheet(style)

    def set_flight_mode(self, text, style):
        """Cập nhật văn bản hiển thị và kiểu CSS cho nhãn Chế độ bay."""
        self.lbl_mode.setText(text)
        self.lbl_mode.setStyleSheet(style)

    def set_connect_button_text(self, text, style):
        """Cập nhật nhãn nút KẾT NỐI/NGẮT KẾT NỐI."""
        self.btn_connect.setText(text)
        self.btn_connect.setStyleSheet(style)
