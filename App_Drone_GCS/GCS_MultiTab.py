import sys
import os

# Đảm bảo thư mục hiện tại nằm trong sys.path để import các mô-đun
current_dir = os.path.dirname(os.path.abspath(__file__))
if current_dir not in sys.path:
    sys.path.append(current_dir)

# =============================================================================
# 1. BẮT BUỘC KHỞI TẠO QAPPLICATION ĐẦU TIÊN
# =============================================================================
# Trong PyQt5, khi nhúng QWebEngineView hiển thị bản đồ, việc gán thuộc tính 
# chia sẻ OpenGL Context (AA_ShareOpenGLContexts) phải được thực hiện TRƯỚC khi 
# đối tượng QApplication và bất kỳ QWebEngineView nào được khởi tạo hoặc import.
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QApplication

QApplication.setAttribute(Qt.AA_ShareOpenGLContexts)
if not QApplication.instance():
    app = QApplication(sys.argv)
else:
    app = QApplication.instance()

# =============================================================================
# 2. SAU ĐÓ MỚI IMPORT CÁC THƯ VIỆN KHÁC VÀ KHỞI CHẠY ỨNG DỤNG
# =============================================================================
from gcs_modules.giao_dien_chinh import GiaoDienChinhGCS

if __name__ == '__main__':
    # Khởi tạo và hiển thị cửa sổ chính của GCS
    window = GiaoDienChinhGCS()
    window.show()
    
    # Bắt đầu vòng lặp sự kiện chính của ứng dụng PyQt5
    sys.exit(app.exec_())