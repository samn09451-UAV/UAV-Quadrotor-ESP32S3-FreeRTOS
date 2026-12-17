# Thiết kế và chế tạo mạch điều khiển bay Quadrotor trên ESP32-S3 sử dụng FreeRTOS

> **Đồ án Tốt nghiệp Kỹ sư Kỹ thuật Hàng không — Học viện Hàng không Việt Nam (VAA)**
> - **Sinh viên thực hiện:** Nguyễn Nhàn Nhân Sâm (MSSV: 2331530020)
> - **Giảng viên hướng dẫn:** ThS. Phương Hữu Công
> - **Kho lưu trữ:** Riêng tư (Private) — Phục vụ lưu trữ mã nguồn và kiểm chứng Hội đồng ĐATN.

---

## 1. Tổng quan hệ thống

Kho lưu trữ này chứa toàn bộ mã nguồn phần mềm nhúng, cầu nối vô tuyến, phần mềm trạm mặt đất (GCS), tiện ích hiển thị trên tay cầm điều khiển và bộ công cụ mô phỏng/kiểm thử cho hệ thống **UAV bốn cánh quay (Quadrotor)** tự thiết kế chạy trên vi điều khiển **ESP32-S3-N16R8** (lõi kép, **FreeRTOS 500 Hz**).

### Các thành phần chính
- **Mạch điều khiển bay (ESP32-S3-N16R8, C++/FreeRTOS):**
  - Vòng điều khiển thái độ & động cơ chạy cố định ở **500 Hz (chu kỳ 2,000 ms)** trên Core 1; các tác vụ cảm biến và truyền thông không đồng bộ chạy trên Core 0.
  - Hòa trộn đa cảm biến: IMU **ICM-20602** (SPI), áp kế **BMP388** (I2C), la bàn số **QMC5883P** (I2C), cảm biến đo khoảng cách laser **MT-06** (UART), định vị vệ tinh **u-blox M10 / BZ-251** (UART UBX).
  - Bộ ước lượng: **ES-EKF** ước lượng thái độ Quaternion, **Kalman 2D** kết hợp laser MT-06 & áp kế BMP388 ước lượng độ cao/vận tốc đứng, **Kalman 2D** ước lượng vị trí/vận tốc ngang GPS–IMU.
  - 4 chế độ bay hoàn chỉnh: **Tự cân bằng (`STABILIZE`)**, **Giữ độ cao (`ALTHOLD`)**, **Giữ vị trí GPS (`POSHOLD`)**, và **Bay tự động theo lộ trình 6 điểm GPS & tự hạ cánh về Home (`AUTO`)**.
- **Cầu nối vô tuyến mặt đất (ESP32-C3):** Truyền nhận hai chiều giao thức **ESP-NOW 2,4 GHz** giữa UAV và máy tính qua cổng USB-Serial.
- **Phần mềm Trạm mặt đất (`App_Drone_GCS`, Python/PyQt5):** Giao diện 6 thẻ (Bay & HUD, Hiệu chuẩn & Cấu hình, Tinh chỉnh PID, Lập kế hoạch bay GPS, Giám sát giữ vị trí, Đồ thị thời gian thực) kèm tự động ghi nhật ký CSV.
- **Tiện ích tay cầm điều khiển (`RadioMaster_TX15_Widget`, EdgeTX Lua):** Hiển thị HUD đường chân trời nhân tạo, chế độ bay, điện áp pin, số vệ tinh và chất lượng liên kết **CRSF/ExpressLRS** trực tiếp trên màn hình tay cầm **RadioMaster TX15**.

---

## 2. Cấu trúc thư mục

```text
FC_esp32_s3/
├── FC_esp32_s3.ino                 # Điểm vào chính của chương trình nhúng ESP32-S3
├── src/                            # Mã nguồn lõi bộ điều khiển bay (C++/FreeRTOS)
│   ├── config/                     # Định nghĩa chân GPIO, hằng số và cấu hình mặc định
│   ├── sensors/                    # Driver ICM-20602, BMP388, QMC5883P, GPS UBX, Laser MT-06
│   ├── estimation/                 # Bộ lọc ES-EKF thái độ, Kalman độ cao 2D, ước lượng vị trí
│   ├── control/                    # PID phân tầng (góc – tốc độ góc), trộn motor, các chế độ bay
│   │   └── modes/                  # ModeStabilize, ModeAltHold, ModePosHold
│   ├── mission/                    # Máy trạng thái bay tự động theo lộ trình GPS & bảo vệ an toàn
│   ├── drivers/                    # Thu phát tay cầm CRSF/ELRS và truyền thông ESP-NOW
│   └── system/                     # Phân bổ tác vụ FreeRTOS 2 lõi, hiệu chuẩn, lưu tham số Flash
├── Code_GCS_Laptop/GCS_Main/       # Firmware cầu nối USB ↔ ESP-NOW cho ESP32-C3
├── App_Drone_GCS/                  # Phần mềm Trạm mặt đất PyQt5 (6 thẻ, bản đồ Leaflet, logger CSV)
├── RadioMaster_TX15_Widget/        # Script Lua hiển thị HUD/PFD trên tay cầm RadioMaster TX15
├── Test_RTOS_500Hz/                # Chương trình đo thực nghiệm chu kỳ vòng lặp RTOS 500 Hz
├── Simulation_AutoMission_GUI/     # Bộ kiểm thử C++ máy trạng thái bay tự động & mô phỏng GUI
├── Simulation_PosHold_GUI/         # Mô phỏng thuật toán giữ vị trí GPS
├── Simulation_Position_GUI/        # Mô phỏng ước lượng vị trí
├── Test_*/                         # Các bộ mã kiểm thử độc lập từng cảm biến và bộ lọc EKF
└── analysis/                       # Kịch bản Python phân tích nhật ký bay CSV & vẽ biểu đồ Chương 4
```

---

## 3. Dữ liệu thực nghiệm & Bản vẽ 3D (Google Drive)

Các tệp dung lượng lớn (video bay thử nghiệm 4 chế độ `Clip_DATN_Ver(3).mp4`, toàn bộ 436 tệp nhật ký bay CSV `flight_logs`, và bộ bản vẽ lắp ráp 3D SolidWorks `Assem15.SLDASM` + tệp in 3D `.STL`) được lưu trữ trong thư mục Google Drive đính kèm tại phần **Phụ lục** của báo cáo ĐATN.
