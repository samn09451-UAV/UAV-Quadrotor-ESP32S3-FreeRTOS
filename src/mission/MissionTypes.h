#ifndef MISSION_TYPES_H
#define MISSION_TYPES_H

#include <Arduino.h>

// =============================================================================
//               HỆ THỐNG KIỂU DỮ LIỆU & ĐỊNH NGHĨA AUTO MISSION
// =============================================================================

// 8 Trạng thái tiêu chuẩn của Máy trạng thái Bay Tự Động (Mission FSM)
enum class MissionState : uint8_t {
    STANDBY       = 0, // Case 0: Chờ dưới đất, kiểm tra an toàn GPS/Kalman & lệnh Ch8
    TAKEOFF       = 1, // Case 1: Tự động cất cánh thẳng đứng lên độ cao mục tiêu
    ALIGN_HEADING = 2, // Case 2: Đứng yên tại chỗ, xoay mũi hướng về Waypoint mục tiêu
    FLY_TO_WP     = 3, // Case 3: Bay hành trình tới tọa độ (North, East, Alt) của Waypoint
    HOLD_AT_WP    = 4, // Case 4: Khóa cứng vị trí tại Waypoint và đếm lùi thời gian dừng
    RETURN_HOME   = 5, // Case 5: Tự động quay về tọa độ gốc Home (0.0m, 0.0m)
    LANDING       = 6, // Case 6: Hạ cánh thẳng đứng êm ái (-0.30 m/s) & phát hiện chạm đất kép
    LANDED        = 7  // Case 7: Đã tiếp đất an toàn, khóa ga sàn (1060us), chờ phi công
};

// 5 Hành vi độc lập do GCS chỉ định (Action-Driven Modularization)
enum class WaypointAction : uint8_t {
    ACTION_TAKEOFF     = 0, // Cất cánh lên độ cao quy định
    ACTION_WAYPOINT    = 1, // Bay hành trình đến điểm (phanh dập quán tính rồi đi tiếp nếu stayTime=0)
    ACTION_HOLD        = 2, // Bay đến và dừng lại giữ vị trí (thực hiện tác vụ chụp ảnh/trinh sát)
    ACTION_RETURN_HOME = 3, // Bay về tọa độ gốc Home (0.0m, 0.0m)
    ACTION_LAND        = 4  // Hạ cánh tại vị trí chỉ định
};

// Cấu trúc 1 Điểm mục tiêu (Căn chỉnh tự nhiên 24 bytes trên kiến trúc Xtensa LX7 32-bit, chuẩn WGS-84 MAVLink)
struct MissionWaypoint {
    uint8_t action;             // 1 byte: Hành vi độc lập (WaypointAction)
    uint8_t reserved[3];        // 3 bytes: Căn chỉnh bộ nhớ 4-byte tự nhiên (Memory Alignment)
    int32_t lat_e7;             // 4 bytes: Vĩ độ WGS-84 tuyệt đối (* 1e7)
    int32_t lon_e7;             // 4 bytes: Kinh độ WGS-84 tuyệt đối (* 1e7)
    float   alt_m;              // 4 bytes: Độ cao mục tiêu so với Home (m)
    float   stayTime_s;         // 4 bytes: Thời gian dừng tại chỗ (s) (0.0s cho lướt qua, >0s cho dừng giữ)
    float   acceptanceRadius_m; // 4 bytes: Bán kính chấp nhận đến đích (m)
}; // Tổng kích thước: Đúng 24 bytes (50 WP x 24 = 1200 bytes tĩnh trong .bss)

#endif // MISSION_TYPES_H
