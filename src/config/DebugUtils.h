#ifndef DEBUG_UTILS_H
#define DEBUG_UTILS_H

#include <Arduino.h>

// ==========================================
// CẤU HÌNH DEBUG CHUNG CHO TOÀN HỆ THỐNG
// ==========================================
#define DEBUG_MODE 1

#if DEBUG_MODE
  #define DEBUG_PRINT(x) Serial.print(x)
  #define DEBUG_PRINTLN(x) Serial.println(x)
  
  // THÊM DÒNG NÀY ĐỂ HỖ TRỢ IN FORMAT (DEBUG_PRINTF)
  #define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__) 
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  
  // THÊM DÒNG NÀY ĐỂ XÓA LỆNH IN FORMAT KHI TẮT DEBUG
  #define DEBUG_PRINTF(...) 
#endif

#endif // DEBUG_UTILS_H
