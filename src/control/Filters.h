#ifndef FILTERS_H
#define FILTERS_H

#include <Arduino.h>

// Bộ lọc thông thấp bậc một PT1 (Low-Pass Filter PT1)
// Tác dụng: giảm nhiễu tín hiệu tần số cao từ động cơ, làm phẳng dữ liệu trước khi đưa vào PID
class LowPassFilterPT1 {
private:
    float _output;     // Giá trị tín hiệu sau khi lọc
    float _alpha;      // Hệ số lọc alpha trong khoảng (0, 1]
    bool _initialized; // Cờ đánh dấu mẫu khởi tạo đầu tiên

public:
    LowPassFilterPT1() : _output(0.0f), _alpha(1.0f), _initialized(false) {}

    // Cập nhật hệ số alpha theo tần số cắt (cutoff_freq) và chu kỳ dt
    void setCutoffFrequency(float cutoff_freq, float dt) {
        if (cutoff_freq <= 0.0f) {
            _alpha = 1.0f;
            return;
        }
        float rc = 1.0f / (2.0f * PI * cutoff_freq);
        _alpha = dt / (rc + dt);
    }

    // Tính toán mẫu lọc mới: output = alpha * input + (1 - alpha) * output_cũ
    float update(float input) {
        if (!_initialized) {
            _output = input;
            _initialized = true;
            return _output;
        }
        _output = _alpha * input + (1.0f - _alpha) * _output;
        return _output;
    }

    // Đặt lại bộ lọc về giá trị ban đầu
    void reset(float value = 0.0f) {
        _output = value;
        _initialized = false;
    }
};

#endif // FILTERS_H
