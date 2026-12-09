# -*- coding: utf-8 -*-
"""
@file    : core/pid.py
@brief   : Bộ điều khiển PID rời rạc tích hợp Anti-Windup và bộ lọc thông thấp
           cho khâu đạo hàm D (Chuyển đổi từ pid.h và pid.c)
"""

# Hệ số lọc thông thấp cho khâu vi phân (0.25 giúp làm mịn nhiễu lấy mẫu ToF 33-50ms)
PID_D_FILTER_ALPHA: float = 0.25


class PIDController:
    """Lớp đối tượng đại diện cho một bộ điều khiển PID (thay cho struct PID_Controller trong C)."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        out_min: float,
        out_max: float,
    ) -> None:
        """Hàm khởi tạo cấu hình bộ điều khiển PID (tương đương hàm PID_Init trong C)."""
        self.kp: float = kp
        self.ki: float = ki
        self.kd: float = kd
        self.out_min: float = out_min
        self.out_max: float = out_max

        # Giới hạn thành phần I đóng góp tối đa 40% công suất đầu ra để tránh vọt lố (Anti-windup)
        self.i_term_max: float = out_max * 0.4

        # Khởi tạo các biến trạng thái nội bộ của bộ PID
        self.prev_error: float = 0.0
        self.integral: float = 0.0
        self.d_filtered: float = 0.0
        self.is_first_run: bool = True

        self.reset()

    def reset(self) -> None:
        """Xóa trạng thái tích phân và sai số về 0 (tương đương hàm PID_Reset trong C)."""
        self.prev_error = 0.0
        self.integral = 0.0
        self.d_filtered = 0.0
        self.is_first_run = True

    def compute(self, setpoint: float, measured: float, dt: float) -> float:
        """Cập nhật và tính toán đầu ra PID theo chu kỳ dt giây (tương đương PID_Compute trong C)."""
        if dt <= 0.0:
            return 0.0

        # 1. Tính sai số hiện tại giữa giá trị đặt (setpoint) và giá trị đo được (measured)
        error: float = setpoint - measured

        # 2. Thành phần Tỷ lệ (Proportional - P)
        p_out: float = self.kp * error

        # 3. Thành phần Tích phân (Integral - I) có chống bão hòa Anti-Windup
        i_out: float = 0.0
        if self.ki > 0.0:
            self.integral += error * dt
            i_out = self.ki * self.integral

            if i_out > self.i_term_max:
                i_out = self.i_term_max
                self.integral = i_out / self.ki
            elif i_out < -self.i_term_max:
                i_out = -self.i_term_max
                self.integral = -self.i_term_max / self.ki
        else:
            self.integral = 0.0

        # 4. Thành phần Đạo hàm (Derivative - D) có bộ lọc thông thấp (Low-pass Filter)
        d_out: float = 0.0
        if self.kd > 0.0:
            if self.is_first_run:
                self.prev_error = error
                self.d_filtered = 0.0
                self.is_first_run = False
            else:
                d_raw: float = (error - self.prev_error) / dt
                # Lọc thông thấp bậc 1 (EMA) triệt tiêu xung nhọn do cảm biến ToF trễ nhịp cập nhật
                self.d_filtered = (
                    (PID_D_FILTER_ALPHA * d_raw)
                    + ((1.0 - PID_D_FILTER_ALPHA) * self.d_filtered)
                )
            d_out = self.kd * self.d_filtered

        # 5. Tổng hợp 3 khâu P-I-D và giới hạn đầu ra (Output Clamping)
        output: float = p_out + i_out + d_out

        if output > self.out_max:
            output = self.out_max
        elif output < self.out_min:
            output = self.out_min

        self.prev_error = error
        return output
