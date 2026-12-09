# -*- coding: utf-8 -*-
"""
@file    : core/sensor_fusion.py
@brief   : Hợp nhất cảm biến ToF VL53L0X, IMU MPU6500 Gyro-Z và Encoder 2 bánh xe
           để nhận diện tường, tính sai số tim đường và góc xoay chuẩn xác
           (Chuyển đổi từ sensor_fusion.h và sensor_fusion.c)
"""

from dataclasses import dataclass
from typing import Any, Optional

from core.config import (
    MAX_WALL_ERROR_CLAMP,
    RAD_TO_DEG,
    TARGET_DIAG_DIST,
    WALL_DIAG_THRESHOLD,
    WALL_FRONT_THRESHOLD,
    WHEEL_TRACK_MM,
)


# 1. CÁC HẰNG SỐ LỌC NHIỄU & HÌNH HỌC CẢM BIẾN (TƯƠNG ĐƯƠNG sensor_fusion.c)

COS_45_DEG: float = 0.7071
ERROR_DEADBAND_MM: float = 1.5

# Khóa cập nhật tường bên và ngắt PID vách ngay khi tiến sát vách trước (<= 135mm)
FRONT_WALL_LOCK_PID_MM: float = 135.0
SIDE_WALL_SCAN_MAX_MM: float = 95.0

# Giới hạn kéo xe VỀ PHÍA tường đơn ở ngã ba (chống hiện tượng xe bị hút vào góc mở)
MAX_CORNER_PULL_MM: float = 10.0

# Bộ lọc xác nhận tường trước (chống xung nhiễu 1 khung hình dọc hành lang dài)
FRONT_STEREO_MAX_DIFF_MM: float = 55.0
FRONT_CONFIRM_FRAMES: int = 2


# 2. CẤU TRÚC DỮ LIỆU ĐẦU RA SAU KHI HỢP NHẤT (TƯƠNG ĐƯƠNG SensorFusion_Data)

@dataclass
class SensorFusionData:
    """Cấu trúc lưu trữ toàn bộ trạng thái tường, sai số lệch tâm và góc xoay đã hợp nhất."""

    wall_left: bool = False
    wall_front: bool = False
    wall_right: bool = False
    wall_error: float = 0.0
    front_dist: float = 999.0
    front_diff: float = 0.0
    front_l: float = 999.0
    front_r: float = 999.0
    diag_l: float = 999.0
    diag_r: float = 999.0
    fused_angle: float = 0.0


def _median3(a: float, b: float, c: float) -> float:
    """Hàm tìm giá trị trung vị của 3 số thực (tương đương hàm static Median3 trong C)."""
    if a > b:
        a, b = b, a
    if b > c:
        b, c = c, b
    if a > b:
        a, b = b, a
    return b


# 3. LỚP XỬ LÝ HỢP NHẤT CẢM BIẾN (TƯƠNG ĐƯƠNG MODULE sensor_fusion.c)

class SensorFusion:
    """Lớp thực hiện lọc nhiễu cảm biến ToF, tính sai số tim hành lang và hợp nhất góc xoay."""

    def __init__(self) -> None:
        """Khởi tạo bộ hợp nhất cảm biến và đặt toàn bộ bộ đệm về trạng thái sạch ban đầu."""
        self.data: SensorFusionData = SensorFusionData()
        self._prev_dist_l: float = 0.0
        self._prev_dist_r: float = 0.0

        # Bộ đệm vòng 3 mẫu cho bộ lọc trung vị (Median-3) của 2 mắt laser phía trước FL & FR
        self._fl_hist: list[float] = [999.0, 999.0, 999.0]
        self._fr_hist: list[float] = [999.0, 999.0, 999.0]
        self._front_hist_idx: int = 0
        self._front_wall_confirm_cnt: int = 0
        self._last_mpu_ref: Optional[Any] = None

        self.init()

    def init(self) -> None:
        """Đặt lại toàn bộ dữ liệu hợp nhất và bộ đệm lọc về giá trị mặc định (SensorFusion_Init)."""
        self.data.wall_left = False
        self.data.wall_front = False
        self.data.wall_right = False
        self.data.wall_error = 0.0
        self.data.front_dist = 999.0
        self.data.front_diff = 0.0
        self.data.front_l = 999.0
        self.data.front_r = 999.0
        self.data.diag_l = 999.0
        self.data.diag_r = 999.0
        self.data.fused_angle = 0.0

        for i in range(3):
            self._fl_hist[i] = 999.0
            self._fr_hist[i] = 999.0

        self._front_hist_idx = 0
        self._front_wall_confirm_cnt = 0

        self.reset_encoders()

    def reset_encoders(self) -> None:
        """Đặt lại mốc quãng đường Encoder tham chiếu về 0 (tương đương SensorFusion_ResetEncoders)."""
        self._prev_dist_l = 0.0
        self._prev_dist_r = 0.0

    def reset_angle(self, mpu_data: Optional[Any] = None) -> None:
        """Đặt lại góc xoay hợp nhất và góc Yaw của IMU về 0 độ (tương đương SensorFusion_ResetAngle)."""
        self.data.fused_angle = 0.0
        target_mpu = mpu_data if mpu_data is not None else self._last_mpu_ref
        if target_mpu is not None and hasattr(target_mpu, "yaw_angle"):
            target_mpu.yaw_angle = 0.0

    def get_data(self) -> SensorFusionData:
        """Trả về cấu trúc dữ liệu hợp nhất hiện tại (tương đương SensorFusion_GetData)."""
        return self.data

    def update(
        self,
        vl_data: Optional[Any],
        mpu_data: Optional[Any],
        dist_l_mm: float,
        dist_r_mm: float,
        dt: float,
    ) -> SensorFusionData:
        """
        Cập nhật thuật toán hợp nhất cảm biến mỗi chu kỳ 10ms (tương đương SensorFusion_Update).
        """
        if vl_data is None:
            return self.data

        if mpu_data is not None:
            self._last_mpu_ref = mpu_data

        # Đọc giá trị khoảng cách thô (mm) từ 4 mắt laser VL53L0X
        raw_fl: float = float(vl_data.front_l)
        raw_fr: float = float(vl_data.front_r)
        diag_l: float = float(vl_data.diag_l)
        diag_r: float = float(vl_data.diag_r)

        # Lọc trung vị 3 mẫu loại bỏ xung nhiễu 1 khung hình (1mm, 26mm, 59mm, 8190...)
        self._fl_hist[self._front_hist_idx] = (
            raw_fl if (4.0 < raw_fl < 2000.0) else 999.0
        )
        self._fr_hist[self._front_hist_idx] = (
            raw_fr if (4.0 < raw_fr < 2000.0) else 999.0
        )
        self._front_hist_idx = (self._front_hist_idx + 1) % 3

        front_l: float = _median3(
            self._fl_hist[0], self._fl_hist[1], self._fl_hist[2]
        )
        front_r: float = _median3(
            self._fr_hist[0], self._fr_hist[1], self._fr_hist[2]
        )

        self.data.front_l = front_l
        self.data.front_r = front_r
        self.data.diag_l = diag_l
        self.data.diag_r = diag_r


        # 1. NHẬN DIỆN TƯỜNG TRƯỚC & KHÓA ĐỒNG THUẬN 2 MẮT (STEREO CHECK)
        #    Vách thật phía trước BẮT BUỘC cả 2 mắt FL & FR cùng nhìn thấy
        #    và chênh lệch <= 55mm (loại bỏ tia lóe phản xạ dọc hành lang dài)

        fl_valid: bool = 4.0 < front_l < 500.0
        fr_valid: bool = 4.0 < front_r < 500.0

        if fl_valid and fr_valid and abs(front_l - front_r) <= FRONT_STEREO_MAX_DIFF_MM:
            self.data.front_dist = (front_l + front_r) * 0.5
            self.data.front_diff = front_l - front_r
        else:
            # Nếu 1 mắt báo 8190 (999) hoặc 2 mắt lệch > 55mm (vd FL=191, FR=1) -> Không có vách chắn
            self.data.front_dist = 999.0
            self.data.front_diff = 0.0

        if self.data.front_dist < WALL_FRONT_THRESHOLD:
            if self._front_wall_confirm_cnt < FRONT_CONFIRM_FRAMES:
                self._front_wall_confirm_cnt += 1
        else:
            self._front_wall_confirm_cnt = 0

        # Chỉ bật cờ có tường trước khi đã xác nhận liên tiếp đủ 2 chu kỳ (20ms)
        self.data.wall_front = self._front_wall_confirm_cnt >= FRONT_CONFIRM_FRAMES


        # 2. NHẬN DIỆN TƯỜNG BÊN TRONG CỬA SỔ QUÉT

        avg_dist: float = (dist_l_mm + dist_r_mm) * 0.5
        if (
            avg_dist <= SIDE_WALL_SCAN_MAX_MM
            and self.data.front_dist > FRONT_WALL_LOCK_PID_MM
        ) or avg_dist < 15.0:
            self.data.wall_left = 0.5 < diag_l < WALL_DIAG_THRESHOLD
            self.data.wall_right = 0.5 < diag_r < WALL_DIAG_THRESHOLD


        # 3. TÍNH SAI SỐ LỆCH TÂM (WALL_ERROR) CHO BỘ ĐIỀU KHIỂN PID

        raw_error: float = 0.0

        left_wall_now: bool = 0.5 < diag_l < WALL_DIAG_THRESHOLD
        right_wall_now: bool = 0.5 < diag_r < WALL_DIAG_THRESHOLD

        # Chỉ ngắt PID vách khi tiến sát tường trước (<= 135mm) hoặc mất CẢ 2 vách bên
        if self.data.front_dist <= FRONT_WALL_LOCK_PID_MM or (not left_wall_now and not right_wall_now):
            raw_error = 0.0
        elif left_wall_now and right_wall_now:
            raw_error = (diag_l - diag_r) * COS_45_DEG
        elif left_wall_now:
            # - Nếu xe xa vách trái (raw_error > 0): Kẹp hút vào <= +10mm (chống hút vào ngã rẽ bên phải)
            # - Nếu xe sát vách trái (raw_error < 0): KHÔNG KẸP! Giữ nguyên lực đẩy ra giữa tim ô
            raw_error = 2.0 * (diag_l - TARGET_DIAG_DIST) * COS_45_DEG
            if raw_error > MAX_CORNER_PULL_MM:
                raw_error = MAX_CORNER_PULL_MM
        else:
            # - Nếu xe xa vách phải (raw_error < 0): Kẹp hút vào >= -10mm (chống hút vào ngã rẽ bên trái)
            # - Nếu xe sát vách phải (raw_error > 0): KHÔNG KẸP! Giữ nguyên lực đẩy ra giữa tim ô
            raw_error = 2.0 * (TARGET_DIAG_DIST - diag_r) * COS_45_DEG
            if raw_error < -MAX_CORNER_PULL_MM:
                raw_error = -MAX_CORNER_PULL_MM

        # Lọc vùng chết (Deadband) triệt tiêu dao động nhỏ quanh vị trí cân bằng
        if abs(raw_error) < ERROR_DEADBAND_MM:
            raw_error = 0.0

        # Giới hạn sai số tối đa (Clamping ±45mm) trước khi đưa vào bộ điều khiển PID
        if raw_error > MAX_WALL_ERROR_CLAMP:
            raw_error = MAX_WALL_ERROR_CLAMP
        elif raw_error < -MAX_WALL_ERROR_CLAMP:
            raw_error = -MAX_WALL_ERROR_CLAMP

        self.data.wall_error = raw_error


        # 4. HỢP NHẤT GÓC XOAY (IMU GYRO Z + ENCODER)

        # Bảo vệ chống nhảy vọt biến thiên nếu Encoder vừa được gọi lệnh Reset về 0
        if abs(dist_l_mm - self._prev_dist_l) > 80.0 or abs(dist_r_mm - self._prev_dist_r) > 80.0:
            self._prev_dist_l = dist_l_mm
            self._prev_dist_r = dist_r_mm

        delta_l: float = dist_l_mm - self._prev_dist_l
        delta_r: float = dist_r_mm - self._prev_dist_r
        self._prev_dist_l = dist_l_mm
        self._prev_dist_r = dist_r_mm

        # Tính góc quay vi phân từ độ chênh lệch quãng đường 2 bánh xe (Odometry)
        delta_angle_encoder: float = ((delta_r - delta_l) / WHEEL_TRACK_MM) * RAD_TO_DEG
        delta_fused_angle: float = 0.0

        if mpu_data is not None and getattr(mpu_data, "is_connected", False):
            delta_angle_gyro: float = float(mpu_data.gyro_z) * dt
            if abs(float(mpu_data.gyro_z)) > 10.0:
                delta_fused_angle = delta_angle_gyro
            else:
                # Bộ lọc bù (Complementary Filter): 99.6% Gyro-Z + 0.4% Encoder chống trôi góc dài hạn
                delta_fused_angle = (0.996 * delta_angle_gyro) + (0.004 * delta_angle_encoder)
        else:
            delta_fused_angle = delta_angle_encoder

        self.data.fused_angle += delta_fused_angle
        return self.data


# 4. THỂ HIỆN DÙNG CHUNG & HÀM TIỆN ÍCH (TƯƠNG THÍCH CÚ PHÁP GỌI HÀM TRONG C)

_default_sensor_fusion = SensorFusion()


sensor_fusion_init = _default_sensor_fusion.init
sensor_fusion_update = _default_sensor_fusion.update
sensor_fusion_get_data = _default_sensor_fusion.get_data
sensor_fusion_reset_encoders = _default_sensor_fusion.reset_encoders
sensor_fusion_reset_angle = _default_sensor_fusion.reset_angle
