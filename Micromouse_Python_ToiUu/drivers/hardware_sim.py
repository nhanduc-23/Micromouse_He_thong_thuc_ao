# -*- coding: utf-8 -*-
"""
@file    : drivers/hardware_sim.py
@brief   : Mô phỏng vật lý 2D và lớp trừu tượng phần cứng (HAL) cho Micromouse 16x16:
           - Mạch công suất động cơ TB6612FNG (PWM, phanh cứng, bù lệch bánh trái)
           - Bộ đếm xung Encoder 2 bánh xe (TIM2 32-bit & TIM3 16-bit)
           - 4 cảm biến laser VL53L0X (bắn tia raycast trên sa bàn thật 16x16)
           - Cảm biến con quay hồi chuyển MPU6500 (Gyro-Z, hiệu chuẩn offset, tích phân Yaw)
           (Chuyển đổi & hợp nhất từ tb6612fng, encoder, vl53l0x, mpu6500)
"""

from dataclasses import dataclass
import math
import random
from typing import Optional

from core.config import (
    D_AXLE_TO_REAR_MM,
    DEG_TO_RAD,
    FULL_CELL,
    MM_PER_COUNT,
    PWM_MAX_LIMIT,
    RAD_TO_DEG,
    WHEEL_TRACK_MM,
)


# 1. CÁC HẰNG SỐ PHẦN CỨNG ĐỘNG CƠ, ENCODER, TOF & IMU (TƯƠNG ĐƯƠNG CÁC FILE .C)

# Thông số bù lực kéo cân bằng cho bánh trái (tương đương tb6612fng.c)
MOTOR_L_BOOST_OFFSET: int = 2
MOTOR_L_SCALE: float = 1.017

# Hệ số cực tính chiều đếm Encoder (tương đương encoder.c)
ENCODER_L_POLARITY: int = -1
ENCODER_R_POLARITY: int = 1

# Thông số cảm biến laser VL53L0X (tương đương vl53l0x.h)
VL53L0X_OFFSET_MM: int = 38
VL53L0X_OUT_OF_RANGE: int = 8190

# Thông số cảm biến con quay MPU6500 (tương đương mpu6500.c)
GYRO_SCALE_FACTOR: float = 16.4
GYRO_DEADBAND_DPS: float = 0.15

# Thông số vật lý sa bàn & mô phỏng động lực học 2D trên máy tính
SIM_MAZE_SIZE: int = 16
HALF_WALL_THICK_MM: float = 6.0
MAX_WHEEL_SPEED_MM_S: float = 1150.0
MOTOR_TIME_CONSTANT_S: float = 0.025


# 2. CẤU TRÚC DỮ LIỆU CẢM BIẾN (TƯƠNG ĐƯƠNG VL53L0X_Data & MPU6500_Data)

@dataclass
class VL53L0XData:
    """Cấu trúc lưu khoảng cách 4 mắt laser VL53L0X (tương đương union struct VL53L0X_Data)."""

    front_l: int = VL53L0X_OUT_OF_RANGE
    diag_l: int = VL53L0X_OUT_OF_RANGE
    diag_r: int = VL53L0X_OUT_OF_RANGE
    front_r: int = VL53L0X_OUT_OF_RANGE

    @property
    def l(self) -> int:
        """Bí danh tương thích tên biến cũ 'l' trong C."""
        return self.front_l

    @property
    def fl(self) -> int:
        """Bí danh tương thích tên biến cũ 'fl' trong C."""
        return self.diag_l

    @property
    def fr(self) -> int:
        """Bí danh tương thích tên biến cũ 'fr' trong C."""
        return self.diag_r

    @property
    def r(self) -> int:
        """Bí danh tương thích tên biến cũ 'r' trong C."""
        return self.front_r


@dataclass
class MPU6500Data:
    """Cấu trúc lưu trạng thái con quay hồi chuyển MPU6500 (tương đương struct MPU6500_Data)."""

    gyro_z_raw: float = 0.0
    gyro_z: float = 0.0
    gz_offset: float = 0.0
    yaw_angle: float = 0.0
    is_connected: bool = True


# 3. SA BÀN MẪU 16x16 PHỤC VỤ MÔ PHỎNG & DỰNG HÌNH PYGAME

class SimulatedMaze16x16:
    """Tạo và lưu trữ cấu trúc tường thật của sa bàn 16x16 để giả lập cảm biến ToF."""

    def __init__(self, seed: int = 2026) -> None:
        """Khởi tạo sa bàn thi đấu 16x16 hợp lệ, thông tới vùng đích trung tâm (7,7)-(8,8)."""
        self.size: int = SIM_MAZE_SIZE
        # Mảng 3D walls[x][y][dir]: True = có tường vật lý, False = đường thông (0:N, 1:E, 2:S, 3:W)
        self.walls: list[list[list[bool]]] = [
            [[True for _ in range(4)] for _ in range(self.size)]
            for _ in range(self.size)
        ]
        self._build_tournament_maze(seed)

    def _set_wall(self, x: int, y: int, direction: int, present: bool) -> None:
        """Đặt hoặc phá một vách tường vật lý và đồng bộ cho cả 2 ô kề nhau."""
        self.walls[x][y][direction] = present
        if direction == 0 and y < self.size - 1:
            self.walls[x][y + 1][2] = present
        elif direction == 1 and x < self.size - 1:
            self.walls[x + 1][y][3] = present
        elif direction == 2 and y > 0:
            self.walls[x][y - 1][0] = present
        elif direction == 3 and x > 0:
            self.walls[x - 1][y][1] = present

    def _build_tournament_maze(self, seed: int) -> None:
        """Xây dựng sa bàn Micromouse 16x16 tiêu chuẩn từ hạt giống cố định."""
        rng = random.Random(seed)
        visited = [[False for _ in range(self.size)] for _ in range(self.size)]
        dx = (0, 1, 0, -1)
        dy = (1, 0, -1, 0)

        # Khóa trước vùng đích trung tâm 2x2 (7,7)-(8,8) để mở hộp đích chuẩn luật
        for gx in (7, 8):
            for gy in (7, 8):
                visited[gx][gy] = True

        # Bắt buộc xuất phát tại (0,0) đi lên Bắc (0,1), vách Đông (0,0)-(1,0) đóng kín
        visited[0][0] = True
        visited[0][1] = True
        self._set_wall(0, 0, 0, False)

        # Thuật toán đào đường ngẫu nhiên (DFS Backtracker) phủ kín toàn bộ các ô ngoài vùng đích
        stack: list[tuple[int, int]] = [(0, 1)]
        while stack:
            cx, cy = stack[-1]
            neighbors: list[tuple[int, int, int]] = []
            for d in range(4):
                nx, ny = cx + dx[d], cy + dy[d]
                if 0 <= nx < self.size and 0 <= ny < self.size and not visited[nx][ny]:
                    neighbors.append((nx, ny, d))
            if neighbors:
                nx, ny, d = rng.choice(neighbors)
                self._set_wall(cx, cy, d, False)
                visited[nx][ny] = True
                stack.append((nx, ny))
            else:
                stack.pop()

        # Mở thông toàn bộ 4 vách nội bộ bên trong khoang đích 2x2 trung tâm (7,7)-(8,8)
        self._set_wall(7, 7, 0, False)
        self._set_wall(7, 7, 1, False)
        self._set_wall(8, 8, 2, False)
        self._set_wall(8, 8, 3, False)

        # Mở 1 cổng vào khoang đích trung tâm tại cạnh Nam của ô (7,7) nối với (7,6)
        self._set_wall(7, 7, 2, False)

        # Mở các vách đang đóng ở nhiều vùng để có đường vòng thật.
        # Không mở thêm cổng đích, cạnh xuất phát hoặc phòng 2x2 thông hoàn toàn.
        candidates = []
        center = {(7, 7), (7, 8), (8, 7), (8, 8)}
        for x in range(self.size):
            for y in range(self.size):
                for direction in (0, 1):
                    nx, ny = x + dx[direction], y + dy[direction]
                    if nx >= self.size or ny >= self.size:
                        continue
                    if (x, y) in center or (nx, ny) in center:
                        continue
                    if (x, y) == (0, 0) or not self.walls[x][y][direction]:
                        continue
                    candidates.append((x, y, direction))
        rng.shuffle(candidates)
        opened = 0
        for x, y, direction in candidates:
            self._set_wall(x, y, direction, False)
            # Một ô vuông thông 4 cạnh tạo phòng rộng, dễ làm cảm biến chéo mất mốc.
            makes_room = any(
                not (self.walls[bx][by][0] or self.walls[bx][by][1]
                     or self.walls[bx + 1][by][0] or self.walls[bx][by + 1][1])
                for bx in range(max(0, x - 1), min(self.size - 1, x + 1))
                for by in range(max(0, y - 1), min(self.size - 1, y + 1))
                if (bx, by) != (7, 7)
            )
            if makes_room:
                self._set_wall(x, y, direction, True)
                continue
            opened += 1
            if opened == 28:
                break



# 4. BỘ MÔ PHỎNG VẬT LÝ & NGOẠI VI STM32 (HARDWARE SIMULATOR)

class HardwareSimulator:
    """Mô phỏng toàn diện động lực học 2D của robot và các ngoại vi phần cứng STM32."""

    def __init__(self, seed: int = 2026) -> None:
        """Khởi tạo môi trường vật lý 2D và đặt robot tại tâm ô xuất phát (0,0) hướng Bắc."""
        self.true_maze = SimulatedMaze16x16(seed=seed)

        # Trạng thái vật lý thực của robot trong không gian 2D (tính bằng mm và độ)
        self.pos_x_mm: float = FULL_CELL * 0.5
        self.pos_y_mm: float = FULL_CELL * 0.5
        self.heading_deg: float = 0.0

        # Trạng thái điều khiển & vận tốc 2 động cơ (TB6612FNG)
        self.pwm_left_cmd: int = 0
        self.pwm_right_cmd: int = 0
        self.brake_left: bool = False
        self.brake_right: bool = False
        self.vel_left_mm_s: float = 0.0
        self.vel_right_mm_s: float = 0.0

        # Trạng thái thanh ghi & bộ đếm xung Encoder 2 bánh xe (TIM3 16-bit & TIM2 32-bit)
        self.raw_cnt_l: int = 0
        self.raw_cnt_r: int = 0
        self._last_raw_l: int = 0
        self._last_raw_r: int = 0
        self._frac_pulses_l: float = 0.0
        self._frac_pulses_r: float = 0.0
        self.total_cnt_l: int = 0
        self.total_cnt_r: int = 0
        self.last_delta_l: int = 0
        self.last_delta_r: int = 0

        # Trạng thái cảm biến laser VL53L0X & con quay MPU6500
        self.vl_data: VL53L0XData = VL53L0XData()
        self.mpu_data: MPU6500Data = MPU6500Data()
        self.led_on: bool = False

        self._update_tof_sensors()

    def reset_to_start(self) -> None:
        """Đưa robot vật lý về lại tâm ô xuất phát (0,0) hướng Bắc (dùng khi bấm Reset mô phỏng)."""
        self.pos_x_mm = FULL_CELL * 0.5
        self.pos_y_mm = FULL_CELL * 0.5
        self.heading_deg = 0.0
        self.vel_left_mm_s = 0.0
        self.vel_right_mm_s = 0.0
        self.tb6612_brake()
        self.encoder_reset()
        self.mpu6500_reset_yaw()
        self._update_tof_sensors()


    # A. MÔ PHỎNG DRIVER ĐỘNG CƠ TB6612FNG (TƯƠNG ĐƯƠNG tb6612fng.c)

    def tb6612_init(self) -> None:
        """Khởi tạo PWM Timer1 và bật chân STBY (tương đương TB6612_Init)."""
        self.tb6612_brake()

    def tb6612_set_speed(self, speed_left: int, speed_right: int) -> None:
        """Cài đặt xung PWM điều tốc cho 2 bánh trái/phải (tương đương TB6612_SetSpeed)."""
        # Kẹp giá trị trong dải [-PWM_MAX_LIMIT, +PWM_MAX_LIMIT]
        clamped_l: int = max(-PWM_MAX_LIMIT, min(PWM_MAX_LIMIT, int(speed_left)))
        clamped_r: int = max(-PWM_MAX_LIMIT, min(PWM_MAX_LIMIT, int(speed_right)))

        self.pwm_left_cmd = clamped_l
        self.pwm_right_cmd = clamped_r
        self.brake_left = clamped_l == 0
        self.brake_right = clamped_r == 0

    def tb6612_stop(self) -> None:
        """Thả trôi tự do cả 2 động cơ - Coast (tương đương TB6612_Stop)."""
        self.pwm_left_cmd = 0
        self.pwm_right_cmd = 0
        self.brake_left = False
        self.brake_right = False

    def tb6612_brake(self) -> None:
        """Phanh cứng điện tử cả 2 bánh - Short Brake (tương đương TB6612_Brake)."""
        self.pwm_left_cmd = 0
        self.pwm_right_cmd = 0
        self.brake_left = True
        self.brake_right = True

    def tb6612_brake_left(self) -> None:
        """Phanh cứng riêng bánh trái làm trụ xoay Swing Turn (TB6612_BrakeLeft)."""
        self.pwm_left_cmd = 0
        self.brake_left = True

    def tb6612_brake_right(self) -> None:
        """Phanh cứng riêng bánh phải làm trụ xoay Swing Turn (TB6612_BrakeRight)."""
        self.pwm_right_cmd = 0
        self.brake_right = True


    # B. MÔ PHỎNG BỘ ĐẾM XUNG ENCODER (TƯƠNG ĐƯƠNG encoder.c)

    def encoder_init(self) -> None:
        """Khởi tạo bộ đếm xung Encoder 2 Timer (tương đương Encoder_Init)."""
        self.encoder_reset()

    def _encoder_update(self) -> None:
        """Đọc thanh ghi CNT mô phỏng 16-bit (TIM3) và 32-bit (TIM2) và tính delta xung."""
        cur_raw_l: int = self.raw_cnt_l & 0xFFFF
        cur_raw_r: int = self.raw_cnt_r & 0xFFFFFFFF

        # Xử lý tràn số 16-bit có dấu cho TIM3 (tương đương ép kiểu (int16_t) trong C)
        diff_l: int = (cur_raw_l - self._last_raw_l) & 0xFFFF
        if diff_l >= 0x8000:
            diff_l -= 0x10000
        delta_l: int = diff_l * ENCODER_L_POLARITY

        # Xử lý tràn số 32-bit có dấu cho TIM2 (tương đương ép kiểu (int32_t) trong C)
        diff_r: int = (cur_raw_r - self._last_raw_r) & 0xFFFFFFFF
        if diff_r >= 0x80000000:
            diff_r -= 0x100000000
        delta_r: int = diff_r * ENCODER_R_POLARITY

        self.total_cnt_l += delta_l
        self.total_cnt_r += delta_r
        self.last_delta_l = delta_l
        self.last_delta_r = delta_r

        self._last_raw_l = cur_raw_l
        self._last_raw_r = cur_raw_r

    def encoder_get_counters(self) -> tuple[int, int]:
        """Lấy tổng số xung tích lũy của 2 bánh (tương đương Encoder_GetCounters)."""
        self._encoder_update()
        return self.total_cnt_l, self.total_cnt_r

    def encoder_get_delta(self) -> tuple[int, int]:
        """Lấy số xung chênh lệch trong chu kỳ vừa qua (tương đương Encoder_GetDelta)."""
        self._encoder_update()
        return self.last_delta_l, self.last_delta_r

    def encoder_get_delta_mm(self) -> tuple[float, float]:
        """Lấy quãng đường chênh lệch tính theo mm trong chu kỳ vừa qua (Encoder_GetDeltaMM)."""
        d_l, d_r = self.encoder_get_delta()
        return float(d_l) * MM_PER_COUNT, float(d_r) * MM_PER_COUNT

    def encoder_get_distance_mm(self) -> tuple[float, float]:
        """Lấy tổng quãng đường tích lũy theo mm của 2 bánh (Encoder_GetDistanceMM)."""
        cnt_l, cnt_r = self.encoder_get_counters()
        return float(cnt_l) * MM_PER_COUNT, float(cnt_r) * MM_PER_COUNT

    def encoder_reset(self) -> None:
        """Đặt lại toàn bộ bộ đếm xung và quãng đường Encoder về 0 (Encoder_Reset)."""
        self._last_raw_l = self.raw_cnt_l & 0xFFFF
        self._last_raw_r = self.raw_cnt_r & 0xFFFFFFFF
        self.total_cnt_l = 0
        self.total_cnt_r = 0
        self.last_delta_l = 0
        self.last_delta_r = 0


    # C. MÔ PHỎNG CON QUAY HỒI CHUYỂN MPU6500 (TƯƠNG ĐƯƠNG mpu6500.c)

    def mpu6500_init(self) -> bool:
        """Khởi tạo cảm biến MPU6500 và hiệu chuẩn sai số tĩnh ban đầu (MPU6500_Init)."""
        self.mpu_data.is_connected = True
        self.mpu6500_calibrate()
        return True

    def mpu6500_calibrate(self) -> None:
        """Hiệu chuẩn offset tĩnh cho Gyro-Z khi xe đứng yên (MPU6500_Calibrate)."""
        self.mpu_data.gz_offset = 0.0
        self.mpu_data.yaw_angle = 0.0

    def mpu6500_read_gyroz(self, dt: float) -> None:
        """Đọc tốc độ góc Gyro-Z và tích phân góc xoay Yaw (MPU6500_Read_GyroZ)."""
        if not self.mpu_data.is_connected or dt <= 0.0:
            return
        gz: float = self.mpu_data.gyro_z_raw - self.mpu_data.gz_offset
        if abs(gz) < GYRO_DEADBAND_DPS:
            gz = 0.0
        self.mpu_data.gyro_z = gz
        self.mpu_data.yaw_angle += self.mpu_data.gyro_z * dt

    def mpu6500_get_data(self) -> MPU6500Data:
        """Lấy cấu trúc dữ liệu hiện tại của MPU6500 (MPU6500_GetData)."""
        return self.mpu_data

    def mpu6500_reset_yaw(self) -> None:
        """Đặt lại góc xoay Yaw tích lũy về 0 (MPU6500_ResetYaw)."""
        self.mpu_data.yaw_angle = 0.0


    # D. MÔ PHỎNG BẮN TIA LASER VL53L0X (TƯƠNG ĐƯƠNG vl53l0x.c)

    def vl53l0x_init_all(self) -> bool:
        """Khởi tạo 4 cảm biến laser VL53L0X (tương đương VL53L0X_Init_All)."""
        self._update_tof_sensors()
        return True

    def vl53l0x_read_all(self, data: Optional[VL53L0XData] = None) -> VL53L0XData:
        """Đọc khoảng cách hiện tại của cả 4 mắt laser (tương đương VL53L0X_Read_All)."""
        if data is not None:
            data.front_l = self.vl_data.front_l
            data.diag_l = self.vl_data.diag_l
            data.diag_r = self.vl_data.diag_r
            data.front_r = self.vl_data.front_r
        return self.vl_data

    def _is_point_inside_wall(self, px: float, py: float) -> bool:
        """Kiểm tra một điểm tọa độ (px, py) trên sa bàn có nằm trong vách tường hay cột trụ không."""
        if px <= HALF_WALL_THICK_MM or px >= (SIM_MAZE_SIZE * FULL_CELL - HALF_WALL_THICK_MM):
            return True
        if py <= HALF_WALL_THICK_MM or py >= (SIM_MAZE_SIZE * FULL_CELL - HALF_WALL_THICK_MM):
            return True

        cx: int = int(px // FULL_CELL)
        cy: int = int(py // FULL_CELL)
        lx: float = px - (cx * FULL_CELL)
        ly: float = py - (cy * FULL_CELL)

        # Kiểm tra 4 cột trụ góc giao nhau của các ô (mỗi trụ vuông 12x12mm tại 4 góc ô)
        in_x_post: bool = (lx <= HALF_WALL_THICK_MM) or (lx >= FULL_CELL - HALF_WALL_THICK_MM)
        in_y_post: bool = (ly <= HALF_WALL_THICK_MM) or (ly >= FULL_CELL - HALF_WALL_THICK_MM)
        if in_x_post and in_y_post:
            return True

        # Kiểm tra 4 vách tường của ô (cx, cy)
        cell_walls = self.true_maze.walls[cx][cy]
        if cell_walls[0] and ly >= (FULL_CELL - HALF_WALL_THICK_MM):
            return True
        if cell_walls[1] and lx >= (FULL_CELL - HALF_WALL_THICK_MM):
            return True
        if cell_walls[2] and ly <= HALF_WALL_THICK_MM:
            return True
        if cell_walls[3] and lx <= HALF_WALL_THICK_MM:
            return True

        return False

    def _cast_single_ray(self, local_fwd_mm, local_left_mm, rel_angle_deg, sensor_offset_mm):
        """Tìm mẫu 1 mm đầu tiên chạm tường hoặc trụ, trong tầm 600 mm như bản gốc.


        Hình học chỉ đổi khi tia đi qua mép dải tường. Xét hai mẫu nguyên kề
        mỗi mép giữ được cả trường hợp tia chạm đúng biên, kể cả trụ góc.
        Tham số offset được giữ tương thích với lời gọi của bốn cảm biến.
        """
        heading = self.heading_deg * DEG_TO_RAD
        sx = self.pos_x_mm - local_fwd_mm * math.sin(heading) - local_left_mm * math.cos(heading)
        sy = self.pos_y_mm + local_fwd_mm * math.cos(heading) - local_left_mm * math.sin(heading)
        ray_angle = (self.heading_deg + rel_angle_deg) * DEG_TO_RAD
        dx, dy = -math.sin(ray_angle), math.cos(ray_angle)
        candidates = {0, 600}
        for origin, delta in ((sx, dx), (sy, dy)):
            if abs(delta) < 1e-14:
                continue
            end = origin + 600 * delta
            low, high = sorted((origin, end))
            first = max(0, math.ceil((low - HALF_WALL_THICK_MM) / FULL_CELL))
            last = min(SIM_MAZE_SIZE, math.floor((high + HALF_WALL_THICK_MM) / FULL_CELL))
            for line in range(first, last + 1):
                for offset in (-HALF_WALL_THICK_MM, HALF_WALL_THICK_MM):
                    boundary = (line * FULL_CELL + offset - origin) / delta
                    sample = math.floor(boundary)
                    for distance in (sample, sample + 1, sample + 2):
                        if 0 <= distance <= 600:
                            candidates.add(distance)
        for distance in sorted(candidates):
            if self._is_point_inside_wall(sx + dx * distance, sy + dy * distance):
                return max(15, distance)
        return VL53L0X_OUT_OF_RANGE

    def _update_tof_sensors(self) -> None:
        """Cập nhật đồng thời số đo của cả 4 cảm biến VL53L0X tại tư thế hiện tại."""
        # 2 mắt nhìn thẳng 0° đặt tại mũi xe cách tâm trục 38mm (khớp VL53L0X_OFFSET_MM = 38)
        self.vl_data.front_l = self._cast_single_ray(38.0, 20.0, 0.0, VL53L0X_OFFSET_MM)
        self.vl_data.front_r = self._cast_single_ray(38.0, -20.0, 0.0, VL53L0X_OFFSET_MM)
        # 2 mắt chéo ±45° đặt gần đầu xe (cách tâm trục 8mm để đọc đúng 110mm tại tim hành lang)
        self.vl_data.diag_l = self._cast_single_ray(8.0, 0.0, 45.0, 0)
        self.vl_data.diag_r = self._cast_single_ray(8.0, 0.0, -45.0, 0)


    # E. BƯỚC TÍCH PHÂN VẬT LÝ 2D MỖI CHU KỲ 10MS (STEP PHYSICS)

    def step_physics(self, dt: float) -> None:
        """Cập nhật động lực học 2D, va chạm tỳ tường cơ học, xung Encoder và Gyro-Z theo nhịp dt."""
        if dt <= 0.0:
            return

        # 1. Tính vận tốc mục tiêu của 2 bánh từ lệnh PWM (có xét phanh ngắn mạch)
        if self.brake_left:
            target_vel_l = 0.0
        else:
            target_vel_l = (self.pwm_left_cmd / float(PWM_MAX_LIMIT)) * MAX_WHEEL_SPEED_MM_S

        if self.brake_right:
            target_vel_r = 0.0
        else:
            target_vel_r = (self.pwm_right_cmd / float(PWM_MAX_LIMIT)) * MAX_WHEEL_SPEED_MM_S

        # Mô phỏng đáp ứng quán tính bậc 1 của động cơ + phanh điện tử
        tau: float = 0.008 if (self.brake_left or self.brake_right) else MOTOR_TIME_CONSTANT_S
        alpha: float = min(1.0, dt / (tau + dt))
        self.vel_left_mm_s += alpha * (target_vel_l - self.vel_left_mm_s)
        self.vel_right_mm_s += alpha * (target_vel_r - self.vel_right_mm_s)

        # 2. Tính quãng đường di chuyển vi phân của từng bánh trong nhịp dt (mm)
        dl_mm: float = self.vel_left_mm_s * dt
        dr_mm: float = self.vel_right_mm_s * dt

        # Nạp số xung tương ứng vào thanh ghi TIM3 (bánh trái) và TIM2 (bánh phải)
        self._frac_pulses_l += (dl_mm / MM_PER_COUNT) * ENCODER_L_POLARITY
        self._frac_pulses_r += (dr_mm / MM_PER_COUNT) * ENCODER_R_POLARITY
        pulses_l: int = int(self._frac_pulses_l)
        pulses_r: int = int(self._frac_pulses_r)
        self._frac_pulses_l -= pulses_l
        self._frac_pulses_r -= pulses_r
        self.raw_cnt_l = (self.raw_cnt_l + pulses_l) & 0xFFFF
        self.raw_cnt_r = (self.raw_cnt_r + pulses_r) & 0xFFFFFFFF

        # 3. Cập nhật vị trí (x, y) và góc hướng trên mặt phẳng sa bàn (Động học vi sai 2 bánh)
        d_center_mm: float = 0.5 * (dl_mm + dr_mm)
        d_theta_rad: float = (dr_mm - dl_mm) / WHEEL_TRACK_MM
        d_theta_deg: float = d_theta_rad * RAD_TO_DEG

        mid_rad: float = (self.heading_deg + 0.5 * d_theta_deg) * DEG_TO_RAD
        new_x: float = self.pos_x_mm - (d_center_mm * math.sin(mid_rad))
        new_y: float = self.pos_y_mm + (d_center_mm * math.cos(mid_rad))

       # 4. Mô phỏng va chạm vật lý & ép lùi tỳ tường vuông góc (Dual-Wall Docking)
        cx: int = max(0, min(SIM_MAZE_SIZE - 1, int(self.pos_x_mm // FULL_CELL)))
        cy: int = max(0, min(SIM_MAZE_SIZE - 1, int(self.pos_y_mm // FULL_CELL)))
        cell_walls = self.true_maze.walls[cx][cy]
        min_x: float = (cx * FULL_CELL) + HALF_WALL_THICK_MM + D_AXLE_TO_REAR_MM
        max_x: float = ((cx + 1) * FULL_CELL) - HALF_WALL_THICK_MM - D_AXLE_TO_REAR_MM
        min_y: float = (cy * FULL_CELL) + HALF_WALL_THICK_MM + D_AXLE_TO_REAR_MM
        max_y: float = ((cy + 1) * FULL_CELL) - HALF_WALL_THICK_MM - D_AXLE_TO_REAR_MM

        hit_wall: bool = False
        if cell_walls[3] and new_x < min_x:
            new_x = min_x
            hit_wall = True
        if cell_walls[1] and new_x > max_x:
            new_x = max_x
            hit_wall = True
        if cell_walls[2] and new_y < min_y:
            new_y = min_y
            hit_wall = True
        if cell_walls[0] and new_y > max_y:
            new_y = max_y
            hit_wall = True

        self.pos_x_mm = new_x
        self.pos_y_mm = new_y
        self.heading_deg += d_theta_deg

        # Nếu xe đang lùi tỳ đuôi vào tường phẳng thì cơ khí tự ép thân xe vuông góc với vách
        if hit_wall and d_center_mm < 0.0:
            nearest_cardinal: float = round(self.heading_deg / 90.0) * 90.0
            self.heading_deg += 0.35 * (nearest_cardinal - self.heading_deg)
            d_theta_deg = 0.0

        # 5. Cập nhật vận tốc góc thực tế cho cảm biến con quay MPU6500
        self.mpu_data.gyro_z_raw = (d_theta_deg / dt) if dt > 0.0 else 0.0

        # 6. Làm mới số đo 4 mắt laser VL53L0X tại vị trí mới
        self._update_tof_sensors()


# 5. THỂ HIỆN DÙNG CHUNG & HÀM TIỆN ÍCH (TƯƠNG THÍCH CÚ PHÁP GỌI HÀM TRONG C)

_default_hw_sim = HardwareSimulator()


def get_hardware_sim() -> HardwareSimulator:
    """Lấy tham chiếu tới đối tượng HardwareSimulator dùng chung toàn chương trình."""
    return _default_hw_sim


tb6612_init = _default_hw_sim.tb6612_init
tb6612_set_speed = _default_hw_sim.tb6612_set_speed
tb6612_stop = _default_hw_sim.tb6612_stop
tb6612_brake = _default_hw_sim.tb6612_brake
tb6612_brake_left = _default_hw_sim.tb6612_brake_left
tb6612_brake_right = _default_hw_sim.tb6612_brake_right
encoder_init = _default_hw_sim.encoder_init
encoder_get_counters = _default_hw_sim.encoder_get_counters
encoder_get_delta = _default_hw_sim.encoder_get_delta
encoder_get_delta_mm = _default_hw_sim.encoder_get_delta_mm
encoder_get_distance_mm = _default_hw_sim.encoder_get_distance_mm
encoder_reset = _default_hw_sim.encoder_reset
vl53l0x_init_all = _default_hw_sim.vl53l0x_init_all
vl53l0x_read_all = _default_hw_sim.vl53l0x_read_all
mpu6500_init = _default_hw_sim.mpu6500_init
mpu6500_calibrate = _default_hw_sim.mpu6500_calibrate
mpu6500_read_gyroz = _default_hw_sim.mpu6500_read_gyroz
mpu6500_get_data = _default_hw_sim.mpu6500_get_data
mpu6500_reset_yaw = _default_hw_sim.mpu6500_reset_yaw
