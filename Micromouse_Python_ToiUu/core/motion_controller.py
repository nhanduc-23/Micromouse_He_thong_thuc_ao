# -*- coding: utf-8 -*-
"""
@file    : core/motion_controller.py
@brief   : Bộ điều khiển quỹ đạo tốc độ cao cho Micromouse 16x16:
           - Chạy thẳng liên tục qua nhiều ô (Explore / Return) & Speedrun 2 nấc tốc độ
           - Đồng bộ cạnh vách (Wall-Edge Sync 120.0mm) & bỏ phiếu tường (15-82mm)
           - Quay ngoặt nhanh (Snap Pivot Turn + phanh xung ngược 165 PWM)
           - Căn chỉnh lại tâm ô ngay lập tức sau khi rẽ (Post-Turn Recentering)
           (Chuyển đổi từ motion_controller.h và motion_controller.c)
"""

from enum import IntEnum
from core.config import (
    CRASH_DIST_LIMIT_MM,
    DOCK_REVERSE_PWM,
    FULL_CELL,
    WALL_DIAG_THRESHOLD,
)
from core.pid import PIDController
from core.sensor_fusion import (
    SensorFusionData,
    sensor_fusion_get_data,
    sensor_fusion_reset_encoders,
)
from drivers.bt_debug import get_bt_debugger
from drivers.hardware_sim import (
    encoder_get_distance_mm,
    encoder_reset,
    get_hardware_sim,
    tb6612_brake,
    tb6612_set_speed,
)


# 1. CÁC HẰNG SỐ ĐIỀU KHIỂN VẬN TỐC, PHANH & CĂN TÂM (MOTION_CONTROLLER.C)

BASE_DRIVE_PWM: float = 305.0
FAST_DRIVE_SHORT_PWM: float = 420.0
FAST_DRIVE_LONG_PWM: float = 505.0
MIN_DRIVE_PWM: float = 95.0

# Mốc dừng sát tường trước khi rẽ (bù 1-2mm quán tính phanh ở tốc độ cao)
EXPLORE_FRONT_STOP_MM: float = 45.0
FAST_FRONT_STOP_MM: float = 45.0

# Dải PWM cho Quay ngoặt nhanh (Snap Pivot Turn 2 bánh ngược chiều)
MIN_ROTATE_PWM: float = 205.0
EXPLORE_ROTATE_MAX_PWM: float = 345.0
FAST_ROTATE_MAX_PWM: float = 390.0

# Phanh xung ngược chủ động & Vi chỉnh góc nhanh sau khi quay ngoặt
REVERSE_BRAKE_PWM: float = 165.0
REVERSE_BRAKE_TIME_MS: int = 19
PASSIVE_BRAKE_END_MS: int = 30
SETTLING_TIME_MS: int = 52
MICRO_ALIGN_MIN_PWM: float = 95.0
MICRO_ALIGN_MAX_PWM: float = 115.0
ALIGN_TOLERANCE_DEG: float = 0.8

# Vùng căn chỉnh tâm ô ngay lập tức sau khi rẽ xong (90mm đầu tiên)
POST_TURN_RECENTER_MM: float = 90.0

# Cửa sổ quét vách ô mới (15-82mm để đủ mẫu ToF ở 305 PWM) và Điểm chốt (135mm)
CELL_SCAN_START_MM: float = 15.0
CELL_SCAN_END_MM: float = 82.0
CELL_DECISION_MM: float = 135.0

# Mốc hình học cạnh kết thúc vách bên: 264mm (mép vách ô kế) - 144mm (tầm nhìn chéo) = 120mm
WALL_EDGE_TARGET_MM: float = 120.0

SIDE_OPEN_EARLY_MM: float = 188.0
FORWARD_TIMEOUT_MS: int = 10000
ROTATE_TIMEOUT_MS: int = 2000


# 2. LIỆT KÊ TRẠNG THÁI BỘ ĐIỀU KHIỂN CHUYỂN ĐỘNG (TƯƠNG ĐƯƠNG MotionState)

class MotionState(IntEnum):
    """Các trạng thái hoạt động nội bộ của bộ điều khiển chuyển động."""

    IDLE = 0
    FORWARD = 1
    CONTINUOUS = 2
    STOP_AT_CENTER = 3
    ROTATE = 4


# 3. LỚP ĐIỀU KHIỂN CHUYỂN ĐỘNG (TƯƠNG ĐƯƠNG MODULE motion_controller.c)

class MotionController:
    """Lớp quản lý vòng lặp điều khiển động cơ, quỹ đạo bám tường và quay ngoặt."""

    def __init__(self) -> None:
        """Khởi tạo các bộ điều khiển PID và toàn bộ biến trạng thái quỹ đạo."""
        # Khởi tạo PID bám tường (Kp=0.30, giới hạn lái ±40 PWM)
        self.last_failure = ""
        self.pid_wall: PIDController = PIDController(0.30, 0.0, 0.0, -40.0, 40.0)
        # Khởi tạo PID giữ hướng & xoay góc (Kp=3.45, Kd=0.58, giới hạn ±390 PWM)
        self.pid_gyro: PIDController = PIDController(
            3.45, 0.0, 0.58, -FAST_ROTATE_MAX_PWM, FAST_ROTATE_MAX_PWM
        )

        self.current_state: MotionState = MotionState.IDLE
        self.is_fast_mode: bool = False

        self.target_distance: float = 0.0
        self.target_angle: float = 0.0
        self.cardinal_angle: float = 0.0
        self.is_finished: bool = True

        # Biến lọc mượt sai số vách & tự động cân bằng 2 bánh khi đi thẳng
        self.filtered_wall_error: float = 0.0
        self.straight_trim_pwm: float = 0.0

        # Cờ kích hoạt căn chỉnh tâm ô ngay lập tức sau cú rẽ
        self.just_finished_turn: bool = False
        self.post_turn_recenter_active: bool = False

        # Đồng hồ thời gian ảo tính theo mili-giây (tương đương HAL_GetTick() trên STM32)
        self._now_ms: int = 0
        self.forward_start_tick: int = 0
        self.rotate_start_tick: int = 0
        self.settle_start_tick: int = 0
        self.is_settling: bool = False
        self.is_turn_left: bool = False

        # Biến quản lý chạy liên tục qua nhiều ô (Explore / Return)
        self.prev_enc_avg_mm: float = 0.0
        self.cell_dist_mm: float = 0.0
        self.cell_scan_started: bool = False
        self.cell_checkpoint_ready: bool = False
        self.cell_checkpoint_dispatched: bool = False

        # Bộ đếm phiếu quét vách trong cửa sổ 15mm - 82mm của ô mới
        self.vote_wall_l: int = 0
        self.vote_open_l: int = 0
        self.vote_wall_r: int = 0
        self.vote_open_r: int = 0

        # Theo dõi trạng thái vách trước đó để đồng bộ cạnh vách (Wall-Edge Sync)
        self.prev_edge_wall_l: bool = False
        self.prev_edge_wall_r: bool = False
        self.edge_synced_this_cell: bool = False

        # Bù sai số dọc cho chế độ Speedrun nhiều ô liên tiếp
        self.fwd_dist_offset: float = 0.0
        self.last_fwd_sync_cell: int = -1

        # Cờ tương thích cho chế độ MoveForward cố định
        self.early_open_left: bool = False
        self.early_open_right: bool = False
        self.latched_turn_left: bool = False
        self.latched_turn_right: bool = False

        # Đăng ký hàm callback để lệnh Bluetooth ("W ...", "G ...") cập nhật thẳng vào PID
        get_bt_debugger().set_pid_callbacks(self.update_pid_wall, self.update_pid_gyro)
        self.init()

    def _reset_cell_scan_votes(self) -> None:
        """Xóa toàn bộ bộ đếm phiếu quét tường bên về 0 cho ô mới (ResetCellScanVotes)."""
        self.vote_wall_l = 0
        self.vote_open_l = 0
        self.vote_wall_r = 0
        self.vote_open_r = 0

    def init(self) -> None:
        """Khởi tạo lại toàn bộ tham số PID và đưa bộ điều khiển về trạng thái nghỉ (Motion_Init)."""
        self.pid_wall = PIDController(0.30, 0.0, 0.0, -40.0, 40.0)
        self.pid_gyro = PIDController(
            3.45, 0.0, 0.58, -FAST_ROTATE_MAX_PWM, FAST_ROTATE_MAX_PWM
        )
        self.cardinal_angle = 0.0
        self.target_angle = 0.0
        self.filtered_wall_error = 0.0
        self.straight_trim_pwm = 0.0
        self.just_finished_turn = False
        self.post_turn_recenter_active = False
        self.stop()

    def update_pid_wall(self, kp: float, ki: float, kd: float) -> None:
        """Cập nhật nóng bộ tham số PID bám tường từ lệnh Bluetooth/Console (Motion_UpdatePIDWall)."""
        self.pid_wall.kp = kp
        self.pid_wall.ki = ki
        self.pid_wall.kd = kd
        self.pid_wall.integral = 0.0

    def update_pid_gyro(self, kp: float, ki: float, kd: float) -> None:
        """Cập nhật nóng bộ tham số PID giữ hướng góc từ lệnh Bluetooth/Console (Motion_UpdatePIDGyro)."""
        self.pid_gyro.kp = kp
        self.pid_gyro.ki = ki
        self.pid_gyro.kd = kd
        self.pid_gyro.integral = 0.0

    def move_forward(self, distance_mm: float) -> None:
        """Chạy thẳng một quãng đường cố định (Speedrun hoặc tiến ngắn sau khi tỳ tường)."""
        if distance_mm >= FULL_CELL:
            # Bù trừ quán tính phanh cho dải tốc độ 420-505 PWM (9mm) và 305 PWM (11mm)
            self.target_distance = (
                (distance_mm - 9.0) if self.is_fast_mode else (distance_mm - 11.0)
            )
        else:
            self.target_distance = distance_mm

        # Kích hoạt chế độ căn chỉnh tâm ô ngay lập tức nếu vừa thoát khỏi cú rẽ
        if self.just_finished_turn and distance_mm >= 60.0:
            self.post_turn_recenter_active = True
            self.just_finished_turn = False
        else:
            self.post_turn_recenter_active = False
            self.just_finished_turn = False

        encoder_reset()
        sensor_fusion_reset_encoders()
        self.pid_wall.reset()
        self.pid_gyro.reset()
        self.filtered_wall_error = 0.0

        self.target_angle = self.cardinal_angle
        self.fwd_dist_offset = 0.0
        self.last_fwd_sync_cell = -1

        sf: SensorFusionData = sensor_fusion_get_data()
        self.prev_edge_wall_l = 1.0 < sf.diag_l < WALL_DIAG_THRESHOLD
        self.prev_edge_wall_r = 1.0 < sf.diag_r < WALL_DIAG_THRESHOLD

        self.early_open_left = False
        self.early_open_right = False
        self.latched_turn_left = False
        self.latched_turn_right = False

        self.current_state = MotionState.FORWARD
        self.is_finished = False
        self.is_settling = False
        self.forward_start_tick = self._now_ms

    def start_continuous_forward(self) -> None:
        """Bắt đầu chạy thẳng liên tục qua nhiều ô trong chế độ Dò đường (Motion_StartContinuousForward)."""
        # Kích hoạt chế độ căn chỉnh tâm ô ngay lập tức nếu vừa thoát khỏi cú rẽ
        self.post_turn_recenter_active = self.just_finished_turn
        self.just_finished_turn = False

        encoder_reset()
        sensor_fusion_reset_encoders()
        self.pid_wall.reset()
        self.pid_gyro.reset()
        self.filtered_wall_error = 0.0

        self.target_angle = self.cardinal_angle
        self.prev_enc_avg_mm = 0.0
        self.cell_dist_mm = 0.0

        self.cell_scan_started = False
        self.cell_checkpoint_ready = False
        self.cell_checkpoint_dispatched = False
        self.edge_synced_this_cell = False

        sf: SensorFusionData = sensor_fusion_get_data()
        self.prev_edge_wall_l = 1.0 < sf.diag_l < WALL_DIAG_THRESHOLD
        self.prev_edge_wall_r = 1.0 < sf.diag_r < WALL_DIAG_THRESHOLD

        self._reset_cell_scan_votes()

        self.current_state = MotionState.CONTINUOUS
        self.is_finished = False
        self.is_settling = False
        self.forward_start_tick = self._now_ms

    def is_cell_checkpoint_ready(self) -> bool:
        """Kiểm tra xe đã chạm mốc 135mm của ô mới để chốt bản đồ & quyết định hướng đi."""
        return self.cell_checkpoint_ready

    def get_cell_wall_votes(self):
        """Quyết định vách trái và phải bằng cùng một quy tắc bỏ phiếu."""
        sf = sensor_fusion_get_data()


        def has_wall(wall_votes, open_votes, diagonal_mm):
            """Khi hòa phiếu, giữ vách. Thiếu phiếu thì xét hai khoảng cách hiện tại."""
            if wall_votes or open_votes:
                return wall_votes >= open_votes
            if diagonal_mm >= SIDE_OPEN_EARLY_MM:
                return False
            return sf.front_dist > 120.0 and 1.0 < diagonal_mm < WALL_DIAG_THRESHOLD


        return (has_wall(self.vote_wall_l, self.vote_open_l, sf.diag_l),
                has_wall(self.vote_wall_r, self.vote_open_r, sf.diag_r))

    def continue_next_cell(self) -> None:
        """Xác nhận đi thẳng tiếp sang ô kế tiếp mà không giảm tốc (Motion_ContinueNextCell)."""
        self.cell_dist_mm -= FULL_CELL
        self.cell_scan_started = False
        self.cell_checkpoint_ready = False
        self.cell_checkpoint_dispatched = False
        self.edge_synced_this_cell = False
        self._reset_cell_scan_votes()
        self.forward_start_tick = self._now_ms

    def commit_stop_at_center(self) -> None:
        """Ra lệnh giảm tốc và dừng sát tường / tâm ô phía trước để rẽ hoặc tỳ tường."""
        self.cell_checkpoint_ready = False
        if self.is_finished or self.current_state == MotionState.IDLE:
            return
        # Trừ 12mm quán tính phanh từ 305 PWM về đúng tâm ô / sát tường trước 45mm
        self.target_distance = FULL_CELL - 12.0
        self.current_state = MotionState.STOP_AT_CENTER
        self.is_finished = False

    def rotate(self, angle_deg: float) -> None:
        """Quay ngoặt nhanh sang hướng cần rẽ (+90° = Trái, -90° = Phải, ±180° = Quay đầu)."""
        self.cardinal_angle += angle_deg
        self.target_angle = self.cardinal_angle

        self.is_turn_left = angle_deg > 0.0
        self.post_turn_recenter_active = False
        self.just_finished_turn = False

        self.pid_gyro.reset()
        self.filtered_wall_error = 0.0
        self.straight_trim_pwm = 0.0

        self.early_open_left = False
        self.early_open_right = False
        self.latched_turn_left = False
        self.latched_turn_right = False

        self.current_state = MotionState.ROTATE
        self.is_finished = False
        self.is_settling = False
        self.rotate_start_tick = self._now_ms

    def stop(self) -> None:
        """Phanh dừng khẩn cấp 2 động cơ và đưa bộ điều khiển về trạng thái nghỉ (Motion_Stop)."""
        tb6612_brake()
        self.current_state = MotionState.IDLE
        self.is_finished = True
        self.is_settling = False
        self.cell_checkpoint_ready = False

    def set_fast_mode(self, enable_fast: bool) -> None:
        """Bật/tắt chế độ chạy tốc độ cao Speedrun (Motion_SetFastMode)."""
        self.is_fast_mode = enable_fast

    def is_finished_motion(self) -> bool:
        """Kiểm tra lệnh chuyển động hiện tại đã hoàn tất hay chưa (Motion_IsFinished)."""
        return self.is_finished

    def get_latched_turn_right(self) -> bool:
        """Đọc và xóa cờ chốt rẽ phải sớm (Motion_GetLatchedTurnRight)."""
        state: bool = self.latched_turn_right
        self.latched_turn_right = False
        return state

    def get_latched_turn_left(self) -> bool:
        """Đọc và xóa cờ chốt rẽ trái sớm (Motion_GetLatchedTurnLeft)."""
        state: bool = self.latched_turn_left
        self.latched_turn_left = False
        return state

    def align_heading_static(self) -> bool:
        """Vi chỉnh tinh góc mũi xe tại chỗ về đúng góc mục tiêu sau khi tỳ tường."""
        sf: SensorFusionData = sensor_fusion_get_data()
        heading_error: float = self.target_angle - sf.fused_angle

        if abs(heading_error) <= ALIGN_TOLERANCE_DEG:
            tb6612_brake()
            return True

        # Tính xung vi chỉnh tỷ lệ theo độ lệch góc, kẹp trong dải [95, 115] PWM
        align_pwm: float = MICRO_ALIGN_MIN_PWM + abs(heading_error) * 12.0
        if align_pwm > MICRO_ALIGN_MAX_PWM:
            align_pwm = MICRO_ALIGN_MAX_PWM

        if heading_error > 0.0:
            tb6612_set_speed(-int(align_pwm), int(align_pwm))
        else:
            tb6612_set_speed(int(align_pwm), -int(align_pwm))

        return False

    def soft_reverse(self, time_ms: int) -> None:
        """Chạy lùi nhẹ trong khoảng thời gian time_ms rồi phanh dừng (Motion_SoftReverse)."""
        hw_sim = get_hardware_sim()
        tb6612_set_speed(-int(DOCK_REVERSE_PWM), -int(DOCK_REVERSE_PWM))
        steps: int = max(1, int(round(time_ms / 10.0)))
        for _ in range(steps):
            hw_sim.step_physics(0.01)
            self._now_ms += 10
        tb6612_brake()
        for _ in range(3):
            hw_sim.step_physics(0.01)
            self._now_ms += 10

    def reset_odometry_at_center(self) -> None:
        """Đồng bộ lại góc và xóa quãng đường Odometry tại tâm ô (Motion_ResetOdometryAtCenter)."""
        sf: SensorFusionData = sensor_fusion_get_data()
        sf.fused_angle = self.cardinal_angle
        self.target_angle = self.cardinal_angle

        encoder_reset()
        sensor_fusion_reset_encoders()
        self.pid_wall.reset()
        self.pid_gyro.reset()
        self.filtered_wall_error = 0.0
        self.straight_trim_pwm = 0.0
        self.just_finished_turn = False
        self.post_turn_recenter_active = False
        self.stop()

    def snap_angle_to_cardinal(self) -> None:
        """Khóa góc hợp nhất về đúng bội số 90° sau khi tỳ phẳng đuôi xe vào tường."""
        sf: SensorFusionData = sensor_fusion_get_data()
        sf.fused_angle = self.cardinal_angle
        self.target_angle = self.cardinal_angle
        self.filtered_wall_error = 0.0
        self.straight_trim_pwm = 0.0
        self.pid_wall.reset()
        self.pid_gyro.reset()

    def reset_encoders_at_center(self) -> None:
        """Xóa toàn bộ bộ đếm xung Encoder và bộ lọc sau khi căn xong 2 vách tại tâm ô."""
        encoder_reset()
        sensor_fusion_reset_encoders()
        self.pid_wall.reset()
        self.pid_gyro.reset()
        self.filtered_wall_error = 0.0
        self.straight_trim_pwm = 0.0
        self.just_finished_turn = False
        self.post_turn_recenter_active = False
        self.stop()


    # BỘ ĐIỀU KHIỂN BÁM TIM & CĂN CHỈNH TÂM Ô NGAY LẬP TỨC SAU KHI RẼ

    def _compute_straight_steering(
        self, sf: SensorFusionData, dist_from_start: float, dt: float
    ) -> float:
        """Tính tín hiệu vi sai lái 2 bánh để giữ xe chạy chính giữa hành lang (ComputeStraightSteering)."""
        recenter_burst: bool = (
            self.post_turn_recenter_active
            and (0.0 <= dist_from_start <= POST_TURN_RECENTER_MM)
        )

        if recenter_burst:
            # Pha căn chỉnh tâm ô ngay lập tức (0 - 90mm sau cua): tăng hệ số kéo về tim đường
            self.filtered_wall_error = (
                0.45 * self.filtered_wall_error + 0.55 * sf.wall_error
            )

            angle_bias: float = self.filtered_wall_error * 0.35
            if angle_bias > 10.0:
                angle_bias = 10.0
            elif angle_bias < -10.0:
                angle_bias = -10.0

            dynamic_target_angle: float = self.target_angle + angle_bias
            heading_corr: float = self.pid_gyro.compute(
                sf.fused_angle, dynamic_target_angle, dt
            )
            wall_corr: float = (self.pid_wall.kp * 1.65) * self.filtered_wall_error

            correction: float = heading_corr + wall_corr + self.straight_trim_pwm
            if correction > 60.0:
                correction = 60.0
            elif correction < -60.0:
                correction = -60.0
            return correction

        # Pha hành trình ổn định sau khi đã vào đúng tim ô
        self.filtered_wall_error = (
            0.82 * self.filtered_wall_error + 0.18 * sf.wall_error
        )

        angle_bias = self.filtered_wall_error * 0.22
        if angle_bias > 6.5:
            angle_bias = 6.5
        elif angle_bias < -6.5:
            angle_bias = -6.5

        dynamic_target_angle = self.target_angle + angle_bias
        heading_corr = self.pid_gyro.compute(sf.fused_angle, dynamic_target_angle, dt)

        wall_corr = self.pid_wall.kp * self.filtered_wall_error
        if (not self.post_turn_recenter_active) and (0.0 <= dist_from_start < 25.0):
            wall_corr *= dist_from_start / 25.0

        # Chỉ tích phân sai số góc so với trục chuẩn cardinal (tránh windup do angle_bias)
        heading_err: float = self.target_angle - sf.fused_angle
        self.straight_trim_pwm += heading_err * 0.12 * dt
        if self.straight_trim_pwm > 8.0:
            self.straight_trim_pwm = 8.0
        elif self.straight_trim_pwm < -8.0:
            self.straight_trim_pwm = -8.0

        correction = heading_corr + wall_corr + self.straight_trim_pwm
        if correction > 52.0:
            correction = 52.0
        elif correction < -52.0:
            correction = -52.0

        return correction


    # VÒNG LẶP CẬP NHẬT CHUYỂN ĐỘNG 100HZ (TƯƠNG ĐƯƠNG Motion_Update)

    def update(self, dt: float) -> None:
        """Cập nhật quỹ đạo và xuất xung PWM điều khiển động cơ mỗi chu kỳ dt giây."""
        if dt > 0.0:
            self._now_ms += max(1, int(round(dt * 1000.0)))

        if self.current_state == MotionState.IDLE:
            return

        sf: SensorFusionData = sensor_fusion_get_data()


        # 1. CHẾ ĐỘ CHẠY THẲNG LIÊN TỤC & TIẾN SÁT TƯỜNG ĐỂ RẼ (EXPLORE / RETURN)

        if self.current_state in (MotionState.CONTINUOUS, MotionState.STOP_AT_CENTER):
            dist_l, dist_r = encoder_get_distance_mm()
            total_avg_mm: float = (dist_l + dist_r) * 0.5
            delta_mm: float = total_avg_mm - self.prev_enc_avg_mm
            self.prev_enc_avg_mm = total_avg_mm

            self.cell_dist_mm += delta_mm

            # Bảo vệ chống treo vòng lặp nếu vượt quá thời gian cho phép
            if (self._now_ms - self.forward_start_tick) > FORWARD_TIMEOUT_MS:
                self.last_failure = "Hết thời gian thực hiện lệnh chuyển động."
                self.stop()
                return

            # Phanh khẩn cấp Crash Guard khi mũi xe tiến quá sát tường trước (<= 32mm)
            if 10.0 < sf.front_dist <= CRASH_DIST_LIMIT_MM:
                need_cp: bool = (
                    self.current_state == MotionState.CONTINUOUS
                    and self.cell_dist_mm >= 85.0
                    and (not self.cell_checkpoint_dispatched)
                )
                self.stop()
                if need_cp:
                    self.cell_checkpoint_ready = True
                    self.cell_checkpoint_dispatched = True
                return

            # A. ĐỒNG BỘ CẠNH VÁCH (WALL-EDGE SYNC) - HIỆU CHUẨN MỐC 120.0MM CHO 16x16
            cur_edge_wall_l: bool = 1.0 < sf.diag_l < WALL_DIAG_THRESHOLD
            cur_edge_wall_r: bool = 1.0 < sf.diag_r < WALL_DIAG_THRESHOLD

            if (
                (not self.edge_synced_this_cell)
                and sf.front_dist > 135.0
                and (100.0 <= self.cell_dist_mm <= 135.0)
            ):
                # Phát hiện sườn xuống khi tia laser chéo vừa thoát khỏi mép tường bên hông
                left_falling: bool = (
                    self.prev_edge_wall_l
                    and (not cur_edge_wall_l)
                    and sf.diag_l >= SIDE_OPEN_EARLY_MM
                )
                right_falling: bool = (
                    self.prev_edge_wall_r
                    and (not cur_edge_wall_r)
                    and sf.diag_r >= SIDE_OPEN_EARLY_MM
                )

                if left_falling or right_falling:
                    # Kéo nhẹ tọa độ quãng đường trong ô về mốc hình học chuẩn 120.0mm
                    self.cell_dist_mm = (0.65 * self.cell_dist_mm) + (0.35 * WALL_EDGE_TARGET_MM)
                    self.edge_synced_this_cell = True

            self.prev_edge_wall_l = cur_edge_wall_l
            self.prev_edge_wall_r = cur_edge_wall_r

            # B. QUÉT VÁCH TRONG CỬA SỔ 15mm -> 82mm & CHỐT QUYẾT ĐỊNH TẠI 135mm
            if self.current_state == MotionState.CONTINUOUS:
                if (not self.cell_scan_started) and self.cell_dist_mm >= CELL_SCAN_START_MM:
                    self.cell_scan_started = True
                    self._reset_cell_scan_votes()

                if CELL_SCAN_START_MM <= self.cell_dist_mm <= CELL_SCAN_END_MM:
                    if sf.front_dist > 95.0:
                        if SIDE_OPEN_EARLY_MM <= sf.diag_l < 2000.0:
                            self.vote_open_l += 1
                        if SIDE_OPEN_EARLY_MM <= sf.diag_r < 2000.0:
                            self.vote_open_r += 1

                    if sf.front_dist > 120.0:
                        if 1.0 < sf.diag_l < WALL_DIAG_THRESHOLD:
                            self.vote_wall_l += 1
                        if 1.0 < sf.diag_r < WALL_DIAG_THRESHOLD:
                            self.vote_wall_r += 1

                # Nếu gặp tường trước chặn sớm khi đã đi qua nửa ô -> dừng ngay tại 45mm và chốt ô
                if (
                    sf.wall_front
                    and self.cell_dist_mm >= 85.0
                    and (10.0 < sf.front_dist <= EXPLORE_FRONT_STOP_MM)
                ):
                    need_cp = not self.cell_checkpoint_dispatched
                    self.stop()
                    if need_cp:
                        self.cell_checkpoint_ready = True
                        self.cell_checkpoint_dispatched = True
                    return

                # Kích hoạt cờ checkpoint khi xe đạt mốc 135mm để FSM quyết định bước tiếp theo
                if (not self.cell_checkpoint_dispatched) and self.cell_dist_mm >= CELL_DECISION_MM:
                    self.cell_checkpoint_ready = True
                    self.cell_checkpoint_dispatched = True

            # C. ĐIỀU KIỆN DỪNG SÁT TƯỜNG TRƯỚC (45mm) HOẶC TÂM Ô (168mm) ĐỂ QUAY NGOẶT
            if self.current_state == MotionState.STOP_AT_CENTER:
                if sf.wall_front:
                    if 10.0 < sf.front_dist <= EXPLORE_FRONT_STOP_MM:
                        self.stop()
                        return
                    if self.cell_dist_mm >= (self.target_distance + 20.0):
                        self.stop()
                        return
                else:
                    if self.cell_dist_mm >= self.target_distance:
                        self.stop()
                        return

            # D. TÍNH TOÁN TỐC ĐỘ & CĂN CHỈNH TIM Ô (305 PWM)
            base_speed: float = BASE_DRIVE_PWM

            # Dốc tăng tốc mượt trong 50mm đầu tiên khi mới xuất phát
            if total_avg_mm < 50.0:
                accel_ratio: float = max(0.0, total_avg_mm / 50.0)
                base_speed = MIN_DRIVE_PWM + ((BASE_DRIVE_PWM - MIN_DRIVE_PWM) * accel_ratio)

            # Hãm phanh theo ToF mắt trước từ 145mm -> dừng chuẩn tại 45mm
            if (
                self.cell_dist_mm > 80.0
                and sf.wall_front
                and (10.0 < sf.front_dist < 145.0)
            ):
                margin: float = max(0.0, sf.front_dist - EXPLORE_FRONT_STOP_MM)
                ratio: float = min(1.0, margin / (145.0 - EXPLORE_FRONT_STOP_MM))
                f_speed: float = MIN_DRIVE_PWM + ((BASE_DRIVE_PWM - MIN_DRIVE_PWM) * ratio)
                if f_speed < base_speed:
                    base_speed = f_speed

            # Giảm tốc mượt theo quãng đường còn lại khi chuẩn bị dừng tại tâm ô trống
            if self.current_state == MotionState.STOP_AT_CENTER:
                rem: float = self.target_distance - self.cell_dist_mm
                if rem < 62.0:
                    decel_ratio: float = max(0.0, rem / 62.0)
                    d_speed: float = MIN_DRIVE_PWM + ((BASE_DRIVE_PWM - MIN_DRIVE_PWM) * decel_ratio)
                    if d_speed < base_speed:
                        base_speed = d_speed

            correction: float = self._compute_straight_steering(sf, total_avg_mm, dt)
            if self.current_state == MotionState.STOP_AT_CENTER and abs(correction) > 26.0:
                correction = 26.0 if correction > 0.0 else -26.0

            speed_left: int = max(int(MIN_DRIVE_PWM), int(base_speed + correction))
            speed_right: int = max(int(MIN_DRIVE_PWM), int(base_speed - correction))
            tb6612_set_speed(speed_left, speed_right)


        # 2. CHẾ ĐỘ ĐI THẲNG CỐ ĐỊNH (SPEEDRUN 16x16 & TIẾN NGẮN SAU TỲ TƯỜNG)

        elif self.current_state == MotionState.FORWARD:
            dist_l, dist_r = encoder_get_distance_mm()
            raw_dist: float = (dist_l + dist_r) * 0.5

            # Đồng bộ cạnh vách ở các ô trung gian (khóa trước vùng phanh 155mm)
            cur_edge_wall_l = 1.0 < sf.diag_l < WALL_DIAG_THRESHOLD
            cur_edge_wall_r = 1.0 < sf.diag_r < WALL_DIAG_THRESHOLD

            if self.target_distance >= 60.0 and sf.front_dist > 135.0:
                est_dist: float = raw_dist + self.fwd_dist_offset
                if 0.0 < est_dist < (self.target_distance - 155.0):
                    cell_idx: int = int(est_dist // FULL_CELL)
                    local_dist: float = est_dist - (float(cell_idx) * FULL_CELL)

                    if cell_idx != self.last_fwd_sync_cell and (100.0 <= local_dist <= 135.0):
                        left_falling = (
                            self.prev_edge_wall_l
                            and (not cur_edge_wall_l)
                            and sf.diag_l >= SIDE_OPEN_EARLY_MM
                        )
                        right_falling = (
                            self.prev_edge_wall_r
                            and (not cur_edge_wall_r)
                            and sf.diag_r >= SIDE_OPEN_EARLY_MM
                        )

                        if left_falling or right_falling:
                            expected_total: float = (float(cell_idx) * FULL_CELL) + WALL_EDGE_TARGET_MM
                            self.fwd_dist_offset += 0.35 * (expected_total - est_dist)
                            self.fwd_dist_offset = max(-35.0, min(15.0, self.fwd_dist_offset))
                            self.last_fwd_sync_cell = cell_idx

            self.prev_edge_wall_l = cur_edge_wall_l
            self.prev_edge_wall_r = cur_edge_wall_r

            current_dist: float = raw_dist + self.fwd_dist_offset

            if (self._now_ms - self.forward_start_tick) > FORWARD_TIMEOUT_MS:
                self.last_failure = "Hết thời gian thực hiện lệnh chuyển động."
                self.stop()
                return

            if 10.0 < sf.front_dist <= CRASH_DIST_LIMIT_MM:
                self.stop()
                return

            # Dừng sát tường trước (45.0mm) hoặc dừng tâm ô (target_distance) rồi mới quay ngoặt
            active_front_stop: float = (
                FAST_FRONT_STOP_MM if self.is_fast_mode else EXPLORE_FRONT_STOP_MM
            )

            if sf.wall_front and self.target_distance >= 60.0:
                if 10.0 < sf.front_dist <= active_front_stop:
                    self.stop()
                    return
                if current_dist >= (self.target_distance + 20.0):
                    self.stop()
                    return
            else:
                if current_dist >= self.target_distance:
                    self.stop()
                    return

            remaining_dist: float = self.target_distance - current_dist
            fast_top_pwm: float = (
                FAST_DRIVE_LONG_PWM
                if self.target_distance >= (3.5 * FULL_CELL)
                else FAST_DRIVE_SHORT_PWM
            )
            max_drive_pwm: float = fast_top_pwm if self.is_fast_mode else BASE_DRIVE_PWM
            base_speed = max_drive_pwm

            if self.target_distance < 60.0:
                # Chế độ bò chậm chính xác (115 -> 90 PWM) cho bước tiến 40mm sau khi tỳ đuôi tường
                base_speed = 115.0
                if remaining_dist < 12.0:
                    crawl: float = max(0.0, remaining_dist / 12.0)
                    base_speed = 90.0 + (25.0 * crawl)
            else:
                # Dốc tăng/giảm tốc căn chỉnh cho dải 420 - 505 PWM
                accel_zone: float = 70.0 if self.is_fast_mode else 50.0
                decel_zone: float = 150.0 if self.is_fast_mode else 62.0

                if current_dist < accel_zone:
                    accel: float = max(0.0, current_dist / accel_zone)
                    base_speed = MIN_DRIVE_PWM + ((max_drive_pwm - MIN_DRIVE_PWM) * accel)
                elif remaining_dist < decel_zone:
                    decel: float = max(0.0, remaining_dist / decel_zone)
                    base_speed = MIN_DRIVE_PWM + ((max_drive_pwm - MIN_DRIVE_PWM) * decel)

                # Phanh sớm theo ToF mắt trước từ 180mm -> dừng sát tường tại 45mm
                front_decel_start: float = 180.0 if self.is_fast_mode else 145.0
                if 10.0 < sf.front_dist < front_decel_start:
                    margin = max(0.0, sf.front_dist - active_front_stop)
                    ratio = min(1.0, margin / (front_decel_start - active_front_stop))
                    f_speed = MIN_DRIVE_PWM + ((max_drive_pwm - MIN_DRIVE_PWM) * ratio)
                    if f_speed < base_speed:
                        base_speed = f_speed

            if self.target_distance < 60.0:
                correction = self.pid_gyro.compute(sf.fused_angle, self.target_angle, dt)
                correction = max(-20.0, min(20.0, correction))
            else:
                correction = self._compute_straight_steering(sf, current_dist, dt)
                if remaining_dist < 45.0 and abs(correction) > 26.0:
                    correction = 26.0 if correction > 0.0 else -26.0

            speed_left = max(int(MIN_DRIVE_PWM), int(base_speed + correction))
            speed_right = max(int(MIN_DRIVE_PWM), int(base_speed - correction))
            tb6612_set_speed(speed_left, speed_right)


        # 3. QUAY NGOẶT NHANH SANG HƯỚNG CẦN RẼ (SNAP PIVOT TURN)

        elif self.current_state == MotionState.ROTATE:
            angle_error: float = self.target_angle - sf.fused_angle
            # Bật pha phanh xung ngược sớm 4.0 độ trước đích để triệt tiêu quán tính quay cao
            target_reached: bool = (
                (angle_error <= 4.0) if self.is_turn_left else (angle_error >= -4.0)
            )

            if self.is_settling or target_reached:
                if not self.is_settling:
                    self.is_settling = True
                    self.settle_start_tick = self._now_ms
                    if self.is_turn_left:
                        tb6612_set_speed(int(REVERSE_BRAKE_PWM), -int(REVERSE_BRAKE_PWM))
                    else:
                        tb6612_set_speed(-int(REVERSE_BRAKE_PWM), int(REVERSE_BRAKE_PWM))
                    return

                settle_elapsed: int = self._now_ms - self.settle_start_tick

                if settle_elapsed < REVERSE_BRAKE_TIME_MS:
                    # Pha 1 (0..19ms): Đảo chiều xung 165 PWM phanh chủ động dập quán tính xoay
                    if self.is_turn_left:
                        tb6612_set_speed(int(REVERSE_BRAKE_PWM), -int(REVERSE_BRAKE_PWM))
                    else:
                        tb6612_set_speed(-int(REVERSE_BRAKE_PWM), int(REVERSE_BRAKE_PWM))
                elif settle_elapsed < PASSIVE_BRAKE_END_MS:
                    # Pha 2 (19..30ms): Khóa phanh ngắn mạch giữ chặt 2 bánh
                    tb6612_brake()
                elif settle_elapsed < SETTLING_TIME_MS:
                    # Pha 3 (30..52ms): Vi chỉnh tinh góc về đúng sai số ±0.8 độ
                    align_error: float = self.target_angle - sf.fused_angle
                    if abs(align_error) > ALIGN_TOLERANCE_DEG:
                        align_pwm: float = min(
                            MICRO_ALIGN_MAX_PWM,
                            MICRO_ALIGN_MIN_PWM + abs(align_error) * 12.0,
                        )
                        if align_error > 0.0:
                            tb6612_set_speed(-int(align_pwm), int(align_pwm))
                        else:
                            tb6612_set_speed(int(align_pwm), -int(align_pwm))
                    else:
                        tb6612_brake()
                else:
                    # Kết thúc pha ổn định: Dừng hẳn và bật cờ kích hoạt căn tâm sau cua
                    self.stop()
                    self.just_finished_turn = True
                    return
                return

            # Bảo vệ chống kẹt xoay quá 2 giây
            if (self._now_ms - self.rotate_start_tick) > ROTATE_TIMEOUT_MS:
                self.last_failure = "Hết thời gian thực hiện lệnh chuyển động."
                self.stop()
                self.just_finished_turn = True
                return

            # Tính xung xoay PID góc kẹp trong dải [205, 345/390] PWM
            turn_effort: float = self.pid_gyro.compute(self.target_angle, sf.fused_angle, dt)
            turn_pwm: float = abs(turn_effort)
            max_rot: float = FAST_ROTATE_MAX_PWM if self.is_fast_mode else EXPLORE_ROTATE_MAX_PWM

            if turn_pwm < MIN_ROTATE_PWM:
                turn_pwm = MIN_ROTATE_PWM
            elif turn_pwm > max_rot:
                turn_pwm = max_rot

            if self.is_turn_left:
                tb6612_set_speed(-int(turn_pwm), int(turn_pwm))
            else:
                tb6612_set_speed(int(turn_pwm), -int(turn_pwm))


# 4. THỂ HIỆN DÙNG CHUNG & HÀM TIỆN ÍCH (TƯƠNG THÍCH CÚ PHÁP GỌI HÀM TRONG C)

_default_motion = MotionController()


def get_motion_controller() -> MotionController:
    """Lấy tham chiếu tới đối tượng MotionController dùng chung toàn chương trình."""
    return _default_motion


motion_init = _default_motion.init
motion_update = _default_motion.update
motion_move_forward = _default_motion.move_forward
motion_start_continuous_forward = _default_motion.start_continuous_forward
motion_is_cell_checkpoint_ready = _default_motion.is_cell_checkpoint_ready
motion_get_cell_wall_votes = _default_motion.get_cell_wall_votes
motion_continue_next_cell = _default_motion.continue_next_cell
motion_commit_stop_at_center = _default_motion.commit_stop_at_center
motion_rotate = _default_motion.rotate
motion_stop = _default_motion.stop
motion_is_finished = _default_motion.is_finished_motion
motion_get_latched_turn_right = _default_motion.get_latched_turn_right
motion_get_latched_turn_left = _default_motion.get_latched_turn_left
motion_update_pid_wall = _default_motion.update_pid_wall
motion_update_pid_gyro = _default_motion.update_pid_gyro
motion_align_heading_static = _default_motion.align_heading_static
motion_set_fast_mode = _default_motion.set_fast_mode
motion_soft_reverse = _default_motion.soft_reverse
motion_reset_odometry_at_center = _default_motion.reset_odometry_at_center
motion_snap_angle_to_cardinal = _default_motion.snap_angle_to_cardinal
motion_reset_encoders_at_center = _default_motion.reset_encoders_at_center
