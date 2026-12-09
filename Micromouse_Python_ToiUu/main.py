# -*- coding: utf-8 -*-
"""
@file    : main.py
@brief   : Chương trình điều khiển chính Micromouse 16x16 (Vòng lặp 100Hz + Giao diện 2 Tab):
           - Tab 1: Mô phỏng 16x16 với 4 tia cảm biến Laser ToF (FL, DL, DR, FR) và điều kiện
             tỳ 2 vách vuông góc (Dual-Wall Docking) đồng bộ 100% với firmware STM32 thực tế:
               + Lượt đi (Explore): đủ >= 20 ô thẳng HOẶC >= 7 góc cua 90°
               + Lượt về (Return) : đủ >= 16 ô thẳng HOẶC >= 6 góc cua 90° (reset khi rời vùng đích)
               + DOCK_ONLY_DEAD_END = True: chỉ tỳ khi gặp ngõ cụt 3 vách, tường trước phẳng & ngoài vùng đích
               + Tỳ 2 vách vuông góc (Vách trước -> Vách bên, ép 450ms) và tỳ Tây -> Nam tại (0,0)
           - Tab 2: Thực-Ảo / Xe thật qua Bluetooth JDY-31 (vẽ bản đồ 16x16 realtime, ToF, gửi lệnh PID)
           - Hỗ trợ chạy giao diện Pygame gốc qua: python main.py --pygame
"""

from copy import copy
from enum import IntEnum
from math import cos, hypot, radians, sin
import queue
import re
import sys
import threading
import tkinter as tk
from tkinter import messagebox, ttk

from core.config import (
    D_AXLE_TO_REAR_MM,
    FULL_CELL,
)
from core.flash_storage import flash_save_data
from core.maze_solver import (
    Action,
    Direction,
    get_default_maze_solver,
    is_center_goal_cell,
    maze_compute_turn_penalty_floodfill,
    maze_get_consecutive_forward_steps,
    maze_get_next_action,
    maze_get_position,
    maze_init,
    maze_is_goal_reached,
    maze_is_optimal_path_found,
    maze_load_from_flash,
    maze_save_to_flash,
    maze_set_target_goal,
    maze_update_position,
    maze_update_walls,
)
from core.motion_controller import (
    get_motion_controller,
    motion_commit_stop_at_center,
    motion_continue_next_cell,
    motion_get_cell_wall_votes,
    motion_init,
    motion_is_cell_checkpoint_ready,
    motion_is_finished,
    motion_move_forward,
    motion_reset_encoders_at_center,
    motion_reset_odometry_at_center,
    motion_rotate,
    motion_set_fast_mode,
    motion_snap_angle_to_cardinal,
    motion_start_continuous_forward,
    motion_stop,
    motion_update,
)
from core.sensor_fusion import (
    SensorFusionData,
    sensor_fusion_get_data,
    sensor_fusion_init,
    sensor_fusion_update,
)
from drivers.bt_debug import (
    bt_init_rx,
    bt_process,
    get_bt_debugger,
    is_bt_stream_enabled,
    log_maze_pos,
    log_maze_stat,
    log_srch,
    log_sys,
    log_wrn,
)
from drivers.hardware_sim import (
    encoder_get_distance_mm,
    encoder_init,
    get_hardware_sim,
    mpu6500_get_data,
    mpu6500_init,
    mpu6500_read_gyroz,
    tb6612_init,
    tb6612_set_speed,
    vl53l0x_init_all,
    vl53l0x_read_all,
)

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False


# ==============================================================================
# 1. CÁC HẰNG SỐ CHU KỲ ĐIỀU KHIỂN & ĐIỀU KIỆN TỲ TƯỜNG (ĐỒNG BỘ main.c THỰC TẾ)
# ==============================================================================

CONTROL_DT_S: float = 0.01
CONTROL_DT_MS: int = 10
DIR_CHARS: tuple[str, str, str, str] = ("N", "E", "S", "W")
MAZE_SIZE: int = 16

# Ngưỡng kích hoạt tỳ 2 vách (Dual-Wall Docking) giống hệt firmware STM32 main.c
DOCK_EXPLORE_STEPS_TH: int = 20     # Lượt đi: tỳ sau >= 20 ô thẳng
DOCK_EXPLORE_TURNS_TH: int = 7      # Lượt đi: tỳ sau >= 7 góc cua 90°
DOCK_RETURN_STEPS_TH: int = 16      # Lượt về: tỳ sau >= 16 ô thẳng
DOCK_RETURN_TURNS_TH: int = 6       # Lượt về: tỳ sau >= 6 góc cua 90°
DOCK_ONLY_DEAD_END: bool = True     # True = chỉ tỳ ở ngõ cụt 3 vách (bỏ tỳ ở góc chữ L)
                                    # False = tỳ cả ngõ cụt 3 vách lẫn góc chữ L

# Tham số vật lý khi lùi ép vách (đồng bộ main.c)
DOCK_REVERSE_PWM: int = 220         # Xung lùi ép đuôi vào tường
DOCK_PRESS_TIME_MS: int = 450       # Thời gian ép tường mỗi vách (ms)
DOCK_BRAKE_SETTLE_MS: int = 65      # Phanh ổn định sau khi nhả xung ép (ms)
DOCK_FINAL_SETTLE_MS: int = 120     # Ổn định tại tâm ô sau khi xong 2 vách (ms)
DOCK_FRONT_CONFIRM_MAX_MM: float = 135.0
DOCK_FRONT_DIFF_MAX_MM: float = 35.0


# ==============================================================================
# 2. MÁY TRẠNG THÁI HỆ THỐNG CHÍNH & PHA CHUYỂN ĐỘNG CON (FSM)
# ==============================================================================

TURN_ANGLES = {Action.TURN_LEFT: 90.0, Action.TURN_RIGHT: -90.0, Action.TURN_AROUND: 180.0}


class SystemState(IntEnum):
    """Các trạng thái vận hành cấp cao của robot Micromouse (tương đương SystemState_t trong main.c)."""

    IDLE_WAIT = 0
    EXPLORE_TO_GOAL = 1
    GOAL_CELEBRATION = 2
    RETURN_TO_START = 3
    ALIGN_AT_START = 4
    SPEEDRUN = 5


class SubPhase(IntEnum):
    """Các pha thực thi chi tiết bên trong mỗi bước di chuyển của FSM."""

    DECIDE_NEXT = 0
    MOVING_CONTINUOUS = 1
    STOPPING_TO_TURN = 2
    EXECUTING_FORWARD = 3
    EXECUTING_TURN = 4
    DUAL_WALL_DOCKING = 5


# ==============================================================================
# 3. LỚP ĐIỀU PHỐI ỨNG DỤNG MICROMOUSE (TƯƠNG ĐƯƠNG VÒNG LẶP while(1) TRONG main.c)
# ==============================================================================

class MicromouseApp:
    """Lớp điều khiển toàn bộ chu trình dò đường, tỳ 2 vách, lưu Flash, Speedrun và hiển thị."""

    def __init__(self, data_dir=None):
        """Khởi tạo các lớp đo, điều khiển, tìm đường và trạng thái của phiên mô phỏng."""
        from pathlib import Path

        self.data_dir = Path(data_dir) if data_dir is not None else Path(__file__).resolve().parent / "maps"
        self.hw_sim = get_hardware_sim()
        self.maze_solver = get_default_maze_solver()
        self.motion_ctrl = get_motion_controller()
        self.bt_debug = get_bt_debugger()
        tb6612_init()
        encoder_init()
        vl53l0x_init_all()
        mpu6500_init()
        bt_init_rx()
        motion_init()
        self.elapsed_ms = 0
        self.last_telemetry_ms = 0
        self.last_vl_data = None
        self._reset_docking_counters()
        self.select_map(0)

    def _reset_docking_counters(self):
        """Đặt lại bộ đếm quãng đường/góc cua và cờ trạng thái tỳ 2 vách."""
        self.steps_since_dock: int = 0
        self.turns_since_dock: int = 0
        self.need_docking: bool = False
        self.pending_docking: bool = False
        self.dock_side_left: bool = True
        self.dock_step: int = 0
        self.dock_count: int = 0

    def _reset_pose(self):
        """Khởi tạo lại đo lường, bộ điều khiển và tư thế tại đầu mỗi lượt."""
        motion_stop()
        self.hw_sim.reset_to_start()
        sensor_fusion_init()
        motion_reset_odometry_at_center()
        self.hw_sim.mpu_data.gyro_z_raw = 0.0
        self.motion_ctrl.last_failure = ""
        # Lấp cửa sổ trung vị và bộ xác nhận trước quyết định đầu tiên.
        for _ in range(3):
            self._update_sensors(CONTROL_DT_S)

    def select_map(self, index):
        """Dừng xe rồi nạp hình học và vùng Flash cùng seed, xóa số liệu lượt cũ."""
        from collections import deque
        from core.flash_storage import select_flash
        from drivers.hardware_sim import SimulatedMaze16x16
        from sim.settings import MAP_SEEDS

        if not 0 <= index < len(MAP_SEEDS):
            raise ValueError("Chỉ số mê cung ngoài phạm vi")
        motion_stop()
        self.map_index = index
        seed = MAP_SEEDS[index]
        self.hw_sim.true_maze = SimulatedMaze16x16(seed)
        select_flash(self.data_dir / f"maze_{seed}.bin")
        self._reset_pose()
        self._reset_docking_counters()
        self.has_valid_map = maze_load_from_flash()
        self.sys_state = SystemState.IDLE_WAIT
        self.sub_phase = SubPhase.DECIDE_NEXT
        self.pending_action = Action.STOP
        self.pending_fwd_steps = 1
        self.align_sub_step = 0
        self.phase_timer_ms = 0
        self.results = {}
        self.trace = {
            s.name: deque(maxlen=8000)
            for s in (SystemState.EXPLORE_TO_GOAL, SystemState.RETURN_TO_START, SystemState.SPEEDRUN)
        }
        self.notice = "Đã có bản đồ. Có thể chạy nhanh." if self.has_valid_map else "Chưa dò mê cung này."
        self.last_fault = ""
        self.segment_started_ms = self.elapsed_ms
        self.progress_marker = None
        self.last_progress_ms = self.elapsed_ms

    def _stop_with_message(self, message, *, fault=False):
        """Phanh xe và trả quyền điều khiển cho người dùng, lưu lý do nếu có lỗi."""
        motion_stop()
        motion_set_fast_mode(False)
        self.sys_state = SystemState.IDLE_WAIT
        self.sub_phase = SubPhase.DECIDE_NEXT
        self.notice = message
        self.last_fault = message if fault else ""

    def tick(self):
        """Chạy đúng 10 ms mô phỏng và ghi nhận chuyển pha, quỹ đạo, thời gian."""
        previous = self.sys_state
        self._control_tick_100hz()
        if previous == SystemState.IDLE_WAIT:
            return
        if self.last_fault:
            return
        if self.motion_ctrl.last_failure:
            self._stop_with_message(self.motion_ctrl.last_failure, fault=True)
            return
        phase = previous.name
        if phase in self.trace:
            points = self.trace[phase]
            point = (self.hw_sim.pos_x_mm, self.hw_sim.pos_y_mm)
            if not points or hypot(point[0] - points[-1][0], point[1] - points[-1][1]) >= 12:
                points.append(point)

        # Tọa độ mô hình chỉ dùng để kiểm chứng kết quả. Bộ giải chỉ nhận thông tin đo.
        if previous != self.sys_state:
            cell = (int(self.hw_sim.pos_x_mm // FULL_CELL), int(self.hw_sim.pos_y_mm // FULL_CELL))
            if previous == SystemState.EXPLORE_TO_GOAL and self.sys_state == SystemState.GOAL_CELEBRATION:
                arrived = is_center_goal_cell(*cell)
            elif previous == SystemState.RETURN_TO_START and self.sys_state == SystemState.ALIGN_AT_START:
                arrived = cell == (0, 0)
            elif previous == SystemState.SPEEDRUN and self.sys_state == SystemState.IDLE_WAIT:
                arrived = maze_is_goal_reached() and is_center_goal_cell(*cell)
            else:
                arrived = None
            if arrived is False:
                self._stop_with_message(f"Chưa tới đích của pha {phase}. Xe đang ở ô {cell}.", fault=True)
                return
            if arrived:
                self.results[phase] = (self.elapsed_ms - self.segment_started_ms) / 1000
                if previous == SystemState.SPEEDRUN:
                    self.notice = "Xe đã về tâm. Có thể chạy lại hoặc đối chiếu hai lượt."
            if self.sys_state == SystemState.RETURN_TO_START:
                self.segment_started_ms = self.elapsed_ms
            if previous == SystemState.ALIGN_AT_START and self.sys_state == SystemState.IDLE_WAIT:
                if not self.has_valid_map:
                    self._stop_with_message("Lưu bản đồ thất bại. Kiểm tra quyền ghi.", fault=True)
                else:
                    self.notice = "Đã tỳ 2 vách Tây -> Nam tại (0,0) & lưu bản đồ. Nhấn Chạy nhanh."
        pos = maze_get_position()
        marker = (self.sys_state, self.sub_phase, pos.x, pos.y, pos.dir, self.align_sub_step, self.dock_step)
        if marker != self.progress_marker:
            self.progress_marker = marker
            self.last_progress_ms = self.elapsed_ms
        elif self.elapsed_ms - self.last_progress_ms > 15000:
            self._stop_with_message("Xe không hoàn tất thao tác sau 15 s mô phỏng.", fault=True)

    def _complete_search_leg(self, is_returning):
        """Chuyển pha khi đã dừng ở tâm hoặc khi quay lại ô xuất phát."""
        motion_stop()
        self.phase_timer_ms = 0
        if is_returning:
            self.sys_state = SystemState.ALIGN_AT_START
            self.align_sub_step = 0
            log_srch("Da ve (0,0)! Bat dau ty 2 vach Tay -> Nam va luu ban do.\r\n")
        else:
            self.sys_state = SystemState.GOAL_CELEBRATION
            log_srch("Da den tam 16x16! Chuan bi quay ve.\r\n")

    # XỬ LÝ NÚT NHẤN PHẦN CỨNG: MODE (PA2) VÀ RESET (NRST + XÓA FLASH)

    def _update_sensors(self, dt: float) -> None:
        """Đọc dữ liệu IMU, 4 mắt laser ToF, Encoder và cập nhật bộ lọc SensorFusion."""
        mpu6500_read_gyroz(dt)
        vl_data = vl53l0x_read_all()
        self.last_vl_data = vl_data
        mpu_data = mpu6500_get_data()
        dist_l_mm, dist_r_mm = encoder_get_distance_mm()
        sensor_fusion_update(vl_data, mpu_data, dist_l_mm, dist_r_mm, dt)

    def _handle_hard_reset(self):
        """Xóa bản đồ đang chọn, xóa vệt và đưa xe về vạch xuất phát."""
        from core.flash_storage import flash_erase_maze_sector

        motion_stop()
        if not flash_erase_maze_sector():
            self._stop_with_message("Không xóa được bản đồ. Kiểm tra quyền ghi thư mục.")
            return
        self.select_map(self.map_index)
        self.notice = "Đã xóa bản đồ của mê cung này. Sẵn sàng dò lại."

    def _handle_mode_button(self):
        """MODE bắt đầu lượt thích hợp hoặc dừng lượt đang chạy."""
        if self.sys_state != SystemState.IDLE_WAIT:
            self._stop_with_message("Đã dừng lượt. Nhấn MODE để chạy lại từ xuất phát.")
            return
        self._reset_pose()
        self._reset_docking_counters()
        self.sub_phase = SubPhase.DECIDE_NEXT
        self.phase_timer_ms = 0
        self.align_sub_step = 0
        if self.has_valid_map and maze_load_from_flash():
            self.sys_state = SystemState.SPEEDRUN
            motion_set_fast_mode(True)
        else:
            self.has_valid_map = False
            maze_init()
            self.sys_state = SystemState.EXPLORE_TO_GOAL
            motion_set_fast_mode(False)
        self.notice = ""
        self.last_fault = ""
        self.segment_started_ms = self.elapsed_ms
        self.last_progress_ms = self.elapsed_ms
        self.progress_marker = None
        self.trace[self.sys_state.name].clear()
        if self.sys_state == SystemState.EXPLORE_TO_GOAL:
            self.trace["RETURN_TO_START"].clear()
        self.results.pop(self.sys_state.name, None)

    # ==========================================================================
    # LOGIC KIỂM TRA ĐIỀU KIỆN & THỰC THI TỲ 2 VÁCH VUÔNG GÓC (DUAL-WALL DOCKING)
    # ==========================================================================

    def _angle_for_action(self, act):
        """Quy đổi rẽ trái/phải và quay đầu sang độ theo quy ước của IMU."""
        return TURN_ANGLES.get(act, 0.0)

    def _update_docking_threshold(self, is_returning: bool) -> None:
        """Bật cờ need_docking khi đạt ngưỡng số ô thẳng hoặc số góc cua 90° của lượt hiện tại."""
        steps_th = DOCK_RETURN_STEPS_TH if is_returning else DOCK_EXPLORE_STEPS_TH
        turns_th = DOCK_RETURN_TURNS_TH if is_returning else DOCK_EXPLORE_TURNS_TH
        if self.steps_since_dock >= steps_th or self.turns_since_dock >= turns_th:
            self.need_docking = True

    def _is_front_wall_confirmed(self, sf: SensorFusionData) -> bool:
        """
        Xác nhận tường trước phẳng & rõ nét bằng cả 2 mắt ToF thẳng (FL, FR),
        giống hệt biểu thức front_confirmed trong main.c thực tế:
          10 < front_l <= 135 mm, 10 < front_r <= 135 mm, |front_l - front_r| <= 35 mm.
        """
        vl = self.last_vl_data
        if vl is not None and hasattr(vl, "front_l") and hasattr(vl, "front_r"):
            fl = float(vl.front_l)
            fr = float(vl.front_r)
            return (
                10.0 < fl <= DOCK_FRONT_CONFIRM_MAX_MM
                and 10.0 < fr <= DOCK_FRONT_CONFIRM_MAX_MM
                and abs(fl - fr) <= DOCK_FRONT_DIFF_MAX_MM
            )
        return sf.wall_front and (10.0 < sf.front_dist <= DOCK_FRONT_CONFIRM_MAX_MM)

    def _check_docking_trigger(self, sf: SensorFusionData, next_act: Action, is_returning: bool) -> bool:
        """
        Kiểm tra đủ 4 điều kiện kích hoạt tỳ 2 vách thực tế tại mốc chốt 135mm:
          1. Đạt ngưỡng số ô / số góc cua (need_docking == True)
          2. Tường trước phẳng & rõ nét từ 2 mắt FL/FR (front_confirmed == True)
          3. Ngoài vùng trung tâm đích 2x2 (7,7)-(8,8) và chưa chạm mục tiêu
          4. Địa hình ngõ cụt 3 vách (hoặc thêm góc chữ L nếu DOCK_ONLY_DEAD_END == False)
        """
        if not self.need_docking:
            return False

        pos = maze_get_position()
        if is_center_goal_cell(pos.x, pos.y):
            return False
        if (not is_returning) and maze_is_goal_reached():
            return False
        if is_returning and pos.x == 0 and pos.y == 0:
            return False

        if not self._is_front_wall_confirmed(sf):
            return False

        # Địa hình ngõ cụt 3 vách: có tường trước, tường trái, tường phải và lệnh quay đầu 180°
        if sf.wall_left and sf.wall_right and next_act == Action.TURN_AROUND:
            self.dock_side_left = True
            return True

        # Tùy chọn mở rộng cho góc chữ L (chỉ bật khi DOCK_ONLY_DEAD_END = False)
        if not DOCK_ONLY_DEAD_END:
            if sf.wall_left and next_act == Action.TURN_RIGHT:
                self.dock_side_left = True
                return True
            if sf.wall_right and next_act == Action.TURN_LEFT:
                self.dock_side_left = False
                return True

        return False

    def _begin_dual_wall_docking(self) -> None:
        """Khởi động chuỗi tỳ 2 vách vuông góc: Vách trước -> Vách bên (đồng bộ SYS_STATE_DOCKING)."""
        self.pending_docking = False
        self.need_docking = False
        self.steps_since_dock = 0
        self.turns_since_dock = 0
        self.dock_step = 1
        self.phase_timer_ms = 0
        self.dock_count += 1
        self.sub_phase = SubPhase.DUAL_WALL_DOCKING

        pos = maze_get_position()
        log_srch(f"[DOCK] Kich hoat ty 2 vach tai ngo cut ({pos.x},{pos.y}).\r\n")
        motion_rotate(180.0 if self.dock_side_left else -180.0)

    def _step_dual_wall_docking(self, sf: SensorFusionData) -> None:
        """
        Thực thi quy trình tỳ 2 vách vuông góc chuẩn giống hệt SYS_STATE_DOCKING trong main.c:
          Step 1 -> Chờ xoay 180° xong, bắt đầu lùi ép vách trước (-220 PWM)
          Step 2 -> Duy trì ép vách trước 450ms rồi phanh
          Step 25 -> Chờ ổn định 65ms, khóa góc chuẩn và tiến ra tâm ô
          Step 3 -> Chờ về tâm xong, xoay ±90° đưa đuôi áp vách bên thứ 2
          Step 4 -> Chờ xoay 90° xong, bắt đầu lùi ép vách bên (-220 PWM)
          Step 5 -> Duy trì ép vách bên 450ms rồi phanh
          Step 55 -> Chờ ổn định 65ms, khóa góc chuẩn và tiến ra tâm ô
          Step 6 -> Chờ về tâm xong, phanh ổn định
          Step 7 -> Chờ 120ms, reset Encoder, cập nhật hướng logic mới và tiếp tục dò
        """
        if self.dock_step == 1:
            if motion_is_finished():
                tb6612_set_speed(-DOCK_REVERSE_PWM, -DOCK_REVERSE_PWM)
                self.phase_timer_ms = 0
                self.dock_step = 2

        elif self.dock_step == 2:
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_PRESS_TIME_MS:
                motion_stop()
                self.phase_timer_ms = 0
                self.dock_step = 25

        elif self.dock_step == 25:
            motion_stop()
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_BRAKE_SETTLE_MS:
                motion_snap_angle_to_cardinal()
                motion_set_fast_mode(False)
                motion_move_forward(D_AXLE_TO_REAR_MM)
                self.dock_step = 3

        elif self.dock_step == 3:
            if motion_is_finished():
                motion_rotate(90.0 if self.dock_side_left else -90.0)
                self.dock_step = 4

        elif self.dock_step == 4:
            if motion_is_finished():
                tb6612_set_speed(-DOCK_REVERSE_PWM, -DOCK_REVERSE_PWM)
                self.phase_timer_ms = 0
                self.dock_step = 5

        elif self.dock_step == 5:
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_PRESS_TIME_MS:
                motion_stop()
                self.phase_timer_ms = 0
                self.dock_step = 55

        elif self.dock_step == 55:
            motion_stop()
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_BRAKE_SETTLE_MS:
                motion_snap_angle_to_cardinal()
                motion_set_fast_mode(False)
                motion_move_forward(D_AXLE_TO_REAR_MM)
                self.dock_step = 6

        elif self.dock_step == 6:
            if motion_is_finished():
                motion_stop()
                self.phase_timer_ms = 0
                self.dock_step = 7

        elif self.dock_step == 7:
            motion_stop()
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_FINAL_SETTLE_MS:
                motion_reset_encoders_at_center()
                # Tổng xoay thực tế sau 180° + (+90°) = Rẽ phải (+1); sau -180° + (-90°) = Rẽ trái (+3)
                maze_update_position(Action.TURN_RIGHT if self.dock_side_left else Action.TURN_LEFT)
                if sf.wall_front:
                    maze_update_walls(sf)
                log_srch("[DOCK] Da can chuan 2 vach & on dinh tai tam o!\r\n")
                self.dock_step = 0
                self.sub_phase = SubPhase.DECIDE_NEXT

    def _step_explore_or_return(self, sf: SensorFusionData, is_returning: bool) -> None:
        """Thực thi logic dò đường tìm đích hoặc dò mở rộng đường về (0,0)."""
        if self.sub_phase == SubPhase.DUAL_WALL_DOCKING:
            self._step_dual_wall_docking(sf)
            return

        if self.sub_phase == SubPhase.DECIDE_NEXT:
            maze_update_walls(sf)
            pos = maze_get_position()
            log_maze_pos(pos.x, pos.y, DIR_CHARS[int(pos.dir)])

            if maze_is_goal_reached():
                self._complete_search_leg(is_returning)
                return

            act: Action = maze_get_next_action(sf)
            if act == Action.FORWARD:
                motion_start_continuous_forward()
                self.sub_phase = SubPhase.MOVING_CONTINUOUS
            elif act in (Action.TURN_LEFT, Action.TURN_RIGHT, Action.TURN_AROUND):
                self.pending_action = act
                motion_rotate(self._angle_for_action(act))
                self.sub_phase = SubPhase.EXECUTING_TURN
            else:
                motion_stop()

        elif self.sub_phase == SubPhase.MOVING_CONTINUOUS:
            if motion_is_cell_checkpoint_ready():
                maze_update_position(Action.FORWARD)
                self.steps_since_dock += 1
                self._update_docking_threshold(is_returning)

                has_left, has_right = motion_get_cell_wall_votes()
                voted_sf: SensorFusionData = copy(sf)
                voted_sf.wall_left = has_left
                voted_sf.wall_right = has_right
                maze_update_walls(voted_sf)

                pos = maze_get_position()
                log_maze_pos(pos.x, pos.y, DIR_CHARS[int(pos.dir)])

                if maze_is_goal_reached():
                    motion_commit_stop_at_center()
                    self.pending_action = Action.STOP
                    self.sub_phase = SubPhase.STOPPING_TO_TURN
                    return

                next_act: Action = maze_get_next_action(voted_sf)

                # Kiểm tra đủ 4 điều kiện tỳ 2 vách thực tế tại mốc 135mm
                if self._check_docking_trigger(voted_sf, next_act, is_returning):
                    self.pending_docking = True
                    self.pending_action = Action.STOP
                    motion_commit_stop_at_center()
                    self.sub_phase = SubPhase.STOPPING_TO_TURN
                    return

                if next_act == Action.FORWARD:
                    motion_continue_next_cell()
                else:
                    motion_commit_stop_at_center()
                    self.pending_action = next_act
                    self.sub_phase = SubPhase.STOPPING_TO_TURN

            elif motion_is_finished():
                if self.motion_ctrl.cell_dist_mm >= 90.0:
                    maze_update_position(Action.FORWARD)
                    self.steps_since_dock += 1
                    self._update_docking_threshold(is_returning)
                self.sub_phase = SubPhase.DECIDE_NEXT

        elif self.sub_phase == SubPhase.STOPPING_TO_TURN:
            if motion_is_finished():
                if maze_is_goal_reached():
                    self._complete_search_leg(is_returning)
                    return

                if self.pending_docking:
                    self._begin_dual_wall_docking()
                    return

                if self.pending_action in (Action.TURN_LEFT, Action.TURN_RIGHT, Action.TURN_AROUND):
                    motion_rotate(self._angle_for_action(self.pending_action))
                    self.sub_phase = SubPhase.EXECUTING_TURN
                else:
                    self.sub_phase = SubPhase.DECIDE_NEXT

        elif self.sub_phase == SubPhase.EXECUTING_TURN:
            if motion_is_finished():
                maze_update_position(self.pending_action)
                if self.pending_action in (Action.TURN_LEFT, Action.TURN_RIGHT):
                    self.turns_since_dock += 1
                    self._update_docking_threshold(is_returning)
                self.sub_phase = SubPhase.DECIDE_NEXT

    # ==========================================================================
    # QUY TRÌNH TỲ 2 VÁCH TÂY -> NAM TẠI (0,0), LƯU FLASH & SPEEDRUN 16x16
    # ==========================================================================

    def _step_align_at_start(self) -> None:
        """
        Tỳ chuẩn 2 vách Tây -> Nam tại ô xuất phát (0,0) hướng Bắc (đồng bộ main.c):
          Step 0-1: Xoay hướng ĐÔNG (đưa đuôi áp tường biên Tây)
          Step 2-3: Lùi ép vách Tây 450ms -> phanh 65ms -> khóa góc & tiến ra tâm X
          Step 4-5: Xoay +90° về hướng BẮC (đưa đuôi áp tường biên Nam) -> lùi ép vách Nam 450ms
          Step 6-7: Phanh 65ms -> khóa góc & tiến ra tâm Y -> chờ 120ms -> tính SPFA 3D & lưu Flash
        """
        pos = maze_get_position()

        if self.align_sub_step == 0:
            if pos.dir == Direction.EAST:
                self.align_sub_step = 2
                self.phase_timer_ms = 0
                tb6612_set_speed(-DOCK_REVERSE_PWM, -DOCK_REVERSE_PWM)
            else:
                diff: int = (int(Direction.EAST) - int(pos.dir) + 4) % 4
                act = (
                    Action.TURN_RIGHT
                    if diff == 1
                    else (Action.TURN_AROUND if diff == 2 else Action.TURN_LEFT)
                )
                self.pending_action = act
                motion_rotate(self._angle_for_action(act))
                self.align_sub_step = 1

        elif self.align_sub_step == 1:
            if motion_is_finished():
                maze_update_position(self.pending_action)
                self.phase_timer_ms = 0
                tb6612_set_speed(-DOCK_REVERSE_PWM, -DOCK_REVERSE_PWM)
                self.align_sub_step = 2

        elif self.align_sub_step == 2:
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_PRESS_TIME_MS:
                motion_stop()
                self.phase_timer_ms = 0
                self.align_sub_step = 25

        elif self.align_sub_step == 25:
            motion_stop()
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_BRAKE_SETTLE_MS:
                motion_snap_angle_to_cardinal()
                motion_set_fast_mode(False)
                motion_move_forward(D_AXLE_TO_REAR_MM)
                self.align_sub_step = 3

        elif self.align_sub_step == 3:
            if motion_is_finished():
                # Đang hướng ĐÔNG -> xoay Trái +90° về chính BẮC để lùi ép vách Nam
                self.pending_action = Action.TURN_LEFT
                motion_rotate(90.0)
                self.align_sub_step = 4

        elif self.align_sub_step == 4:
            if motion_is_finished():
                maze_update_position(Action.TURN_LEFT)
                self.phase_timer_ms = 0
                tb6612_set_speed(-DOCK_REVERSE_PWM, -DOCK_REVERSE_PWM)
                self.align_sub_step = 5

        elif self.align_sub_step == 5:
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_PRESS_TIME_MS:
                motion_stop()
                self.phase_timer_ms = 0
                self.align_sub_step = 55

        elif self.align_sub_step == 55:
            motion_stop()
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_BRAKE_SETTLE_MS:
                motion_snap_angle_to_cardinal()
                motion_set_fast_mode(False)
                motion_move_forward(D_AXLE_TO_REAR_MM)
                self.align_sub_step = 6

        elif self.align_sub_step == 6:
            if motion_is_finished():
                motion_stop()
                self.phase_timer_ms = 0
                self.align_sub_step = 7

        elif self.align_sub_step == 7:
            motion_stop()
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= DOCK_FINAL_SETTLE_MS:
                motion_reset_odometry_at_center()
                maze_set_target_goal(True)
                maze_compute_turn_penalty_floodfill()
                has_route = self.maze_solver.cost_map[0][0][Direction.NORTH] < 0xFFFF
                saved_ok = has_route and maze_save_to_flash()
                if saved_ok:
                    self.has_valid_map = True
                    log_sys(
                        "[START-DOCK] Da can chuan 2 vach Tay -> Nam & LUU FLASH THANH CONG! "
                        "Nhan [MODE / SPACE] de chay SPEEDRUN!\r\n"
                    )
                else:
                    log_wrn("Loi luu ban do xuong Flash!\r\n")

                self.sys_state = SystemState.IDLE_WAIT
                self.sub_phase = SubPhase.DECIDE_NEXT

    def _step_speedrun(self, sf: SensorFusionData) -> None:
        """Thực thi lượt chạy tốc độ cao (420 - 505 PWM) gộp nhiều ô thẳng theo lộ trình SPFA 3D."""
        if self.sub_phase == SubPhase.DECIDE_NEXT:
            pos = maze_get_position()
            log_maze_pos(pos.x, pos.y, DIR_CHARS[int(pos.dir)])

            if maze_is_goal_reached():
                motion_stop()
                motion_set_fast_mode(False)
                self.sys_state = SystemState.IDLE_WAIT
                log_sys(
                    "*** HOAN THANH SPEEDRUN 16x16 VE DICH THANH CONG! *** "
                    "(Nhan MODE de chay lai)\r\n"
                )
                return

            act: Action = maze_get_next_action(sf)
            if act == Action.FORWARD:
                steps: int = maze_get_consecutive_forward_steps()
                self.pending_fwd_steps = steps
                log_sys(f"[SPEED] Tang toc chay thang {steps} o ({steps * 180} mm)...\r\n")
                motion_move_forward(float(steps) * FULL_CELL)
                self.sub_phase = SubPhase.EXECUTING_FORWARD
            elif act in (Action.TURN_LEFT, Action.TURN_RIGHT, Action.TURN_AROUND):
                self.pending_action = act
                motion_rotate(self._angle_for_action(act))
                self.sub_phase = SubPhase.EXECUTING_TURN
            else:
                motion_stop()
                self.sys_state = SystemState.IDLE_WAIT

        elif self.sub_phase == SubPhase.EXECUTING_FORWARD:
            if motion_is_finished():
                left_mm, right_mm = encoder_get_distance_mm()
                if (left_mm + right_mm) / 2 < (self.pending_fwd_steps - 0.5) * FULL_CELL:
                    self._stop_with_message("Xe dừng sớm trong đoạn chạy nhanh.", fault=True)
                    return
                for _ in range(self.pending_fwd_steps):
                    maze_update_position(Action.FORWARD)
                self.sub_phase = SubPhase.DECIDE_NEXT

        elif self.sub_phase == SubPhase.EXECUTING_TURN:
            if motion_is_finished():
                maze_update_position(self.pending_action)
                self.sub_phase = SubPhase.DECIDE_NEXT

    # BƯỚC CẬP NHẬT ĐIỀU KHIỂN 100HZ (TƯƠNG ĐƯƠNG NGẮT TIMER 10MS TRONG STM32)

    def _control_tick_100hz(self) -> None:
        """Thực hiện một chu kỳ điều khiển đầy đủ 10ms (100Hz): Vật lý -> Cảm biến -> FSM -> Động cơ."""
        self.elapsed_ms += CONTROL_DT_MS

        self.hw_sim.step_physics(CONTROL_DT_S)
        self._update_sensors(CONTROL_DT_S)
        sf: SensorFusionData = sensor_fusion_get_data()

        bt_process()

        if self.sys_state == SystemState.IDLE_WAIT:
            period: int = 250 if self.has_valid_map else 800
            self.hw_sim.led_on = ((self.elapsed_ms // period) % 2) == 0
        elif self.sys_state == SystemState.SPEEDRUN:
            self.hw_sim.led_on = ((self.elapsed_ms // 100) % 2) == 0
        else:
            self.hw_sim.led_on = True

        if self.sys_state == SystemState.EXPLORE_TO_GOAL:
            self._step_explore_or_return(sf, is_returning=False)
        elif self.sys_state == SystemState.GOAL_CELEBRATION:
            self.phase_timer_ms += CONTROL_DT_MS
            if self.phase_timer_ms >= 400:
                maze_set_target_goal(False)
                # Reset bộ đếm tỳ tường khi bắt đầu lượt về để áp đúng ngưỡng 16 ô / 6 cua
                self.steps_since_dock = 0
                self.turns_since_dock = 0
                self.need_docking = False
                self.pending_docking = False
                self.dock_step = 0
                self.sys_state = SystemState.RETURN_TO_START
                self.sub_phase = SubPhase.DECIDE_NEXT
        elif self.sys_state == SystemState.RETURN_TO_START:
            self._step_explore_or_return(sf, is_returning=True)
        elif self.sys_state == SystemState.ALIGN_AT_START:
            self._step_align_at_start()
        elif self.sys_state == SystemState.SPEEDRUN:
            self._step_speedrun(sf)

        motion_update(CONTROL_DT_S)

        if self.sys_state != SystemState.IDLE_WAIT:
            if is_bt_stream_enabled() and (self.elapsed_ms - self.last_telemetry_ms) >= 250:
                self.last_telemetry_ms = self.elapsed_ms
                pos = maze_get_position()
                visited_flag: int = 1 if self.maze_solver.cell_is_visited(pos.x, pos.y) else 0
                log_maze_stat(
                    int(sf.front_dist),
                    visited_flag,
                    int(self.sys_state),
                )

    def run_pygame(self):
        """Chạy giao diện Pygame gốc từ sim.maze_visualizer."""
        from sim.maze_visualizer import MazeVisualizer

        MazeVisualizer(self).run()

    def run(self):
        """Chạy giao diện hợp nhất 2 Tab: Tab 1 (Mô phỏng) + Tab 2 (Thực-Ảo JDY-31)."""
        suite = UnifiedMicromouseGUI(self)
        suite.run()


# ==============================================================================
# 4. GIAO DIỆN HỢP NHẤT 2 TAB (TAB 1: MÔ PHỎNG | TAB 2: THỰC-ẢO JDY-31)
# ==============================================================================

WALL_EXIT = 0
WALL_PRESENT = 1
WALL_UNKNOWN = 2

DIR_NAMES = {0: "Bắc (N)", 1: "Đông (E)", 2: "Nam (S)", 3: "Tây (W)"}
LIVE_MODE_NAMES = {
    "I": "IDLE",
    "E": "EXPLORE (Dò đi)",
    "R": "RETURN (Dò về)",
    "F": "FAST RUN (Speedrun)",
    "D": "DOCKING (Tỳ vách)",
}
SIM_STATE_NAMES = {
    SystemState.IDLE_WAIT: "IDLE (Chờ lệnh MODE)",
    SystemState.EXPLORE_TO_GOAL: "EXPLORE (Dò đến tâm)",
    SystemState.GOAL_CELEBRATION: "GOAL (Chạm đích 2x2)",
    SystemState.RETURN_TO_START: "RETURN (Quay về 0,0)",
    SystemState.ALIGN_AT_START: "ALIGN (Tỳ Tây -> Nam & Lưu Flash)",
    SystemState.SPEEDRUN: "SPEEDRUN (Chạy tốc độ cao)",
}

BG_MAIN = "#0f172a"
BG_PANEL = "#1e293b"
BG_CELL_UNVISITED = "#0f172a"
BG_CELL_VISITED = "#1e293b"
BG_CELL_START = "#172554"
BG_CELL_GOAL = "#064e3b"
COLOR_WALL_PRESENT = "#f97316"
COLOR_WALL_TRUE_HINT = "#334155"
COLOR_WALL_UNKNOWN = "#273449"
COLOR_POST = "#64748b"
COLOR_ROBOT = "#38bdf8"
COLOR_TEXT = "#f8fafc"
COLOR_MUTED = "#94a3b8"


def _read_true_maze_wall(true_maze, x: int, y: int, d: int) -> bool:
    """Đọc trạng thái tường của mê cung thật trong mô phỏng một cách an toàn."""
    if true_maze is None:
        return False
    for method_name in ("has_wall", "is_wall"):
        fn = getattr(true_maze, method_name, None)
        if callable(fn):
            try:
                return bool(fn(x, y, Direction(d)))
            except Exception:
                try:
                    return bool(fn(x, y, d))
                except Exception:
                    pass
    for attr_name in ("walls", "maze", "grid", "cells"):
        grid = getattr(true_maze, attr_name, None)
        if grid is not None:
            try:
                cell = grid[x][y]
                if isinstance(cell, (list, tuple)):
                    return bool(cell[d])
                field = ("north", "east", "south", "west")[d]
                if hasattr(cell, field):
                    return int(getattr(cell, field)) == 1
                if isinstance(cell, int):
                    return bool(cell & (1 << d))
            except Exception:
                pass
    return False


def _read_solver_wall_state(solver, x: int, y: int, d: int) -> int:
    """Trả về trạng thái tường trong MazeSolver: 0=EXIT, 1=PRESENT, 2=UNKNOWN."""
    grid = getattr(solver, "maze", None)
    if grid is not None:
        try:
            cell = grid[x][y]
            field = ("north", "east", "south", "west")[d]
            if hasattr(cell, field):
                return int(getattr(cell, field))
            if isinstance(cell, (list, tuple)):
                return int(cell[d])
        except Exception:
            pass
    try:
        if solver.cell_is_visited(x, y):
            return WALL_PRESENT if solver.has_wall(x, y, Direction(d)) else WALL_EXIT
    except Exception:
        pass
    return WALL_UNKNOWN


class SimulationTab(tk.Frame):
    """Tab 1: Điều khiển và trực quan hóa phiên mô phỏng MicromouseApp 16x16 + 4 tia Laser ToF."""

    def __init__(self, parent, sim_app: MicromouseApp):
        super().__init__(parent, bg=BG_MAIN)
        self.sim_app = sim_app
        self.speed_mult = tk.IntVar(value=2)
        self.show_true_walls = tk.BooleanVar(value=True)
        self.show_sensor_rays = tk.BooleanVar(value=True)

        try:
            from sim.settings import MAP_SEEDS
            self.map_seeds = list(MAP_SEEDS)
        except Exception:
            self.map_seeds = [0]

        self._build_ui()
        self.draw_sim()

    def _build_ui(self):
        left = tk.Frame(self, bg=BG_MAIN, padx=14, pady=12)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        hdr = tk.Frame(left, bg=BG_MAIN)
        hdr.pack(fill=tk.X, pady=(0, 6))
        tk.Label(
            hdr, text="MÔ PHỎNG MICROMOUSE 16 × 16 (100Hz PHYSICS)",
            font=("Segoe UI", 12, "bold"), fg=COLOR_TEXT, bg=BG_MAIN
        ).pack(side=tk.LEFT)
        tk.Label(
            hdr, text="— Dò đi   — Dò về   — Speedrun   — 4 Tia ToF",
            font=("Segoe UI", 9), fg=COLOR_MUTED, bg=BG_MAIN
        ).pack(side=tk.RIGHT)

        self.canvas = tk.Canvas(
            left, width=620, height=620, bg="#020617",
            highlightthickness=1, highlightbackground="#334155"
        )
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", lambda _e: self.draw_sim())

        right = tk.Frame(self, bg=BG_PANEL, width=385, padx=14, pady=12)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        self._section_title(right, "1. CHỌN SA BÀN & ĐIỀU KHIỂN")
        map_row = tk.Frame(right, bg=BG_PANEL)
        map_row.pack(fill=tk.X, pady=(6, 6))

        tk.Label(map_row, text="Sa bàn (Seed):", fg=COLOR_MUTED, bg=BG_PANEL, font=("Segoe UI", 9)).pack(side=tk.LEFT)
        map_labels = [f"Map #{i + 1} (seed {s})" for i, s in enumerate(self.map_seeds)]
        self.map_var = tk.StringVar(value=map_labels[self.sim_app.map_index])
        self.map_combo = ttk.Combobox(map_row, textvariable=self.map_var, values=map_labels, state="readonly", width=22)
        self.map_combo.pack(side=tk.RIGHT)
        self.map_combo.bind("<<ComboboxSelected>>", self._on_map_selected)

        btn_row = tk.Frame(right, bg=BG_PANEL)
        btn_row.pack(fill=tk.X, pady=(4, 6))

        self.btn_mode = tk.Button(
            btn_row, text="MODE: Chạy / Dừng (Space)", command=self.trigger_mode,
            bg="#0284c7", fg="white", font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT, pady=7, cursor="hand2"
        )
        self.btn_mode.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        tk.Button(
            btn_row, text="RESET Flash (R)", command=self.trigger_reset,
            bg="#b91c1c", fg="white", font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT, pady=7, padx=10, cursor="hand2"
        ).pack(side=tk.RIGHT)

        opt_row = tk.Frame(right, bg=BG_PANEL)
        opt_row.pack(fill=tk.X, pady=(2, 6))

        tk.Label(opt_row, text="Tốc độ:", fg=COLOR_MUTED, bg=BG_PANEL, font=("Segoe UI", 9)).pack(side=tk.LEFT)
        for mult in (1, 2, 5, 10):
            tk.Radiobutton(
                opt_row, text=f"{mult}x", variable=self.speed_mult, value=mult,
                bg=BG_PANEL, fg=COLOR_TEXT, selectcolor="#0f172a",
                activebackground=BG_PANEL, activeforeground=COLOR_TEXT, font=("Segoe UI", 9)
            ).pack(side=tk.LEFT, padx=3)

        tk.Checkbutton(
            right, text="Hiển thị mờ tường mê cung thật (Ground Truth)",
            variable=self.show_true_walls, command=self.draw_sim,
            bg=BG_PANEL, fg=COLOR_MUTED, selectcolor="#0f172a",
            activebackground=BG_PANEL, activeforeground=COLOR_TEXT, anchor="w"
        ).pack(fill=tk.X)

        tk.Checkbutton(
            right, text="Hiển thị 4 tia cảm biến Laser (FL, DL, DR, FR)",
            variable=self.show_sensor_rays, command=self.draw_sim,
            bg=BG_PANEL, fg=COLOR_MUTED, selectcolor="#0f172a",
            activebackground=BG_PANEL, activeforeground=COLOR_TEXT, anchor="w"
        ).pack(fill=tk.X, pady=(0, 8))

        # 2. Trạng thái & Thông số mô phỏng
        self._section_title(right, "2. TRẠNG THÁI MÔ PHỎNG & TỲ VÁCH")
        info = tk.Frame(right, bg="#0f172a", padx=10, pady=8)
        info.pack(fill=tk.X, pady=(4, 8))

        self.lbl_state = tk.Label(info, text="Trạng thái: IDLE", fg="#fbbf24", bg="#0f172a", font=("Segoe UI", 9, "bold"), anchor="w")
        self.lbl_state.pack(fill=tk.X)

        self.lbl_pos = tk.Label(info, text="Tọa độ: (0, 0) | Hướng: Bắc (N)", fg=COLOR_ROBOT, bg="#0f172a", font=("Consolas", 10, "bold"), anchor="w")
        self.lbl_pos.pack(fill=tk.X, pady=(2, 0))

        self.lbl_xy = tk.Label(info, text="Vị trí thực: (90.0, 90.0) mm | Góc: 0.0°", fg=COLOR_TEXT, bg="#0f172a", font=("Consolas", 9), anchor="w")
        self.lbl_xy.pack(fill=tk.X, pady=(2, 0))

        self.lbl_tof = tk.Label(info, text="ToF | Front: ---  DL: ---  DR: ---", fg="#a7f3d0", bg="#0f172a", font=("Consolas", 9), anchor="w")
        self.lbl_tof.pack(fill=tk.X, pady=(2, 0))

        self.lbl_dock = tk.Label(info, text="Tỳ vách (Ngõ cụt): 0/20 ô | 0/7 cua | Đã tỳ: 0", fg="#fb923c", bg="#0f172a", font=("Consolas", 9), anchor="w")
        self.lbl_dock.pack(fill=tk.X, pady=(2, 0))

        self.lbl_flash = tk.Label(info, text="Flash Map: Chưa lưu", fg=COLOR_MUTED, bg="#0f172a", font=("Segoe UI", 9), anchor="w")
        self.lbl_flash.pack(fill=tk.X, pady=(2, 0))

        # 3. Kết quả thời gian từng pha
        self._section_title(right, "3. THỜI GIAN HOÀN THÀNH CÁC PHA")
        res_box = tk.Frame(right, bg="#0f172a", padx=10, pady=8)
        res_box.pack(fill=tk.X, pady=(4, 8))

        self.lbl_res_explore = tk.Label(res_box, text="• Dò đi (Explore):  ---", fg="#38bdf8", bg="#0f172a", font=("Consolas", 10), anchor="w")
        self.lbl_res_explore.pack(fill=tk.X)
        self.lbl_res_return = tk.Label(res_box, text="• Dò về (Return) :  ---", fg="#a78bfa", bg="#0f172a", font=("Consolas", 10), anchor="w")
        self.lbl_res_return.pack(fill=tk.X, pady=(2, 0))
        self.lbl_res_speed = tk.Label(res_box, text="• Speedrun       :  ---", fg="#4ade80", bg="#0f172a", font=("Consolas", 10, "bold"), anchor="w")
        self.lbl_res_speed.pack(fill=tk.X, pady=(2, 0))

        # 4. Thông báo hệ thống
        self._section_title(right, "4. THÔNG BÁO HỆ THỐNG")
        self.lbl_notice = tk.Label(
            right, text=self.sim_app.notice, fg="#cbd5e1", bg="#020617",
            font=("Segoe UI", 9), wraplength=340, justify=tk.LEFT, anchor="nw", padx=8, pady=8
        )
        self.lbl_notice.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

    def _section_title(self, parent, text):
        tk.Label(
            parent, text=text, font=("Segoe UI", 9, "bold"),
            fg="#38bdf8", bg=BG_PANEL, anchor="w"
        ).pack(fill=tk.X, pady=(4, 0))

    def _on_map_selected(self, _event=None):
        idx = self.map_combo.current()
        if idx >= 0:
            self.sim_app.select_map(idx)
            self.update_ui_labels()
            self.draw_sim()

    def trigger_mode(self):
        self.sim_app._handle_mode_button()
        self.update_ui_labels()
        self.draw_sim()

    def trigger_reset(self):
        self.sim_app._handle_hard_reset()
        self.update_ui_labels()
        self.draw_sim()

    def step_frame(self):
        """Tiến mô phỏng theo tốc độ đã chọn (gọi mỗi ~20ms -> 50 FPS)."""
        if self.sim_app.sys_state != SystemState.IDLE_WAIT:
            ticks_per_frame = 2 * max(1, int(self.speed_mult.get()))
            for _ in range(ticks_per_frame):
                self.sim_app.tick()
                if self.sim_app.sys_state == SystemState.IDLE_WAIT:
                    break
        self.update_ui_labels()
        self.draw_sim()

    def update_ui_labels(self):
        pos = maze_get_position()
        sf = sensor_fusion_get_data()
        state_str = SIM_STATE_NAMES.get(self.sim_app.sys_state, str(self.sim_app.sys_state))
        if self.sim_app.sub_phase == SubPhase.DUAL_WALL_DOCKING:
            state_str = f"DOCKING (Đang tỳ 2 vách bước {self.sim_app.dock_step})"
        self.lbl_state.configure(text=f"Trạng thái: {state_str}")
        self.lbl_pos.configure(text=f"Tọa độ: ({pos.x}, {pos.y}) | Hướng: {DIR_NAMES.get(int(pos.dir), '?')}")
        self.lbl_xy.configure(
            text=f"Vị trí thực: ({self.sim_app.hw_sim.pos_x_mm:6.1f}, {self.sim_app.hw_sim.pos_y_mm:6.1f}) mm | Góc: {sf.fused_angle:5.1f}°"
        )
        self.lbl_tof.configure(
            text=f"ToF | Front:{sf.front_dist:5.0f}  DL:{sf.diag_l:5.0f}  DR:{sf.diag_r:5.0f} mm"
        )

        is_ret = self.sim_app.sys_state == SystemState.RETURN_TO_START
        s_th = DOCK_RETURN_STEPS_TH if is_ret else DOCK_EXPLORE_STEPS_TH
        t_th = DOCK_RETURN_TURNS_TH if is_ret else DOCK_EXPLORE_TURNS_TH
        ready_txt = "CHỜ NGÕ CỤT" if self.sim_app.need_docking else "Tích lũy"
        self.lbl_dock.configure(
            text=f"Tỳ vách: {self.sim_app.steps_since_dock}/{s_th} ô | {self.sim_app.turns_since_dock}/{t_th} cua | {ready_txt} ({self.sim_app.dock_count})",
            fg="#facc15" if self.sim_app.need_docking else "#fb923c",
        )

        self.lbl_flash.configure(
            text=f"Flash Map: {'ĐÃ LƯU (Sẵn sàng Speedrun)' if self.sim_app.has_valid_map else 'Chưa có (Sẽ dò đường)'}",
            fg="#4ade80" if self.sim_app.has_valid_map else COLOR_MUTED,
        )

        res = self.sim_app.results
        e_t = f"{res['EXPLORE_TO_GOAL']:.2f} s" if "EXPLORE_TO_GOAL" in res else "---"
        r_t = f"{res['RETURN_TO_START']:.2f} s" if "RETURN_TO_START" in res else "---"
        s_t = f"{res['SPEEDRUN']:.2f} s" if "SPEEDRUN" in res else "---"
        self.lbl_res_explore.configure(text=f"• Dò đi (Explore):  {e_t}")
        self.lbl_res_return.configure(text=f"• Dò về (Return) :  {r_t}")
        self.lbl_res_speed.configure(text=f"• Speedrun       :  {s_t}")

        msg = self.sim_app.last_fault or self.sim_app.notice or "Đang chạy..."
        self.lbl_notice.configure(text=msg, fg="#f87171" if self.sim_app.last_fault else "#cbd5e1")

    def _draw_sensor_rays(self, mm_to_canvas, sf):
        """Vẽ 4 tia laser mô phỏng hướng nhìn của FL (0°), FR (0°), DL (+45°), DR (-45°)."""
        if not self.show_sensor_rays.get():
            return

        vl = getattr(self.sim_app, "last_vl_data", None)
        d_fl = float(getattr(vl, "front_l", sf.front_dist)) if vl is not None else float(sf.front_dist)
        d_fr = float(getattr(vl, "front_r", sf.front_dist)) if vl is not None else float(sf.front_dist)
        d_dl = float(getattr(vl, "diag_l", sf.diag_l)) if vl is not None else float(sf.diag_l)
        d_dr = float(getattr(vl, "diag_r", sf.diag_r)) if vl is not None else float(sf.diag_r)

        x_mm = self.sim_app.hw_sim.pos_x_mm
        y_mm = self.sim_app.hw_sim.pos_y_mm
        heading_deg = sf.fused_angle
        ang = radians(heading_deg)

        # Vector đơn vị trong hệ tọa độ thế giới (mm): +X Đông, +Y Bắc
        fx, fy = -sin(ang), cos(ang)
        rx, ry = cos(ang), sin(ang)

        sensors = [
            ("FL", 38.0, -22.0,   0.0, d_fl, "front"),
            ("FR", 38.0,  22.0,   0.0, d_fr, "front"),
            ("DL", 36.0, -12.0,  45.0, d_dl, "diag"),
            ("DR", 36.0,  12.0, -45.0, d_dr, "diag"),
        ]

        max_world_mm = MAZE_SIZE * FULL_CELL
        max_ray_mm = 260.0

        for _name, fwd_off, right_off, rel_deg, dist_mm, kind in sensors:
            sx_mm = x_mm + fx * fwd_off + rx * right_off
            sy_mm = y_mm + fy * fwd_off + ry * right_off

            ray_ang = radians(heading_deg + rel_deg)
            dx, dy = -sin(ray_ang), cos(ray_ang)

            clamped_d = max(4.0, min(dist_mm, max_ray_mm))
            ex_mm = max(0.0, min(max_world_mm, sx_mm + dx * clamped_d))
            ey_mm = max(0.0, min(max_world_mm, sy_mm + dy * clamped_d))

            x0, y0 = mm_to_canvas(sx_mm, sy_mm)
            x1, y1 = mm_to_canvas(ex_mm, ey_mm)

            if kind == "front":
                hit_wall = 10.0 < dist_mm < 150.0
                color = "#ef4444" if hit_wall else "#fca5a5"
                dash = None if hit_wall else (4, 3)
            else:
                hit_wall = 1.0 < dist_mm < 168.0
                color = "#f59e0b" if hit_wall else "#22c55e"
                dash = None if hit_wall else (4, 3)

            line_kwargs = {"fill": color, "width": 2}
            if dash is not None:
                line_kwargs["dash"] = dash
            self.canvas.create_line(x0, y0, x1, y1, **line_kwargs)

            if hit_wall:
                self.canvas.create_oval(x1 - 3, y1 - 3, x1 + 3, y1 + 3, fill=color, outline="white", width=1)

    def draw_sim(self):
        self.canvas.delete("all")
        w = max(self.canvas.winfo_width(), 320)
        h = max(self.canvas.winfo_height(), 320)
        margin = 30
        grid_px = min(w, h) - 2 * margin
        cell = grid_px / MAZE_SIZE
        ox = (w - grid_px) / 2.0
        oy = (h - grid_px) / 2.0
        mm_to_px = cell / FULL_CELL

        def cell_rect(cx, cy):
            x0 = ox + cx * cell
            y0 = oy + (MAZE_SIZE - 1 - cy) * cell
            return x0, y0, x0 + cell, y0 + cell

        def mm_to_canvas(x_mm, y_mm):
            px = ox + x_mm * mm_to_px
            py = oy + grid_px - y_mm * mm_to_px
            return px, py

        solver = self.sim_app.maze_solver
        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                x0, y0, x1, y1 = cell_rect(x, y)
                if 7 <= x <= 8 and 7 <= y <= 8:
                    fill = BG_CELL_GOAL
                elif x == 0 and y == 0:
                    fill = BG_CELL_START
                elif solver.cell_is_visited(x, y):
                    fill = BG_CELL_VISITED
                else:
                    fill = BG_CELL_UNVISITED
                self.canvas.create_rectangle(x0, y0, x1, y1, fill=fill, outline="")

        gx0, gy0, _, _ = cell_rect(7, 8)
        _, _, gx1, gy1 = cell_rect(8, 7)
        self.canvas.create_text(
            (gx0 + gx1) / 2, (gy0 + gy1) / 2,
            text="GOAL", fill="#34d399", font=("Segoe UI", max(8, int(cell * 0.30)), "bold")
        )

        trace_colors = [
            ("EXPLORE_TO_GOAL", "#0ea5e9", 1.8),
            ("RETURN_TO_START", "#a855f7", 1.8),
            ("SPEEDRUN", "#22c55e", 2.8),
        ]
        for phase_name, color, width in trace_colors:
            pts_mm = self.sim_app.trace.get(phase_name)
            if pts_mm and len(pts_mm) >= 2:
                pts_px = []
                for xm, ym in pts_mm:
                    px, py = mm_to_canvas(xm, ym)
                    pts_px.extend([px, py])
                self.canvas.create_line(pts_px, fill=color, width=width)

        true_maze = getattr(self.sim_app.hw_sim, "true_maze", None)
        show_truth = self.show_true_walls.get()

        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                x0, y0, x1, y1 = cell_rect(x, y)
                st_n = _read_solver_wall_state(solver, x, y, 0)
                if st_n == WALL_PRESENT:
                    self.canvas.create_line(x0, y0, x1, y0, fill=COLOR_WALL_PRESENT, width=3)
                elif show_truth and _read_true_maze_wall(true_maze, x, y, 0):
                    self.canvas.create_line(x0, y0, x1, y0, fill=COLOR_WALL_TRUE_HINT, width=2, dash=(3, 3))

                st_e = _read_solver_wall_state(solver, x, y, 1)
                if st_e == WALL_PRESENT:
                    self.canvas.create_line(x1, y0, x1, y1, fill=COLOR_WALL_PRESENT, width=3)
                elif show_truth and _read_true_maze_wall(true_maze, x, y, 1):
                    self.canvas.create_line(x1, y0, x1, y1, fill=COLOR_WALL_TRUE_HINT, width=2, dash=(3, 3))

                if y == 0:
                    self.canvas.create_line(x0, y1, x1, y1, fill=COLOR_WALL_PRESENT, width=3)
                if x == 0:
                    self.canvas.create_line(x0, y0, x0, y1, fill=COLOR_WALL_PRESENT, width=3)

        for i in range(MAZE_SIZE + 1):
            px = ox + i * cell
            for j in range(MAZE_SIZE + 1):
                py = oy + j * cell
                self.canvas.create_rectangle(px - 1.3, py - 1.3, px + 1.3, py + 1.3, fill=COLOR_POST, outline="")

        for i in range(MAZE_SIZE):
            self.canvas.create_text(ox + (i + 0.5) * cell, oy + grid_px + 14, text=str(i), fill=COLOR_MUTED, font=("Consolas", 8))
            self.canvas.create_text(ox - 14, oy + (MAZE_SIZE - 1 - i + 0.5) * cell, text=str(i), fill=COLOR_MUTED, font=("Consolas", 8))

        sf = sensor_fusion_get_data()
        # Vẽ 4 tia cảm biến Laser ToF trước để thân xe nằm nổi bên trên gốc tia
        self._draw_sensor_rays(mm_to_canvas, sf)

        cx, cy = mm_to_canvas(self.sim_app.hw_sim.pos_x_mm, self.sim_app.hw_sim.pos_y_mm)
        ang = radians(sf.fused_angle)
        fx, fy = -sin(ang), -cos(ang)
        rx, ry = -fy, fx

        r = cell * 0.36
        poly = [
            cx + fx * r, cy + fy * r,
            cx - fx * r * 0.8 - rx * r * 0.72, cy - fy * r * 0.8 - ry * r * 0.72,
            cx - fx * r * 0.3, cy - fy * r * 0.3,
            cx - fx * r * 0.8 + rx * r * 0.72, cy - fy * r * 0.8 + ry * r * 0.72,
        ]
        self.canvas.create_polygon(poly, fill=COLOR_ROBOT, outline="white", width=1.5)


class LiveJDY31Tab(tk.Frame):
    """Tab 2: Theo dõi xe thật (Thực-Ảo) qua Bluetooth JDY-31 trên bản đồ 16x16."""

    def __init__(self, parent):
        super().__init__(parent, bg=BG_MAIN)

        self.ser = None
        self.serial_thread = None
        self.stop_event = threading.Event()
        self.rx_queue = queue.Queue()

        self.demo_running = False
        self.demo_index = 0
        self.demo_after_id = None

        self.walls = None
        self.visited = None
        self.trail = []
        self.robot_x = 0
        self.robot_y = 0
        self.robot_dir = 0
        self.robot_mode = "IDLE"
        self.tof_values = {"FL": 0, "DL": 0, "DR": 0, "FR": 0}

        self._init_maze_state()
        self._build_ui()
        self.refresh_ports()
        self.draw_maze()

    def _init_maze_state(self):
        self.walls = [
            [[WALL_UNKNOWN for _ in range(4)] for _ in range(MAZE_SIZE)]
            for _ in range(MAZE_SIZE)
        ]
        self.visited = [[False for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)]

        for i in range(MAZE_SIZE):
            self.walls[i][0][2] = WALL_PRESENT
            self.walls[i][MAZE_SIZE - 1][0] = WALL_PRESENT
            self.walls[0][i][3] = WALL_PRESENT
            self.walls[MAZE_SIZE - 1][i][1] = WALL_PRESENT

        self.walls[0][0][1] = WALL_PRESENT
        self.walls[1][0][3] = WALL_PRESENT

        self.robot_x = 0
        self.robot_y = 0
        self.robot_dir = 0
        self.robot_mode = "IDLE"
        self.visited[0][0] = True
        self.trail = [(0, 0)]

    def _build_ui(self):
        left = tk.Frame(self, bg=BG_MAIN, padx=14, pady=12)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        hdr = tk.Frame(left, bg=BG_MAIN)
        hdr.pack(fill=tk.X, pady=(0, 6))
        tk.Label(
            hdr, text="THỰC-ẢO MICROMOUSE 16 × 16 (JDY-31 REALTIME)",
            font=("Segoe UI", 12, "bold"), fg=COLOR_TEXT, bg=BG_MAIN
        ).pack(side=tk.LEFT)
        tk.Label(
            hdr, text="● Tường đã dò   --- Chưa quét   ▲ Xe thật",
            font=("Segoe UI", 9), fg=COLOR_MUTED, bg=BG_MAIN
        ).pack(side=tk.RIGHT)

        self.canvas = tk.Canvas(
            left, width=620, height=620, bg="#020617",
            highlightthickness=1, highlightbackground="#334155"
        )
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", lambda _e: self.draw_maze())

        right = tk.Frame(self, bg=BG_PANEL, width=385, padx=14, pady=12)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        # 1. Kết nối JDY-31
        self._section_title(right, "1. KẾT NỐI BLUETOOTH (JDY-31)")
        conn_grid = tk.Frame(right, bg=BG_PANEL)
        conn_grid.pack(fill=tk.X, pady=(4, 8))

        tk.Label(conn_grid, text="Cổng COM:", fg=COLOR_MUTED, bg=BG_PANEL, font=("Segoe UI", 9)).grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn_grid, textvariable=self.port_var, width=14, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=6, pady=2)

        tk.Button(
            conn_grid, text="Quét", command=self.refresh_ports,
            bg="#334155", fg=COLOR_TEXT, relief=tk.FLAT, padx=8, pady=2, cursor="hand2"
        ).grid(row=0, column=2, padx=2)

        tk.Label(conn_grid, text="Baudrate:", fg=COLOR_MUTED, bg=BG_PANEL, font=("Segoe UI", 9)).grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.baud_var = tk.StringVar(value="9600")
        self.baud_combo = ttk.Combobox(
            conn_grid, textvariable=self.baud_var, width=14,
            values=["9600", "19200", "38400", "57600", "115200"], state="readonly"
        )
        self.baud_combo.grid(row=1, column=1, padx=6, pady=(6, 0))

        btn_row = tk.Frame(right, bg=BG_PANEL)
        btn_row.pack(fill=tk.X, pady=(4, 6))

        self.btn_connect = tk.Button(
            btn_row, text="Kết nối JDY-31", command=self.toggle_connection,
            bg="#0284c7", fg="white", font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT, pady=6, cursor="hand2"
        )
        self.btn_connect.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        self.btn_demo = tk.Button(
            btn_row, text="Test gói tin ảo", command=self.toggle_demo,
            bg="#059669", fg="white", font=("Segoe UI", 9, "bold"),
            relief=tk.FLAT, pady=6, cursor="hand2"
        )
        self.btn_demo.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.status_lbl = tk.Label(
            right, text="● Chưa kết nối", fg="#f87171",
            bg=BG_PANEL, font=("Segoe UI", 9, "bold"), anchor="w"
        )
        self.status_lbl.pack(fill=tk.X, pady=(2, 8))

        # 2. Trạng thái xe thật
        self._section_title(right, "2. TRẠNG THÁI XE THẬT")
        info_box = tk.Frame(right, bg="#0f172a", padx=10, pady=8)
        info_box.pack(fill=tk.X, pady=(4, 8))

        self.lbl_pos = tk.Label(info_box, text="Tọa độ: (0, 0)", fg=COLOR_ROBOT, bg="#0f172a", font=("Consolas", 11, "bold"), anchor="w")
        self.lbl_pos.pack(fill=tk.X)

        self.lbl_dir = tk.Label(info_box, text="Hướng mũi: Bắc (N)", fg=COLOR_TEXT, bg="#0f172a", font=("Segoe UI", 9), anchor="w")
        self.lbl_dir.pack(fill=tk.X, pady=(2, 0))

        self.lbl_mode = tk.Label(info_box, text="Chế độ: IDLE", fg="#fbbf24", bg="#0f172a", font=("Segoe UI", 9, "bold"), anchor="w")
        self.lbl_mode.pack(fill=tk.X, pady=(2, 0))

        self.lbl_visited = tk.Label(info_box, text="Đã quét: 1 / 256 ô", fg=COLOR_MUTED, bg="#0f172a", font=("Segoe UI", 9), anchor="w")
        self.lbl_visited.pack(fill=tk.X, pady=(2, 0))

        self.lbl_tof = tk.Label(
            info_box, text="ToF (mm) | FL: ---  DL: ---  DR: ---  FR: ---",
            fg="#a7f3d0", bg="#0f172a", font=("Consolas", 9), anchor="w"
        )
        self.lbl_tof.pack(fill=tk.X, pady=(4, 0))

        # 3. Gửi lệnh PID / Debug
        self._section_title(right, "3. GỬI LỆNH QUA JDY-31")
        cmd_row = tk.Frame(right, bg=BG_PANEL)
        cmd_row.pack(fill=tk.X, pady=(4, 4))

        self.cmd_entry = tk.Entry(
            cmd_row, bg="#0f172a", fg=COLOR_TEXT, insertbackground="white",
            font=("Consolas", 10), relief=tk.FLAT
        )
        self.cmd_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=5, padx=(0, 6))
        self.cmd_entry.bind("<Return>", lambda _e: self.send_command())

        tk.Button(
            cmd_row, text="Gửi", command=self.send_command,
            bg="#4f46e5", fg="white", relief=tk.FLAT, padx=12, pady=4, cursor="hand2"
        ).pack(side=tk.RIGHT)

        quick_row = tk.Frame(right, bg=BG_PANEL)
        quick_row.pack(fill=tk.X, pady=(2, 8))

        for label, cmd in [("Bật/Tắt ToF (T)", "T"), ("Xem PID (P)", "P")]:
            tk.Button(
                quick_row, text=label, command=lambda c=cmd: self.send_raw(c),
                bg="#334155", fg=COLOR_TEXT, relief=tk.FLAT, font=("Segoe UI", 8),
                padx=8, pady=4, cursor="hand2"
            ).pack(side=tk.LEFT, padx=(0, 6))

        tk.Button(
            quick_row, text="Xóa Map", command=self.reset_map,
            bg="#b91c1c", fg="white", relief=tk.FLAT, font=("Segoe UI", 8, "bold"),
            padx=10, pady=4, cursor="hand2"
        ).pack(side=tk.RIGHT)

        # 4. Log dữ liệu Serial
        self._section_title(right, "4. LOG DỮ LIỆU SERIAL")
        log_frame = tk.Frame(right, bg="#020617")
        log_frame.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

        self.log_text = tk.Text(
            log_frame, bg="#020617", fg="#cbd5e1", font=("Consolas", 9),
            relief=tk.FLAT, wrap=tk.WORD, state=tk.DISABLED
        )
        scrollbar = tk.Scrollbar(log_frame, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=4, pady=4)

        if not HAS_SERIAL:
            self.append_log("[CẢNH BÁO] Chưa cài pyserial! Chạy: pip install pyserial")
        else:
            self.append_log("[SẴN SÀNG] Chọn cổng COM Outgoing của JDY-31 (9600 baud) rồi bấm Kết nối.")

    def _section_title(self, parent, text):
        tk.Label(
            parent, text=text, font=("Segoe UI", 9, "bold"),
            fg="#38bdf8", bg=BG_PANEL, anchor="w"
        ).pack(fill=tk.X, pady=(4, 0))

    def append_log(self, msg: str):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, msg + "\n")
        line_count = int(self.log_text.index("end-1c").split(".")[0])
        if line_count > 300:
            self.log_text.delete("1.0", "50.0")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def refresh_ports(self):
        if not HAS_SERIAL:
            self.port_combo["values"] = []
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])
        elif not ports:
            self.port_var.set("")

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect_serial()
        else:
            self.connect_serial()

    def connect_serial(self):
        if not HAS_SERIAL:
            messagebox.showerror("Thiếu thư viện", "Hãy mở Terminal trong VS Code và chạy:\npip install pyserial")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Chưa chọn cổng COM", "Vui lòng ghép nối Bluetooth JDY-31 trên Windows rồi bấm 'Quét'.")
            return
        try:
            baud = int(self.baud_var.get())
            self.ser = serial.Serial(port, baudrate=baud, timeout=0.1)
            self.stop_event.clear()
            self.serial_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
            self.serial_thread.start()

            self.btn_connect.configure(text="Ngắt kết nối", bg="#dc2626")
            self.status_lbl.configure(text=f"● Đã kết nối {port} ({baud} baud)", fg="#4ade80")
            self.append_log(f"[OK] Đã mở cổng {port} @ {baud} baud.")
        except Exception as exc:
            messagebox.showerror("Lỗi kết nối", f"Không thể mở {port}:\n{exc}")

    def disconnect_serial(self):
        self.stop_event.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.btn_connect.configure(text="Kết nối JDY-31", bg="#0284c7")
        self.status_lbl.configure(text="● Đã ngắt kết nối", fg="#f87171")

    def _serial_reader_loop(self):
        buffer = ""
        while not self.stop_event.is_set():
            try:
                if self.ser and self.ser.in_waiting > 0:
                    chunk = self.ser.read(self.ser.in_waiting).decode("utf-8", errors="ignore")
                    buffer += chunk
                    while "\n" in buffer:
                        line, buffer = buffer.split("\n", 1)
                        line = line.strip()
                        if line:
                            self.rx_queue.put(line)
                else:
                    self.stop_event.wait(0.01)
            except Exception as exc:
                self.rx_queue.put(f"__ERR__:{exc}")
                break

    def send_command(self):
        cmd = self.cmd_entry.get().strip()
        if cmd:
            self.send_raw(cmd)
            self.cmd_entry.delete(0, tk.END)

    def send_raw(self, text: str):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((text + "\r\n").encode("utf-8"))
                self.append_log(f">> TX: {text}")
            except Exception as exc:
                self.append_log(f"[ERR TX] {exc}")
        else:
            self.append_log(f"[LOCAL] Chưa kết nối COM (lệnh: {text})")

    def reset_map(self):
        self._init_maze_state()
        self._update_telemetry_labels()
        self.draw_maze()
        self.append_log("[UI] Đã xóa bản đồ thực-ảo trên màn hình.")

    def poll_rx_queue(self):
        updated_map = False
        while not self.rx_queue.empty():
            line = self.rx_queue.get_nowait()
            if line.startswith("__ERR__:"):
                self.append_log(f"[MẤT KẾT NỐI] {line[8:]}")
                self.disconnect_serial()
                break
            if self.parse_line(line):
                updated_map = True

        if updated_map:
            self._update_telemetry_labels()
            self.draw_maze()

    def parse_line(self, line: str) -> bool:
        """
        Gói tin từ STM32:
          1) M,<x>,<y>,<dir>,<present_mask>[,<known_mask>[,<mode>]]
          2) CLR -> xóa bản đồ bắt đầu lượt mới
          3) FL: 230 | DL: 114 | DR: 115 | FR: 228 -> cập nhật ToF
        """
        if line == "CLR":
            self._init_maze_state()
            self.append_log("[STM32] Bắt đầu bản đồ mới.")
            return True

        if line.startswith("M,"):
            parts = line.split(",")
            if len(parts) >= 5:
                try:
                    x = int(parts[1])
                    y = int(parts[2])
                    d = int(parts[3]) & 0x03
                    present_mask = int(parts[4]) & 0x0F
                    known_mask = (int(parts[5]) & 0x0F) if len(parts) >= 6 else 0x0F
                    mode_code = parts[6].strip().upper() if len(parts) >= 7 else ""

                    if 0 <= x < MAZE_SIZE and 0 <= y < MAZE_SIZE:
                        self.robot_x = x
                        self.robot_y = y
                        self.robot_dir = d
                        self.visited[x][y] = True
                        if not self.trail or self.trail[-1] != (x, y):
                            self.trail.append((x, y))
                        if mode_code in LIVE_MODE_NAMES:
                            self.robot_mode = LIVE_MODE_NAMES[mode_code]

                        self._apply_cell_walls(x, y, present_mask, known_mask)
                        return True
                except ValueError:
                    pass

        tof_match = re.search(
            r"FL:\s*(\d+)\s*\|\s*DL:\s*(\d+)\s*\|\s*DR:\s*(\d+)\s*\|\s*FR:\s*(\d+)", line
        )
        if tof_match:
            self.tof_values["FL"] = int(tof_match.group(1))
            self.tof_values["DL"] = int(tof_match.group(2))
            self.tof_values["DR"] = int(tof_match.group(3))
            self.tof_values["FR"] = int(tof_match.group(4))
            self.lbl_tof.configure(
                text=f"ToF (mm) | FL:{self.tof_values['FL']:4d} DL:{self.tof_values['DL']:4d} "
                     f"DR:{self.tof_values['DR']:4d} FR:{self.tof_values['FR']:4d}"
            )
            return False

        self.append_log(line)
        return False

    def _apply_cell_walls(self, x: int, y: int, present_mask: int, known_mask: int):
        dx = [0, 1, 0, -1]
        dy = [1, 0, -1, 0]
        for d in range(4):
            if known_mask & (1 << d):
                state = WALL_PRESENT if (present_mask & (1 << d)) else WALL_EXIT
                self.walls[x][y][d] = state
                nx, ny = x + dx[d], y + dy[d]
                if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                    self.walls[nx][ny][(d + 2) % 4] = state

    def _update_telemetry_labels(self):
        visited_cnt = sum(1 for x in range(MAZE_SIZE) for y in range(MAZE_SIZE) if self.visited[x][y])
        self.lbl_pos.configure(text=f"Tọa độ: ({self.robot_x}, {self.robot_y})")
        self.lbl_dir.configure(text=f"Hướng mũi: {DIR_NAMES.get(self.robot_dir, '?')}")
        self.lbl_mode.configure(text=f"Chế độ: {self.robot_mode}")
        self.lbl_visited.configure(text=f"Đã quét: {visited_cnt} / 256 ô")

    def draw_maze(self):
        self.canvas.delete("all")
        w = max(self.canvas.winfo_width(), 320)
        h = max(self.canvas.winfo_height(), 320)
        margin = 30
        grid_px = min(w, h) - 2 * margin
        cell = grid_px / MAZE_SIZE
        ox = (w - grid_px) / 2.0
        oy = (h - grid_px) / 2.0

        def cell_rect(cx, cy):
            x0 = ox + cx * cell
            y0 = oy + (MAZE_SIZE - 1 - cy) * cell
            return x0, y0, x0 + cell, y0 + cell

        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                x0, y0, x1, y1 = cell_rect(x, y)
                if 7 <= x <= 8 and 7 <= y <= 8:
                    fill = BG_CELL_GOAL
                elif x == 0 and y == 0:
                    fill = BG_CELL_START
                elif self.visited[x][y]:
                    fill = BG_CELL_VISITED
                else:
                    fill = BG_CELL_UNVISITED
                self.canvas.create_rectangle(x0, y0, x1, y1, fill=fill, outline="")

        gx0, gy0, _, _ = cell_rect(7, 8)
        _, _, gx1, gy1 = cell_rect(8, 7)
        self.canvas.create_text(
            (gx0 + gx1) / 2, (gy0 + gy1) / 2,
            text="GOAL", fill="#34d399", font=("Segoe UI", max(8, int(cell * 0.30)), "bold")
        )

        if len(self.trail) >= 2:
            pts = []
            for tx, ty in self.trail:
                x0, y0, x1, y1 = cell_rect(tx, ty)
                pts.extend([(x0 + x1) / 2, (y0 + y1) / 2])
            self.canvas.create_line(pts, fill="#0ea5e9", width=2)

        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                x0, y0, x1, y1 = cell_rect(x, y)
                st_n = self.walls[x][y][0]
                if st_n == WALL_PRESENT:
                    self.canvas.create_line(x0, y0, x1, y0, fill=COLOR_WALL_PRESENT, width=3)
                elif st_n == WALL_UNKNOWN:
                    self.canvas.create_line(x0, y0, x1, y0, fill=COLOR_WALL_UNKNOWN, width=1, dash=(2, 3))

                st_e = self.walls[x][y][1]
                if st_e == WALL_PRESENT:
                    self.canvas.create_line(x1, y0, x1, y1, fill=COLOR_WALL_PRESENT, width=3)
                elif st_e == WALL_UNKNOWN:
                    self.canvas.create_line(x1, y0, x1, y1, fill=COLOR_WALL_UNKNOWN, width=1, dash=(2, 3))

                if y == 0 and self.walls[x][y][2] == WALL_PRESENT:
                    self.canvas.create_line(x0, y1, x1, y1, fill=COLOR_WALL_PRESENT, width=3)
                if x == 0 and self.walls[x][y][3] == WALL_PRESENT:
                    self.canvas.create_line(x0, y0, x0, y1, fill=COLOR_WALL_PRESENT, width=3)

        for i in range(MAZE_SIZE + 1):
            px = ox + i * cell
            for j in range(MAZE_SIZE + 1):
                py = oy + j * cell
                self.canvas.create_rectangle(px - 1.3, py - 1.3, px + 1.3, py + 1.3, fill=COLOR_POST, outline="")

        for i in range(MAZE_SIZE):
            self.canvas.create_text(ox + (i + 0.5) * cell, oy + grid_px + 14, text=str(i), fill=COLOR_MUTED, font=("Consolas", 8))
            self.canvas.create_text(ox - 14, oy + (MAZE_SIZE - 1 - i + 0.5) * cell, text=str(i), fill=COLOR_MUTED, font=("Consolas", 8))

        rx0, ry0, rx1, ry1 = cell_rect(self.robot_x, self.robot_y)
        cx, cy = (rx0 + rx1) / 2.0, (ry0 + ry1) / 2.0
        r = cell * 0.34
        if self.robot_dir == 0:
            poly = [cx, cy - r, cx - r * 0.78, cy + r * 0.8, cx, cy + r * 0.35, cx + r * 0.78, cy + r * 0.8]
        elif self.robot_dir == 1:
            poly = [cx + r, cy, cx - r * 0.8, cy - r * 0.78, cx - r * 0.35, cy, cx - r * 0.8, cy + r * 0.78]
        elif self.robot_dir == 2:
            poly = [cx, cy + r, cx - r * 0.78, cy - r * 0.8, cx, cy - r * 0.35, cx + r * 0.78, cy - r * 0.8]
        else:
            poly = [cx - r, cy, cx + r * 0.8, cy - r * 0.78, cx + r * 0.35, cy, cx + r * 0.8, cy + r * 0.78]

        self.canvas.create_polygon(poly, fill=COLOR_ROBOT, outline="white", width=1.5)

    def toggle_demo(self):
        if self.demo_running:
            self.demo_running = False
            if self.demo_after_id:
                self.after_cancel(self.demo_after_id)
            self.btn_demo.configure(text="Test gói tin ảo", bg="#059669")
            return

        self.reset_map()
        self.demo_running = True
        self.demo_index = 0
        self.btn_demo.configure(text="Dừng test", bg="#d97706")
        self.append_log("[DEMO] Đang giả lập gói tin M,x,y,dir,wall_mask...")
        self._demo_step()

    def _demo_step(self):
        if not self.demo_running:
            return
        demo_packets = [
            "M,0,0,0,14,15,E", "M,0,1,0,10,15,E", "M,0,2,0,10,15,E", "M,0,3,0,9,15,E",
            "M,0,3,1,9,15,E",  "M,1,3,1,5,15,E",  "M,2,3,1,5,15,E",  "M,3,3,1,6,15,E",
            "M,3,3,0,6,15,E",  "M,3,4,0,10,15,E", "M,3,5,0,10,15,E", "M,3,6,0,9,15,E",
            "M,3,6,1,9,15,E",  "M,4,6,1,5,15,E",  "M,5,6,1,5,15,E",  "M,6,6,1,6,15,E",
            "M,6,6,0,6,15,E",  "M,6,7,0,9,15,E",  "M,6,7,1,9,15,E",  "M,7,7,1,12,15,E",
        ]
        if self.demo_index < len(demo_packets):
            pkt = demo_packets[self.demo_index]
            self.parse_line(pkt)
            self._update_telemetry_labels()
            self.draw_maze()
            self.append_log(f"[DEMO RX] {pkt}")
            self.demo_index += 1
            self.demo_after_id = self.after(200, self._demo_step)
        else:
            self.demo_running = False
            self.btn_demo.configure(text="Test gói tin ảo", bg="#059669")
            self.append_log("[DEMO] Hoàn tất giả lập chạm đích (7,7)!")


class UnifiedMicromouseGUI:
    """Cửa sổ chính chứa 2 Tab: Tab 1 (Mô phỏng) và Tab 2 (Thực-Ảo JDY-31)."""

    def __init__(self, sim_app: MicromouseApp):
        self.sim_app = sim_app
        self.root = tk.Tk()
        self.root.title("Micromouse 16x16 Studio — Mô phỏng & Thực-Ảo (JDY-31)")
        self.root.configure(bg=BG_MAIN)
        self.root.geometry("1120x760")
        self.root.minsize(980, 680)

        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TNotebook", background=BG_MAIN, borderwidth=0)
        style.configure("TNotebook.Tab", background="#1e293b", foreground="#cbd5e1", padding=(16, 8), font=("Segoe UI", 10, "bold"))
        style.map("TNotebook.Tab", background=[("selected", "#0284c7")], foreground=[("selected", "white")])
        style.configure("TCombobox", fieldbackground="#0f172a", background="#334155", foreground=COLOR_TEXT)

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True)

        self.sim_tab = SimulationTab(self.notebook, sim_app)
        self.live_tab = LiveJDY31Tab(self.notebook)

        self.notebook.add(self.sim_tab, text="  1. Mô phỏng (Simulation)  ")
        self.notebook.add(self.live_tab, text="  2. Thực-Ảo / Xe thật (JDY-31)  ")

        # Phím tắt khi đang ở Tab Mô phỏng (SPACE = MODE, R = RESET Flash)
        self.root.bind("<space>", self._on_space_key)
        self.root.bind("<KeyPress-r>", self._on_reset_key)
        self.root.bind("<KeyPress-R>", self._on_reset_key)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _on_space_key(self, event):
        if self.notebook.index("current") == 0 and not isinstance(event.widget, tk.Entry):
            self.sim_tab.trigger_mode()

    def _on_reset_key(self, event):
        if self.notebook.index("current") == 0 and not isinstance(event.widget, tk.Entry):
            self.sim_tab.trigger_reset()

    def _loop(self):
        # Luôn đọc gói tin JDY-31 ở nền để không mất dữ liệu khi chuyển qua lại giữa 2 tab
        self.live_tab.poll_rx_queue()
        if self.notebook.index("current") == 0:
            self.sim_tab.step_frame()
        self.root.after(20, self._loop)

    def _on_close(self):
        self.live_tab.disconnect_serial()
        self.root.destroy()

    def run(self):
        self.root.after(20, self._loop)
        self.root.mainloop()


# ==============================================================================
# 5. ĐIỂM VÀO CHƯƠNG TRÌNH CHÍNH (ENTRY POINT)
# ==============================================================================

if __name__ == "__main__":
    app = MicromouseApp()
    if "--pygame" in sys.argv:
        app.run_pygame()
    else:
        app.run()