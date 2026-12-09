# -*- coding: utf-8 -*-
"""
@file    : core/maze_solver.py
@brief   : Giải thuật Flood Fill Peter Harrison (Bitmask 2-bit & MASK_OPEN/CLOSED)
           Tích hợp SPFA 3D phạt góc cua (Turn-Penalty) tối ưu cho Speedrun 16x16
           Vùng đích trung tâm 4 ô: (7,7), (7,8), (8,7), (8,8)
           (Chuyển đổi từ maze_solver.h và maze_solver.c)
"""

from collections import deque
from dataclasses import dataclass
from enum import IntEnum
import struct
from typing import Optional

from core.config import (
    WALL_OPENING_HIGH_THRESHOLD,
)
from core.flash_storage import (
    FLASH_MAGIC_HEADER,
    flash_read_data,
    flash_save_data,
)
from core.sensor_fusion import (
    SensorFusionData,
)


# 1. CÁC HẰNG SỐ KÍCH THƯỚC SA BÀN & TRỌNG SỐ PHẠT GÓC CUA (MAZE_SOLVER)

MAZE_SIZE: int = 16
START_X: int = 0
START_Y: int = 0
ACTIVE_MAZE_LIMIT: int = 16

# Trọng số chi phí cho thuật toán SPFA 3D phạt góc cua (Turn-Penalty - Speedrun)
COST_STRAIGHT: int = 10
PENALTY_TURN: int = 22
PENALTY_UTURN: int = 60

# Vector dịch chuyển tọa độ ứng với 4 hướng la bàn: 0:BẮC, 1:ĐÔNG, 2:NAM, 3:TÂY
DX: tuple[int, int, int, int] = (0, 1, 0, -1)
DY: tuple[int, int, int, int] = (1, 0, -1, 0)


# 2. CÁC KIỂU LIỆT KÊ & CẤU TRÚC DỮ LIỆU MÊ CUNG (TƯƠNG ĐƯƠNG maze_solver.h)

EDGE_NAMES = ("north", "east", "south", "west")


class Direction(IntEnum):
    """Hướng mũi xe trên sa bàn theo chiều kim đồng hồ (tương đương enum Direction)."""

    NORTH = 0
    EAST = 1
    SOUTH = 2
    WEST = 3


class Action(IntEnum):
    """Tập lệnh hành động điều hướng cấp cao gửi sang MotionController (enum Action)."""

    STOP = 0
    FORWARD = 1
    TURN_LEFT = 2
    TURN_RIGHT = 3
    TURN_AROUND = 4


class WallState(IntEnum):
    """Trạng thái tường 2-bit chuẩn Peter Harrison (tương đương enum WallState)."""

    EXIT = 0
    PRESENT = 1
    UNKNOWN = 2


class MazeMask(IntEnum):
    """Mặt nạ bit chuyển đổi hành vi giữa chế độ Dò đường và Chạy tốc độ (MazeMask)."""

    OPEN = 0x01
    CLOSED = 0x03


@dataclass
class Cell:
    """Cấu trúc lưu trạng thái 4 vách bao quanh một ô mê cung (tương đương struct Cell)."""

    north: int = WallState.UNKNOWN
    east: int = WallState.UNKNOWN
    south: int = WallState.UNKNOWN
    west: int = WallState.UNKNOWN

    def pack_byte(self) -> int:
        """Nén 4 trường 2-bit thành đúng 1 byte (8-bit) giống hệt bit-field trong C."""
        return (
            (self.north & 0x03)
            | ((self.east & 0x03) << 2)
            | ((self.south & 0x03) << 4)
            | ((self.west & 0x03) << 6)
        )

    @classmethod
    def unpack_byte(cls, raw_byte: int) -> "Cell":
        """Giải nén 1 byte đọc từ bộ nhớ Flash thành đối tượng Cell 4 hướng."""
        return cls(
            north=(raw_byte & 0x03),
            east=((raw_byte >> 2) & 0x03),
            south=((raw_byte >> 4) & 0x03),
            west=((raw_byte >> 6) & 0x03),
        )


@dataclass
class RobotPosition:
    """Cấu trúc lưu tọa độ (x, y) và hướng hiện tại của robot (struct RobotPosition)."""

    x: int = START_X
    y: int = START_Y
    dir: Direction = Direction.NORTH


def is_center_goal_cell(x: int, y: int) -> bool:
    """Kiểm tra tọa độ (x, y) có thuộc cụm 4 ô đích trung tâm hay không."""
    if ACTIVE_MAZE_LIMIT == 16:
        return (7 <= x <= 8) and (7 <= y <= 8)
    return (3 <= x <= 4) and (y <= 1)


# 3. LỚP GIẢI THUẬT DẪN ĐƯỜNG MÊ CUNG (TƯƠNG ĐƯƠNG MODULE maze_solver.c)

class MazeSolver:
    """Lớp quản lý bản đồ 16x16, giải thuật Flood Fill 2D, SPFA 3D và lưu trữ Flash."""

    def __init__(self) -> None:
        """Khởi tạo bộ giải mê cung và thiết lập trạng thái bản đồ ban đầu."""
        self.revision = 0
        self.maze: list[list[Cell]] = [
            [Cell() for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)
        ]
        self.dist_map: list[list[int]] = [
            [65535 for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)
        ]
        # Khởi tạo ma trận chi phí 3D: cost_map[x][y][hướng_mũi_xe] (0xFFFF = vô cực)
        self.cost_map: list[list[list[int]]] = [
            [[0xFFFF for _ in range(4)] for _ in range(MAZE_SIZE)]
            for _ in range(MAZE_SIZE)
        ]
        self.robot: RobotPosition = RobotPosition(START_X, START_Y, Direction.NORTH)
        self.target_is_center: bool = True
        self.current_mask: MazeMask = MazeMask.OPEN
        self.use_turn_penalty: bool = False

        self.init()


    # CÁC HÀM NỘI BỘ KIỂM TRA TƯỜNG & CẬP NHẬT BITMASK PETER HARRISON

    def is_exit(self, x: int, y: int, direction: Direction) -> bool:
        """Tra cạnh theo mặt nạ của lượt dò hoặc lượt chạy nhanh."""
        nx, ny = x + DX[direction], y + DY[direction]
        if not (0 <= x < ACTIVE_MAZE_LIMIT and 0 <= y < ACTIVE_MAZE_LIMIT
                and 0 <= nx < ACTIVE_MAZE_LIMIT and 0 <= ny < ACTIVE_MAZE_LIMIT):
            return False
        edge = getattr(self.maze[x][y], EDGE_NAMES[direction])
        return (edge & self.current_mask) == WallState.EXIT

    def has_wall(self, x: int, y: int, direction: Direction) -> bool:
        """Kiểm tra tại ô (x, y) hướng direction có bị chặn bởi tường hay không."""
        return not self.is_exit(x, y, direction)

    def cell_is_visited(self, x: int, y: int) -> bool:
        """Kiểm tra ô (x, y) đã được khảo sát đầy đủ cả 4 vách hay chưa."""
        cell = self.maze[x][y]
        return (
            cell.north != WallState.UNKNOWN
            and cell.east != WallState.UNKNOWN
            and cell.south != WallState.UNKNOWN
            and cell.west != WallState.UNKNOWN
        )

    def _set_wall_state(self, x, y, direction, state):
        """Ghi cạnh và cạnh đối diện của ô kề trong cùng một thao tác."""
        setattr(self.maze[x][y], EDGE_NAMES[direction], state)
        nx, ny = x + DX[direction], y + DY[direction]
        if 0 <= nx < ACTIVE_MAZE_LIMIT and 0 <= ny < ACTIVE_MAZE_LIMIT:
            setattr(self.maze[nx][ny], EDGE_NAMES[(direction + 2) % 4], state)

    def _update_wall_state(self, x, y, direction, state):
        """Chỉ bổ sung cạnh chưa biết. Cạnh biên và cạnh đầu đã khóa khi khởi tạo."""
        if getattr(self.maze[x][y], EDGE_NAMES[direction]) != WallState.UNKNOWN:
            return False
        self._set_wall_state(x, y, direction, state)
        return True

    def _clear_wall(self, x: int, y: int, direction: Direction) -> None:
        """Xóa tường giả định khi Floodfill rơi vào ngõ cụt bít kín (tương đương ClearWall)."""
        if direction == Direction.NORTH and y >= ACTIVE_MAZE_LIMIT - 1:
            return
        if direction == Direction.EAST and x >= ACTIVE_MAZE_LIMIT - 1:
            return
        if direction == Direction.SOUTH and y == 0:
            return
        if direction == Direction.WEST and x == 0:
            return

        # Không được phá vách ngăn cố định cạnh ô xuất phát (0,0)
        if (x == 0 and y == 0 and direction == Direction.EAST) or (
            x == 1 and y == 0 and direction == Direction.WEST
        ):
            return

        self._set_wall_state(x, y, direction, WallState.EXIT)


    # CÁC HÀM GIAO DIỆN CÔNG KHAI QUẢN LÝ BẢN ĐỒ & DẪN ĐƯỜNG

    def open_center_goal_box(self) -> None:
        """Mở thông 4 vách nội bộ của khoang đích 2x2 trung tâm (7,7)-(8,8)."""
        if ACTIVE_MAZE_LIMIT == 16:
            self._set_wall_state(7, 7, Direction.NORTH, WallState.EXIT)
            self._set_wall_state(7, 7, Direction.EAST, WallState.EXIT)
            self._set_wall_state(8, 8, Direction.SOUTH, WallState.EXIT)
            self._set_wall_state(8, 8, Direction.WEST, WallState.EXIT)

    def init(self) -> None:
        """Khởi tạo mê cung trống và đặt vị trí robot về (0,0) hướng Bắc (Maze_Init)."""
        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                self.maze[x][y] = Cell(
                    north=WallState.UNKNOWN,
                    east=WallState.UNKNOWN,
                    south=WallState.UNKNOWN,
                    west=WallState.UNKNOWN,
                )

        self.robot = RobotPosition(START_X, START_Y, Direction.NORTH)
        self.target_is_center = True
        self.use_turn_penalty = False
        self.current_mask = MazeMask.OPEN

        # Dựng sẵn 4 đường tường bao quanh chu vi ngoài cùng của sa bàn 16x16
        for i in range(ACTIVE_MAZE_LIMIT):
            self._set_wall_state(i, 0, Direction.SOUTH, WallState.PRESENT)
            self._set_wall_state(i, ACTIVE_MAZE_LIMIT - 1, Direction.NORTH, WallState.PRESENT)
            self._set_wall_state(0, i, Direction.WEST, WallState.PRESENT)
            self._set_wall_state(ACTIVE_MAZE_LIMIT - 1, i, Direction.EAST, WallState.PRESENT)

        # Thiết lập vách ngăn chuẩn bên phải ô xuất phát (0,0)
        self._set_wall_state(0, 0, Direction.EAST, WallState.PRESENT)

        self.compute_floodfill()

    def set_mask(self, mask: MazeMask) -> None:
        """Cài đặt mặt nạ bit (MASK_OPEN hoặc MASK_CLOSED) cho bộ giải mê cung."""
        self.current_mask = mask

    def get_mask(self) -> MazeMask:
        """Lấy mặt nạ bit đang áp dụng hiện tại."""
        return self.current_mask

    def update_walls(self, sf: SensorFusionData) -> None:
        """Cập nhật tường từ dữ liệu cảm biến và tính lại Floodfill nếu có tường mới."""
        x: int = self.robot.x
        y: int = self.robot.y
        front_dir: Direction = self.robot.dir
        left_dir: Direction = Direction((self.robot.dir + 3) % 4)
        right_dir: Direction = Direction((self.robot.dir + 1) % 4)

        wall_changed: bool = False

        # 1. Cập nhật vách phía trước mũi xe
        st_front: WallState = WallState.PRESENT if sf.wall_front else WallState.EXIT
        if self._update_wall_state(x, y, front_dir, st_front):
            wall_changed = True

        # 2. Cập nhật vách bên trái xe
        st_left: WallState = WallState.PRESENT if sf.wall_left else WallState.EXIT
        if self._update_wall_state(x, y, left_dir, st_left):
            wall_changed = True

        # 3. Cập nhật vách bên phải xe
        st_right: WallState = WallState.PRESENT if sf.wall_right else WallState.EXIT
        if self._update_wall_state(x, y, right_dir, st_right):
            wall_changed = True

        # 4. Nếu robot vừa bước vào vùng đích 2x2 trung tâm thì mở thông toàn bộ hộp đích
        if is_center_goal_cell(x, y):
            self.open_center_goal_box()
            wall_changed = True

        if wall_changed:
            self.compute_floodfill()

    def set_target_goal(self, to_center: bool) -> None:
        """Chọn mục tiêu cho Floodfill: True = Về tâm (7,7)-(8,8); False = Quay về (0,0)."""
        self.target_is_center = to_center
        self.use_turn_penalty = False
        self.current_mask = MazeMask.OPEN
        self.compute_floodfill()

    def compute_floodfill(self) -> None:
        """Tính toán ma trận khoảng cách Floodfill 2D bằng thuật toán loang BFS."""
        self.revision += 1
        self.use_turn_penalty = False
        self.current_mask = MazeMask.OPEN

        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                self.dist_map[x][y] = 65535

        queue: deque[tuple[int, int]] = deque()

        if self.target_is_center:
            goals = (
                ((7, 7), (7, 8), (8, 7), (8, 8))
                if ACTIVE_MAZE_LIMIT == 16
                else ((3, 0), (3, 1), (4, 0), (4, 1))
            )
            for gx, gy in goals:
                if gx < ACTIVE_MAZE_LIMIT and gy < ACTIVE_MAZE_LIMIT:
                    self.dist_map[gx][gy] = 0
                    queue.append((gx, gy))
        else:
            self.dist_map[START_X][START_Y] = 0
            queue.append((START_X, START_Y))

        while queue:
            x, y = queue.popleft()
            current_dist: int = self.dist_map[x][y]

            for d in range(4):
                direction = Direction(d)
                if self.is_exit(x, y, direction):
                    nx: int = x + DX[d]
                    ny: int = y + DY[d]
                    if 0 <= nx < ACTIVE_MAZE_LIMIT and 0 <= ny < ACTIVE_MAZE_LIMIT:
                        if self.dist_map[nx][ny] > current_dist + 1:
                            self.dist_map[nx][ny] = current_dist + 1
                            queue.append((nx, ny))

    def _run_turn_penalty_spfa(self) -> None:
        """Chạy thuật toán SPFA trên không gian trạng thái 3D (x, y, dir) có phạt góc cua."""
        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                for d in range(4):
                    self.cost_map[x][y][d] = 0xFFFF

        # Mảng đánh dấu trạng thái (x, y, dir) đang nằm trong hàng đợi SPFA để tránh nạp trùng
        in_q3d: list[list[list[bool]]] = [
            [[False for _ in range(4)] for _ in range(MAZE_SIZE)]
            for _ in range(MAZE_SIZE)
        ]
        q3d: deque[tuple[int, int, int]] = deque()

        def push_3d(px: int, py: int, pdir: int) -> None:
            """Hàm nội bộ đẩy một trạng thái 3D vào hàng đợi nếu chưa có mặt."""
            if not in_q3d[px][py][pdir]:
                q3d.append((px, py, pdir))
                in_q3d[px][py][pdir] = True

        if self.target_is_center:
            goals = (
                ((7, 7), (7, 8), (8, 7), (8, 8))
                if ACTIVE_MAZE_LIMIT == 16
                else ((3, 0), (3, 1), (4, 0), (4, 1))
            )
            for gx, gy in goals:
                if gx < ACTIVE_MAZE_LIMIT and gy < ACTIVE_MAZE_LIMIT:
                    for d in range(4):
                        self.cost_map[gx][gy][d] = 0
                        push_3d(gx, gy, d)
        else:
            for d in range(4):
                self.cost_map[START_X][START_Y][d] = 0
                push_3d(START_X, START_Y, d)

        while q3d:
            cx, cy, cdir = q3d.popleft()
            in_q3d[cx][cy][cdir] = False
            c_cost: int = self.cost_map[cx][cy][cdir]

            # 1. Xét bước lùi ngược về ô tiền nhiệm (px, py) đi thẳng tới (cx, cy) theo hướng cdir
            px: int = cx - DX[cdir]
            py: int = cy - DY[cdir]
            if 0 <= px < ACTIVE_MAZE_LIMIT and 0 <= py < ACTIVE_MAZE_LIMIT:
                if self.is_exit(px, py, Direction(cdir)):
                    new_cost: int = c_cost + COST_STRAIGHT
                    if new_cost < self.cost_map[px][py][cdir]:
                        self.cost_map[px][py][cdir] = new_cost
                        push_3d(px, py, cdir)

            # 2. Xét thao tác xoay tại chỗ ngay trong ô (cx, cy) từ hướng cũ pdir sang hướng cdir
            for pdir in range(4):
                if pdir == cdir:
                    continue
                diff: int = (cdir - pdir + 4) % 4
                penalty: int = PENALTY_UTURN if diff == 2 else PENALTY_TURN
                new_cost = c_cost + penalty
                if new_cost < self.cost_map[cx][cy][pdir]:
                    self.cost_map[cx][cy][pdir] = new_cost
                    push_3d(cx, cy, pdir)

    def compute_turn_penalty_floodfill(self) -> None:
        """Tính toán lộ trình tối ưu phạt góc cua trên bản đồ đã khóa kín ô chưa biết (Speedrun)."""
        self.revision += 1
        self.current_mask = MazeMask.CLOSED
        self._run_turn_penalty_spfa()
        self.use_turn_penalty = True

    def is_optimal_path_found(self) -> bool:
        """Kiểm tra lộ trình đã khám phá đã đạt chi phí ngắn nhất lý tưởng chưa (Maze_IsOptimalPathFound)."""
        saved_target: bool = self.target_is_center
        saved_mask: MazeMask = self.current_mask
        saved_penalty: bool = self.use_turn_penalty

        # Bước 1: Tính chi phí lý tưởng (lạc quan) nếu coi các ô chưa biết đều thông thoáng (MASK_OPEN)
        self.target_is_center = True
        self.current_mask = MazeMask.OPEN
        self._run_turn_penalty_spfa()
        optimistic_cost: int = self.cost_map[START_X][START_Y][Direction.NORTH]

        # Bước 2: Tính chi phí thực tế đã xác nhận chỉ đi qua các ô đã biết (MASK_CLOSED)
        self.current_mask = MazeMask.CLOSED
        self._run_turn_penalty_spfa()
        confirmed_cost: int = self.cost_map[START_X][START_Y][Direction.NORTH]

        # Bước 3: Khôi phục nguyên trạng các biến điều khiển của bộ giải mê cung
        self.target_is_center = saved_target
        self.current_mask = saved_mask
        if saved_penalty:
            self.compute_turn_penalty_floodfill()
        else:
            self.compute_floodfill()

        # Lộ trình tối ưu khi chi phí đã xác nhận hữu hạn và không lớn hơn chi phí lạc quan
        return (confirmed_cost != 0xFFFF) and (confirmed_cost <= optimistic_cost)

    def _get_best_action_at_state(self, x: int, y: int, d: Direction) -> Action:
        """Tìm hành động tối ưu tại trạng thái bất kỳ (x, y, d) (dùng cho Speedrun và nhìn trước)."""
        if self.use_turn_penalty and self.cost_map[x][y][d] == 0xFFFF:
            return Action.STOP
        if self.target_is_center:
            if is_center_goal_cell(x, y):
                return Action.STOP
        else:
            if x == START_X and y == START_Y:
                return Action.STOP

        if self.use_turn_penalty:
            min_cost: int = 0xFFFFFFFF
            best_action: Action = Action.STOP

            # 1. Đánh giá phương án đi thẳng (nếu phía trước không có tường)
            if self.is_exit(x, y, d):
                nx: int = x + DX[d]
                ny: int = y + DY[d]
                c_fwd: int = self.cost_map[nx][ny][d] + COST_STRAIGHT
                min_cost = c_fwd
                best_action = Action.FORWARD

            # 2. Đánh giá phương án rẽ phải 90 độ
            r_dir = Direction((d + 1) % 4)
            c_right: int = self.cost_map[x][y][r_dir] + PENALTY_TURN
            if c_right < min_cost:
                min_cost = c_right
                best_action = Action.TURN_RIGHT

            # 3. Đánh giá phương án rẽ trái 90 độ
            l_dir = Direction((d + 3) % 4)
            c_left: int = self.cost_map[x][y][l_dir] + PENALTY_TURN
            if c_left < min_cost:
                min_cost = c_left
                best_action = Action.TURN_LEFT

            # 4. Đánh giá phương án quay đầu 180 độ
            b_dir = Direction((d + 2) % 4)
            c_back: int = self.cost_map[x][y][b_dir] + PENALTY_UTURN
            if c_back < min_cost:
                min_cost = c_back
                best_action = Action.TURN_AROUND

            return best_action

        # Trường hợp dùng Floodfill 2D khoảng cách thông thường
        min_dist: int = 65535
        best_dir: Direction = d
        found_move: bool = False

        # Thứ tự ưu tiên khi khoảng cách bằng nhau: Đi thẳng -> Rẽ phải -> Rẽ trái -> Quay đầu
        test_dirs: tuple[Direction, ...] = (
            d,
            Direction((d + 1) % 4),
            Direction((d + 3) % 4),
            Direction((d + 2) % 4),
        )

        for td in test_dirs:
            if not self.is_exit(x, y, td):
                continue
            nx = x + DX[td]
            ny = y + DY[td]
            nd: int = self.dist_map[nx][ny]
            if not found_move or nd < min_dist:
                min_dist = nd
                best_dir = td
                found_move = True

        if not found_move:
            return Action.TURN_AROUND

        dir_diff: int = (best_dir - d + 4) % 4
        if dir_diff == 0:
            return Action.FORWARD
        if dir_diff == 1:
            return Action.TURN_RIGHT
        if dir_diff == 2:
            return Action.TURN_AROUND
        if dir_diff == 3:
            return Action.TURN_LEFT
        return Action.STOP

    def get_next_action(self, sf: Optional[SensorFusionData] = None) -> Action:
        """Quyết định hành động tiếp theo cho robot tại vị trí hiện tại (Maze_GetNextAction)."""
        if self.use_turn_penalty:
            return self._get_best_action_at_state(self.robot.x, self.robot.y, self.robot.dir)

        x: int = self.robot.x
        y: int = self.robot.y

        if self.dist_map[x][y] == 0:
            return Action.STOP

        # Cơ chế tự phục hồi nếu cảm biến đọc nhầm tường khiến Floodfill bị cô lập (dist_map == 65535)
        if self.dist_map[x][y] == 65535:
            if sf is not None:
                left_d = Direction((self.robot.dir + 3) % 4)
                right_d = Direction((self.robot.dir + 1) % 4)
                if sf.front_dist > 165.0:
                    self._clear_wall(x, y, self.robot.dir)
                if sf.diag_l >= WALL_OPENING_HIGH_THRESHOLD:
                    self._clear_wall(x, y, left_d)
                if sf.diag_r >= WALL_OPENING_HIGH_THRESHOLD:
                    self._clear_wall(x, y, right_d)
                self.compute_floodfill()

            if self.dist_map[x][y] == 65535:
                back_d = Direction((self.robot.dir + 2) % 4)
                self._clear_wall(x, y, back_d)
                self.compute_floodfill()

        min_dist: int = 65535
        best_dir: Direction = self.robot.dir
        found_move: bool = False

        test_dirs: tuple[Direction, ...] = (
            self.robot.dir,
            Direction((self.robot.dir + 1) % 4),
            Direction((self.robot.dir + 3) % 4),
            Direction((self.robot.dir + 2) % 4),
        )

        for d in test_dirs:
            if not self.is_exit(x, y, d):
                continue

            nx: int = x + DX[d]
            ny: int = y + DY[d]
            neighbor_dist: int = self.dist_map[nx][ny]

            if not found_move or neighbor_dist < min_dist:
                min_dist = neighbor_dist
                best_dir = d
                found_move = True
            elif neighbor_dist == min_dist and found_move:
                bx: int = x + DX[best_dir]
                by: int = y + DY[best_dir]
                best_is_visited: bool = self.cell_is_visited(bx, by)
                neighbor_is_visited: bool = self.cell_is_visited(nx, ny)
                # Ưu tiên rẽ sang ô CHƯA từng đi qua để mở rộng bản đồ tối đa
                if best_is_visited and not neighbor_is_visited:
                    best_dir = d

        if not found_move:
            back_dir = Direction((self.robot.dir + 2) % 4)
            self._clear_wall(x, y, back_dir)
            self.compute_floodfill()
            return Action.TURN_AROUND

        dir_diff: int = (best_dir - self.robot.dir + 4) % 4
        if dir_diff == 0:
            return Action.FORWARD
        if dir_diff == 1:
            return Action.TURN_RIGHT
        if dir_diff == 2:
            return Action.TURN_AROUND
        if dir_diff == 3:
            return Action.TURN_LEFT
        return Action.STOP

    def get_consecutive_forward_steps(self) -> int:
        """Nhìn trước lộ trình đếm số ô chạy thẳng liên tiếp (phục vụ tăng tốc Speedrun)."""
        cur_x: int = self.robot.x
        cur_y: int = self.robot.y
        cur_dir: Direction = self.robot.dir
        steps: int = 0

        while steps < (ACTIVE_MAZE_LIMIT - 1):
            if self.target_is_center:
                if is_center_goal_cell(cur_x, cur_y):
                    break
            else:
                if cur_x == START_X and cur_y == START_Y:
                    break

            if self.has_wall(cur_x, cur_y, cur_dir):
                break

            nx: int = cur_x + DX[cur_dir]
            ny: int = cur_y + DY[cur_dir]
            if nx < 0 or nx >= ACTIVE_MAZE_LIMIT or ny < 0 or ny >= ACTIVE_MAZE_LIMIT:
                break

            if self.use_turn_penalty:
                c_fwd: int = self.cost_map[nx][ny][cur_dir] + COST_STRAIGHT
                l_dir = Direction((cur_dir + 3) % 4)
                r_dir = Direction((cur_dir + 1) % 4)
                c_left: int = self.cost_map[cur_x][cur_y][l_dir] + PENALTY_TURN
                c_right: int = self.cost_map[cur_x][cur_y][r_dir] + PENALTY_TURN

                # Chỉ gộp bước thẳng nếu đi tiếp rẻ hơn hoặc bằng việc rẽ ngang tại ô này
                if c_fwd <= c_left and c_fwd <= c_right:
                    steps += 1
                    cur_x = nx
                    cur_y = ny
                else:
                    break
            else:
                if self.dist_map[nx][ny] == self.dist_map[cur_x][cur_y] - 1:
                    steps += 1
                    cur_x = nx
                    cur_y = ny
                else:
                    break

        return 1 if steps == 0 else steps

    def peek_next_action_after_forward(self, forward_steps: int) -> Action:
        """Nhìn trước hành động kế tiếp sau khi đi hết forward_steps ô thẳng."""
        cur_x: int = self.robot.x
        cur_y: int = self.robot.y
        cur_dir: Direction = self.robot.dir

        for _ in range(forward_steps):
            if self.has_wall(cur_x, cur_y, cur_dir):
                break
            nx: int = cur_x + DX[cur_dir]
            ny: int = cur_y + DY[cur_dir]
            if nx < 0 or nx >= ACTIVE_MAZE_LIMIT or ny < 0 or ny >= ACTIVE_MAZE_LIMIT:
                break
            cur_x = nx
            cur_y = ny

        # Trả về hành động tối ưu ngay tại ô cuối cùng của đoạn thẳng
        return self._get_best_action_at_state(cur_x, cur_y, cur_dir)

    def update_position(self, act: Action) -> None:
        """Cập nhật tọa độ (x, y) và hướng của robot sau khi hoàn tất 1 hành động."""
        if act == Action.TURN_LEFT:
            self.robot.dir = Direction((self.robot.dir + 3) % 4)
        elif act == Action.TURN_RIGHT:
            self.robot.dir = Direction((self.robot.dir + 1) % 4)
        elif act == Action.TURN_AROUND:
            self.robot.dir = Direction((self.robot.dir + 2) % 4)

        if act == Action.FORWARD:
            if self.robot.dir == Direction.NORTH and self.robot.y < ACTIVE_MAZE_LIMIT - 1:
                self.robot.y += 1
            elif self.robot.dir == Direction.EAST and self.robot.x < ACTIVE_MAZE_LIMIT - 1:
                self.robot.x += 1
            elif self.robot.dir == Direction.SOUTH and self.robot.y > 0:
                self.robot.y -= 1
            elif self.robot.dir == Direction.WEST and self.robot.x > 0:
                self.robot.x -= 1

    def is_goal_reached(self) -> bool:
        """Kiểm tra robot đã chạm đích hay chưa (tùy theo chiều đi tới tâm hay quay về)."""
        if self.target_is_center:
            return is_center_goal_cell(self.robot.x, self.robot.y)
        return (self.robot.x == START_X) and (self.robot.y == START_Y)

    def is_at_start(self) -> bool:
        """Kiểm tra robot có đang đứng tại ô xuất phát (0,0) hay không."""
        return (self.robot.x == START_X) and (self.robot.y == START_Y)

    def get_position(self) -> RobotPosition:
        """Trả về thông tin tọa độ và hướng hiện tại của robot (Maze_GetPosition)."""
        return self.robot


    # LƯU TRỮ & KHÔI PHỤC BẢN ĐỒ TỪ BỘ NHỚ FLASH (TƯƠNG ĐƯƠNG Maze_Save/LoadToFlash)

    def save_to_flash(self):
        """Lưu 256 ô theo thứ tự x rồi y; giữ thông tin cạnh chưa đo cho giao diện."""
        self.open_center_goal_box()
        cells = bytes(cell.pack_byte() for column in self.maze for cell in column)
        return flash_save_data(struct.pack("<I", FLASH_MAGIC_HEADER) + cells)

    def load_from_flash(self):
        """Kiểm tra kích thước, header, trạng thái cạnh, tính đối xứng và đường tới tâm."""
        raw = flash_read_data(4 + MAZE_SIZE ** 2)
        if len(raw) != 4 + MAZE_SIZE ** 2 or raw[:4] != struct.pack("<I", FLASH_MAGIC_HEADER):
            self.init()
            return False
        cells = [Cell.unpack_byte(value) for value in raw[4:]]
        self.maze = [cells[x:x+MAZE_SIZE] for x in range(0, len(cells), MAZE_SIZE)]
        for x, column in enumerate(self.maze):
            for y, cell in enumerate(column):
                for d, name in enumerate(EDGE_NAMES):
                    edge = getattr(cell, name)
                    nx, ny = x + DX[d], y + DY[d]
                    if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                        valid = edge != 3 and edge == getattr(self.maze[nx][ny], EDGE_NAMES[(d+2) % 4])
                    else:
                        valid = edge == WallState.PRESENT
                    if not valid:
                        self.init()
                        return False
        self.robot = RobotPosition(START_X, START_Y, Direction.NORTH)
        self.target_is_center = True
        self.compute_turn_penalty_floodfill()
        if self.maze[0][0].east != WallState.PRESENT or self.cost_map[0][0][Direction.NORTH] == 0xFFFF:
            self.init()
            return False
        return True


# 4. THỂ HIỆN DÙNG CHUNG & HÀM TIỆN ÍCH (TƯƠNG THÍCH CÚ PHÁP GỌI HÀM TRONG C)

_default_maze = MazeSolver()


def get_default_maze_solver() -> MazeSolver:
    """Lấy tham chiếu tới đối tượng MazeSolver dùng chung toàn chương trình."""
    return _default_maze


maze_init = _default_maze.init
maze_set_mask = _default_maze.set_mask
maze_get_mask = _default_maze.get_mask
maze_update_walls = _default_maze.update_walls
maze_compute_floodfill = _default_maze.compute_floodfill
maze_get_next_action = _default_maze.get_next_action
maze_update_position = _default_maze.update_position
maze_is_goal_reached = _default_maze.is_goal_reached
maze_is_at_start = _default_maze.is_at_start
maze_set_target_goal = _default_maze.set_target_goal
maze_get_position = _default_maze.get_position
maze_save_to_flash = _default_maze.save_to_flash
maze_load_from_flash = _default_maze.load_from_flash
maze_get_consecutive_forward_steps = _default_maze.get_consecutive_forward_steps
maze_peek_next_action_after_forward = _default_maze.peek_next_action_after_forward
maze_compute_turn_penalty_floodfill = _default_maze.compute_turn_penalty_floodfill
maze_open_center_goal_box = _default_maze.open_center_goal_box
maze_is_optimal_path_found = _default_maze.is_optimal_path_found
