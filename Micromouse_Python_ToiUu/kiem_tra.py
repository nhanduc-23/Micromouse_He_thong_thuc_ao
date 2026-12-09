"""Kiểm tra nguồn mô phỏng mà không cần giao diện, xe thật hoặc cổng COM."""


import argparse
from contextlib import redirect_stdout
from heapq import heappop, heappush
from math import cos, floor, sin
import os
import random
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


from main import MicromouseApp, SystemState
from core.config import FULL_CELL, DEG_TO_RAD
from core.maze_solver import Direction, WallState, DX, DY, MazeSolver, is_center_goal_cell
from core.pid import PIDController
from core.sensor_fusion import SensorFusion
from drivers.hardware_sim import HardwareSimulator, VL53L0X_OUT_OF_RANGE, SimulatedMaze16x16
from sim.settings import MAP_SEEDS




class Regression(unittest.TestCase):
    def test_walls(self):
        """Hai ô chia sẻ vách; khi chạy nhanh robot chỉ đi qua cạnh đã xác nhận."""
        solver = MazeSolver()
        self.assertTrue(solver.is_exit(0, 0, Direction.NORTH))
        self.assertFalse(solver.is_exit(0, 0, Direction.EAST))
        solver._update_wall_state(0, 0, Direction.NORTH, WallState.EXIT)
        self.assertEqual(solver.maze[0][1].south, WallState.EXIT)
        solver.compute_turn_penalty_floodfill()
        self.assertFalse(solver.is_exit(0, 1, Direction.NORTH))


    def test_sensor_fusion_and_pid(self):
        """Kiểm tra xác nhận vách, hợp nhất gyro và giới hạn đầu ra bộ điều khiển."""
        hw = HardwareSimulator()
        measure = hw.vl_data
        measure.front_l, measure.front_r = 100, 102
        measure.diag_l, measure.diag_r = 100, 115
        hw.mpu_data.gyro_z = 20.0
        fusion = SensorFusion()
        for _ in range(3):
            data = fusion.update(measure, hw.mpu_data, 0.0, 0.0, .01)
        self.assertTrue(data.wall_front)
        self.assertAlmostEqual(data.front_dist, 101.0)
        self.assertAlmostEqual(data.fused_angle, .6)
        pid = PIDController(2.0, 0.0, 0.0, -40.0, 40.0)
        self.assertEqual(pid.compute(100, 0, .01), 40.0)
        self.assertEqual(pid.compute(-100, 0, .01), -40.0)
        pid.reset()
        self.assertEqual(pid.compute(0, 0, .01), 0.0)


    def test_map_geometry(self):
        """Bảy sa bàn khác nhau, có tường biên và có lối từ xuất phát tới mọi ô."""
        layouts = set()
        for seed in MAP_SEEDS:
            walls = SimulatedMaze16x16(seed).walls
            layouts.add(bytes(int(w) for col in walls for cell in col for w in cell))
            seen = {(0, 0)}
            todo = [(0, 0)]
            while todo:
                x, y = todo.pop()
                for d, wall in enumerate(walls[x][y]):
                    nx, ny = x + DX[d], y + DY[d]
                    if not (0 <= nx < 16 and 0 <= ny < 16):
                        self.assertTrue(wall)
                        continue
                    self.assertEqual(wall, walls[nx][ny][(d+2) % 4])
                    if not wall and (nx, ny) not in seen:
                        seen.add((nx, ny))
                        todo.append((nx, ny))
            self.assertEqual(len(seen), 256)
            degrees = [4 - sum(cell) for column in walls for cell in column]
            self.assertGreaterEqual(degrees.count(1), 10)  # Giữ ngõ cụt để dò có nhánh sai.
            self.assertGreaterEqual(sum(d >= 3 for d in degrees), 50)
            self.assertGreaterEqual(sum(degrees) // 2 - 255, 25)  # Số chu trình độc lập.
        self.assertEqual(len(layouts), 7)


    def test_tof_same_sample(self):
        """So khoảng cách tối ưu với phép quét từng mm ở các tư thế tái lập được."""
        hw = HardwareSimulator()
        rng = random.Random(6612)
        for i in range(100):
            hw.pos_x_mm = rng.uniform(50, 2830)
            hw.pos_y_mm = rng.uniform(50, 2830)
            hw.heading_deg = (0, 90, 180, 270)[i % 4] if i < 20 else rng.uniform(-360, 360)
            h = hw.heading_deg * DEG_TO_RAD
            for front, left, angle in ((38,20,0), (38,-20,0), (8,0,45), (8,0,-45)):
                sx = hw.pos_x_mm - front*sin(h) - left*cos(h)
                sy = hw.pos_y_mm + front*cos(h) - left*sin(h)
                a = (hw.heading_deg + angle) * DEG_TO_RAD
                dx, dy = -sin(a), cos(a)
                ref = next((max(15, d) for d in range(601)
                            if hw._is_point_inside_wall(sx+d*dx, sy+d*dy)), VL53L0X_OUT_OF_RANGE)
                self.assertEqual(hw._cast_single_ray(front, left, angle, 0), ref)


    def test_spfa(self):
        """Đối chiếu chi phí từ ô xuất phát với Dijkstra độc lập, chỉ dùng trong test."""
        for seed in MAP_SEEDS:
            walls = SimulatedMaze16x16(seed).walls
            solver = MazeSolver()
            for x, col in enumerate(walls):
                for y, cell in enumerate(col):
                    for d, wall in enumerate(cell):
                        solver._set_wall_state(x, y, d, WallState.PRESENT if wall else WallState.EXIT)
            solver.compute_turn_penalty_floodfill()
            queue = [(0, 0, 0, 0)]
            seen = set()
            while queue:
                cost, x, y, d = heappop(queue)
                if (x,y,d) in seen:
                    continue
                seen.add((x,y,d))
                if is_center_goal_cell(x,y):
                    break
                if not walls[x][y][d]:
                    heappush(queue, (cost+10, x+DX[d], y+DY[d], d))
                for turn, penalty in ((1,22), (-1,22), (2,60)):
                    heappush(queue, (cost+penalty, x,y,(d+turn)%4))
            self.assertEqual(solver.cost_map[0][0][0], cost)


    def test_reset_switch(self):
        """Reset trong lúc chạy, đổi map và từ chối tệp Flash có header bị cắt."""
        with TemporaryDirectory() as tmp:
            app = MicromouseApp(tmp)
            app._handle_mode_button()
            for _ in range(40):
                app.tick()
            app._handle_hard_reset()
            self.assertEqual(app.sys_state, SystemState.IDLE_WAIT)
            self.assertFalse(app.has_valid_map)
            self.assertEqual((app.maze_solver.robot.x, app.maze_solver.robot.y), (0,0))
            for i, seed in enumerate(MAP_SEEDS):
                (Path(tmp) / f"maze_{seed}.bin").write_bytes(bytes.fromhex("3412aa55"))
                app.select_map(i)
                self.assertFalse(app.has_valid_map)
                self.assertEqual(app.map_index, i)




def full_run(index):
    """Kiểm tra hai lượt, quỹ đạo khác nhau và mọi cạnh chạy nhanh đã được xác nhận."""
    from itertools import pairwise
    from core.maze_solver import WallState

    with TemporaryDirectory() as tmp, open(os.devnull, "w") as quiet, redirect_stdout(quiet):
        app = MicromouseApp(tmp)
        app.select_map(index)
        routes = {}
        known_edges = {}
        for fast in (False, True):
            app._handle_mode_button()
            expected = SystemState.SPEEDRUN if fast else SystemState.EXPLORE_TO_GOAL
            if app.sys_state != expected:
                raise AssertionError(f"Sai chế độ khởi hành: {app.sys_state.name}")
            route = [(0, 0)]
            if fast:
                known_edges = {(x, y, d): getattr(cell, name)
                               for x, column in enumerate(app.maze_solver.maze)
                               for y, cell in enumerate(column)
                               for d, name in enumerate(("north", "east", "south", "west"))}
            for _ in range(120000):
                state = app.sys_state
                app.tick()
                pos = app.maze_solver.robot
                point = (pos.x, pos.y)
                if state == expected and point != route[-1]:
                    # Speedrun chốt một đoạn thẳng gộp. Tách ra để đếm từng cạnh.
                    x, y = route[-1]
                    if x != point[0] and y != point[1]:
                        raise AssertionError("Quỹ đạo có bước chéo ngoài mô hình hành động.")
                    while (x, y) != point:
                        x += (point[0] > x) - (point[0] < x)
                        y += (point[1] > y) - (point[1] < y)
                        route.append((x, y))
                if app.sys_state == SystemState.IDLE_WAIT:
                    break
            else:
                raise AssertionError(f"Quá 1.200 s mô phỏng: {app.sys_state.name}")
            if app.last_fault or not app.has_valid_map:
                raise AssertionError(app.last_fault or app.notice)
            physical = (floor(app.hw_sim.pos_x_mm / FULL_CELL), floor(app.hw_sim.pos_y_mm / FULL_CELL))
            logical = (app.maze_solver.robot.x, app.maze_solver.robot.y)
            if logical != physical or not (is_center_goal_cell(*physical) if fast else physical == (0, 0)):
                raise AssertionError(f"Sai ô kết thúc: logic {logical}, mô hình {physical}")
            routes["fast" if fast else "explore"] = route

        def route_edges(route):
            """Kiểm tra tuyến theo hình học thật và trả về tập cạnh vô hướng đã đi."""
            result = set()
            for a, b in pairwise(route):
                delta = b[0] - a[0], b[1] - a[1]
                direction = tuple(zip(DX, DY)).index(delta)
                if app.hw_sim.true_maze.walls[a[0]][a[1]][direction]:
                    raise AssertionError(f"Đường đi xuyên vách: {a} → {b}")
                result.add(tuple(sorted((a, b))))
            return result

        explore_edges = route_edges(routes["explore"])
        fast_edges = route_edges(routes["fast"])
        if len(fast_edges - explore_edges) < 6:
            raise AssertionError("Map chưa tạo tuyến thay thế ở lượt chạy nhanh.")
        if len(routes["fast"]) - 1 > .75 * (len(routes["explore"]) - 1):
            raise AssertionError("Bộ map minh họa yêu cầu lượt chạy nhanh ít bước hơn lượt dò.")
        for a, b in pairwise(routes["fast"]):
            direction = tuple(zip(DX, DY)).index((b[0] - a[0], b[1] - a[1]))
            if known_edges[a[0], a[1], direction] != WallState.EXIT:
                raise AssertionError("Chạy nhanh sử dụng cạnh chưa biết trước lượt chạy.")

        required = {"EXPLORE_TO_GOAL", "RETURN_TO_START", "SPEEDRUN"}
        if not required.issubset(app.results):
            raise AssertionError("Thiếu kết quả của một chặng")
        return dict(times=app.results, explore_steps=len(routes["explore"]) - 1,
                    fast_steps=len(routes["fast"]) - 1,
                    alternative_edges=len(fast_edges - explore_edges))




if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--all", action="store_true", help="Chạy đủ cả hai lượt trên cả 7 mê cung")
    args = parser.parse_args()
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Regression)
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        raise SystemExit(1)
    if args.all:
        failures = 0
        for index in range(len(MAP_SEEDS)):
            try:
                print(f"Map {index+1}: PASS {full_run(index)}", flush=True)
            except (AssertionError, RuntimeError) as exc:
                failures += 1
                print(f"Map {index+1}: FAIL {exc}", flush=True)
        raise SystemExit(int(bool(failures)))
