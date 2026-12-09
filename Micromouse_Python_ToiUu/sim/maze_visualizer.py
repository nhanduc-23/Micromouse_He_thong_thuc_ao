"""Giao diện quan sát Micromouse. Mọi thuật toán điều khiển nằm ngoài lớp hiển thị."""


from itertools import chain
from math import cos, radians, sin
from time import perf_counter
import tkinter as tk
from tkinter import ttk
from tkinter import font as tkfont


from core.config import FULL_CELL
from core.maze_solver import ACTIVE_MAZE_LIMIT, WallState
from core.sensor_fusion import sensor_fusion_get_data
from sim.settings import MAP_NAMES, SPEEDS


BG = "#f2f5f4"
INK = "#172d31"
FLOOR = "#fffef9"
DARK = "#103b40"
PHASES = {
    "EXPLORE_TO_GOAL": ("Dò đường", "#086a9a"),
    "RETURN_TO_START": ("Về xuất phát", "#ae5a09"),
    "SPEEDRUN": ("Chạy nhanh", "#98324f"),
}
STATUS = {key: value[0] for key, value in PHASES.items()}
STATUS.update(IDLE_WAIT="Chờ lệnh", GOAL_CELEBRATION="Đã đến tâm", ALIGN_AT_START="Căn xe tại xuất phát")




class MazeVisualizer:
    """Hiển thị sa bàn theo kích thước cửa sổ và nhận thao tác điều khiển."""


    def __init__(self, app):
        """Tạo cửa sổ, thanh công cụ, sa bàn và hai thẻ giám sát."""
        self.app = app
        # Khai báo DPI trước khi tạo cửa sổ để Windows vẽ chữ ở độ phân giải màn hình.
        import sys
        if sys.platform == "win32":
            import ctypes
            try:
                ctypes.windll.shcore.SetProcessDpiAwareness(1)
            except (AttributeError, OSError):
                ctypes.windll.user32.SetProcessDPIAware()
        self.root = tk.Tk()
        self.root.title("Micromouse · Mô phỏng đo lường và điều khiển")
        sw, sh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        self.root.geometry(f"{min(1250, int(sw * .9))}x{min(800, int(sh * .82))}")
        self.root.minsize(min(710, int(sw * .85)), min(460, int(sh * .72)))
        self.root.configure(bg=BG)
        self.full = False
        self.speed = tk.IntVar(value=1)
        self.map_name = tk.StringVar(value=MAP_NAMES[app.map_index])
        self.numbers = tk.BooleanVar(value=False)
        self.previous_board = None
        self.font = "Segoe UI" if self.root.tk.call("tk", "windowingsystem") == "win32" else "DejaVu Sans"
        style = ttk.Style(self.root)
        style.configure("TButton", padding=(7, 5))
        style.configure("TNotebook.Tab", padding=(12, 5))
        header = tk.Frame(self.root, bg=DARK, padx=14, pady=8)
        header.pack(fill="x")
        tk.Label(header, text="Micromouse  /  16 × 16", font=(self.font, 15, "bold"),
                 bg=DARK, fg="white").pack(side="left")
        self.full_btn = ttk.Button(header, text="Toàn màn hình · F11", command=self.toggle_fullscreen)
        self.full_btn.pack(side="right")
        bar = tk.Frame(self.root, bg=BG, padx=12, pady=6)
        bar.pack(fill="x")
        self.choose_map = ttk.Combobox(bar, values=MAP_NAMES, textvariable=self.map_name,
                                       state="readonly", width=12)
        self.choose_map.pack(side="left", padx=(0, 6))
        self.choose_map.bind("<<ComboboxSelected>>", self.change_map)
        self.mode = ttk.Button(bar, command=self.mode_button)
        self.mode.pack(side="left", padx=3)
        ttk.Button(bar, text="Dò lại · R", command=self.reset).pack(side="left", padx=3)
        self.speed_btn = ttk.Button(bar, text="Tốc độ  1×", command=self.next_speed)
        self.speed_btn.pack(side="left", padx=3)
        ttk.Checkbutton(bar, text="Số ô · F", variable=self.numbers).pack(side="left", padx=5)


        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True, padx=10, pady=(0, 8))
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(body, bg=FLOOR, highlightthickness=0, width=260, height=220)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        # Tính chiều rộng theo phông chữ đang dùng, bao gồm mức DPI của Windows.
        panel_font = tkfont.Font(root=self.root, family=self.font, size=11)
        panel_width = panel_font.measure("Vách T / trước / P") + panel_font.measure("-1000 / -1000 mm") + 100
        body.columnconfigure(1, minsize=panel_width)
        self.root.minsize(min(max(710, panel_width + 240), int(sw * .95)),
                          min(460, int(sh * .72)))
        tabs = ttk.Notebook(body, width=panel_width)
        tabs.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        trip = tk.Frame(tabs, bg="white", padx=13, pady=10)
        measure = tk.Frame(tabs, bg="white", padx=13, pady=10)
        tabs.add(trip, text="Hành trình")
        tabs.add(measure, text="Đo & điều khiển")
        self.phase = self.label(trip, size=15, bold=True)
        self.detail = self.label(trip)
        self.score = self.label(trip)
        for label, color in PHASES.values():
            self.label(trip, "━   " + label, color=color, bold=True)
        self._build_telemetry(measure)
        self.notice = self.label(self.root, color=INK)
        self.notice.configure(bg=BG, wraplength=max(550, int(sw * .65)))
        self.root.bind("<F11>", self.toggle_fullscreen)
        self.root.bind("<Escape>", self.escape)
        for key, handler in (("m", self.mode_button), ("r", self.reset), ("f", self.toggle_numbers)):
            self.root.bind(f"<KeyPress-{key}>", handler)
        self.root.bind("<space>", self.space)
        for key, rate in (("1", 1), ("2", 2), ("4", 4), ("6", 6), ("8", 8), ("0", 10)):
            self.root.bind(f"<KeyPress-{key}>", lambda event, selected=rate: self.set_speed(selected))
        self.root.protocol("WM_DELETE_WINDOW", self.root.destroy)
        self.last_time = perf_counter()
        self.accumulator = 0.0


    def label(self, parent, text="", size=11, color=INK, bold=False):
        """Tạo nhãn có thể xuống dòng trong bảng hẹp."""
        label = tk.Label(parent, text=text, bg="white", fg=color, anchor="w", justify="left",
                         font=(self.font, size, "bold" if bold else "normal"), wraplength=270)
        label.pack(fill="x", anchor="w", pady=(0, 5))
        label.bind("<Configure>", self._resize_label)
        return label

    @staticmethod
    def _resize_label(event):
        """Ngắt dòng theo chiều rộng thực tế của nhãn sau khi bố trí cửa sổ."""
        width = max(16, event.width - 4)
        if int(event.widget.cget("wraplength")) != width:
            event.widget.configure(wraplength=width)

    def _build_telemetry(self, parent):
        """Tách tên và giá trị đo thành các cột; cuộn dọc khi cửa sổ thấp."""
        viewport = tk.Canvas(parent, bg="white", width=1, height=1, highlightthickness=0)
        scrollbar = ttk.Scrollbar(parent, orient="vertical", command=viewport.yview)
        scrollbar.pack(side="right", fill="y")
        viewport.pack(side="left", fill="both", expand=True)
        viewport.configure(yscrollcommand=scrollbar.set)
        content = tk.Frame(viewport, bg="white")
        window = viewport.create_window(0, 0, window=content, anchor="nw")
        content.bind("<Configure>", lambda event: viewport.configure(scrollregion=viewport.bbox("all")))
        viewport.bind("<Configure>", lambda event: viewport.itemconfigure(window, width=event.width))
        content.columnconfigure(0, weight=4, uniform="measure")
        content.columnconfigure(1, weight=5, uniform="measure")
        self.telemetry_values = {}
        fields = (
            ("front", "ToF trước T / P"),
            ("diagonal", "ToF chéo T / P"),
            ("walls", "Vách T / trước / P"),
            ("wall_error", "Sai số bám vách"),
            ("angle", "Góc hợp nhất"),
            ("yaw", "IMU yaw"),
            ("pwm", "PWM T / P"),
            ("position", "X / Y mô hình"),
            ("led", "LED"),
        )
        for row, (key, title) in enumerate(fields):
            self._telemetry_cell(content, row, 0, title)
            self.telemetry_values[key] = self._telemetry_cell(content, row, 1)
        pid = tk.Frame(content, bg="white")
        pid.grid(row=len(fields), column=0, columnspan=2, sticky="ew", pady=(12, 0))
        pid.columnconfigure(0, weight=2, uniform="pid")
        for column in (1, 2, 3):
            pid.columnconfigure(column, weight=1, uniform="pid")
        for column, title in enumerate(("PID", "Kp", "Ki", "Kd")):
            self._telemetry_cell(pid, 0, column, title, bold=True)
        self.pid_values = {}
        for row, (key, title) in enumerate((("wall", "Bám vách"), ("gyro", "Giữ hướng")), start=1):
            self._telemetry_cell(pid, row, 0, title)
            self.pid_values[key] = tuple(self._telemetry_cell(pid, row, column)
                                         for column in (1, 2, 3))
        self._bind_panel_scroll(content, viewport)

    def _telemetry_cell(self, parent, row, column, text="", bold=False):
        """Tạo ô thông số có chiều rộng co giãn và ngắt dòng theo ô."""
        cell = tk.Label(parent, text=text, width=1, anchor="w", justify="left",
                        bg="white", fg=INK, wraplength=130,
                        font=(self.font, 11, "bold" if bold else "normal"))
        cell.grid(row=row, column=column, sticky="nsew", padx=(0, 8), pady=(0, 7))
        cell.bind("<Configure>", self._resize_label)
        return cell

    def _bind_panel_scroll(self, widget, viewport):
        """Chỉ cuộn khung thông số khi con trỏ ở trong khung này."""
        def scroll(event):
            if event.num in (4, 5):
                units = -1 if event.num == 4 else 1
            else:
                units = -1 if event.delta > 0 else 1
            viewport.yview_scroll(units, "units")
            return "break"

        widget.bind("<MouseWheel>", scroll)
        widget.bind("<Button-4>", scroll)
        widget.bind("<Button-5>", scroll)
        for child in widget.winfo_children():
            self._bind_panel_scroll(child, viewport)



    def change_map(self, event=None):
        """Chuyển sang sa bàn đã chọn; các lượt lưu của sa bàn khác vẫn truy cập được."""
        self.app.select_map(MAP_NAMES.index(self.map_name.get()))
        self.previous_board = None


    def mode_button(self, event=None):
        """Bắt đầu dò, dừng hoặc bắt đầu chạy nhanh tùy trạng thái robot."""
        self.app._handle_mode_button()
        return "break"


    def space(self, event):
        """Giữ hành vi bàn phím của combobox và nút đang có tiêu điểm."""
        if isinstance(event.widget, (ttk.Button, ttk.Checkbutton, ttk.Combobox)):
            return
        return self.mode_button()


    def reset(self, event=None):
        """Dò lại từ đầu trên sa bàn đang mở."""
        self.app._handle_hard_reset()
        self.previous_board = None
        return "break"


    def toggle_fullscreen(self, event=None):
        """Đổi chế độ hiển thị và yêu cầu bố trí lại sa bàn."""
        self.full = not self.full
        self.root.attributes("-fullscreen", self.full)
        self.full_btn.configure(text="Thu cửa sổ · Esc" if self.full else "Toàn màn hình · F11")
        return "break"


    def escape(self, event=None):
        """Trở về cửa sổ, hoặc đóng mô phỏng khi đã ở chế độ cửa sổ."""
        if self.full:
            return self.toggle_fullscreen()
        self.root.destroy()
        return "break"


    def set_speed(self, rate):
        """Đổi số bước mô phỏng trên thời gian thực, giữ chu kỳ điều khiển 10 ms."""
        self.speed.set(rate)
        self.speed_btn.configure(text=f"Tốc độ  {rate}×")
        return "break"


    def next_speed(self):
        """Chuyển tuần tự các tốc độ đã cấu hình."""
        self.set_speed(SPEEDS[(SPEEDS.index(self.speed.get()) + 1) % len(SPEEDS)])


    def toggle_numbers(self, event=None):
        """Bật hoặc tắt trường khoảng cách BFS hay chi phí SPFA."""
        self.numbers.set(not self.numbers.get())
        return "break"


    def project(self, x, y):
        """Đổi đơn vị ô sang pixel, với trục Bắc hướng lên."""
        return self.left + x * self.cell, self.bottom - y * self.cell


    def static_board(self):
        """Vẽ lại tường và chi phí khi kích thước, bản đồ hoặc thuật toán đổi."""
        cv, solver = self.canvas, self.app.maze_solver
        n = ACTIVE_MAZE_LIMIT
        width, height = cv.winfo_width(), cv.winfo_height()
        signature = (width, height, self.app.map_index, solver.revision, self.numbers.get())
        if signature == self.previous_board:
            return
        self.previous_board = signature
        cv.delete("all")
        self.cell = max(1, min(width - 52, height - 44) / n)
        self.left = (width - n * self.cell) / 2 + 5
        self.bottom = (height + n * self.cell) / 2 - 4
        true_walls = self.app.hw_sim.true_maze.walls
        for x, y, w, color in ((0, 0, 1, "#c7eadf"), (7, 7, 2, "#ffdd96")):
            cv.create_rectangle(*self.project(x, y), *self.project(x+w, y+w), fill=color, outline="")
        for i in range(n + 1):
            cv.create_line(*self.project(i, 0), *self.project(i, n), fill="#d8ded8")
            cv.create_line(*self.project(0, i), *self.project(n, i), fill="#d8ded8")
            if i < n:
                xx, yy = self.project(i + .5, 0)
                cv.create_text(xx, yy+10, text=str(i), fill=INK, font=(self.font, 8))
                xx, yy = self.project(0, i + .5)
                cv.create_text(xx-10, yy, text=str(i), fill=INK, font=(self.font, 8))
        for x in range(n):
            for y in range(n):
                cell = solver.maze[x][y]
                edges = [(0, cell.north, (x, y+1), (x+1, y+1)),
                         (1, cell.east, (x+1, y), (x+1, y+1))]
                if x == 0:
                    edges.append((3, cell.west, (0, y), (0, y+1)))
                if y == 0:
                    edges.append((2, cell.south, (x, 0), (x+1, 0)))
                for direction, known, a, b in edges:
                    if known == WallState.PRESENT or true_walls[x][y][direction]:
                        ink = DARK if known == WallState.PRESENT else "#849499"
                        thick = 3 if known == WallState.PRESENT else 1.5
                        cv.create_line(*self.project(*a), *self.project(*b), fill=ink, width=thick)
                if self.numbers.get() and self.cell >= 18:
                    cost = min(solver.cost_map[x][y]) if solver.use_turn_penalty else solver.dist_map[x][y]
                    if cost < 65535:
                        cv.create_text(*self.project(x+.5, y+.5), text=str(cost), fill="#405557",
                                       font=(self.font, -max(9, min(18, int(self.cell * .32)))))
        self.previous_board = signature


    def draw_vehicle(self):
        """Vẽ vệt từng pha, thân có mũi chỉ hướng và bốn tia từ vị trí gá cảm biến."""
        self.static_board()
        cv, hw = self.canvas, self.app.hw_sim
        cv.delete("live")
        for phase, points in self.app.trace.items():
            if len(points) > 1:
                coords = (self.project(x/FULL_CELL, y/FULL_CELL) for x, y in points)
                cv.create_line(*chain.from_iterable(coords), fill=PHASES[phase][1], width=2,
                               dash=(4, 3) if phase == "RETURN_TO_START" else (), tags="live")
        angle = radians(hw.heading_deg)
        def sensor_point(front, left):
            """Chiếu một điểm trên thân xe từ hệ tọa độ xe lên sa bàn."""
            x = hw.pos_x_mm - front*sin(angle) - left*cos(angle)
            y = hw.pos_y_mm + front*cos(angle) - left*sin(angle)
            return self.project(x/FULL_CELL, y/FULL_CELL)
        for distance, front, left, offset in ((hw.vl_data.front_l, 38, 20, 0),
                                              (hw.vl_data.front_r, 38, -20, 0),
                                              (hw.vl_data.diag_l, 8, 0, 45),
                                              (hw.vl_data.diag_r, 8, 0, -45)):
            ray = radians(offset)
            length = min(distance, 600)
            cv.create_line(*sensor_point(front, left),
                           *sensor_point(front+length*cos(ray), left+length*sin(ray)),
                           fill="#d56938" if distance < 600 else "#98b8b2", tags="live")
        corners = (sensor_point(f, l) for f, l in ((56, 0), (14, 39), (-44, 39), (-44, -39), (14, -39)))
        cv.create_polygon(*chain.from_iterable(corners), fill="#0b6382", outline="white", width=2, tags="live")


    def render(self):
        """Hiển thị trạng thái FSM, kết quả từng chặng và tham số PID đang thực sự dùng."""
        app = self.app
        self.draw_vehicle()
        state = app.sys_state.name
        hw, pos = app.hw_sim, app.maze_solver.robot
        sf = sensor_fusion_get_data()
        color = PHASES.get(state, ("", DARK))[1]
        self.phase.configure(text=STATUS[state], fg=color)
        self.mode.configure(text=("Dừng lượt · M" if state != "IDLE_WAIT" else
                                  "Chạy nhanh · M" if app.has_valid_map else "Dò đường · M"))
        self.detail.configure(text=f"Ô ({pos.x}, {pos.y})  ·  {('Bắc','Đông','Nam','Tây')[pos.dir]}\n"
                                   f"{'SPFA · có chi phí rẽ' if app.maze_solver.use_turn_penalty else 'Flood-fill · BFS'}\n"
                                   f"Bản đồ  {'đã lưu' if app.has_valid_map else 'chưa lưu'}")
        rows = []
        for key, (label, _) in PHASES.items():
            value = app.results.get(key)
            if key == state:
                value = (app.elapsed_ms - app.segment_started_ms) / 1000
            rows.append(f"{label}   {value:.2f} s" if value is not None else f"{label}   —")
        self.score.configure(text="Thời gian mô phỏng\n" + "\n".join(rows))
        wall, gyro = app.motion_ctrl.pid_wall, app.motion_ctrl.pid_gyro
        flags = " / ".join("Có" if wall_flag else "–" for wall_flag in
                           (sf.wall_left, sf.wall_front, sf.wall_right))
        values = {
            "front": f"{sf.front_l:.0f} / {sf.front_r:.0f} mm",
            "diagonal": f"{sf.diag_l:.0f} / {sf.diag_r:.0f} mm",
            "walls": flags,
            "wall_error": f"{sf.wall_error:+.1f} mm",
            "angle": f"{sf.fused_angle:+.1f}°",
            "yaw": f"{hw.mpu_data.yaw_angle:+.1f}°",
            "pwm": f"{hw.pwm_left_cmd} / {hw.pwm_right_cmd}",
            "position": f"{hw.pos_x_mm:.0f} / {hw.pos_y_mm:.0f} mm",
            "led": "bật" if hw.led_on else "tắt",
        }
        for key, value in values.items():
            cell = self.telemetry_values[key]
            if cell.cget("text") != value:
                cell.configure(text=value)
        for key, controller in (("wall", wall), ("gyro", gyro)):
            for cell, value in zip(self.pid_values[key], (controller.kp, controller.ki, controller.kd)):
                text = f"{value:g}"
                if cell.cget("text") != text:
                    cell.configure(text=text)
        self.notice.configure(text=app.notice or f"{STATUS[state]}   ·   Tường đậm là tường đã nhận biết.")


    def frame(self):
        """Tích lũy thời gian thực; mỗi tick luôn bằng 10 ms ở mọi tốc độ."""
        now = perf_counter()
        elapsed, self.last_time = now - self.last_time, now
        self.accumulator += min(elapsed, .08) * self.speed.get()
        # Giới hạn ngân sách mỗi khung để chuột và F11 vẫn phản hồi trên máy chậm.
        deadline = now + .018
        while self.accumulator >= .01 and perf_counter() < deadline:
            self.app.tick()
            self.accumulator -= .01
        self.accumulator = min(self.accumulator, .25)
        self.render()
        self.root.after(12, self.frame)


    def run(self):
        """Khởi động vòng sự kiện đồ họa; toàn bộ xử lý diễn ra trên cùng một luồng."""
        self.root.after_idle(self.frame)
        self.root.mainloop()
