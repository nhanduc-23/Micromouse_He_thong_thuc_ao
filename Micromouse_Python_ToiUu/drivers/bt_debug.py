# -*- coding: utf-8 -*-
"""
@file    : drivers/bt_debug.py
@brief   : Giao tiếp UART Bluetooth (9600 baud), định hướng luồng log hệ thống
           và phân tích lệnh tinh chỉnh tham số PID từ xa ngoài ngắt
           (Chuyển đổi từ bt_debug.h và bt_debug.c)
"""

from collections import deque
from typing import Callable, Optional

try:
    import serial
except ImportError:
    serial = None


# 1. CÁC HẰNG SỐ BỘ ĐỆM & THAM SỐ KHỞI ĐẦU (TƯƠNG ĐƯƠNG bt_debug.c)

RX_BUFFER_SIZE: int = 64
DEFAULT_BT_BAUDRATE: int = 9600

#Kiểu hàm callback cập nhật tham số PID (kp, ki, kd) sang MotionController
PIDUpdateCallback = Callable[[float, float, float], None]


# 2. LỚP QUẢN LÝ BLUETOOTH DEBUG & TINH CHỈNH PID (TƯƠNG ĐƯƠNG bt_debug.c)

class BTDebugger:
    """Lớp quản lý luồng dữ liệu log UART và bộ giải mã lệnh điều khiển Bluetooth."""

    def __init__(self) -> None:
        """Khởi tạo các tham số PID mặc định và bộ đệm nhận lệnh UART."""
        # Cờ bật/tắt in luồng dữ liệu cảm biến ToF lên màn hình (Mặc định: BẬT)
        self.g_bt_stream_enabled: bool = True

        # Thông số khởi đầu của Wall PID (Đồng bộ với bt_debug.c)
        self.kp_wall: float = 0.25
        self.ki_wall: float = 0.0
        self.kd_wall: float = 0.0

        # Thông số khởi đầu của Gyro PID (Đồng bộ với bt_debug.c)
        self.kp_gyro: float = 2.15
        self.ki_gyro: float = 0.00
        self.kd_gyro: float = 0.45

        # Bộ đệm nhận dữ liệu từng byte giống cơ chế ngắt HAL_UART_RxCpltCallback
        self._rx_buffer: list[str] = []
        self._pending_commands: deque[str] = deque(maxlen=16)
        self._serial_port: Optional[object] = None

        # Các hàm callback liên kết tới MotionController (tránh lỗi import vòng tròn)
        self._on_update_pid_wall: Optional[PIDUpdateCallback] = None
        self._on_update_pid_gyro: Optional[PIDUpdateCallback] = None

    def set_pid_callbacks(
        self,
        on_wall: Optional[PIDUpdateCallback] = None,
        on_gyro: Optional[PIDUpdateCallback] = None,
    ) -> None:
        """Đăng ký hàm cập nhật PID của MotionController để đồng bộ khi có lệnh mới."""
        self._on_update_pid_wall = on_wall
        self._on_update_pid_gyro = on_gyro

    def init(self, port: Optional[str] = None, baudrate: int = DEFAULT_BT_BAUDRATE) -> bool:
        """Khởi tạo cổng giao tiếp UART Bluetooth (tương đương BT_Init trong C)."""
        if port is None or serial is None:
            self._serial_port = None
            return True

        try:
            self._serial_port = serial.Serial(
                port=port,
                baudrate=baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.0,
                write_timeout=0.05,
            )
            return True
        except Exception as exc:
            self._serial_port = None
            self.log_wrn(f"Khong mo duoc cong {port} ({exc}), chuyen sang Console.\r\n")
            return False

    def init_rx(self, port: Optional[str] = None, baudrate: int = DEFAULT_BT_BAUDRATE) -> bool:
        """Khởi tạo UART kèm kích hoạt luồng nhận dữ liệu (tương đương BT_Init_Rx trong C)."""
        self._rx_buffer.clear()
        self._pending_commands.clear()
        return self.init(port=port, baudrate=baudrate)

    def transmit_text(self, text: str) -> None:
        """Gửi chuỗi văn bản ra cổng Bluetooth UART và in đồng thời lên Console."""
        print(text, end="", flush=True)
        if self._serial_port is not None:
            try:
                self._serial_port.write(text.encode("utf-8", errors="replace"))
            except Exception:
                pass


    # CÁC MACRO LOG HỆ THỐNG (TƯƠNG ĐƯƠNG LOG_SYS, LOG_SRCH, LOG_WRN, LOG_ERR...)

    def log_sys(self, msg: str) -> None:
        """In thông báo hệ thống với tiền tố [SYS] (tương đương macro LOG_SYS)."""
        self.transmit_text(f"[SYS] {msg}")

    def log_srch(self, msg: str) -> None:
        """In thông báo quá trình dò đường với tiền tố [SRCH] (tương đương macro LOG_SRCH)."""
        self.transmit_text(f"[SRCH] {msg}")

    def log_wrn(self, msg: str) -> None:
        """In cảnh báo với tiền tố [WRN] (tương đương macro LOG_WRN)."""
        self.transmit_text(f"[WRN] {msg}")

    def log_err(self, msg: str) -> None:
        """In thông báo lỗi với tiền tố [ERR] (tương đương macro LOG_ERR)."""
        self.transmit_text(f"[ERR] {msg}")

    def log_maze_pos(self, x: int, y: int, direction_char: str) -> None:
        """Gửi gói tin tọa độ và hướng robot trên sa bàn (tương đương macro LOG_MAZE_POS)."""
        self.transmit_text(f"[MAZE] POS:{int(x)},{int(y)},{direction_char}\r\n")

    def log_maze_stat(self, front_val: int, visited_val: int, state_val: int) -> None:
        """Gửi gói tin trạng thái mê cung (tương đương macro LOG_MAZE_STAT)."""
        self.transmit_text(f"[MAZE] STAT:{int(front_val)},{int(visited_val)},{int(state_val)}\r\n")


    # THU THẬP BYTE UART & GIẢI MÃ LỆNH (TƯƠNG ĐƯƠNG HAL_UART_RxCpltCallback)

    def feed_rx_byte(self, ch: str) -> None:
        """Nạp từng ký tự nhận được vào bộ đệm vòng và tách lệnh khi gặp ký tự xuống dòng."""
        if ch in ("\n", "\r"):
            if len(self._rx_buffer) > 0:
                cmd_str: str = "".join(self._rx_buffer)
                self._pending_commands.append(cmd_str)
            self._rx_buffer.clear()
        elif len(self._rx_buffer) < (RX_BUFFER_SIZE - 1):
            self._rx_buffer.append(ch)
        else:
            self._rx_buffer.clear()

    def push_command(self, cmd: str) -> None:
        """Cho phép đẩy trực tiếp một chuỗi lệnh từ bàn phím hoặc giao diện mô phỏng."""
        cleaned: str = cmd.strip()
        if cleaned:
            self._pending_commands.append(cleaned)

    def _poll_serial_rx(self) -> None:
        """Đọc các byte mới từ cổng Serial vật lý nếu đang kết nối (tự phục hồi lỗi đường truyền)."""
        if self._serial_port is None:
            return
        try:
            waiting: int = getattr(self._serial_port, "in_waiting", 0)
            if waiting > 0:
                raw_bytes: bytes = self._serial_port.read(waiting)
                text: str = raw_bytes.decode("utf-8", errors="ignore")
                for ch in text:
                    self.feed_rx_byte(ch)
        except Exception:
            self._rx_buffer.clear()

    def _parse_floats(self, raw_args: str, min_count: int, exact_count: Optional[int] = None) -> Optional[list[float]]:
        """Hàm phụ trợ tách các tham số số thực từ chuỗi lệnh (thay cho sscanf trong C)."""
        parts: list[str] = raw_args.strip().split()
        if exact_count is not None and len(parts) != exact_count:
            return None
        if len(parts) < min_count:
            return None
        try:
            return [float(item) for item in parts[:3]]
        except ValueError:
            return None

    def _parse_command(self, cmd: str) -> None:
        """Phân tích và thực thi câu lệnh điều khiển từ Bluetooth (tương đương BT_ParseCommand)."""
        if not cmd:
            return

        # 1. Lệnh Bật/Tắt in luồng dữ liệu ToF: Phím "T" hoặc "t"
        if cmd[0] in ("T", "t") and len(cmd.strip()) == 1:
            self.g_bt_stream_enabled = not self.g_bt_stream_enabled
            status_str: str = "BAT (RUN)" if self.g_bt_stream_enabled else "TAT (PAUSE)"
            self.log_sys(f"\r\n>>> ToF Stream: {status_str} <<<\r\n")
            return

        # 2. Lệnh xem thông số PID hiện tại: Phím "P" hoặc "p"
        if cmd[0] in ("P", "p") and len(cmd.strip()) == 1:
            self.log_sys("\r\n--- CURRENT PID VALUES ---\r\n")
            self.log_sys(
                f"WALL: Kp={self.kp_wall:.2f}, Ki={self.ki_wall:.3f}, Kd={self.kd_wall:.2f}\r\n"
            )
            self.log_sys(
                f"GYRO: Kp={self.kp_gyro:.2f}, Ki={self.ki_gyro:.3f}, Kd={self.kd_gyro:.2f}\r\n"
            )
            self.log_sys("--------------------------\r\n")
            return

        # 3. Lệnh cập nhật Wall PID: Hỗ trợ cả "W 0.75 0.0 0.6" và "PID_WALL 0.75 0.0 0.6"
        if len(cmd) >= 2 and cmd[0] in ("W", "w") and cmd[1] in (" ", "\t"):
            vals = self._parse_floats(cmd[1:], min_count=1)
            if vals is not None:
                p: float = vals[0]
                i: float = vals[1] if len(vals) >= 2 else 0.0
                d: float = vals[2] if len(vals) >= 3 else 0.0
                self.kp_wall, self.ki_wall, self.kd_wall = p, i, d
                if self._on_update_pid_wall is not None:
                    self._on_update_pid_wall(p, i, d)
                self.log_sys(f"\r\n>>> [OK] WALL PID: P={p:.2f}, I={i:.3f}, D={d:.2f}\r\n")
                return
        elif cmd.startswith("PID_WALL "):
            vals = self._parse_floats(cmd[len("PID_WALL "):], min_count=3, exact_count=3)
            if vals is not None:
                p, i, d = vals[0], vals[1], vals[2]
                self.kp_wall, self.ki_wall, self.kd_wall = p, i, d
                if self._on_update_pid_wall is not None:
                    self._on_update_pid_wall(p, i, d)
                self.log_sys(f"\r\n>>> [OK] PID Wall updated: P={p:.2f}, I={i:.2f}, D={d:.2f}\r\n")
                return

        # 4. Lệnh cập nhật Gyro PID: Hỗ trợ "G 2.3 0.0 0.65", "PID_GYRO ...", và "PID ..."
        if len(cmd) >= 2 and cmd[0] in ("G", "g") and cmd[1] in (" ", "\t"):
            vals = self._parse_floats(cmd[1:], min_count=1)
            if vals is not None:
                p = vals[0]
                i = vals[1] if len(vals) >= 2 else 0.0
                d = vals[2] if len(vals) >= 3 else 0.0
                self.kp_gyro, self.ki_gyro, self.kd_gyro = p, i, d
                if self._on_update_pid_gyro is not None:
                    self._on_update_pid_gyro(p, i, d)
                self.log_sys(f"\r\n>>> [OK] GYRO PID: P={p:.2f}, I={i:.3f}, D={d:.2f}\r\n")
                return
        elif cmd.startswith("PID_GYRO "):
            vals = self._parse_floats(cmd[len("PID_GYRO "):], min_count=3, exact_count=3)
            if vals is not None:
                p, i, d = vals[0], vals[1], vals[2]
                self.kp_gyro, self.ki_gyro, self.kd_gyro = p, i, d
                if self._on_update_pid_gyro is not None:
                    self._on_update_pid_gyro(p, i, d)
                self.log_sys(f"\r\n>>> [OK] PID Gyro updated: P={p:.2f}, I={i:.2f}, D={d:.2f}\r\n")
                return
        elif cmd.startswith("PID "):
            vals = self._parse_floats(cmd[len("PID "):], min_count=3, exact_count=3)
            if vals is not None:
                p, i, d = vals[0], vals[1], vals[2]
                self.kp_gyro, self.ki_gyro, self.kd_gyro = p, i, d
                if self._on_update_pid_gyro is not None:
                    self._on_update_pid_gyro(p, i, d)
                self.log_sys(f"\r\n>>> [OK] PID Gyro (Default) updated: P={p:.2f}, I={i:.2f}, D={d:.2f}\r\n")
                return

        # Báo cảnh báo nếu nhận được chuỗi lệnh không nằm trong danh sách hỗ trợ
        self.log_wrn(f"Unknown cmd: {cmd}\r\n")

    def process(self) -> None:
        """Xử lý các lệnh Bluetooth đang chờ trong vòng lặp chính 100Hz (tương đương BT_Process)."""
        self._poll_serial_rx()
        while self._pending_commands:
            cmd: str = self._pending_commands.popleft()
            self._parse_command(cmd)


# 3. THỂ HIỆN DÙNG CHUNG & HÀM TIỆN ÍCH (TƯƠNG THÍCH CÚ PHÁP GỌI HÀM TRONG C)

_default_bt = BTDebugger()


def get_bt_debugger() -> BTDebugger:
    """Lấy tham chiếu tới đối tượng BTDebugger dùng chung toàn chương trình."""
    return _default_bt


def bt_init(port: Optional[str] = None, baudrate: int = DEFAULT_BT_BAUDRATE) -> bool:
    """Khởi tạo giao tiếp Bluetooth UART (tương đương BT_Init() trong C)."""
    return _default_bt.init(port=port, baudrate=baudrate)


def bt_init_rx(port: Optional[str] = None, baudrate: int = DEFAULT_BT_BAUDRATE) -> bool:
    """Khởi tạo giao tiếp Bluetooth kèm luồng nhận lệnh (tương đương BT_Init_Rx() trong C)."""
    return _default_bt.init_rx(port=port, baudrate=baudrate)


bt_process = _default_bt.process


def is_bt_stream_enabled() -> bool:
    """Kiểm tra trạng thái cờ cho phép xuất luồng dữ liệu cảm biến ToF."""
    return _default_bt.g_bt_stream_enabled


log_sys = _default_bt.log_sys
log_srch = _default_bt.log_srch
log_wrn = _default_bt.log_wrn
log_err = _default_bt.log_err
log_maze_pos = _default_bt.log_maze_pos
log_maze_stat = _default_bt.log_maze_stat
