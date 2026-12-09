# Hệ Thống Mô Phỏng & Thực–Ảo (Digital Twin) Cho Robot Micromouse 16×16

Phần mềm thuần **Python 3** mô phỏng vòng kín (100 Hz) và giám sát thời gian thực (Thực–Ảo qua Bluetooth JDY-31) cho robot tự hành giải mê cung **Micromouse 16×16**.

---

## Tính năng chính

* **Lớp xử lý cảm biến & điều khiển cấp thấp (`100 Hz`, $\Delta t = 0.01\text{ s}$):**
  * Lọc trung vị 3 mẫu cho cảm biến khoảng cách phía trước (`FL`, `FR`), xác nhận vách trước qua 2 chu kỳ liên tiếp và bỏ phiếu vách bên từ hai cảm biến chéo (`DL`, `DR`) trong cửa sổ hành trình `15–82 mm`.
  * Quy đổi quãng đường từ encoder hai bánh (xử lý tràn bộ đếm) và hợp nhất góc hướng từ con quay hồi chuyển (IMU) với encoder.
  * Bộ điều khiển **PID rời rạc** (chống bão hòa tích phân anti-windup, lọc thông thấp đạo hàm) phối hợp giữ hướng và bám tâm hành lang.
  * Tự động **tỳ 2 vách vuông góc** tại ngõ cụt khi tích lũy đủ ngưỡng hành trình và căn chuẩn 2 biên Tây–Nam tại ô xuất phát `(0,0)` để triệt tiêu sai số trôi tích lũy.
* **Lớp lập bản đồ, tìm đường & điều phối cấp cao:**
  * Cập nhật trạng thái vách đối xứng hai phía trên lưới `16×16` (`EXIT`, `PRESENT`, `UNKNOWN`).
  * Thuật toán **Flood-fill (BFS)** phục vụ pha dò tìm vùng đích trung tâm `(7..8, 7..8)` và pha quay về xuất phát `(0,0)`.
  * Thuật toán **SPFA 3D có xét chi phí phạt góc rẽ** kết hợp **gộp các đoạn thẳng liên tiếp** tối ưu tốc độ cho lượt chạy nhanh (`SPEEDRUN`).
  * Lưu và nạp ảnh bản đồ nhị phân theo từng seed (`maps/maze_<seed>.bin`) kèm kiểm tra tính hợp lệ trước khi chạy nhanh.
* **Giao diện hợp nhất 2 thẻ (Tkinter):**
  * **Thẻ 1 – Mô phỏng (`Simulation`):** Trực quan hóa mê cung `16×16`, 4 tia laser ToF, quỹ đạo phân tách 3 pha (Dò đi / Dò về / Speedrun), bộ đếm tỳ vách trên 7 seed mê cung nhiều nhánh với tốc độ `1x` – `10x`.
  * **Thẻ 2 – Thực–Ảo / Xe thật (`JDY-31`):** Duy trì luồng nhận dữ liệu nối tiếp chạy nền (`pyserial`), giải mã khung trạng thái ô `M,x,y,dir,present,known,mode`, dựng dần bản đồ đối xứng của xe thật, hiển thị thông số ToF và gửi lệnh tinh chỉnh PID từ xa.

---

## Cấu trúc thư mục mã nguồn

```text
Micromouse_He_thong_thuc_ao/
└── Micromouse_Python_ToiUu/
    ├── main.py                     # Điểm khởi chạy, máy trạng thái FSM 6 pha và giao diện 2 thẻ
    ├── kiem_tra.py                 # Bộ kiểm thử tự động unittest (6 nhóm hồi quy & 7 chu trình map)
    ├── core/
    │   ├── config.py               # Hằng số hình học xe, ngưỡng cảm biến ToF và giới hạn PWM
    │   ├── sensor_fusion.py        # Lọc trung vị ToF, sai số bám vách và hợp nhất góc IMU/Encoder
    │   ├── pid.py                  # Bộ điều khiển PID rời rạc chống bão hòa
    │   ├── motion_controller.py    # Điều khiển tiến, quay 90°/180°, phanh và tỳ 2 vách vuông góc
    │   ├── maze_solver.py          # Bản đồ đối xứng 16×16, Flood-fill BFS, SPFA và gộp đoạn thẳng
    │   └── flash_storage.py        # Lưu và nạp bản đồ nhị phân theo seed
    ├── drivers/
    │   ├── hardware_sim.py         # Mô hình vật lý 2 bánh vi sai, 4 tia ToF, encoder và gyro
    │   └── bt_debug.py             # Giao tiếp giám sát và tinh chỉnh tham số PID
    └── sim/
        ├── maze_visualizer.py      # Giao diện mô phỏng phụ
        └── settings.py             # Bộ 7 mê cung tái lập (MAP_SEEDS) và cấu hình tốc độ
```

---

## Cài đặt môi trường & thư viện

### 1. Yêu cầu hệ thống
* **Python 3.10+** (khuyến nghị **Python 3.12**).
* **Tkinter** (đã có sẵn trong Python chuẩn trên Windows/macOS; trên Ubuntu/Debian cài bằng `sudo apt-get install python3-tk`).

### 2. Tải mã nguồn và cài đặt thư viện

```bash
git clone [https://github.com/nhanduc-23/Micromouse_He_thong_thuc_ao.git](https://github.com/nhanduc-23/Micromouse_He_thong_thuc_ao.git)
cd Micromouse_He_thong_thuc_ao/Micromouse_Python_ToiUu
pip install pyserial
```

---

## Hướng dẫn chạy chương trình

### 1. Mở giao diện Mô phỏng & Thực–Ảo

```bash
python main.py
```

* **Trên thẻ `1. Mô phỏng (Simulation)`:**
  * Bấm **`MODE: Chạy / Dừng`** (hoặc phím `Space`) để bắt đầu. Nếu map chưa có dữ liệu lưu trong Flash, robot sẽ chạy trọn chu trình **Dò tới tâm → Quay về → Căn 2 vách xuất phát → Lưu bản đồ**. Bấm **`MODE`** lần tiếp theo để chạy **`SPEEDRUN`**.
  * Bấm **`RESET Flash`** (hoặc phím `R`) để xóa bản đồ đã lưu của seed hiện tại và dò lại từ đầu.
* **Trên thẻ `2. Thực-Ảo / Xe thật (JDY-31)`:**
  * Bấm **`Test gói tin ảo`** để thử nghiệm giao diện và bộ giải mã khung truyền mà không cần kết nối phần cứng.
  * Để kết nối robot thật: ghép đôi Bluetooth **JDY-31** với máy tính, bấm **`Quét`**, chọn đúng cổng **COM** (Baudrate `9600`) và bấm **`Kết nối JDY-31`**.

| Lệnh gửi qua JDY-31 | Chức năng |
| :--- | :--- |
| `T` | Bật / tắt luồng truyền dữ liệu khoảng cách 4 cảm biến ToF |
| `P` | Truy vấn các hệ số PID hiện tại trên robot |
| `W <kp> <ki> <kd>` | Tinh chỉnh hệ số PID bám vách (ví dụ: `W 0.30 0 0`) |
| `G <kp> <ki> <kd>` | Tinh chỉnh hệ số PID giữ hướng (ví dụ: `G 3.45 0 0.58`) |

### 2. Chạy bộ kiểm thử tự động (`unittest`)

```bash
# Chạy 6 nhóm kiểm thử hồi quy (vách đối xứng, hình học 7 map, tia ToF, SPFA vs Dijkstra, PID, JDY-31)
python kiem_tra.py

# Chạy 6 nhóm hồi quy kèm chu trình tích hợp đầy đủ trên cả 7 mê cung
python kiem_tra.py --all
```

---

## Phần cứng robot Micromouse thực tế

* **Vi điều khiển trung tâm:** STM32F411CEU6 (Black Pill)
* **Truyền động:** Mạch cầu H TB6612FNG + 2× động cơ giảm tốc N20 tích hợp Encoder (`825` xung/vòng, đường kính bánh `34 mm`, khoảng cách hai bánh `91 mm`)
* **Cảm biến:** 4× cảm biến khoảng cách laser ToF **VL53L0X** (`FL`, `DL`, `DR`, `FR`) + cảm biến quán tính **IMU MPU-92/65**
* **Truyền thông không dây:** Module Bluetooth UART **JDY-31** (`9600 baud`)

---

## Video minh chứng thực nghiệm

Xem toàn bộ video đối chiếu hệ thống Thực–Ảo song song, xe chạy trên sa bàn thật và mô phỏng 3 pha tại:  
[Thư mục Video thực nghiệm Micromouse (Google Drive)]([https://drive.google.com/drive/folders/1MYhK3yVxcrgYSAfFZTWQyjiYDmf2rvY2?usp=drive_link](https://drive.google.com/drive/folders/1MYhK3yVxcrgYSAfFZTWQyjiYDmf2rvY2?usp=drive_link)
