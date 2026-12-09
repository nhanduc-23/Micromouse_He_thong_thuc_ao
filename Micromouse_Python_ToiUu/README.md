# Micromouse 16 × 16 · mô phỏng trên máy tính


Mở thư mục này trong VS Code, chọn main.py và nhấn Run Python File. Dùng Python 3.10 trở lên có Tkinter. Bản này dùng giao diện Tkinter tích hợp trong Python. Mô phỏng chạy trực tiếp trên PC. Nếu dùng Windows và chữ bị phóng to, thử F11 để tận dụng toàn màn hình.


## Trình diễn một lượt


1. Chọn một trong bảy mê cung. Bảy mê cung dùng các seed cố định của bộ map nhiều nhánh để tái lập phép thử. Trên bản đồ trống chọn Dò đường.
2. Theo dõi vệt xanh của lượt đi, sau đó vệt cam nét đứt của lượt về. Bản đồ chỉ sẵn sàng khi xe quay về, căn tại xuất phát và lưu đường hợp lệ.
3. Chọn Chạy nhanh để thấy vệt đỏ, chi phí có xét hướng và thao tác gộp đoạn thẳng. Bảng Hành trình giữ riêng thời gian đi tới tâm, về xuất phát và chạy nhanh trong phiên của mê cung đang mở.
4. Thẻ Đo & điều khiển hiển thị khoảng cách, vách, sai số bám vách, góc, PWM và bộ hệ số PID đang dùng. Bật Số ô để xem số bước BFS hoặc chi phí SPFA nhỏ nhất trong bốn hướng tại mỗi ô. Chi phí 10/22/60 là trọng số, thời gian được ghi bằng giây mô phỏng.


M hoặc nút chính bắt đầu/dừng lượt. R xóa bản đồ đã lưu của mê cung hiện tại. F bật/tắt số ô. F11 chuyển toàn màn hình. Esc thoát toàn màn hình, Esc khi đang ở cửa sổ đóng mô phỏng. Các phím 1, 2, 4, 6, 8, 0 đặt tốc độ 1×, 2×, 4×, 6×, 8×, 10×. Tốc độ thực đạt được phụ thuộc máy. Mỗi tick mô phỏng luôn là 10 ms. Lượt đang chạy dừng khi đổi sa bàn. Các tệp maps/maze_<seed>.bin chỉ sinh khi dùng, độc lập giữa các sa bàn.


## Mã nguồn và đề môn học


| Phần | Vị trí trong chương trình | Minh họa cần có trong báo cáo và draw.io |
| --- | --- | --- |
| Câu 1 · 2 điểm | main.MicromouseApp._control_tick_100hz | Sơ đồ xương cá của một chu kỳ. Các nhánh gồm nguồn đo, xử lý cấp thấp, bản đồ và quyết định cấp cao, cơ cấu chấp hành. Vẽ vòng phản hồi chuyển động về encoder, IMU và ToF. |
| Câu 2 · 4 điểm | drivers/hardware_sim.py, core/sensor_fusion.py, core/pid.py, core/motion_controller.py | Bốn tia ToF → kiểm tra/trung vị/xác nhận vách; encoder + gyro → góc hợp nhất; bỏ phiếu vách bên → sai số bám vách; điều khiển tiến, quay, phanh và căn xe → PWM. |
| Câu 3 · 4 điểm | core/maze_solver.py, core/flash_storage.py, main.py | Cập nhật hai ô chung vách; BFS dò/về; SPFA trên (x, y, hướng); gộp lệnh tiến; FSM và điều kiện lưu, nạp, Reset. |


Phần mềm ứng dụng được viết bằng Python. Để hoàn thiện hồ sơ, nhóm ghép 2–5 nội dung tương ứng số thành viên, báo cáo Word/PDF, sơ đồ khối draw.io và mã nguồn .py theo đề. Xe, video và ảnh là phần tự chọn. Khi có dữ liệu từ xe thật, trình bày riêng kết quả thực nghiệm.


## Kiểm tra


Chạy `py kiem_tra.py` để kiểm tra bản đồ, Reset, tính đối xứng, phép đo ToF và chi phí SPFA. Chạy `py kiem_tra.py --all` để thực sự chạy vòng điều khiển của cả bảy sa bàn tới khi hoàn tất hoặc phát hiện lỗi. Tệp Flash của kiểm thử nằm trong thư mục tạm. Mỗi dòng PASS/FAIL được tính từ lần chạy đó. Nếu FAIL, giữ lại số map, pha và lý do để đối chiếu. Dijkstra trong phép thử chỉ tạo kết quả tham chiếu độc lập.


Mở So_do_Micromouse.drawio trong diagrams.net để xem hoặc chỉnh năm trang minh họa kèm theo.

## Bộ map nhiều nhánh

Bộ map này được lựa chọn để minh họa sự khác nhau giữa dò trong mê cung chưa biết
và chạy theo bản đồ đã học. Mỗi map có nhiều giao lộ, ngõ cụt và đường vòng.
Bộ tạo map giữ khung DFS, rồi mở thêm 28 vách đang đóng ở các vị trí theo seed.
Các vách biên, vách Đông ô xuất phát và cấu trúc cổng đích được giữ theo quy ước.
Các phòng 2 × 2 mở toàn bộ bốn cạnh bị loại trừ bên ngoài khoang đích.

Chạy lượt dò trọn vẹn, đợi xe về xuất phát và lưu, sau đó bấm Chạy nhanh.
Vệt xanh là lượt đi dò; vệt cam nét đứt là lượt về; vệt đỏ là lượt chạy nhanh.
Lối khác của lượt chạy nhanh đã được quan sát từ lượt đi hoặc lượt về.
Cả hai lượt vẫn có thể dùng chung một số hành lang bắt buộc.
Thuật toán chạy nhanh tối ưu chi phí 10/22/60 trên bản đồ đã biết.

Các seed mới dùng tệp bản đồ riêng. Giải nén vào một thư mục mới rồi chạy main.py.
Bảng sau ghi kết quả của một chu trình hoàn chỉnh trên từng map với bản này.

| Map | Seed | Bước dò | Bước chạy nhanh | Cạnh thay thế |
| --- | --- | --- | --- | --- |
| 1 | 1000 | 38 | 16 | 8 |
| 2 | 1005 | 44 | 20 | 8 |
| 3 | 1007 | 56 | 18 | 13 |
| 4 | 1017 | 60 | 22 | 17 |
| 5 | 1013 | 60 | 18 | 10 |
| 6 | 1012 | 70 | 22 | 8 |
| 7 | 1022 | 42 | 26 | 21 |

Một bước là đi qua một cạnh giữa hai ô kề. Đoạn tiến gộp được tách thành từng
bước khi kiểm tra. Cạnh thay thế là cạnh vô hướng trong tuyến chạy nhanh chưa
từng được xe đi qua ở lượt đi dò tới tâm; cạnh đó có thể được nhìn thấy từ bên
cạnh hoặc đi qua khi quay về. Kiểm thử xác nhận nó đã được đánh dấu là lối mở
trước lúc chạy nhanh, đồng thời kiểm tra nó thông trên hình học mô phỏng.

Bộ map có chủ đích phục vụ minh họa. Kết quả một chu trình/map mô tả bộ dữ liệu
này; để đánh giá độ tin cậy với nhiễu và phần cứng cần thử nghiệm bổ sung.
Số liệu thời gian của bộ map hiện tại nằm trong KET_QUA_KIEM_TRA.txt.
