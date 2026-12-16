# Báo cáo kiểm thử MPU6050

## Đối chiếu bản thảo

Đã đọc **CTUJoISD-inclination monitoring system_Revised-04-11-26.docx**, các mục **2.3.2**, **2.3.3**, **2.3.4**, **3.2**, **3.4.2** và **3.5**. Công thức (4)–(17) được đối chiếu với cấu trúc toán học OMML trong tài liệu Word, gồm dấu ngoặc, căn bậc hai, phân số và trị tuyệt đối. Bài báo ghi 50 Hz, α = 0,98, Q = 0,001, R = 0,03, N = 10, ngưỡng ≥ 0,30° và hiệu chuẩn offset tĩnh 2.000 mẫu trên mặt phẳng chuẩn ở 25 °C.

Công thức (4) và (5) định nghĩa hai góc theo thành phần Ax và Ay của trọng lực. Quy ước mặc định của sketch dùng roll quanh X và pitch quanh Y như mã ban đầu của repo, với **atan2(Ay, Az)** và **atan2(−Ax, hypot(Ay, Az))**. Hai field X/Y của nhánh **Paper Small-angle** giữ đúng góc hướng trong bản thảo. Bản thảo ghép gyro cùng chỉ số trục trong (6) và (7) mà chưa mô tả một phép đổi trục tốc độ góc riêng.

Công thức (8) ghi hai cách biểu diễn **ztc**. Biểu thức arccos dùng ba thành phần gia tốc đã hiệu chuẩn, còn biểu thức xấp xỉ dùng căn tổng bình phương của hai góc **sau complementary**. Văn bản xác định **ztc** là đầu vào Kalman nhưng chưa chỉ rõ nhánh đã dùng tại mỗi thí nghiệm. Firmware công bố cả các cách xử lý sau.

| Nhánh | Đầu vào Kalman 1D |
|---|---|
| Standalone | Góc từ vector gia tốc đã hiệu chuẩn, dùng atan2 tương đương biểu thức arccos của (8) |
| Paper Small-angle | Căn tổng bình phương của hai góc sau complementary theo (4)–(7), áp dụng Kalman và Moving Average riêng |
| Hybrid mặc định | Góc từ vector trọng lực dựng lại từ X/Y sau complementary, áp dụng Kalman và Moving Average |

Thử tổng hợp dưới đây cho thấy nhánh hình học và xấp xỉ gần bằng nhau quanh tư thế thẳng đứng. Với roll = pitch = 45°, mô hình hình học cho 60° và nhánh xấp xỉ của bài báo cho 54,08327°. Nhánh hình học được chọn mặc định để đọc góc đúng theo quy ước roll/pitch trên miền cho phép. Baseline đặt thủ công, điều kiện kiểm tra đứng yên, hiệu chuẩn gyro tại nhiệt độ bắt đầu phiên, DLPF, chính sách phục hồi và histogram jitter là lựa chọn triển khai. Median và bù nhiệt là thử nghiệm riêng. Các kết quả MAE/RMSE, thử ổn định 24 giờ và dữ liệu vận hành 66 giờ trong bản thảo thuộc phép đo của tác giả.

## Kết quả trên máy tính

- **arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all .** hoàn tất với Arduino CLI 1.6.0 và ESP32 Arduino Core 3.3.11. Firmware dùng 1.014.732/1.310.720 byte flash (77%) và 72.072/327.680 byte RAM tĩnh (21%). RAM còn lại trong báo cáo linker là 255.608 byte.
- **python tests/run_tests.py** biên dịch và chạy 6 nhóm assertion bằng GCC C++17 với **-Wall -Wextra -Wpedantic -Werror**. Phạm vi gồm hình học và góc nhỏ, bộ lọc riêng lẻ, thống kê và bù nhiệt, hiệu chuẩn, chuỗi DSP và baseline, đối chứng cùng dữ liệu.
- Đã chạy **--replay** trên CSV tổng hợp 150 khung với một lượt đọc lỗi. Tất cả nhánh đối chứng dùng cùng 131 khung đủ cửa sổ và được ghép với giá trị tham chiếu tổng hợp.
- **node tests/test_dashboard.js** kiểm tra JavaScript nhúng với DOM và HTTP mô phỏng. Phạm vi gồm hiển thị snapshot, bỏ qua mẫu trùng, dừng và reset, giới hạn 480 điểm, lệnh baseline và trạng thái mất kết nối.
- Thư mục bổ trợ **MATLAB_MPU6050** mô tả các CSV đi kèm được tạo từ mô hình. Các bảng đó không cung cấp chuỗi 50 Hz gia tốc và gyro thô ghi đồng bộ trên phần cứng thật.

### So sánh cùng một đầu vào

Mẫu tổng hợp ở roll/pitch 0,60°/−0,30° với nhiễu lặp lại được và các spike đơn lẻ. Mỗi nhánh dùng cùng 2.500 mẫu sau thời gian khởi động. DLPF vật lý không nằm trong mô phỏng.

| Nhánh | SD Z (°) | Peak-to-peak Z (°) |
|---|---:|---:|
| Raw / Calibrated với hệ số đơn vị | 0,13794 | 1,64359 |
| Complementary | 0,01278 | 0,07031 |
| Kalman standalone | 0,04209 | 0,36828 |
| Complementary + Kalman | 0,01203 | 0,06327 |
| Moving Average cuối | 0,01187 | 0,06189 |
| Paper Small-angle | 0,01187 | 0,06189 |
| Median Hybrid | 0,01223 | 0,06448 |

Chênh lệch lớn nhất giữa hai nhánh Moving Average là 0,0000061° trên chuỗi này. Ở nhánh mặc định, các bước lý tưởng 0,10°, 0,20°, 0,30° và 5,00° với gyro tương ứng đều đạt khoảng ±2% của biên độ sau 0,52 s. Đây là số liệu của mô hình đầu vào xác định, gồm gyro lý tưởng. Phản ứng thực tế còn phụ thuộc DLPF, cách tạo bước và vị trí lắp cảm biến.

## Replay một chuỗi riêng

Chạy **python tests/run_tests.py --replay <file.csv>** với CSV có header sau.

~~~csv
time_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c,status,ref_tilt_deg
~~~

Mỗi hàng dùng timestamp tăng, các trục đồng bộ và tốc độ gần 50 Hz. Dùng **status=1** cho frame có dữ liệu và **status=0** khi đã mất frame, nhập **nan** cho đại lượng vắng mặt. Gia tốc và tốc độ quay trong replay có thể được chuẩn bị trước bằng hệ số đã xác nhận của cảm biến, vì harness dùng gain đơn vị và bias zero. Chỉ điền **ref_tilt_deg** nếu có góc không gian tham chiếu độc lập cùng timestamp. Thống kê chỉ nhận frame đủ cửa sổ, để các nhánh được đối chiếu cùng hàng.

## Kiểm chứng còn lại trên thiết bị

| Hạng mục | Phép đo cần làm |
|---|---|
| Khởi động, AP, HTTP offline | Nạp firmware, giữ thiết bị đứng yên, mở dashboard từ máy tính và điện thoại rồi quan sát trạng thái và dữ liệu |
| Noise và góc nhỏ | Đặt gá cố định, xoay 0,10°, 0,20°, 0,30° theo từng trục có đối chuẩn. Dùng lệnh T và ghi số mẫu, SD, peak-to-peak, MAE/RMSE và độ không đảm bảo của chuẩn |
| Step và settling | Ghi cùng mốc giờ với dụng cụ tham chiếu khi đổi tư thế. Đo riêng DLPF bật/tắt với kích thích lặp lại |
| Drift và nhiệt | Chạy nhiều giờ ở tư thế cố định. Ghi nhiệt độ MPU6050, xu hướng, SD và biến thiên theo thời gian. Đánh giá hệ số nhiệt trên dữ liệu riêng |
| Scheduling và tải Wi-Fi | So sánh khi không có client và khi có 1–3 client, ghi min/mean/max, P95/P99, deadline miss, dropped, execution và latency. Đo thêm lúc NVS ghi dữ liệu |
| Lỗi I²C | Kiểm tra AD0 ở hai địa chỉ, tháo và gắn lại cảm biến, theo dõi invalid và phục hồi. Đo ở 400 và 100 kHz |
| Khởi động lại và baseline | Kiểm tra CRC và load hiệu chuẩn, hiệu chuẩn gyro mới và giữ góc tuyệt đối khi đặt baseline ở tư thế nghiêng. Thử dịch chuyển khác hướng nhưng cùng độ lớn Z |

Chưa xác nhận UART kết nối ESP32 trong phiên kiểm thử. Các cổng COM hiện diện được Windows nhận dạng là Bluetooth modem. Chưa có kết quả đo trên ESP32/MPU6050 cho các mục trong bảng.
