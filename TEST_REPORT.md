# Báo cáo kiểm thử MPU6050

## Đối chiếu bản thảo

Đã đọc **CTUJoISD-inclination monitoring system_Revised-04-11-26.docx**, các mục **2.3.2**, **2.3.3**, **2.3.4**, **3.2**, **3.4.2** và **3.5**. Công thức (4)–(17) được đối chiếu với cấu trúc toán học OMML trong tài liệu Word, gồm dấu ngoặc, căn bậc hai, phân số và trị tuyệt đối. Bài báo ghi 50 Hz, α = 0,98, Q = 0,001, R = 0,03, N = 10, ngưỡng ≥ 0,30° và hiệu chuẩn offset tĩnh 2.000 mẫu trên mặt phẳng chuẩn ở 25 °C.

Công thức (4) và (5) định nghĩa hai góc theo thành phần Ax và Ay của trọng lực. Quy ước mặc định của sketch dùng roll quanh X và pitch quanh Y như mã ban đầu của repo, với **atan2(Ay, Az)** và **atan2(−Ax, hypot(Ay, Az))**. Hai field X/Y của nhánh **Paper Small-angle** giữ đúng góc hướng trong bản thảo. Bản thảo ghép gyro cùng chỉ số trục trong (6) và (7) mà chưa mô tả một phép đổi trục tốc độ góc riêng.

Nhánh mặc định chuyển tốc độ quay đã trừ bias **p, q, r** sang **roll̇ = p + tan(pitch) × (sin(roll) × q + cos(roll) × r)** và **pitcḣ = cos(roll) × q − sin(roll) × r**. Complementary dùng hai tốc độ này ở tư thế trước đó. Giới hạn tư thế vẫn nằm ngoài điểm kỳ dị Euler ở pitch ±90°. Tham chiếu tương đối dùng góc giữa hai vector trọng lực bằng atan2 của tích có hướng và tích vô hướng. X/Y tuyệt đối đi trực tiếp từ từng trục lọc.

Công thức (8) ghi hai cách biểu diễn **ztc**. Biểu thức arccos dùng ba thành phần gia tốc đã hiệu chuẩn, còn biểu thức xấp xỉ dùng căn tổng bình phương của hai góc **sau complementary**. Văn bản xác định **ztc** là đầu vào Kalman nhưng chưa chỉ rõ nhánh đã dùng tại mỗi thí nghiệm. Firmware công bố cả các cách xử lý sau.

| Nhánh | Đầu vào Kalman 1D |
|---|---|
| Standalone | Góc từ vector gia tốc đã hiệu chuẩn, dùng atan2 tương đương biểu thức arccos của (8) |
| Paper Small-angle | Căn tổng bình phương của hai góc sau complementary theo (4)–(7), áp dụng Kalman và Moving Average riêng |
| Hybrid mặc định | Góc từ vector trọng lực dựng lại từ X/Y sau complementary, áp dụng Kalman và Moving Average |

Thử tổng hợp dưới đây cho thấy nhánh hình học và xấp xỉ gần bằng nhau quanh tư thế thẳng đứng. Với roll = pitch = 45°, mô hình hình học cho 60° và nhánh xấp xỉ của bài báo cho 54,08327°. Nhánh hình học được chọn mặc định để đọc góc đúng theo quy ước roll/pitch trên miền cho phép. Baseline đặt thủ công, điều kiện kiểm tra đứng yên, hiệu chuẩn gyro tại nhiệt độ bắt đầu phiên, DLPF, chính sách phục hồi và histogram jitter là lựa chọn triển khai. Median và bù nhiệt là thử nghiệm riêng. Các kết quả MAE/RMSE, thử ổn định 24 giờ và dữ liệu vận hành 66 giờ trong bản thảo thuộc phép đo của tác giả.

## Audit và hồi quy

| Hiện tượng | Nguyên nhân và phép tái hiện | Thay đổi và xác minh |
|---|---|---|
| Gyro Collecting kéo dài dù có frame hợp lệ | **SensorCalibration::update** xóa toàn bộ thống kê khi gặp một khung lỗi hoặc khoảng trống trên 30 ms. **MonitorRuntime::sample** cũng gọi reset khi bỏ slot. Chuỗi tổng hợp 2.100 khung với chín lần thiếu khung làm assertion hiệu chuẩn thất bại trên mã cũ. | Tiếp tục thu khi khoảng trống ngắn và tỷ lệ mất thấp, giữ giới hạn 2.000 mẫu và 120 giây. Phân biệt lỗi sensor, I²C, gap, motion, gravity, noise từng sensor và timeout. Kiểm thử bảo toàn mẫu tốt, từ chối chuyển động, mất mẫu kéo dài và hai loại nhiễu. |
| Raw và standalone có số, Hybrid trống | **InclinationPipeline::update** yêu cầu bias đã xác nhận cho mọi nhánh hợp nhất. Giá trị kalman từ gia tốc có thể tính sớm hơn. | API công bố trạng thái từng nhánh. Kiểm thử nhánh độc lập trước hiệu chuẩn và đủ 10 mẫu hợp lệ sau hiệu chuẩn. Gyro bão hòa vẫn cho phép đọc X/Y/Z từ gia tốc hợp lệ. |
| Median và temperature có nhiều ô trống, đổi Filter gây warm-up | **updateExperiments** chỉ chạy nhánh được chọn, rồi **update** reset bộ đệm khi stage đổi. Nhánh nhiệt chưa có mô hình trả về số trống. | Hai nhánh chạy song song khi đủ điều kiện. Kiểm thử chuyển stage liên tục, bù nhiệt trong miền hiệu chuẩn và hiển thị rõ khi thiếu mô hình. |
| Góc bị lệch khi quay kết hợp | Tốc độ quay quanh các trục thân khác đạo hàm Euler khi roll/pitch khác 0. Một tốc độ gyro Z trên tư thế nghiêng có thể làm thay đổi cả roll và pitch. | **tilt::eulerRates** chuyển tốc độ thân sang đạo hàm Euler cho các nhánh hình học. Kiểm thử p/q/r ở tư thế nghiêng và giữ nhánh bài báo theo đúng công thức in. |
| Dashboard báo Connected nhưng số trống, thời gian giống uptime, lệnh bị từ chối chung chung | **WebDashboard::snapshot** dùng một cờ valid chung. Giao diện đọc uptime và mất kết quả khi biên nhận lệnh kế tiếp ghi đè. Chín khung dropped trong ảnh có thể là quá trình khởi tạo sensor vì mã cũ đếm cả Starting. Ảnh chưa đủ để gán nguyên nhân trên thiết bị. | **/api/snapshot** gửi tuổi của frame hợp lệ, trạng thái và lý do từng stage. Chart ngắt tại gián đoạn và giữ lịch sử qua đổi bộ lọc. **/api/command** trả trạng thái thực theo ID và lý do. Kiểm thử JS với khung trùng, mất, phục hồi, số 0 hợp lệ và biên nhận thành công/thất bại. |
| MAE/RMSE chỉ có ở Serial | Thống kê cũ thu Z của nhiều nhánh nhưng ghép X/Y từ Moving Average cố định. Chưa có cấu hình thời lượng và kết quả qua API. | **ReferenceCapture** dùng ba kênh cùng stage và cùng frame đạt điều kiện. Kiểm thử số học MAE 1,5°/3°/1° và RMSE √2,5/√10/√1,25 với lỗi tổng hợp. Kiểm tra sai tham chiếu, settle, stop, reset và NaN khi thiếu mẫu. |

## Kết quả trên máy tính

- **arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all** hoàn tất với Arduino CLI 1.6.0 và ESP32 Arduino Core 3.3.11. Bản build kiểm tra dùng toàn bộ 36 tệp firmware giống cây nguồn chuẩn bị commit, loại cấu hình Wi-Fi cục bộ. Firmware dùng **1.031.176/1.310.720 byte flash (78%)** và **71.776/327.680 byte RAM tĩnh (21%)**.
- **python tests/run_tests.py** biên dịch với GCC C++17, **-Wall -Wextra -Wpedantic -Werror**. Chạy 8 nhóm DSP/accuracy và kiểm thử driver với Wire mô phỏng cho AD0, data-ready, bão hòa, ngắt kết nối, phục hồi và đổi cấu hình DLPF.
- Kiểm thử runtime dùng đồng hồ FreeRTOS mô phỏng, luân phiên 0–3 client đọc snapshot, gửi lệnh đổi chế độ và thử đổi DLPF giữa phiên đo. Xác nhận lịch giả lập 20 ms, biên nhận lệnh, hiệu chuẩn, ngắt kết nối và phục hồi. Mô phỏng này không đo chi phí Wi-Fi, jitter hoặc ưu tiên ngắt của ESP32.
- **node tests/test_dashboard.js** kiểm tra JavaScript nhúng với DOM, Canvas và HTTP mô phỏng, gồm lịch sử tối đa 960 khung và kết quả Accuracy Test.
- Chrome headless xác nhận dashboard không tràn ngang tại viewport 360, 430 và 1280 px. Hai viewport điện thoại dùng hai cột thẻ đo, còn desktop dùng năm cột.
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

Windows nhận diện USB-SERIAL CH340 ở COM6, nhưng cổng từ chối mở khi kiểm tra thụ động. Chưa xác nhận bo đích hoặc nạp firmware mới. Số liệu trên máy tính chưa xác lập độ chính xác vật lý, jitter, deadline hoặc ảnh hưởng khi có 0–3 client Wi-Fi. Mô phỏng HTTP/Canvas chỉ kiểm tra phép hiển thị và xử lý API ở phía trình duyệt.
