# Báo cáo kỹ thuật MPU6050

## Benchmark đối chứng TOPCON GM-55 tổng hợp

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA**

Chạy seed **302055**, ở cadence firmware **50 Hz**, với reference toán học độc lập. Mỗi lượt hiệu chuẩn bằng dữ liệu sáu mặt và dữ liệu gyro riêng. Baseline của từng nhánh thu 250 mẫu tĩnh ở tư thế **+0,40°/−0,25°**. Mỗi tư thế có 5 giây ổn định và cửa sổ đo 2 giây. Kịch bản lý tưởng và kịch bản tĩnh có nhiễu đều dùng 13 tư thế × 5 lần lặp. Ba tư thế bổ sung tạo 15 cặp riêng. [Giao thức và lệnh chạy](benchmarks/topcon/README.md)

Giá trị dưới đây là **MAE / RMSE / Max Error của Z**, tính bằng độ, trên **65 cặp tĩnh có nhiễu**. PASS yêu cầu đủ 65 cặp và đạt cả ba ngưỡng trên cả X, Y, Z. Bảng đầy đủ từng trục nằm trong `summary.md` và `metrics.json` do benchmark sinh ra.

| Nhánh | Z tuyệt đối | Z tương đối | Tuyệt đối | Tương đối |
|---|---:|---:|---|---|
| Raw accelerometer | 0,31074 / 0,35659 / 0,52199 | 0,00908 / 0,01167 / 0,03759 | FAIL | FAIL |
| Calibrated | 0,02720 / 0,03353 / 0,08085 | 0,00649 / 0,00757 / 0,01522 | FAIL | PASS |
| Complementary | 0,02807 / 0,03274 / 0,05439 | 0,01259 / 0,01499 / 0,03044 | FAIL | FAIL |
| Kalman Standalone | 0,02385 / 0,02792 / 0,04587 | 0,00474 / 0,00555 / 0,01349 | FAIL | PASS |
| Complementary + Kalman | 0,02802 / 0,03266 / 0,05389 | 0,01341 / 0,01585 / 0,03181 | FAIL | FAIL |
| Moving Average | 0,02394 / 0,02797 / 0,04596 | 0,00488 / 0,00569 / 0,01333 | FAIL | PASS |
| Hybrid Final | 0,02797 / 0,03260 / 0,05343 | 0,01420 / 0,01668 / 0,03402 | FAIL | FAIL |

- **Ca lý tưởng** đạt các ngưỡng cho cả bảy nhánh, ở cả hai hệ quy chiếu. Trong ca có nhiễu, Hybrid Final có SD Z tương đối gộp trong từng cửa sổ tĩnh **0,00420°**, so với **0,01635°** của Kalman Standalone. Khi có rung, RMSE Z tương đối theo mẫu lần lượt là **0,01338°** và **0,13194°**. Độ tản trong cửa sổ và sai số giữa các tư thế là hai đại lượng riêng.
- **Ca động 0,5°** với xung gia tốc tuyến tính cho t90 roll của Hybrid Final khoảng **1,021 s**, với overshoot **0,02461°**. Cửa sổ 5 s chưa xác lập ổn định trong dải ±2% suốt 0,5 s liên tục cho bất kỳ nhánh nào. Ramp nhiệt 120 s ghi xu hướng sai số Z tương đối của Hybrid Final khoảng **−0,805°/giờ** trên đoạn mô phỏng, dùng hệ số nhiệt minh họa.
- **Toàn dải** cho đủ 10/10 cặp pitch và Z ở mọi nhánh. Roll có 8/10 cặp vì hai tư thế cực pitch. CPU Windows GCC 16.2.0 đo khoảng **0,85 µs** trung bình cho một lượt cập nhật cả bảy nhánh. Các kích thước host lần lượt là **1.016 byte** cho pipeline, **212 byte** cho frame và **1.752 byte** cho hiệu chuẩn.
- **Kiểm chứng** chạy toàn bộ benchmark, sáu bài test benchmark riêng, 14 nhóm DSP/baseline/Accuracy cùng driver, runtime và dashboard. Benchmark nằm ngoài sketch và thư mục mã sản xuất. Độ chính xác của gá, cảm biến thật và bộ đo TOPCON cần đối chứng đồng bộ qua replay. [Đề xuất tích hợp Node](NODE_INTEGRATION.md)

## Đo toàn dải tư thế bằng hướng trọng lực

**Nguyên nhân.** Bản Euler `ba94035` chặn tiến trình lọc khi `|roll| ≥ 90°` hoặc `|pitch| ≥ 80°`. Giới hạn này cũng chặn baseline, góc tương đối, Accuracy và cảnh báo ở tư thế hợp lệ. Trên cùng lưới mô phỏng 72 tư thế, bản Euler chỉ hiển thị Hybrid Final và chụp đủ bảy baseline ở **9/72** tư thế. Ánh xạ trục đúng giải quyết trường hợp mặt phẳng công trình đang ngang nhưng MPU6050 được gắn đứng, nằm ngang bên hoặc lắp ngược. Một ánh xạ cố định vẫn cần cho phép công trình đo ở góc thật ngoài miền cũ.

**Thuật toán.** Sau khi hiệu chỉnh offset/scale/bias trong hệ cảm biến, áp dụng cùng một phép đổi trục tay phải cho gia tốc và gyro. Complementary quay vector trọng lực đơn vị theo nghịch đảo quaternion gia số của gyro rồi hiệu chỉnh về gia tốc. Standalone và Hybrid dùng hai ước lượng Kalman độc lập với giả định hiệp phương sai tiếp tuyến đẳng hướng. Khi góc nhỏ, độ dài tiếp tuyến xấp xỉ góc radian, nên Q/R khởi đầu là **3,046 × 10⁻⁷** mỗi 20 ms và **9,139 × 10⁻⁶**. Q được nhân theo Δt thực. Moving Average và Hybrid Final trung bình trượt ba thành phần vector, chuẩn hóa kết quả và loại cửa sổ gần triệt tiêu. Các tham số còn lại là **50 Hz**, **α 0,98**, **N 10** và **DLPF CFG 4**.

**Miền và điểm kỳ dị.** Roll tuyệt đối nằm trong ±180°, pitch trong ±90°, Z tuyệt đối và tương đối trong 0–180°. Khi độ dài hình chiếu YZ của hướng đơn vị ≤ 0,0001, roll được đánh dấu không xác định. Pitch và Z vẫn hợp lệ. Δroll dùng cung ngắn nhất khi hai roll xác định, Δpitch dùng hiệu có dấu, còn ΔZ dùng `atan2(|g₀ × g|, g₀ · g)`. MPU6050 quan sát hướng trọng lực. Yaw tuyệt đối cần nguồn tham chiếu độc lập.

**Baseline và Accuracy.** Mỗi nhánh cộng vector đơn vị trong 250 khung tĩnh chung, chuẩn hóa trung bình rồi mới tính góc baseline. Giới hạn chụp là 15 giây và bản ghi hợp lệ trước đó được giữ nếu chụp lại thất bại. Accuracy chờ 5 giây, đo 30/60 giây, cố định chế độ và baseline lúc bắt đầu. Số khung chung lấy theo Z. Roll chỉ tính trên các mẫu xác định, với sai số cung ngắn nhất ở biên ±180°. JSON giữ số mẫu từng trục và MAE, RMSE, sai số cực đại, bias, SD, peak-to-peak.

**Tệp và kiểm thử.** Các thay đổi DSP nằm trong `src/TiltCalculator`, `src/ComplementaryFilter`, `src/KalmanFilter`, `src/InclinationPipeline` và `src/Config.h`. `src/MonitorRuntime` và `src/WebDashboard` cập nhật điều kiện hợp lệ và miền tham chiếu, với bố cục và CSS hiện có. **14 nhóm** DSP/baseline/Accuracy cùng các bài tích hợp driver, runtime và dashboard đã qua. Bao phủ 24 ánh xạ tay phải, lưới 72 tư thế, chuyển động qua roll ±180° và pitch ±90°, baseline ở cực và tư thế lắp ngược, bộ đếm Accuracy ở cực, mất mẫu và phục hồi I²C.

### So sánh tái lập với bản Euler

Giữ cấu hình Euler tại [commit ba94035](https://github.com/Tower-Monitoring-System/read-value-mpu6050-sensor/tree/ba940356cecce60183314bb9525633ede1890caa). Xuất mã bằng `git archive ba94035 src` và truyền thư mục `src` đó vào `python tests/run_tests.py --benchmark <SOURCE>`. Chạy lệnh với `--benchmark` để dùng phiên bản hiện tại. Hai phép thử dùng cùng chuỗi 50 Hz, 2.500 mẫu sau warm-up và Z chuẩn tổng hợp 0,67082°. Mỗi ô dưới đây ghi **Euler → vector**, số liệu góc tính bằng độ.

| Nhánh | MAE | RMSE | Sai số cực đại | SD | Peak-to-peak | Bias |
|---|---:|---:|---:|---:|---:|---:|
| Kalman Standalone | 0,02735 → 0,02735 | 0,04170 → 0,04170 | 0,26994 → 0,26993 | 0,04089 → 0,04089 | 0,35857 → 0,35856 | +0,00820 → +0,00820 |
| Complementary + Kalman | 0,01092 → 0,01092 | 0,01444 → 0,01444 | 0,04660 → 0,04660 | 0,01203 → 0,01203 | 0,06327 → 0,06327 | +0,00799 → +0,00798 |
| Moving Average | 0,02938 → 0,02894 | 0,04490 → 0,04351 | 0,21475 → 0,20781 | 0,04405 → 0,04273 | 0,31990 → 0,31297 | +0,00870 → +0,00823 |
| Hybrid Final | 0,01081 → 0,01081 | 0,01430 → 0,01430 | 0,04633 → 0,04633 | 0,01187 → 0,01187 | 0,06189 → 0,06189 | +0,00798 → +0,00798 |

- **Tư thế.** Hybrid Final sẵn sàng và chụp đủ bảy baseline ở **72/72** ca, so với **9/72** của bản Euler. Tại pitch ±90°, cả hai kênh Z vẫn có số đo và kênh roll không có mẫu.
- **Bước 0,50°.** Cả Z tuyệt đối và tương đối của Hybrid Final đạt 90% sau **0,34 s**, ổn định trong ±2% sau **0,52 s**, giống bản Euler. Kalman Standalone và Complementary + Kalman ổn định sau **0,42 s**. Hai bản ghi overshoot 0,00000° trong ca lý tưởng này.
- **Thời gian xử lý.** GCC 16.2.0 `-O2` trên Windows, 5 lượt × 300.000 khung, với baseline đã chụp. Trung vị mỗi khung là **1,169 µs** cho Euler (1,135–1,201) và **1,163 µs** cho vector (0,696–1,287). Các khoảng chồng lấp. Timing này đo pipeline máy tính và chưa đo I²C, Wi-Fi hay lịch ESP32.
- **Build.** Arduino ESP32 Core 3.3.11, board ESP32 Dev Module với `--warnings all`, xác minh SHA-256 của 32 tệp firmware. **1.042.596 byte flash (79%)**, **82.152 byte RAM tĩnh (25%)**. Các cấu trúc DSP, cửa sổ và tổng vector dùng bộ nhớ cố định.

### Đối chứng phần cứng còn lại

Thử lại sau khi nạp lên ESP32 với **SDA GPIO18, SCL GPIO19** và ánh xạ trục theo cách lắp thực. Đồng bộ MPU6050 với **TOPCON GM-55** theo giao thức **13 tư thế × 5 lần lặp độc lập**. Ghi timestamp, cấu hình, số mẫu hợp lệ, thời gian xử lý và jitter 50 Hz. Các mục tiêu MAE < 0,010°, RMSE < 0,015° và sai số tuyệt đối cực đại < 0,030° chờ đối chứng bằng bộ đo này.

## Kết quả Kalman roll/pitch ở phiên `5871484`

So với bản `8194a7f`, Kalman Standalone lọc roll/pitch từ gia tốc đã hiệu chỉnh và vẫn chạy khi gyro chưa xác nhận. Complementary + Kalman lọc roll/pitch của Complementary bằng một cặp Kalman độc lập khác. Hybrid Final lấy trung bình trượt trên hai đầu ra đó rồi dựng Z từ cặp góc cuối cùng. Bản trước lọc Kalman trên Z tuyệt đối, nên X/Y và Z tương đối bỏ qua tầng Kalman.

- **InclinationPipeline** quản lý bốn Kalman vô hướng và hai cửa sổ của Hybrid Final. **KalmanFilter** kiểm tra tham số, khởi tạo bằng mẫu hợp lệ đầu tiên, tăng hiệp phương sai theo Δt thực và giữ phép cập nhật vô hướng. **TiltCalculator** dựng trọng lực từ roll/pitch và dùng `atan2(hypot(gx, gy), gz)` để tính Z tuyệt đối.
- Baseline vẫn dùng 250 khung tĩnh chung và vector riêng theo nhánh. Hiển thị, Accuracy tương đối và cảnh báo Hybrid Final dùng `wrap180(roll − roll₀)`, `pitch − pitch₀` và `atan2(|g₀ × g|, g₀ · g)`. Dữ liệu Z được tính từ cùng tư thế X/Y. Cấu hình mới chỉ vô hiệu hóa baseline phụ thuộc tham số đã đổi. DLPF và hiệu chuẩn tiếp tục qua đường điều khiển và reset hiện có.
- **Config.h** giữ **50 Hz**, **20 ms**, **α = 0,98**, **Q = 0,001 °² mỗi 20 ms** và **R = 0,03 °²** cho từng Kalman, **N = 10**, **DLPF CFG 4**. Bốn cặp Q/R đặt riêng được. Lệnh Serial `F` vẫn đặt Q/R chung. Complementary là tầng tích phân gyro. Kalman chỉ dự đoán hiệp phương sai và cập nhật theo góc đo. Việc ghép hai tầng tạo tương quan theo thời gian, nên kết quả dưới đây chỉ đánh giá trên các tín hiệu đã thử.
- **tests/test_dsp.cpp** kiểm tra trạng thái từng trục, độc lập giữa hai nhánh, thời gian 24 ms từ timestamp 0, hướng trọng lực, thay đổi có dấu ở hai trục, Accuracy với baseline khác 0°, mất mẫu, đổi cấu hình và hồi phục. Hồi quy tổng cộng **12 nhóm DSP/baseline/accuracy**, driver, runtime và dashboard đều qua. Ca tĩnh tổng hợp 180.000 khung kiểm tra hành vi dài hạn khi bias đã hiệu chỉnh.
- Build firmware công khai bằng Arduino CLI cho **ESP32 Dev Module**, ESP32 Arduino Core **3.3.11**, `--warnings all`. SHA-256 của **32 tệp firmware** khớp workspace. Flash dùng **1.042.256 byte (79%)**, tăng **836 byte**. RAM tĩnh dùng **82.152 byte (25%)**, tăng **200 byte**. DSP dùng đối tượng và bộ đệm vòng kích thước cố định.

### So sánh cùng luồng mẫu tổng hợp

Chạy `python tests/run_tests.py --benchmark` hoặc truyền đường dẫn thư mục `src` của `8194a7f` sau `--benchmark`. Hai bản nhận cùng đầu vào. Thử tĩnh tại roll/pitch 0,60°/−0,30°, bias gyro 12/−17/6 °/s được trừ, nhiễu gia tốc tương quan giữa hai trục và xung 1,4° mỗi 173 mẫu. Bỏ 500 mẫu đầu, thống kê Z tuyệt đối trên 2.500 mẫu so với Z lý tưởng 0,67082°. Số liệu góc tính bằng độ.

| Nhánh và phiên bản | MAE | RMSE | Sai số cực đại | SD | Peak-to-peak | Bias |
|---|---:|---:|---:|---:|---:|---:|
| Raw / Calibrated, cả hai bản | 0,08243 | 0,13818 | 1,49381 | 0,13794 | 1,64359 | +0,00868 |
| Complementary, cả hai bản | 0,01135 | 0,01507 | 0,05069 | 0,01278 | 0,07031 | +0,00800 |
| Kalman Standalone, `8194a7f` | 0,02777 | 0,04297 | 0,27968 | 0,04209 | 0,36828 | +0,00870 |
| Kalman Standalone, bản mới | 0,02735 | 0,04170 | 0,26994 | 0,04089 | 0,35857 | +0,00820 |
| Complementary + Kalman, cả hai bản | 0,01092 | 0,01444 | 0,04660 | 0,01203 | 0,06327 | +0,00799 |
| Moving Average, cả hai bản | 0,02938 | 0,04490 | 0,21475 | 0,04405 | 0,31990 | +0,00870 |
| Hybrid Final, cả hai bản | 0,01081 | 0,01430 | 0,04633 | 0,01187 | 0,06189 | +0,00798 |

Bước roll 0,50° từ baseline ngang dùng xung gyro lý tưởng trong một chu kỳ. Mốc 0 s là mẫu đầu tiên sau bước. Mỗi ô ghi **Z tuyệt đối / Z tương đối**. Thời gian ổn định là lúc vào và giữ trong dải ±2% đến hết cửa sổ 10 s. Cả hai bản ghi overshoot 0,00000° trong ca này.

| Nhánh | t90 trước (s) | t90 mới (s) | Ổn định trước (s) | Ổn định mới (s) |
|---|---:|---:|---:|---:|
| Kalman Standalone | 0,24 / 0,00 | 0,24 / 0,24 | 0,42 / 0,00 | 0,42 / 0,42 |
| Complementary + Kalman | 0,24 / 0,00 | 0,24 / 0,24 | 0,42 / 0,00 | 0,42 / 0,42 |
| Hybrid Final | 0,34 / 0,18 | 0,34 / 0,34 | 0,52 / 0,18 | 0,52 / 0,52 |

Trong ca tĩnh này, Kalman Standalone giảm SD và sai số cực đại. Hai nhánh có Complementary cho thống kê Z tuyệt đối tương đương ở độ phân giải báo cáo. Chi phí của việc lọc nhất quán trên X/Y là đáp ứng Z tương đối chậm hơn. Với Hybrid Final, cửa sổ 10 mẫu bổ sung khoảng 0,10 s vào thời gian ổn định của bước thử so với Complementary + Kalman.

Trên máy tính Windows với GCC 16.2.0 `-O2`, thời gian trung vị của `InclinationPipeline::update()` khi đã có baseline tăng từ **0,253 µs/khung** (0,249–0,276) lên **0,333 µs/khung** (0,329–0,341), qua 5 lượt × 300.000 khung mỗi bản. Phép đo bao gồm cập nhật bảy nhánh và Z tương đối của Hybrid Final. I²C, Wi-Fi và lịch FreeRTOS thuộc phép đo riêng trên bo.

### Đối chứng còn lại

Các CSV MATLAB trong thư mục dự án lân cận được sinh từ mô hình. Bảng tính telemetry có góc đầu ra X/Y/Z và mức pin. Đối chứng firmware cần chuỗi MPU6050 thô có timestamp và góc tham chiếu độc lập đồng bộ, để cả hai bản có thể xử lý cùng đầu vào.

Khi có bộ đo **TOPCON GM-55**, thu **13 tư thế không gian × 5 lần lặp độc lập = 65 cặp đo** theo giao thức nghiên cứu. Lưu cấu hình lọc, nhiệt độ, trạng thái baseline, các timestamp hợp lệ chung và số đo tham chiếu. Đo thời gian xử lý và jitter trên ESP32 khi lấy mẫu 50 Hz. Các ngưỡng **MAE < 0,010°**, **RMSE < 0,015°** và **sai số tuyệt đối cực đại < 0,030°** chờ kiểm chứng bằng dữ liệu độc lập này.

## Kết quả baseline nhiều mẫu và Accuracy tương đối ở `8194a7f`

- Kiểm thử hồi quy tái hiện lỗi ghi baseline ngay từ một khung. **ReferenceCapture** trước đây đọc trực tiếp góc tuyệt đối của từng nhánh. Bản sửa chỉ lưu baseline sau 250 timestamp tĩnh chung trong tối đa 15 giây. Mỗi nhánh có trung bình roll đã unwrap, pitch và góc Z tuyệt đối, cùng vector trọng lực trung bình đã chuẩn hóa. Mẫu lỗi ngắn bị bỏ qua. Chuyển động làm bỏ phần đang tích lũy. Hủy hoặc hết hạn giữ baseline đã ghi.
- Accuracy cố định chế độ đo và bản chụp baseline khi bắt đầu. Test với baseline roll **−1,500°**, góc đo tuyệt đối **−0,990°** và tham chiếu tương đối **+0,500°** cho góc đo tương đối **+0,510°** và MAE, RMSE, sai số cực đại và bias đều **0,010°** trên một mẫu. Cùng dữ liệu trong Absolute với giá trị nhập **+0,500°** cho MAE **1,490°**. Z Relative hiện **N/A** nếu thiếu cả tổng nghiêng chuẩn trực tiếp lẫn hình học độc lập để suy ra.
- Mười nhóm DSP/baseline/accuracy, kiểm thử driver/runtime mô phỏng và dashboard đều qua. Bao phủ đủ 250 mẫu, tư thế nghiêng, mất một khung, chuyển động, timeout, hủy, retry, hiệu lực từng nhánh sau hiệu chuẩn, khóa baseline khi đo, hình học Z và xuất JSON. Markup và CSS dashboard trùng với phiên bản trước.
- Build **ESP32 Dev Module** với **--warnings all** thành công. Bản build khớp với 32 tệp firmware và bỏ cấu hình Wi-Fi cục bộ. Firmware dùng **1.041.420 byte flash (79%)** và **81.952 byte RAM tĩnh (25%)**, tăng **6.096 byte flash** và **3.176 byte RAM tĩnh** so với bản build 227d72d. Các tổng cố định, baseline riêng mỗi nhánh, snapshot Accuracy và bộ đệm JSON chiếm phần RAM bổ sung. Thời gian thực thi trên bo của bản mới chưa được đo.
- Mục tiêu thực nghiệm **MAE < 0,010°**, **RMSE < 0,015°** và **sai số tuyệt đối cực đại < 0,030°** cần xác nhận bằng phép đo cùng TOPCON GM-55. Kiểm thử tổng hợp chỉ xác nhận hệ quy chiếu và phép tính.

## Kết quả của phiên 227d72d và các đối chứng trước đó

### Nguyên nhân và hồi quy

| Triệu chứng | Nguyên nhân tìm thấy trong mã | Thay đổi và kiểm thử |
|---|---|---|
| Waiting for gyro calibration, sau đó Timeout | Phiên cũ bắt đầu 120 giây ngay khi task khởi động. IMU chưa online vẫn tiêu thời gian. Giá trị gyro tức thời vượt 5 °/s bị coi là chuyển động, kể cả offset tĩnh. | Test trên mã cũ thất bại khi giữ offline quá 120 giây. Bản sửa bắt đầu tính khi có khung hợp lệ, hoàn tất ở tư thế 35°/−20° với bias tổng hợp 12/−17/6 °/s. Dữ liệu mất khung, nhiễu riêng từng sensor, chuyển động, timeout và retry được thử riêng. |
| Bộ lọc trống sau timeout | Các nhánh fusion cần bias hợp lệ; Moving Average cũ là cuối chuỗi fusion. | Bốn nhánh gia tốc chạy độc lập. Ba nhánh fusion chờ bias xác nhận. Bản ghi NVS được kiểm tra version/CRC và giới hạn hệ số. Gia tốc đã xác nhận được phục hồi ngay; bias gyro cũ được lưu dưới trạng thái chưa xác nhận cho tới khi đo lại. |
| Set Baseline không thực hiện | Mã cũ chỉ kiểm tra nhánh cuối, bỏ qua nhánh tham chiếu đang xem. | Lưu góc và vector từ nhánh được chọn sau kiểm tra 15 mẫu ổn định. Có đường xác nhận riêng cho baseline chỉ gia tốc. Kiểm thử tại tư thế khác 0°, qua đổi nhánh và qua mất hoặc nhận lại dữ liệu. |
| Accuracy không đối chứng đủ nhánh | Phiên cũ chỉ tích lũy một nhánh. | Dùng giao của các timestamp sẵn sàng cho bảy nhánh, hoặc bốn nhánh gia tốc khi phiên bắt đầu với gyro chưa xác nhận. Kiểm thử giá trị MAE/RMSE/max/bias, tham chiếu thiếu từng kênh, mẫu lỗi, thời gian ổn định và bản JSON tải xuống. |

Hãng công bố độ lệch zero-rate ban đầu ±20 °/s ở 25 °C. Firmware dùng giới hạn kiểm tra bias ±25 °/s mỗi trục để loại giá trị bất hợp lý. Ba điều kiện tĩnh là chuẩn trọng lực, thay đổi gyro/hướng trọng lực so với đầu đoạn và SD trong cửa sổ 50 mẫu lẫn toàn phiên. Giữ IMU cố định là điều kiện vật lý cần thiết, vì yaw quay đều có thể không phân biệt được với bias tĩnh bằng IMU 6 trục. Nhiệt độ lúc ước lượng bias là nhiệt độ die đo được. [Đặc tính MPU-6000/MPU-6050, mục 6.1](https://www.ic-components.se/files/bb/MPU-6050.pdf#page=12)

### Phương pháp và tham số của phiên 227d72d

Đối chiếu trực tiếp công thức (4)–(17) và phần kiểm chứng thực nghiệm trong **CTUJoISD-inclination monitoring system_Revised-04-11-26.docx**. Bài báo lấy 2.000 mẫu hiệu chuẩn offset trên mặt phẳng chuẩn ở 25 °C. Firmware chỉ cho lấy offset mức ngang qua **ACC LEVEL** khi người dùng có gá ngang độc lập. Hệ số scale dùng kết quả hiệu chuẩn sáu mặt nhập qua **ACC**. Baseline lưu tư thế đo riêng.

- Roll = atan2(Ay, Az), pitch = atan2(−Ax, hypot(Ay, Az)), Z gia tốc = atan2(hypot(Ax, Ay), Az). Relative Z dùng atan2 của độ lớn tích có hướng và tích vô hướng giữa hai vector.
- Nhánh chuẩn dùng đạo hàm Euler roll/pitch từ tốc độ quay thân p/q/r với thời gian thực. Kalman random walk chỉ lọc Z hình học. Complementary dùng α = 0,98, Kalman dùng Q = 0,001 °² trên một chu kỳ 20 ms và R = 0,03 °², hai cửa sổ Moving Average độc lập dùng N = 10.
- Xác minh FS_SEL = 0 và AFS_SEL = 0, tương ứng 131 LSB/(°/s) và 16.384 LSB/g. **DLPF_CFG = 4** có băng thông danh định 20 Hz cho gyro và 21 Hz cho accelerometer. **SMPLRT_DIV = 9** khi DLPF bật và **79** khi tắt, cho ODR gyro 100 Hz. ESP32 đọc khung mới theo tín hiệu data-ready ở 50 Hz. [Bản đồ thanh ghi MPU-6000/MPU-6050](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)
- Median và bù nhiệt thực nghiệm được gỡ khỏi build ESP32. Công thức xấp xỉ góc nhỏ và kết quả đối chứng trước đây ở [báo cáo phiên d58b6c4](https://github.com/Tower-Monitoring-System/read-value-mpu6050-sensor/blob/d58b6c47147597d508089eaf3fb8cee4858f26ae/TEST_REPORT.md). Ở roll/pitch 45°/45°, hình học cho 60°, ví dụ xấp xỉ từ hai góc hướng theo bài báo cho khoảng 54,08°.

### Kiểm thử trên máy tính của phiên 227d72d

- **Arduino CLI**, board **ESP32 Dev Module** trên ESP32 Arduino Core 3.3.11, build với **--warnings all** thành công. SHA-256 của 32 tệp firmware khớp với workspace. Bản build bỏ cấu hình Wi-Fi cục bộ. Firmware dùng **1.035.324 byte flash (78%)** và **78.776 byte RAM tĩnh (24%)**. Thống kê theo từng nhánh cần thêm RAM tĩnh. Việc gỡ các nhánh thử nghiệm giảm số phép tính mỗi mẫu. Chưa đo thời gian thực thi bản này trên bo.
- **python tests/run_tests.py** với GCC C++17 và kiểm tra cảnh báo nghiêm ngặt. Tám nhóm DSP/accuracy và hai bài kiểm thử tích hợp driver/runtime. Kiểm thử dữ liệu hợp lệ, No Ready, AD0, bão hòa gyro, tắt/mở DLPF, mất kết nối và phục hồi. Runtime mô phỏng 0–3 client đọc, lệnh đổi bộ lọc, hiệu chuẩn, baseline có xác nhận và hai slot bị bỏ qua. Jitter vật lý và chi phí Wi-Fi nằm ngoài đồng hồ mô phỏng.
- Quét chín tư thế −1° đến +1° với bước 0,25° có cả roll và pitch. Kiểm thử phép đổi trục và một giờ lấy mẫu tổng hợp tĩnh (180.000 khung), kiểm tra không có drift do tích phân khi bias đã trừ chính xác và dữ liệu lý tưởng.
- **node tests/test_dashboard.js** kiểm tra bảy lựa chọn, mặc định Hybrid Final, lịch sử qua đổi nhánh, mất kết nối, số 0, giá trị trống, xác nhận baseline, biên nhận lệnh và tải JSON. Bố cục và CSS của Dashboard được giữ.
- Chrome headless xác nhận CSS trùng phiên trước, đủ bảy chế độ và không tràn ngang tại viewport 360, 430 và 1280 px. Replay CSV tổng hợp 150 khung với một khung lỗi cho cả bảy nhánh cùng 131 khung đủ điều kiện khi đối chứng.
- Cùng 2.500 khung tổng hợp có nhiễu và spike sau warm-up, Hybrid Final giảm SD Z từ 0,13794° của Raw xuống 0,01187° trong khi Moving Average độc lập đạt 0,04405°. Bước lý tưởng 0,10°, 0,20°, 0,30° và 5,00° đạt tiêu chí ±2% sau 0,52 s ở Hybrid Final với gyro lý tưởng.

| Nhánh | SD Z (°) | Peak-to-peak Z (°) |
|---|---:|---:|
| Raw / Calibrated với hệ số đơn vị | 0,13794 | 1,64359 |
| Complementary | 0,01278 | 0,07031 |
| Kalman Standalone | 0,04209 | 0,36828 |
| Complementary + Kalman | 0,01203 | 0,06327 |
| Moving Average | 0,04405 | 0,31990 |
| Hybrid Final | 0,01187 | 0,06189 |

### Đối chứng trên bo thật của phiên 227d72d

COM6 trả log của firmware đã cài. Theo yêu cầu, phiên này chỉ build và chạy kiểm thử trên máy tính. Độ chính xác MAE khoảng 0,010°, RMSE khoảng 0,015° và sai số cực đại khoảng 0,030° vẫn là mục tiêu đối chứng. Để so sánh cần thu 50 Hz ở chín mức ±1° với chuẩn độc lập, tại các mức nhiệt đã biết, sau thời gian ổn định và dưới 0–3 client Wi-Fi. Ghi số mẫu chung, MAE/RMSE, bias, SD, cực đại, drift, thời gian đáp ứng, jitter, deadline, heap và stack. Chỉ tinh chỉnh DLPF, α, Q/R và N trên tập huấn luyện riêng rồi đánh giá lại trên dữ liệu giữ lại.

Có thể dùng replay **python tests/run_tests.py --replay capture.csv** với cột **time_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c,status,ref_tilt_deg**. Status 1 là khung hợp lệ, 0 là khung lỗi. Chỉ nhập góc tham chiếu độc lập vào ref_tilt_deg; trường không có chuẩn dùng nan.
