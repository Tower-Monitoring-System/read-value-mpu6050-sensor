# MPU6050 Inclination Monitor

Firmware kiểm thử góc nghiêng cho ESP32-WROOM và MPU6050. Các nhánh DSP dùng cùng khung lấy mẫu 50 Hz. Dashboard chạy offline qua Wi-Fi AP.

## Build và kết nối

Dùng Arduino ESP32 Core **3.3.11**, board **ESP32 Dev Module**. Nối SDA **GPIO18**, SCL **GPIO19**, nguồn và I²C pull-up 3,3 V. Driver dò 0x68 và 0x69, dùng ±2 g và ±250 °/s. Chỉnh địa chỉ, chân bus và clock trong [Config.h](src/Config.h). Mặc định I²C 400 kHz. Khi kiểm tra đường bus dài hoặc không ổn định, có thể thử 100 kHz và ghi lại cấu hình.

~~~sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all .
~~~

Mở Serial Monitor ở **115200 baud**, chọn **Newline**, gửi **WIFI**, nhập tên mạng và mật khẩu theo từng dòng rồi nhấn **EN/RESET**. Nếu chưa lưu cấu hình, firmware dùng mạng **MPU6050-Monitor** và in mật khẩu ngẫu nhiên lúc boot. Kết nối AP rồi mở [dashboard](http://192.168.4.1/). File tùy chọn **src/WifiLocal.h** được Git bỏ qua.

## Hiệu chuẩn và baseline

- Giữ IMU đứng yên khi boot hoặc khi nhấn **Calibrate**. Đồng hồ 120 giây bắt đầu ở khung hợp lệ đầu tiên. 2.000 mẫu tĩnh cần khoảng 40 giây ở 50 Hz. Các khoảng gián đoạn tối đa 80 ms và tối đa 5 khung mất mỗi cửa sổ 50 mẫu được bỏ qua. Chuyển động thật hoặc độ nhiễu vượt ngưỡng làm kiểm tra tĩnh bắt đầu lại. Dashboard và API phân biệt lỗi bus, khung mất, norm trọng lực, nhiễu và bias ngoài miền. Có thể nhấn **Calibrate** lại sau timeout.
- Calibrate gyro ở bất kỳ tư thế tĩnh được hỗ trợ. Bias của phiên trước trong NVS được đánh dấu chưa xác nhận cho tới khi thu lại dữ liệu tĩnh của phiên mới. Hệ số gia tốc đã xác nhận được nạp ngay. Nhiệt độ die thực tế được ghi cùng với bias. Nhiệt độ tham chiếu theo bài báo là 25 °C.
- Nhập **ACC bx by bz sx sy sz** để lưu hệ số gia tốc đã kiểm chứng. Với gá chuẩn sáu mặt, cho mỗi trục tính **offset = (plus + minus)/2** và **scale = 2/(plus − minus)** từ trung bình ±1 g trong hệ trục cảm biến. **ACC LEVEL** chỉ dùng khi dụng cụ độc lập xác nhận mặt phẳng ngang và +Z của hệ công trình hướng lên. Lệnh này lấy offset theo vector chuẩn, giữ scale và xóa baseline cũ khi hoàn tất. Cấu hình **kMountingX/Y/Z** dùng các chỉ số trục ký dấu của cảm biến, ví dụ **2, −1, 3** cho phép quay đúng hệ tay phải.
- **Set baseline** khởi động thu **250 khung tĩnh chung** cho các nhánh có hướng trọng lực hợp lệ, gồm cả tư thế đứng, nghiêng hoặc lắp ngược. Nếu dữ liệu liên tục, việc thu mẫu mất khoảng 5 giây. Dashboard báo tiến độ trong tối đa 15 giây. Mẫu lỗi ngắn được bỏ qua. Chuyển động làm hủy phần tích lũy và thiết bị chờ trở lại tư thế ban đầu. Mỗi nhánh lưu hướng trung bình đã chuẩn hóa khi đủ khung. **Cancel baseline** hoặc hết hạn giữ lại baseline cũ.
- Nếu gyro chưa xác nhận, cần kết thúc hoặc hủy phiên hiệu chuẩn đang chạy rồi xác nhận baseline **accelerometer only**. Khi đang xem nhánh fusion, phương án này lấy Calibrated làm nguồn và chỉ lưu các nhánh gia tốc đã sẵn sàng. Mỗi nhánh có góc và vector trọng lực tham chiếu riêng. Đổi nhánh sử dụng baseline của nhánh đó. Góc tương đối Z là góc giữa hai vector trọng lực, còn góc tuyệt đối giữ nguyên.
- Accuracy Test khóa các lệnh đặt/xóa baseline. Đổi DLPF xóa tất cả baseline. Đổi tham số lọc làm mất hiệu lực baseline của các nhánh chịu ảnh hưởng. Hiệu chuẩn gyro mới làm mất hiệu lực các baseline fusion, còn đổi hệ số gia tốc làm mất hiệu lực các nhánh đã dùng hệ số cũ.

## Bảy chế độ đo

| ID | Nhánh | Xử lý |
|---:|---|---|
| 0 | Raw Accelerometer | Góc từ gia tốc gốc đã đổi sang hệ công trình |
| 1 | Calibrated | Góc từ gia tốc đã hiệu chỉnh offset/scale |
| 2 | Complementary | Quay hướng trọng lực theo gyro đã trừ bias, sau đó hiệu chỉnh bằng gia tốc |
| 3 | Kalman Standalone | Kalman trên hướng trọng lực từ gia tốc đã hiệu chỉnh |
| 4 | Complementary + Kalman | Kalman trên hướng trọng lực của Complementary |
| 5 | Moving Average | Trung bình trượt các thành phần vector trọng lực của Calibrated |
| 6 | Hybrid Final | Trung bình trượt các thành phần vector trọng lực của Complementary + Kalman |

Hybrid Final được chọn mặc định. Bộ lọc dùng **50 Hz**, **α = 0,98**, **N = 10** và **DLPF CFG 4**. Driver giữ ODR 100 Hz và đọc khung mới nhất theo lịch 50 Hz. Kalman Standalone và Complementary + Kalman có Q/R và trạng thái riêng. Theo xấp xỉ góc nhỏ, Q/R khởi đầu **0,001 °² mỗi 20 ms** và **0,03 °²** tương đương khoảng **3,046 × 10⁻⁷** và **9,139 × 10⁻⁶** trong mặt phẳng tiếp tuyến của vector đơn vị. Q được nhân theo khoảng thời gian thực. Đổi nhánh hiển thị dùng trạng thái đang chạy của nhánh đó. Đổi DLPF tạo lượt đo phần cứng mới.

Mỗi nhánh dùng một hướng trọng lực cho các góc tuyệt đối, tương đối và Accuracy Test. Miền tuyệt đối là **roll ±180°**, **pitch ±90°**, **Z 0–180°**. Z tuyệt đối là góc với phương +Z của công trình. Z tương đối là góc giữa vector hiện tại và vector baseline của cùng nhánh. Δroll dùng sai khác ngắn nhất qua biên ±180°, còn Δpitch là hiệu pitch có dấu. Gần pitch ±90°, roll và Δroll hiện dấu gạch ngang khi hình chiếu xuống mặt phẳng YZ không đủ xác định. Pitch, Z và cảnh báo Z tiếp tục hoạt động. MPU6050 6 trục chỉ quan sát hướng trọng lực, còn yaw tuyệt đối cần tham chiếu hướng độc lập.

Ba giá trị **kMountingX/Y/Z** trong [Config.h](src/Config.h) mô tả trục cảm biến nào tương ứng với từng trục công trình. Chọn ánh xạ theo cách lắp thực tế rồi build lại firmware. Ví dụ `{-3, 2, 1}` dùng −Z cảm biến làm X công trình và +X cảm biến làm Z công trình. Cùng ánh xạ được áp dụng sau hiệu chỉnh gia tốc và trừ bias gyro trong hệ cảm biến. Baseline ghi tư thế ban đầu trong hệ công trình, còn ánh xạ trục cố định suốt phiên đo.

Các nhánh Paper Small-angle, Median Hybrid và Temperature Hybrid được gỡ khỏi bản chạy. Báo cáo đối chứng trước đây vẫn có trong lịch sử. [Báo cáo kiểm thử](TEST_REPORT.md)

## Accuracy Test

Nhập góc chuẩn độc lập từ **TOPCON GM-55** theo cùng hệ trục công trình. Accuracy Test mặc định dùng **Relative** khi đã có baseline và **Absolute** khi chưa có. Chế độ và bản chụp baseline được cố định khi phiên bắt đầu. Trong Relative, nhập Δroll/Δpitch có dấu và Z là góc giữa hai hướng trọng lực chuẩn. Khi để trống Z, sai số Z hiện **N/A**, trừ khi API nhận đủ hình học TOPCON của hai tư thế với roll xác định để suy ra Z. Trong Absolute, có thể suy ra Z từ roll/pitch chuẩn, hoặc từ pitch ±90° tại cực. Nếu có đủ hình học độc lập, Z nhập trực tiếp phải phù hợp trong 0,10°. Bỏ trống cả ba để đo độ ổn định.

Phiên đo chờ 5 giây rồi thu 30 hoặc 60 giây từ luồng 50 Hz trên các timestamp có hướng hợp lệ chung. Roll chỉ tích lũy khi xác định và dùng sai số góc theo cung ngắn nhất. Relative chỉ đánh giá nhánh có baseline. Nếu nhánh đang chọn thiếu baseline, cần chọn nhánh đã có baseline hoặc chụp lại. **Download JSON** lưu chế độ, tham chiếu độc lập, góc và vector baseline, số mẫu từng trục, MAE, RMSE, sai số cực đại, bias, độ lệch chuẩn và peak-to-peak theo nhánh.

## Serial và kiểm thử

| Lệnh | Tác dụng |
|---|---|
| H, DEV, REL | Trợ giúp, log chi tiết, log vận hành |
| 0 hoặc T 0.1 0, X | Thử 60 giây theo chế độ mặc định với góc chuẩn hoặc dừng thử |
| T ABS 0.1 0 hoặc T REL 0.1 0 0.1 | Chọn Absolute hoặc Relative. Số cuối là Z chuẩn tùy chọn |
| G, C | Bắt đầu hoặc hủy hiệu chuẩn gyro |
| B, B ACC, B CANCEL, U | Chụp baseline, xác nhận baseline chỉ gia tốc, hủy chụp hoặc xóa baseline |
| ACC LEVEL hoặc ACC bx by bz sx sy sz | Đo offset trên gá ngang độc lập hoặc nhập hệ số đã kiểm chứng |
| I, R | Thử kết nối lại, đặt lại thống kê |
| D 0 hoặc D 1, M 0…6 | Tắt/bật DLPF, chọn chế độ đo |
| F 0.98 0.001 0.03 10 0.30 | Đặt α, Q/R chung cho hai bộ Kalman theo đơn vị góc cũ, N và ngưỡng cảnh báo trong RAM |

Chạy **python tests/run_tests.py** với GCC hoặc Clang C++17 và **node tests/test_dashboard.js**. Chạy **python tests/run_tests.py --benchmark** để đo nhiễu tĩnh, đáp ứng bước 0,5°, khả năng đo trên lưới tư thế và thời gian xử lý trên máy tính. Truyền thư mục `src` của phiên bản Euler `ba94035` sau `--benchmark` để đối chứng trên cùng đầu vào. [Báo cáo kiểm thử](TEST_REPORT.md) · [Ghi chú tích hợp Node](NODE_INTEGRATION.md)

Chạy **python benchmarks/topcon/run.py** để đối chứng tổng hợp 13 tư thế × 5 lần lặp trên cả bảy nhánh, xuất CSV, JSON và biểu đồ, hoặc replay CSV đồng bộ từ phép đo thực. [Giao thức benchmark TOPCON GM-55](benchmarks/topcon/README.md)
