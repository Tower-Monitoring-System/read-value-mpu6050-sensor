# MPU6050 Inclination Monitor

Firmware kiểm thử góc nghiêng cho ESP32-WROOM và MPU6050. Các nhánh DSP dùng cùng khung lấy mẫu 50 Hz. Dashboard chạy offline qua Wi-Fi AP.

## Build và kết nối

Dùng Arduino ESP32 Core **3.3.11**, board **ESP32 Dev Module**. Nối SDA GPIO21, SCL GPIO22, nguồn và I²C pull-up 3,3 V. Driver dò 0x68 và 0x69, dùng ±2 g và ±250 °/s. Chỉnh địa chỉ, chân bus và clock trong [Config.h](src/Config.h). Mặc định I²C 400 kHz. Khi kiểm tra đường bus dài hoặc không ổn định, có thể thử 100 kHz và ghi lại cấu hình.

~~~sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all .
~~~

Mở Serial Monitor ở **115200 baud**, chọn **Newline**, gửi **WIFI**, nhập tên mạng và mật khẩu theo từng dòng rồi nhấn **EN/RESET**. Nếu chưa lưu cấu hình, firmware dùng mạng **MPU6050-Monitor** và in mật khẩu ngẫu nhiên lúc boot. Kết nối AP rồi mở [dashboard](http://192.168.4.1/). File tùy chọn **src/WifiLocal.h** được Git bỏ qua.

## Hiệu chuẩn và baseline

- Giữ IMU đứng yên khi boot hoặc khi nhấn **Calibrate**. Đồng hồ 120 giây bắt đầu ở khung hợp lệ đầu tiên. 2.000 mẫu tĩnh cần khoảng 40 giây ở 50 Hz. Các khoảng gián đoạn tối đa 80 ms và tối đa 5 khung mất mỗi cửa sổ 50 mẫu được bỏ qua. Chuyển động thật hoặc độ nhiễu vượt ngưỡng làm kiểm tra tĩnh bắt đầu lại. Dashboard và API phân biệt lỗi bus, khung mất, norm trọng lực, nhiễu và bias ngoài miền. Có thể nhấn **Calibrate** lại sau timeout.
- Calibrate gyro ở bất kỳ tư thế tĩnh được hỗ trợ. Bias của phiên trước trong NVS được đánh dấu chưa xác nhận cho tới khi thu lại dữ liệu tĩnh của phiên mới. Hệ số gia tốc đã xác nhận được nạp ngay. Nhiệt độ die thực tế được ghi cùng với bias. Nhiệt độ tham chiếu theo bài báo là 25 °C.
- Nhập **ACC bx by bz sx sy sz** để lưu hệ số gia tốc đã kiểm chứng. Với gá chuẩn sáu mặt, cho mỗi trục tính **offset = (plus + minus)/2** và **scale = 2/(plus − minus)** từ trung bình ±1 g trong hệ trục cảm biến. **ACC LEVEL** chỉ dùng khi dụng cụ độc lập xác nhận mặt phẳng ngang và +Z của hệ công trình hướng lên. Lệnh này lấy offset theo vector chuẩn, giữ scale và xóa baseline cũ khi hoàn tất. Cấu hình **kMountingX/Y/Z** dùng các chỉ số trục ký dấu của cảm biến, ví dụ **2, −1, 3** cho phép quay đúng hệ tay phải.
- **Set baseline** chụp tư thế từ nhánh đang chọn khi mẫu mới và ổn định. Nếu gyro chưa xác nhận, người dùng xác nhận baseline **accelerometer only** trước khi lưu. Khi đang xem nhánh fusion chưa sẵn sàng, phương án dự phòng dùng nhánh Calibrated. Baseline giữ góc, vector trọng lực và tên nguồn khi đổi nhánh. Góc tương đối Z là góc giữa hai vector trọng lực. Giá trị tuyệt đối giữ nguyên.

## Bảy chế độ đo

| ID | Nhánh | Xử lý |
|---:|---|---|
| 0 | Raw Accelerometer | Góc từ gia tốc gốc đã đổi sang hệ công trình |
| 1 | Calibrated | Góc từ gia tốc đã hiệu chỉnh offset/scale |
| 2 | Complementary | Roll/pitch từ trọng lực và gyro bias đã xác nhận |
| 3 | Kalman Standalone | X/Y từ gia tốc đã hiệu chỉnh, Kalman 1D chỉ lọc Z |
| 4 | Complementary + Kalman | X/Y từ complementary, Kalman 1D lọc Z hình học |
| 5 | Moving Average | Trung bình trượt riêng trên X/Y/Z của Calibrated |
| 6 | Hybrid Final | Trung bình trượt trên X/Y/Z của Complementary + Kalman |

Hybrid Final được chọn mặc định. Bộ lọc giữ tham số ban đầu của bài báo với **50 Hz**, **α = 0,98**, **Q = 0,001 °² mỗi 20 ms**, **R = 0,03 °²** và **N = 10**. Kalman là random walk vô hướng của Z, không ước lượng bias gyro. Roll/pitch dùng đạo hàm Euler từ tốc độ quay thân đã trừ bias. Z tuyệt đối dùng hướng trọng lực hợp nhất so với +Z. Miền fusion hỗ trợ roll nằm trong ±90° và pitch trong ±80°; giao diện báo khi ngoài miền. DLPF mặc định **CFG 4**, driver để ODR 100 Hz rồi lấy khung mới nhất theo lịch 50 Hz của host. Đổi nhánh hiển thị giữ nguyên lịch và trạng thái bộ lọc. Đổi DLPF tạo lượt đo phần cứng mới.

Các nhánh Paper Small-angle, Median Hybrid và Temperature Hybrid được gỡ khỏi bản chạy. Báo cáo đối chứng trước đây vẫn có trong lịch sử. [Báo cáo kiểm thử](TEST_REPORT.md)

## Accuracy Test

Nhập các góc từ dụng cụ tham chiếu độc lập. Nếu nhập đủ roll/pitch, có thể để trống Z để suy ra bằng hình học. Nếu có cả ba, Z nhập phải phù hợp trong 0,10°. Một kênh thiếu tham chiếu hiển thị **N/A** cho sai số. Bỏ trống tất cả để đo độ ổn định.

Phiên đo chờ 5 giây rồi thu 30 hoặc 60 giây. Firmware tính trên luồng 50 Hz và chỉ nhận timestamp mà mọi nhánh tham gia đều sẵn sàng. Nếu phiên bắt đầu khi gyro chưa xác nhận, bốn nhánh gia tốc tham gia cố định. Đổi nhánh xem trong lúc đo giữ nguyên cấu hình phiên. **Download JSON** sau khi kết thúc để lưu MAE, RMSE, sai số tuyệt đối cực đại, bias, SD, peak-to-peak, drift và số mẫu theo từng trục và bộ lọc.

## Serial và kiểm thử

| Lệnh | Tác dụng |
|---|---|
| H, DEV, REL | Trợ giúp, log chi tiết, log vận hành |
| 0 hoặc T 0.1 0, X | Thử 60 giây với góc chuẩn; dừng thử |
| G, C | Bắt đầu hoặc hủy hiệu chuẩn gyro |
| B, B ACC, U | Đặt baseline, xác nhận baseline chỉ gia tốc, xóa baseline |
| ACC LEVEL hoặc ACC bx by bz sx sy sz | Đo offset trên gá ngang độc lập hoặc nhập hệ số đã kiểm chứng |
| I, R | Thử kết nối lại, đặt lại thống kê |
| D 0 hoặc D 1, M 0…6 | Tắt/bật DLPF, chọn chế độ đo |
| F 0.98 0.001 0.03 10 0.30 | Đặt α, Q, R, N và ngưỡng cảnh báo trong RAM |

Chạy **python tests/run_tests.py** với GCC hoặc Clang C++17 và **node tests/test_dashboard.js**. Tách biệt core đo, mạng và giao diện theo [ghi chú tích hợp Node](NODE_INTEGRATION.md).
