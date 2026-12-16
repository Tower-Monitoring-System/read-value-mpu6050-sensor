# MPU6050 Inclination Monitor

Firmware kiểm thử góc nghiêng trên ESP32-WROOM-32 và MPU6050. Thiết bị lấy mẫu ở 50 Hz, chạy các nhánh lọc trên cùng mẫu và phục vụ dashboard offline qua Wi-Fi AP.

## Kết nối và build

| Chân | Kết nối |
|---|---|
| SDA | GPIO21 |
| SCL | GPIO22 |
| GND | GND chung |
| VCC | 3,3 V nếu module hỗ trợ |
| AD0 | LOW cho 0x68, HIGH cho 0x69 |
| dashboard ESP32 | http://192.168.4.1 |

Driver dò hai địa chỉ mặc định. Nếu có hai thiết bị cùng bus, đặt địa chỉ cụ thể trong [Config.h](src/Config.h). Bus dùng 400 kHz. Đặt **kI2cHz = 100000** và build lại để thử truyền thông ở 100 kHz. Pull-up I²C phải phù hợp với mức logic 3,3 V. MPU6050 dùng ±2 g và ±250 °/s. [Sơ đồ thanh ghi MPU6050 của TDK InvenSense](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)

### Build và kết nối Wi-Fi

Dùng Arduino ESP32 Core **3.3.11** với board **ESP32 Dev Module**.

~~~sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all .
~~~

Serial Monitor chạy ở **115200 baud**. Chọn **Newline**, gửi **WIFI**, nhập SSID và mật khẩu theo từng dòng rồi nhấn **EN/RESET**. Firmware lưu cặp Wi-Fi trong NVS. Khi chưa cấu hình, mạng mặc định là **MPU6050-Monitor** với mật khẩu in qua Serial lúc boot. Sau khi kết nối, mở [dashboard](http://192.168.4.1/). Một bản build riêng có thể dùng **src/WifiLocal.h** để đặt mật khẩu mặc định cục bộ. Git bỏ qua file này.

## Đo góc và hiệu chuẩn

Gắn +Z hướng lên ở tư thế thẳng đứng. Để thiết bị đứng yên khi boot. Hiệu chuẩn gyro cần **2.000 mẫu hợp lệ** đạt kiểm tra tĩnh, khoảng 40 giây ở 50 Hz và giới hạn tối đa 120 giây. Firmware bỏ khung lỗi và chịu được tối đa 5 khung mất trên mỗi cửa sổ 50 mẫu khi thời gian giữa các mẫu hợp lệ không vượt 80 ms. Chuyển động, chuẩn trọng lực sai hoặc độ nhiễu vượt ngưỡng khởi động lại quá trình kiểm tra tĩnh. Dashboard ghi bộ đếm riêng theo từng nguyên nhân. Firmware khởi tạo góc từ gia tốc hợp lệ và dùng gia tốc đã hiệu chỉnh theo hệ số đã nạp. Khi chưa có hệ số riêng, dashboard hiển thị *factory scale*. Tư thế nghiêng tĩnh vẫn giữ góc tuyệt đối của nó.

- **Set baseline** chụp tư thế tham chiếu hiện tại khi Moving Average đã sẵn sàng. Thao tác này giữ nguyên các góc tuyệt đối. ΔX/ΔY là chênh lệch từng trục, còn ΔZ là góc giữa hai vector trọng lực.
- Cảnh báo thử nghiệm theo điều kiện (15)–(17) của bài báo. Mặt cắt X/Y dùng chênh lệch với X/Y baseline, còn Z dùng chênh lệch độ lớn góc tuyệt đối. Mỗi trục so ngưỡng **≥ 0,30°**. ΔZ hình học là số đo riêng.
- Thử hệ số accelerometer bằng sáu tư thế ±X, ±Y, ±Z đã được xác nhận. Trên mỗi trục, lấy hai giá trị trung bình tính bằng g và tính **offset = (plus + minus)/2**, **scale = 2/(plus − minus)**. Dùng thiết bị tham chiếu độc lập để xác nhận hệ số rồi nhập qua lệnh **ACC**. Giữ nguyên các thanh ghi factory trim.
- Dữ liệu hiệu chuẩn được lưu trong NVS với version và CRC. Bắt đầu mỗi phiên đo bằng gyro bias mới. Baseline tồn tại trong RAM và chỉ thay đổi qua lệnh, khi đổi hiệu chuẩn gia tốc, khi đổi tham số lọc hoặc khi khởi động lại.
- Compensation nhiệt theo dõi cảm biến nội bộ. Nhánh thử nghiệm nhận hệ số thực nghiệm theo từng trục và chỉ áp dụng trong khoảng nhiệt đã khai báo.

## Chuỗi xử lý

~~~text
MPU6050 → hiệu chuẩn → Roll/Pitch từ trọng lực
        → Complementary X/Y → góc không gian từ vector hợp nhất
        → Kalman 1D trên góc không gian → Moving Average (10)
~~~

Nhánh mặc định chuyển tốc độ quay thân sang đạo hàm Euler roll/pitch tại tư thế hiện tại. Firmware dùng DLPF mặc định, α = 0,98, Q = 0,001, R = 0,03 và N = 10. Cửa sổ đủ 10 mẫu hợp lệ liên tiếp mới công bố đầu ra cuối và xét cảnh báo. Các nhánh độc lập gồm Raw, Calibrated, Complementary, Kalman standalone, Complementary + Kalman, Moving Average, xấp xỉ góc nhỏ trong bài báo, median thử nghiệm và bù nhiệt thử nghiệm. Chọn bộ lọc chỉ đổi nhánh hiển thị. Median và nhánh bù nhiệt đã có hệ số chạy song song trên cùng luồng mẫu. Biểu đồ lưu tối đa 960 snapshot, cho phép xem 30/60/120 giây và ngắt đường tại khung mất hoặc cấu hình DLPF khác. Kết hợp chế độ Moving Average với công tắc DLPF để đo hai cấu hình phần cứng. Phép A/B DLPF dùng hai lượt thu riêng với cùng kích thích tham chiếu.

Phần mềm tái hiện cùng trình tự xử lý như bài báo CTUJoISD bản sửa 04-11-26 và dùng hình học vector của roll/pitch hợp nhất ở nhánh mặc định. Nhánh **Paper Small-angle** tính X/Y theo các công thức (4)–(7) và góc tổng theo xấp xỉ (8). [Báo cáo kiểm thử](TEST_REPORT.md) nêu quy ước trục, chênh lệch giữa hai nhánh và giới hạn đã xác minh.

## Accuracy Test

Đặt MPU6050 và dụng cụ tham chiếu độc lập ở cùng tư thế. Chọn bộ lọc đo, nhập roll/pitch chuẩn và chọn 30 hoặc 60 giây. Có thể để trống Total Tilt để suy ra từ hình học của roll/pitch. Nếu nhập cả ba, tổng nghiêng nhập tay phải cách kết quả hình học không quá **0,10°**. Firmware chờ 5 giây để ổn định rồi tính MAE, RMSE, SD và peak-to-peak cho ba kênh trên cùng tập mẫu hợp lệ. Với Paper Small-angle, tham chiếu roll/pitch được chuyển sang hai góc phương trong bài báo trước khi so sánh.

Khi kết thúc hoặc bấm **Stop test**, kết quả và thông tin tham chiếu, bộ lọc, DLPF, trạng thái hiệu chuẩn và timestamps được giữ trong RAM. Bấm **Download JSON** để lưu bản kết quả. Các phép đo thiếu dữ liệu hiện **N/A**. Lựa chọn bộ lọc hiển thị trong lúc chạy giữ nguyên bộ lọc đã chọn cho phép đo. Các mốc thời gian là microsecond kể từ khi ESP32 khởi động.

## Serial

| Lệnh | Tác dụng |
|---|---|
| H | Trợ giúp |
| DEV / REL | Log chi tiết hoặc log vận hành |
| 0 / T 0.1 0 | Đo với tham chiếu độc lập ở nhánh đang chọn, chờ 5 giây và đo 60 giây |
| X / I | Hủy phiên tham chiếu hoặc thử kết nối lại MPU6050 |
| G / C | Bắt đầu hoặc hủy hiệu chuẩn gyro |
| B / U | Đặt hoặc xóa baseline |
| R | Đặt lại thống kê trực tiếp |
| D 0 / D 1 | Tắt hoặc bật cấu hình DLPF mặc định |
| M 0 … M 8 | Chọn nhánh theo thứ tự hiển thị trên dashboard |
| F 0.98 0.001 0.03 10 0.30 | Đặt α, Q, R, N và ngưỡng trong RAM |
| ACC bx by bz sx sy sz | Lưu offset (g) và scale đã xác nhận |
| TEMP Tref Tmin Tmax Gx Gy Gz Ax Ay Az | Cài hệ số dps/°C và g/°C cho nhánh thử nghiệm trong RAM |

DEV và dashboard đọc cùng snapshot. Lệnh **T** và Accuracy Test dùng cùng phép tính và cùng định nghĩa tư thế tham chiếu.

## Kiến trúc và kiểm thử

- Thu mẫu và kết nối lại thực hiện trên một task FreeRTOS ưu tiên 3 ở core 1. Tác vụ Arduino lo Wi-Fi, HTTP, Serial và lưu NVS. Lệnh và snapshot đi qua queue tĩnh, với một bản snapshot mới nhất trên ESP32.
- Thời gian lấy mẫu dùng đồng hồ monotonic. Snapshot ghi chu kỳ, jitter, P95/P99, thời gian xử lý, độ trễ từ lịch phát tác vụ đến kết quả, deadline miss, số mẫu rơi, lỗi I²C và stack còn lại. Flash, bus và Wi-Fi vẫn cần được đo trên thiết bị.
- Chạy bộ kiểm thử bằng **python tests/run_tests.py** với GCC hoặc Clang C++17. Tham số **--cxx** chọn executable khi compiler nằm ngoài PATH. [Báo cáo kiểm thử](TEST_REPORT.md)

| Module | Trách nhiệm |
|---|---|
| [MPU6050Driver](src/MPU6050Driver/README.md) | Cấu hình và lấy dữ liệu MPU6050 qua I²C |
| [SensorCalibration](src/SensorCalibration/README.md) | Hiệu chuẩn tĩnh, áp dụng hệ số và NVS |
| [TiltCalculator](src/TiltCalculator/README.md) | Hệ trục, roll/pitch và hình học góc |
| [ComplementaryFilter](src/ComplementaryFilter/README.md) | Hợp nhất gia tốc và tốc độ góc theo từng trục |
| [KalmanFilter](src/KalmanFilter/README.md) | Kalman scalar với mô hình random walk |
| [MovingAverageFilter](src/MovingAverageFilter/README.md) | Trung bình trượt với bộ đệm vòng |
| [MedianFilter](src/MedianFilter/README.md) | Nhánh median thử nghiệm |
| [TemperatureCompensation](src/TemperatureCompensation/README.md) | Bù nhiệt với hệ số đặc trưng cảm biến |
| [SignalStatistics](src/SignalStatistics/README.md) | Thống kê tín hiệu và jitter |
| [InclinationPipeline](src/InclinationPipeline/README.md) | So sánh nhánh, baseline và cảnh báo |
| [MonitorRuntime](src/MonitorRuntime/README.md) | Điều phối lấy mẫu và cung cấp snapshot |
| [WiFiManager](src/WiFiManager/README.md) | Khởi động AP |
| [WebDashboard](src/WebDashboard/README.md) | API và giao diện offline |

## Tích hợp sang Tower Node

Xem [ghi chú tích hợp](NODE_INTEGRATION.md) để ánh xạ vào **TowerSensors** và duy trì các chức năng LoRa, OLED, LM35 và đo pin.
