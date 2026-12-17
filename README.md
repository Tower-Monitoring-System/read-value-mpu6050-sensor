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
- **Set baseline** khởi động thu **250 khung tĩnh chung** cho các nhánh đang sẵn sàng, khoảng 5 giây nếu dữ liệu liên tục. Dashboard báo tiến độ trong tối đa 15 giây. Mẫu lỗi ngắn được bỏ qua. Nếu phát hiện chuyển động, firmware bỏ phần tích lũy và chờ trở lại tư thế ban đầu. Kết quả mới chỉ được ghi khi đủ khung. **Cancel baseline** hoặc hết hạn giữ lại baseline cũ.
- Nếu gyro chưa xác nhận, cần kết thúc hoặc hủy phiên hiệu chuẩn đang chạy rồi xác nhận baseline **accelerometer only**. Khi đang xem nhánh fusion, phương án này lấy Calibrated làm nguồn và chỉ lưu các nhánh gia tốc đã sẵn sàng. Mỗi nhánh có góc và vector trọng lực tham chiếu riêng. Đổi nhánh sử dụng baseline của nhánh đó. Góc tương đối Z là góc giữa hai vector trọng lực, còn góc tuyệt đối giữ nguyên.
- Accuracy Test khóa các lệnh đặt/xóa baseline. Đổi DLPF xóa tất cả baseline. Đổi tham số lọc làm mất hiệu lực baseline của các nhánh chịu ảnh hưởng. Hiệu chuẩn gyro mới làm mất hiệu lực các baseline fusion, còn đổi hệ số gia tốc làm mất hiệu lực các nhánh đã dùng hệ số cũ.

## Bảy chế độ đo

| ID | Nhánh | Xử lý |
|---:|---|---|
| 0 | Raw Accelerometer | Góc từ gia tốc gốc đã đổi sang hệ công trình |
| 1 | Calibrated | Góc từ gia tốc đã hiệu chỉnh offset/scale |
| 2 | Complementary | Roll/pitch từ trọng lực và gyro bias đã xác nhận |
| 3 | Kalman Standalone | Kalman độc lập trên X/Y từ gia tốc đã hiệu chỉnh, sau đó tính Z từ X/Y |
| 4 | Complementary + Kalman | Kalman độc lập trên X/Y của Complementary, sau đó tính Z từ X/Y |
| 5 | Moving Average | Trung bình trượt riêng trên X/Y/Z của Calibrated |
| 6 | Hybrid Final | Trung bình trượt trên X/Y của Complementary + Kalman, sau đó tính Z từ X/Y |

Hybrid Final được chọn mặc định. Bộ lọc giữ các giá trị khởi đầu **50 Hz**, **α = 0,98**, **Q = 0,001 °² mỗi 20 ms**, **R = 0,03 °²** và **N = 10**. Có bốn cặp Q/R riêng trong [Config.h](src/Config.h) cho Roll/Pitch của Standalone và Roll/Pitch của Complementary + Kalman. Kalman dùng mô hình random walk vô hướng trên góc, với Q nhân theo khoảng thời gian thực. Complementary thực hiện tích phân gyro đã trừ bias theo đạo hàm Euler. Miền fusion hỗ trợ `|roll| < 90°` và `|pitch| < 80°`. DLPF mặc định **CFG 4**, driver để ODR 100 Hz rồi lấy khung mới nhất theo lịch 50 Hz của host. Đổi nhánh hiển thị giữ nguyên lịch và trạng thái bộ lọc. Đổi DLPF tạo lượt đo phần cứng mới.

Ba nhánh Kalman dùng cùng tư thế X/Y cho Z tuyệt đối, Z tương đối và Accuracy Test. Z tuyệt đối là góc với phương +Z. Z tương đối là góc giữa vector trọng lực hiện tại và vector baseline của chính nhánh đó. Hybrid Final sẵn sàng khi cả hai cửa sổ X/Y đủ mẫu. Cảnh báo Z dùng góc tương đối của Hybrid Final.

Các nhánh Paper Small-angle, Median Hybrid và Temperature Hybrid được gỡ khỏi bản chạy. Báo cáo đối chứng trước đây vẫn có trong lịch sử. [Báo cáo kiểm thử](TEST_REPORT.md)

## Accuracy Test

Nhập góc chuẩn độc lập từ **TOPCON GM-55**. Accuracy Test mặc định dùng **Relative** khi đã có baseline và **Absolute** khi chưa có. Chế độ và bản chụp baseline được cố định khi phiên bắt đầu. Trong Relative, nhập độ thay đổi X/Y có dấu và Z là góc giữa hai hướng trọng lực chuẩn. Khi để trống Z, sai số Z hiện **N/A**, trừ khi API nhận đủ X/Y và roll/pitch của tư thế ban đầu từ TOPCON để suy ra Z. Trong Absolute, có thể suy ra Z từ roll/pitch chuẩn tuyệt đối. Nếu có đủ hình học độc lập, Z nhập trực tiếp phải phù hợp trong 0,10°. Bỏ trống cả ba để đo độ ổn định.

Phiên đo chờ 5 giây rồi thu 30 hoặc 60 giây từ luồng 50 Hz trên các timestamp sẵn sàng chung. Relative chỉ đánh giá nhánh có baseline cùng phiên chụp. Nếu nhánh đang chọn thiếu baseline, lệnh Relative báo lỗi và cần chọn nhánh đã có baseline hoặc chụp lại. **Download JSON** lưu chế độ đo, tham chiếu độc lập, góc và vector baseline, số mẫu và thống kê theo từng nhánh.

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
| F 0.98 0.001 0.03 10 0.30 | Đặt α, Q/R chung cho cả bốn bộ lọc Kalman, N và ngưỡng cảnh báo trong RAM |

Chạy **python tests/run_tests.py** với GCC hoặc Clang C++17 và **node tests/test_dashboard.js**. Chạy **python tests/run_tests.py --benchmark** để đo nhiễu tĩnh, đáp ứng bước 0,5° và thời gian xử lý trên máy tính. Truyền đường dẫn thư mục `src` của một bản cũ sau `--benchmark` để dùng cùng bộ đầu vào trên bản đó. [Báo cáo kiểm thử](TEST_REPORT.md) · [Ghi chú tích hợp Node](NODE_INTEGRATION.md)
