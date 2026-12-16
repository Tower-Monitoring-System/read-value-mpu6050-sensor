# WiFiManager

**startAccessPoint()** dùng cặp SSID và mật khẩu đã lưu trong NVS, với cấu hình trong **Config.h** làm mặc định. Channel, IP tĩnh và số client tối đa lấy từ Config. Nếu chưa lưu và mật khẩu trong Config để trống, ESP32 tạo mật khẩu ngẫu nhiên 20 ký tự lúc boot và in qua Serial.

Lệnh **WIFI** trong Serial Monitor ở 115200 baud nhập SSID và mật khẩu từng dòng. **saveAccessPoint()** ghi cả cặp trong một bản ghi ở namespace **monitor-wifi**. **WIFI RESET** xóa bản ghi đó. Nhấn **EN/RESET** để áp dụng thay đổi.
