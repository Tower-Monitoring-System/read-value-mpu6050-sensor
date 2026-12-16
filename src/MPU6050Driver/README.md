# MPU6050Driver

Truyền **TwoWire&** và **BusConfig** rồi gọi **begin()** một lần để chuẩn bị controller và bộ đệm Wire. Gọi **read(timeUs, sequence)** định kỳ với timestamp monotonic. Các bước dò địa chỉ, reset, đánh thức, đọc lại thanh ghi cấu hình và xác nhận dữ liệu mới được phân trên nhiều lượt gọi.

**Sample** chứa 7 giá trị đếm, gia tốc g, tốc độ góc °/s, nhiệt độ °C và trạng thái. Burst 15 byte gồm INT_STATUS và 14 byte dữ liệu. Hãy kiểm tra **SampleStatus::Valid** trước khi dùng cho DSP. Driver lấy khung mới nhất ở tốc độ host, với ODR phần cứng 100 Hz để tránh pha trùng giữa hai đồng hồ. Lỗi hoặc timeout lặp lại kích hoạt thử kết nối lại có giới hạn. **begin()** khởi tạo handle I²C của hai địa chỉ trước khi task chạy. Chọn tần số bus lúc build vì Arduino Core cấp phát lại handle khi đổi tốc độ.
