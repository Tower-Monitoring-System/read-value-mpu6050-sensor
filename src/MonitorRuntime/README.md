# MonitorRuntime

Task cảm biến duy trì chu kỳ 20 ms bằng **vTaskDelayUntil** và lấy thời gian monotonic bằng **esp_timer_get_time**. Snapshot và lệnh dùng queue tĩnh. I²C có timeout 4 ms theo giao dịch. Web, Serial và ghi NVS chạy ngoài task cảm biến. Bộ đếm tách khung khởi tạo, sensor chưa có dữ liệu mới, lỗi giao dịch và slot bị bỏ qua. Deadline và jitter vẫn cần đo trên ESP32.

**ReferenceCapture** thu trên cùng timestamp hợp lệ của mọi nhánh tham gia. Lúc bắt đầu, cố định DLPF và tập bảy nhánh hoặc bốn nhánh gia tốc nếu chưa xác nhận gyro. Điều khiển đổi nhánh chỉ đổi dữ liệu hiển thị. Bảng Accuracy giữ định dạng hiện có, kết quả chi tiết từng nhánh nằm trong JSON tải xuống và Serial.
