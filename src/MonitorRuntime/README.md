# MonitorRuntime

Task cảm biến duy trì chu kỳ 20 ms bằng **vTaskDelayUntil** và lấy thời gian monotonic bằng **esp_timer_get_time**. Snapshot và lệnh dùng queue tĩnh. I²C có timeout 4 ms theo giao dịch. Web, Serial và ghi NVS chạy ngoài task cảm biến. Bộ đếm tách khung khởi tạo, sensor chưa có dữ liệu mới, lỗi giao dịch và slot bị bỏ qua. Deadline và jitter vẫn cần đo trên ESP32.

**ReferenceCapture** cố định Absolute hoặc Relative, baseline và DLPF tại thời điểm bắt đầu. Relative chỉ thu từ các nhánh có baseline cùng phiên chụp. Cả hai chế độ dùng timestamp hợp lệ chung. Đổi nhánh hiển thị giữ nguyên cấu hình đo. Lệnh thay đổi baseline, hiệu chuẩn và cấu hình bị từ chối khi đang đo để số liệu nhất quán. Bảng Accuracy giữ định dạng hiện có, kết quả chi tiết nằm trong JSON tải xuống và Serial.
