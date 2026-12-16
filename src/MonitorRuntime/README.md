# MonitorRuntime

ESP32 chạy một task lấy mẫu tĩnh ưu tiên 3 trên core 1 với lịch FreeRTOS 20 ms. Timestamp dùng **esp_timer_get_time()**. Task theo dõi jitter theo chênh lệch chu kỳ đến lần lấy mẫu trước, execution time từ lúc bắt đầu task tới hoàn tất tính toán và latency từ lịch phát đến kết quả sẵn sàng. Snapshot được công bố ngay sau thời điểm đo latency. Deadline misses gồm slot bỏ qua và kết quả hoàn tất trễ, còn dropped gồm slot bỏ qua và frame invalid. Bộ đếm và thống kê có thể đặt lại bằng Serial.

HTTP và Serial gửi **Command** qua queue. Mỗi chu kỳ xử lý tối đa một lệnh. Snapshot và yêu cầu NVS dùng queue một phần tử, chứa phiên bản mới nhất. Task Arduino xử lý phần mạng và NVS. Flash ghi lúc lưu hiệu chuẩn có thể tạm dừng thực thi ở mức hệ thống. Kiểm tra các lần này khi đo timing thực tế.

**SerialConsole** và Web dùng cùng **ReferenceCapture**. Một phiên lưu stage và DLPF lúc bắt đầu, rồi chỉ đưa vào thống kê các frame có cả ba trục đã sẵn sàng và không báo nhiễu động. Kết quả giữ đến phiên mới hoặc reset. Lịch lấy mẫu tiếp tục khi dashboard đổi stage hiển thị.
