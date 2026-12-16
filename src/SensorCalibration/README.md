# SensorCalibration

Hiệu chuẩn gyro thu 2.000 mẫu tĩnh. Timeout 120 giây tính từ khung hoạt động đầu tiên. Mẫu khuyết ngắn bị loại và ghi nhận theo nguyên nhân. 50 mẫu đầu xác nhận độ ổn định và các cửa sổ sau kiểm tra thống kê cục bộ lẫn tích lũy. Độ lớn bias, biến thiên số đọc, norm trọng lực và thay đổi hướng trọng lực là các điều kiện riêng. Giới hạn bias ±25 °/s mỗi trục không phải ngưỡng phát hiện chuyển động. IMU 6 trục vẫn cần giữ yên trên gá, vì quay yaw đều có thể giống bias tĩnh.

Bản ghi NVS giữ version và CRC. Khi boot, nạp offset/scale đã xác nhận, giữ bias cũ kèm nhiệt độ dưới trạng thái chưa xác nhận và thu lại bias của phiên mới. **ACC LEVEL** cần vector trọng lực đo theo hệ trục cảm biến và mặt phẳng chuẩn độc lập. Offset mới giữ scale đang dùng. Hiệu chuẩn sáu mặt thực hiện trên gá riêng rồi nhập kết quả bằng lệnh **ACC**. Baseline được quản lý tại pipeline.
