# KalmanFilter

**update(measurement, elapsedPeriods)** ước lượng một trục góc theo mô hình random walk vô hướng. Mẫu hợp lệ đầu tiên đặt góc bằng số đo và P bằng R. Sau đó dùng P′ = P + Q × Δt/20 ms và K = P′/(P′ + R). Góc cập nhật bằng góc trước cộng K nhân sai lệch số đo. Cập nhật P = K × R tránh mất độ chính xác khi K gần 1. Q tính theo °² mỗi chu kỳ danh định và R tính theo °². **reset()** khởi tạo lại từ mẫu hợp lệ kế tiếp.

Standalone nhận roll/pitch gia tốc đã hiệu chỉnh. Complementary + Kalman nhận roll/pitch đã hợp nhất với gyro. Mỗi cặp dùng hai đối tượng độc lập với Q/R, trạng thái và hiệp phương sai riêng. Chuỗi Complementary + Kalman xử lý số đo có tương quan theo thời gian. Chất lượng của chuỗi cần được đánh giá qua đáp ứng và tham chiếu độc lập.
