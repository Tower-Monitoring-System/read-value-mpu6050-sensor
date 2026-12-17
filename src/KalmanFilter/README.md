# KalmanFilter

**update(measurement, elapsedPeriods)** nhận hướng trọng lực đơn vị. Giả định nhiễu đẳng hướng trong mặt phẳng tiếp tuyến, nên cả hai chiều tiếp tuyến dùng chung hiệp phương sai vô hướng P. Mẫu đầu đặt hướng bằng số đo và P bằng R. Sau đó tính P′ = P + Q × Δt/20 ms, K = P′/(P′ + R) và tiến một phần K về phía hướng đo trên cung ngắn nhất. Cập nhật P = K × R tránh mất độ chính xác khi K gần 1.

Với góc nhỏ, độ dịch chuyển trên mặt tiếp tuyến của vector đơn vị xấp xỉ góc tính bằng radian. Q/R khởi đầu được nhân `(π/180)²` từ đơn vị độ bình phương. Q dùng cho mỗi chu kỳ 20 ms và được giãn theo Δt. Standalone và Complementary + Kalman có hai đối tượng riêng, nhận hướng từ Calibrated và Complementary. Đây là xấp xỉ Kalman đẳng hướng. Đầu vào từ Complementary có tương quan theo thời gian, nên độ chính xác cần kiểm chứng với tham chiếu độc lập.
