# TemperatureCompensation

**configure(TemperatureModel)** cần nhiệt độ hiệu chuẩn gia tốc, miền đã đo và hệ số từng trục tính bằng g/°C hoặc °/s/°C. **apply()** dùng ΔT so với nhiệt độ hiệu chuẩn gia tốc cho nhánh gia tốc và ΔT so với nhiệt độ đo bias gyro của phiên hiện tại cho nhánh tốc độ góc. Nhánh thử nghiệm bỏ đầu ra nếu nhiệt độ hiện tại hoặc nhiệt độ đo bias vượt miền đã xác nhận, hoặc khi chưa có mô hình. T dùng nhiệt độ nội bộ MPU6050.
