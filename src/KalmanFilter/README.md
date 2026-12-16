# KalmanFilter

**update(z, elapsedPeriods)** dùng mô hình random walk scalar đối với góc không gian. Mẫu đầu tiên đặt state bằng giá trị đo và P bằng R. Sau đó dùng P' = P + Q × số chu kỳ, K = P'/(P' + R), cập nhật state bằng innovation và cập nhật P theo K × R, tương đương (1 − K) × P'. **reset()** chuẩn bị bắt đầu lại từ mẫu hợp lệ kế tiếp. Đầu vào Q/R tính theo độ bình phương, với Q quy về một chu kỳ danh định.

Pipeline dùng đối tượng độc lập cho góc gia tốc, góc hợp nhất và mỗi nhánh thử nghiệm. Bias gyro được xử lý bởi hiệu chuẩn.
