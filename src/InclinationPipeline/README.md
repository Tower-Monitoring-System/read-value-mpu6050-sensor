# InclinationPipeline

**update(sample, calibration)** trả về các góc đối chứng đồng thời và trạng thái từng nhánh. Raw, Calibrated và Kalman standalone dùng gia tốc độc lập với bias gyro. Nhánh chuẩn chuyển tốc độ quay thân sang đạo hàm Euler, hợp nhất roll/pitch, tái tạo vector trọng lực, tính spatial tilt, lọc Kalman và lấy Moving Average. **PaperApproximation** giữ góc và ghép gyro X/Y theo công thức (4)–(7), sau đó dùng xấp xỉ (8). Median luôn đối chứng song song. Bù nhiệt cần mô hình hợp lệ và nhiệt độ trong phạm vi đã xác nhận. Tham số Stage tùy chọn của API cũ được giữ để mã tích hợp tiếp tục biên dịch.

Mẫu lỗi giữ output trống và xóa cửa sổ trung bình. Mất mẫu ngắn bỏ tích phân trong khoảng thiếu. Sau gap lớn hơn 55 ms, pipeline khởi tạo lại từ trọng lực hợp lệ. Nếu |a| lệch quá 0,10 g khỏi 1 g, chỉ có thể xuất gyro prediction ngắn hạn từ state sẵn có. Tư thế ngoài miền upright bị đánh dấu. Phép kiểm tra |a| có thể bỏ sót gia tốc động có độ lớn tổng gần 1 g.

**setBaseline(frame)** chụp output đã sẵn sàng và **clearBaseline()** xóa tham chiếu. **ready** áp dụng cho nhánh mặc định. Dashboard vẫn xem được raw khi các nhánh hợp nhất chưa sẵn sàng.
