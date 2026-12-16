# InclinationPipeline

**update(sample, calibration, stage)** trả về các góc đối chứng đồng thời. Các stage Raw và Calibrated xuất từ gia tốc. Standalone Kalman lọc góc không gian từ gia tốc đã hiệu chuẩn. Nhánh chuẩn hợp nhất roll/pitch, tái tạo vector trọng lực, tính spatial tilt, lọc Kalman và lấy Moving Average. **PaperApproximation** giữ góc và ghép gyro X/Y theo công thức (4)–(7), sau đó dùng xấp xỉ (8). Median và bù nhiệt có trạng thái riêng và chỉ xử lý khi được chọn.

Mẫu lỗi giữ output trống và xóa cửa sổ trung bình. Mất mẫu ngắn bỏ tích phân trong khoảng thiếu. Sau gap lớn hơn 55 ms, pipeline khởi tạo lại từ trọng lực hợp lệ. Nếu |a| lệch quá 0,10 g khỏi 1 g, chỉ có thể xuất gyro prediction ngắn hạn từ state sẵn có. Tư thế ngoài miền upright bị đánh dấu. Phép kiểm tra |a| có thể bỏ sót gia tốc động có độ lớn tổng gần 1 g.

**setBaseline(frame)** chụp output đã sẵn sàng và **clearBaseline()** xóa tham chiếu. **ready** áp dụng cho nhánh mặc định. Dashboard vẫn xem được raw khi các nhánh hợp nhất chưa sẵn sàng.
