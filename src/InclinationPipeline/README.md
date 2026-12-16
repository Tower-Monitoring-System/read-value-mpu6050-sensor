# InclinationPipeline

**update(sample, calibration, selected)** trả bảy nhánh trên cùng khung và trạng thái riêng cho mỗi nhánh. **selected** chỉ chọn số đo tương đối để hiển thị. Raw, Calibrated, Kalman Standalone và Moving Average dùng thành phần gia tốc độc lập. Moving Average dùng bộ đệm vòng chạy trên Calibrated. Hybrid Final dùng một bộ đệm vòng riêng sau Complementary + Kalman.

Hiệu chỉnh offset/scale/bias trong hệ trục cảm biến rồi đổi sang hệ công trình bằng một phép hoán vị trục có dấu, tay phải. Raw bỏ qua offset/scale. Góc Z từ hình học vector trọng lực, riêng các nhánh Kalman lọc Z vô hướng. Roll/pitch tiếp tục là hai góc độc lập. Sau gap ngắn firmware bỏ phần tích phân bị mất. Sau gap dài hoặc tư thế ngoài miền, fusion khởi tạo lại từ trọng lực hợp lệ.

**startBaseline(frame, nowUs, stage, accelFallback)** bắt đầu phiên chụp tối đa 15 giây. **setBaseline(frame, stage, accelFallback)** dùng thời gian của khung gần nhất và giữ hành vi trả kết quả chấp nhận lệnh. Baseline chỉ được ghi sau 250 khung chung hợp lệ của các nhánh tham gia. Mỗi nhánh lưu trung bình roll đã unwrap, pitch, tilt tuyệt đối và vector trọng lực trung bình đã chuẩn hóa. Ghi đè baseline một lần sau khi toàn bộ tập kết quả hợp lệ. Hủy hoặc timeout giữ lại kết quả đã ghi trước đó.

**Baseline::relative()** dùng góc của đúng nhánh và tính Z từ tích có hướng và tích vô hướng giữa hai vector trọng lực. Đường hiển thị và Accuracy Test dùng chung hàm này.
