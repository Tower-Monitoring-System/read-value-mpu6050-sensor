# InclinationPipeline

**update(sample, calibration, selected)** trả bảy nhánh trên cùng khung và trạng thái riêng cho mỗi nhánh. **selected** chỉ chọn số đo tương đối để hiển thị. Raw, Calibrated, Kalman Standalone và Moving Average dùng thành phần gia tốc độc lập. Moving Average dùng bộ đệm vòng chạy trên Calibrated. Hybrid Final dùng một bộ đệm vòng riêng sau Complementary + Kalman.

Hiệu chỉnh offset/scale/bias trong hệ trục cảm biến rồi đổi sang hệ công trình bằng một phép hoán vị trục có dấu, tay phải. Raw bỏ qua offset/scale. Góc Z từ hình học vector trọng lực, riêng các nhánh Kalman lọc Z vô hướng. Roll/pitch tiếp tục là hai góc độc lập. Sau gap ngắn firmware bỏ phần tích phân bị mất. Sau gap dài hoặc tư thế ngoài miền, fusion khởi tạo lại từ trọng lực hợp lệ.

**setBaseline(frame, stage, accelFallback)** cần khung ổn định và nguồn sẵn sàng. Lưu góc, vector và nguồn baseline. Dùng tích có hướng và tích vô hướng để tính góc giữa hướng hiện tại và vector đã lưu.
