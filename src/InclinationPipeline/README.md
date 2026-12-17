# InclinationPipeline

**update(sample, calibration, selected)** trả bảy nhánh trên cùng khung và trạng thái riêng cho mỗi nhánh. **selected** chỉ chọn số đo tương đối để hiển thị. Raw, Calibrated, Kalman Standalone và Moving Average dùng gia tốc độc lập. Moving Average chạy trên X/Y/Z của Calibrated. Hybrid Final dùng hai cửa sổ độc lập sau Roll/Pitch của Complementary + Kalman và công bố dữ liệu khi cả hai cửa sổ đầy.

Hiệu chỉnh offset/scale/bias trong hệ trục cảm biến rồi đổi sang hệ công trình bằng một phép hoán vị trục có dấu, tay phải. Raw bỏ qua offset/scale. Cả ba nhánh qua Kalman tính Z bằng **TiltCalculator::fromAxes()** sau bước lọc X/Y cuối cùng. Sau gap ngắn firmware bỏ phần tích phân bị mất và tích lũy lại hai cửa sổ Hybrid Final. Sau gap dài, các bộ lọc khởi tạo lại từ trọng lực hợp lệ. Thay đổi cấu hình lọc đặt lại trạng thái và vô hiệu hóa baseline của các nhánh chịu ảnh hưởng.

**startBaseline(frame, nowUs, stage, accelFallback)** bắt đầu phiên chụp tối đa 15 giây. **setBaseline(frame, stage, accelFallback)** dùng thời gian của khung gần nhất và giữ hành vi trả kết quả chấp nhận lệnh. Baseline chỉ được ghi sau 250 khung chung hợp lệ của các nhánh tham gia. Mỗi nhánh lưu trung bình roll đã unwrap, pitch, tilt tuyệt đối và vector trọng lực trung bình đã chuẩn hóa. Ghi đè baseline một lần sau khi toàn bộ tập kết quả hợp lệ. Hủy hoặc timeout giữ lại kết quả đã ghi trước đó.

**Baseline::relative()** dùng góc của đúng nhánh và tính Z từ tích có hướng và tích vô hướng giữa hai vector trọng lực. Hiển thị, Accuracy Test và cảnh báo Hybrid Final dùng chung phép tính này.
