# InclinationPipeline

**update(sample, calibration, selected)** trả bảy nhánh trên cùng khung. Mỗi nhánh lưu hướng trọng lực đơn vị và các góc chiếu từ hướng đó. **selected** chỉ chọn số đo tương đối để hiển thị. Raw, Calibrated, Kalman Standalone và Moving Average dùng gia tốc độc lập. Hybrid Final lấy trung bình vector sau Complementary + Kalman rồi chuẩn hóa. Nếu tổng vector gần triệt tiêu, nhánh chờ một cửa sổ có hướng rõ.

Hiệu chỉnh offset/scale/bias trong hệ trục cảm biến rồi đổi sang hệ công trình bằng phép hoán vị trục có dấu, tay phải. Raw bỏ qua offset/scale. Pitch và Z khả dụng ở tư thế kỳ dị của roll. Sau gap ngắn firmware bỏ phần tích phân bị mất và tích lũy lại hai nhánh Moving Average. Sau gap dài, các bộ lọc khởi tạo lại từ trọng lực hợp lệ. Thay đổi cấu hình lọc đặt lại trạng thái và vô hiệu hóa baseline của các nhánh chịu ảnh hưởng.

**startBaseline(frame, nowUs, stage, accelFallback)** bắt đầu phiên chụp tối đa 15 giây. **setBaseline(frame, stage, accelFallback)** dùng thời gian của khung gần nhất. Baseline được ghi sau 250 khung tĩnh hợp lệ chung của các nhánh tham gia. Mỗi nhánh cộng các vector đơn vị, chuẩn hóa vector trung bình và tính các góc tham chiếu từ vector đó. Hủy hoặc timeout giữ lại kết quả đã ghi trước đó.

**Baseline::relative()** dùng góc của đúng nhánh và tính Z từ tích có hướng và tích vô hướng giữa hai vector trọng lực. Hiển thị, Accuracy Test và cảnh báo Hybrid Final dùng chung phép tính này.
