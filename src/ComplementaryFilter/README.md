# ComplementaryFilter

Dùng một đối tượng cho mỗi trục. **update(accelAngleDeg, gyroDps, dtSeconds)** khởi tạo từ góc gia tốc hợp lệ rồi hợp nhất trên khoảng thời gian đo được. **configure(alpha)** cho phép đặt hệ số từ 0 đến dưới 1. Dùng nhánh sai số góc ngắn qua biên ±180°. Gia tốc không đáng tin cậy có thể được biểu diễn bằng NaN để chỉ dự đoán gyro sau khi khởi tạo.

Pipeline cấp tốc độ góc đã trừ bias, đồng thời quyết định khi nào bỏ phần tích phân hoặc reset do mất mẫu. Phương trình lấy trực tiếp ωx/ωy như bài báo, phù hợp phép đo nghiêng chậm quanh tư thế đứng. Chuyển động đa trục lớn làm tăng sai số do tốc độ góc thân và tốc độ thay đổi Euler khác nhau.
