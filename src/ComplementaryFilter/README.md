# ComplementaryFilter

Dùng một đối tượng cho mỗi trục. **update(accelAngleDeg, gyroDps, dtSeconds)** khởi tạo từ góc gia tốc hợp lệ rồi hợp nhất trên khoảng thời gian đo được. **configure(alpha)** cho phép đặt hệ số từ 0 đến dưới 1. Dùng nhánh sai số góc ngắn qua biên ±180°. Gia tốc không đáng tin cậy có thể được biểu diễn bằng NaN để chỉ dự đoán gyro sau khi khởi tạo.

Pipeline cấp tốc độ góc đã trừ bias, chuyển tốc độ quay thân sang đạo hàm Euler roll/pitch và quyết định khi nào bỏ tích phân hoặc reset do mất mẫu. Nhánh Paper Small-angle giữ cách ghép ωx/ωy và hai góc phương trong bài báo để đối chứng gần tư thế đứng.
