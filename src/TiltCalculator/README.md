# TiltCalculator

**fromGravity()** dùng roll = atan2(Ay, Az), pitch = atan2(−Ax, hypot(Ay, Az)) và spatial tilt = atan2(hypot(Ax, Ay), Az). Định nghĩa +Z thẳng đứng, dùng độ ở biên API. Roll không xác định khi vector song song trục X. Vector rỗng hoặc vô hạn cho giá trị không hợp lệ.

**gravityVector()** dựng hướng trọng lực từ roll và pitch, kể cả tại cực pitch ±90° nơi hướng chỉ phụ thuộc vào dấu pitch. **fromGravity()** trả roll là NaN khi độ dài hình chiếu YZ của vector đơn vị ≤ 0,0001. Pitch và Z vẫn hữu hạn. **separation()** tính `atan2(|g₀ × g|, g₀ · g)` bằng double, ổn định tới hai đầu miền 0–180°. Baseline tương đối dùng phép tính này với vector của cùng nhánh.

**rotateGravity()** áp dụng phép quay quaternion gia số sinh từ gyro, còn **blendDirections()** tiến theo cung ngắn nhất trên mặt cầu. Với hai hướng đối cực, phép nội suy chọn một trục vuông góc để cập nhật vẫn tiến về số đo.

**paperAxes()** trả hai góc theo thành phần Ax/Ay trong phương trình (4) và (5) của bản thảo. Hai trường roll/pitch trong kết quả hàm này chứa X/Y của bài báo.
