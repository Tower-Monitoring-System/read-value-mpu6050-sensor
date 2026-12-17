# TiltCalculator

**fromGravity()** dùng roll = atan2(Ay, Az), pitch = atan2(−Ax, hypot(Ay, Az)) và spatial tilt = atan2(hypot(Ax, Ay), Az). Định nghĩa +Z thẳng đứng, dùng độ ở biên API. Roll không xác định khi vector song song trục X. Vector rỗng hoặc vô hạn cho giá trị không hợp lệ.

**gravityVector()** dựng hướng trọng lực từ roll và pitch. **fromAxes()** dùng hướng này để tính Z tuyệt đối với phương +Z sau khi lọc X/Y. **separation()** tính atan2 của độ lớn tích có hướng và tích vô hướng bằng double để giữ độ chính xác ở góc nhỏ. Baseline tương đối dùng phép tính này với vector trọng lực của cùng nhánh lọc. MPU6050 6 trục không quan sát được yaw tuyệt đối.

**paperAxes()** trả hai góc theo thành phần Ax/Ay trong phương trình (4) và (5) của bản thảo. Hai trường roll/pitch trong kết quả hàm này chứa X/Y của bài báo.
