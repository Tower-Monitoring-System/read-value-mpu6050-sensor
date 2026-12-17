# ComplementaryFilter

**update(accelerationDirection, gyroDps, dtSeconds)** khởi tạo hướng trọng lực đơn vị từ gia tốc hợp lệ. Sau đó dự đoán bằng phép quay ngược với tốc độ góc thân trong thời gian thực đã quan sát, rồi hiệu chỉnh hướng về phía gia tốc theo trọng số `1 − α`. Dùng vector 0 để yêu cầu chỉ dự đoán gyro sau khi đã khởi tạo.

Pipeline cấp tốc độ đã trừ bias và đổi trục. Phép quay dùng quaternion gia số trên vector trọng lực, vì ở pitch ±90° đạo hàm Euler roll không xác định. Khi thiếu mẫu, pipeline bỏ phần tích phân chưa quan sát. Hướng trọng lực chỉ mô tả hai bậc tự do.
