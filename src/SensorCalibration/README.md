# SensorCalibration

**start()**, **update()**, **cancel()** cho phép hiệu chuẩn gyro trên luồng mẫu 50 Hz. **update()** trả về true một lần khi hoàn tất. Kiểm tra biên độ gyro, |a| gần 1 g và độ lệch chuẩn từng trục theo cửa sổ 50 mẫu lẫn toàn phiên. Cần 2.000 mẫu liên tiếp, tương đương khoảng 40 giây đứng yên, trong phiên tối đa 120 giây. IMU khó phân biệt chuyển động quay chậm đều với lệch zero-rate. Cố định gá trong suốt hiệu chuẩn.

**AccelCalibration::apply()** dùng **(raw − offset) × scale** từng trục. **setAccelerometer()** nhận bộ hệ số đã đo và kiểm tra miền hợp lý. Thư viện giữ factory trim của MPU6050, tách hệ số hiệu chuẩn khỏi tư thế gá và baseline kết cấu. Khi load NVS, xác nhận gyro bằng phép đo tĩnh mới cho mỗi phiên boot. Chỉ gọi **readCalibration()** và **writeCalibration()** ở luồng ngoài đường lấy mẫu.
