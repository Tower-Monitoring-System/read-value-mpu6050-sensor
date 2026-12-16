# WebDashboard

**WebDashboard** phục vụ HTML, CSS và JavaScript nhúng. **GET /api/snapshot** đánh dấu snapshot hết hạn sau 400 ms. Từng phần tử **stages** có ID, tên, X/Y/Z trong **value**, timestamp, sample count, valid, state, reason và continuity để ngắt đồ thị qua gián đoạn. Giá trị không hợp lệ là JSON null.

**POST /api/control** trả 202 cùng ID khi đã vào queue. **GET /api/command?id=…** cho biết đang chờ, đã áp dụng, bị từ chối hoặc hết hạn. Kết quả có lý do và trạng thái cập nhật. Firmware giữ 16 biên nhận gần nhất.

Trình duyệt poll khoảng 8 Hz và giữ tối đa 960 khung cho mọi stage. Dừng hoặc xóa chart chỉ tác động tab hiện tại. Accuracy Test hiển thị số mẫu hợp lệ và các chỉ số trên một stage cố định, giữ kết quả đủ metadata để tải JSON sau khi hoàn tất.

Các lệnh cũ tự chọn Relative khi có baseline hoặc Absolute khi chưa có. API nhận thêm chế độ và tùy chọn tư thế đầu độc lập của TOPCON theo cú pháp **reference-start X Y seconds Z [auto|absolute|relative] [originRoll originPitch]**. Dùng **nan** cho trục chưa có chuẩn và **auto** ở trường Z để suy ra khi đủ hình học. Ví dụ **reference-start 0.5 0 60 auto relative -1.5 25** dùng roll/pitch ban đầu TOPCON là −1,5° và 25°. Lệnh **reference-no-angle 30|60 [mode]** chạy thống kê độ ổn định.

Lệnh **baseline** hoặc **baseline-accel** trả biên nhận khi bắt đầu chụp. Theo dõi **baselineCapture** trong snapshot để biết khi firmware đã lưu. **baseline-cancel** hủy phần đang tích lũy. JSON phiên Accuracy chứa chế độ đã cố định, thông tin baseline và bit tham gia được phản ánh qua số mẫu theo từng nhánh.
