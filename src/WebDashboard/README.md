# WebDashboard

**WebDashboard** phục vụ HTML, CSS và JavaScript nhúng. **GET /api/snapshot** đánh dấu snapshot hết hạn sau 400 ms. Từng phần tử **stages** có ID, tên, X/Y/Z trong **value**, timestamp, sample count, valid, state, reason và continuity để ngắt đồ thị qua gián đoạn. Giá trị không hợp lệ là JSON null.

**POST /api/control** trả 202 cùng ID khi đã vào queue. **GET /api/command?id=…** cho biết đang chờ, đã áp dụng, bị từ chối hoặc hết hạn. Kết quả có lý do và trạng thái cập nhật. Firmware giữ 16 biên nhận gần nhất.

Trình duyệt poll khoảng 8 Hz và giữ tối đa 960 khung cho mọi stage. Dừng hoặc xóa chart chỉ tác động tab hiện tại. Accuracy Test hiển thị số mẫu hợp lệ và các chỉ số trên một stage cố định, giữ kết quả đủ metadata để tải JSON sau khi hoàn tất.
