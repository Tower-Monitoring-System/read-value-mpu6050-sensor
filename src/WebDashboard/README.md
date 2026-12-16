# WebDashboard

**WebDashboard** phục vụ HTML, CSS và JavaScript nhúng, giao diện responsive với biểu đồ Canvas. **GET /api/snapshot** đọc snapshot mới nhất, đánh dấu hết hạn sau 400 ms và mã hóa dữ liệu không hợp lệ thành JSON null. **POST /api/control** chuyển lệnh sang runtime qua queue và trả ticket.

Trình duyệt poll khoảng 8 Hz và giữ tối đa 480 điểm trong RAM. Lệnh dừng hoặc reset chart chỉ tác động dữ liệu của tab. Lựa chọn chế độ đổi stage hiển thị. Thay đổi DLPF cấu hình lại phần cứng. Nhánh cảnh báo dùng pipeline mặc định.
