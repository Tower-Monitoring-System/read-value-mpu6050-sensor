# MovingAverageFilter

**update(value)** dùng bộ đệm vòng cố định và running sum với chi phí O(1). Mặc định cửa sổ 10 mẫu, có thể đặt kích thước từ 1 tới dung lượng khai báo trong Config. Dùng double cho tổng tích lũy. API có giá trị trung gian theo số mẫu thực đã nhận. Pipeline chỉ công bố kết quả cuối khi **ready()** và xóa cửa sổ khi chuỗi bị gián đoạn.

Moving Average và Hybrid Final mỗi nhánh dùng ba cửa sổ cho ba thành phần của vector trọng lực đầu vào. Pipeline chuẩn hóa vector trung bình có hướng rõ rồi mới tính các góc. Cách này giữ được hướng đúng khi roll đi qua biên ±180°.
