# MovingAverageFilter

**update(value)** dùng bộ đệm vòng cố định và running sum với chi phí O(1). Mặc định cửa sổ 10 mẫu, có thể đặt kích thước từ 1 tới dung lượng khai báo trong Config. Dùng double cho tổng tích lũy. API có giá trị trung gian theo số mẫu thực đã nhận. Pipeline chỉ công bố kết quả cuối khi **ready()** và xóa cửa sổ khi chuỗi bị gián đoạn.
