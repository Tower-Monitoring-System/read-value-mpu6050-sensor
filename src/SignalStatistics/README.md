# SignalStatistics

**add(value, seconds, reference)** nhận mẫu hữu hạn. Welford tính mean, SD mẫu và RMS. Min/max và peak-to-peak được cập nhật trực tuyến. Hồi quy theo thời gian cho xu hướng °/giờ, có ý nghĩa drift khi giữ tư thế cố định. MAE và RMSE chỉ được tính với cặp có tham chiếu hữu hạn.

**JitterHistogram** trả biên trên của bin 100 µs của |jitter| tại percentile yêu cầu. Nếu percentile nằm trong bin tràn từ 20 ms trở lên, báo tối đa quan sát được. Phần mềm báo percentile xấp xỉ với độ phân giải bin.
