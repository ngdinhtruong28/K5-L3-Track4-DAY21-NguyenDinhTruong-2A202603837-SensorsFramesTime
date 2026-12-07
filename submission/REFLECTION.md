# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách phát hiện |
|---|---|---|
| Copilot / trợ lý AI | Đọc yêu cầu lab, triển khai các hàm CP1–CP5, hoàn thiện báo cáo và kiểm tra lỗi | Không giữ lại gợi ý mã sai nào. Đối chiếu bằng `python run.py test`, `python run.py all`, `python evaluate.py` và kiểm tra các số đo khớp với JSON sinh ra. |

Kết quả đã kiểm chứng: hiệu chỉnh extrinsics giảm RMS tái chiếu từ 20.484 px xuống 0.076 px; bộ test công khai đạt 50 passed, 1 skipped và điểm D chấm thử đạt 70/70. Có thể kiểm tra lại bằng các lệnh trên và đối chiếu `results/cp4_extrinsics.json`, `results/score_public.json`.

## Việc tốn nhiều thời gian nhất

Phân biệt sai lệch extrinsics với sai lệch thời gian: cả hai đều làm điểm LiDAR lệch khỏi ảnh khi robot chạy. So sánh cọc ở nhiều khoảng cách trong S0 và cost theo τ trên S1–S3 giúp tách hai nguyên nhân.

## Một điều sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp đo thực tế của camera và LiDAR, đặc biệt phân biệt thời điểm đo với thời điểm driver nhận dữ liệu; sau đó xác nhận bằng một đoạn chạy thẳng và một đoạn quay có pose odometry đồng bộ.
