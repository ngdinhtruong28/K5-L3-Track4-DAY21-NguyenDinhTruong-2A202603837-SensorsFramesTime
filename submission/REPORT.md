# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

MSHV: `2A202603837`. Các số đo dưới đây lấy từ log riêng trong `data/my_log/` và các tệp JSON do `python run.py all` sinh.

## 1. Dự đoán

Ghi chú: mục dự đoán này được hoàn thiện trong quá trình làm lab; không có bản ghi dự đoán được lưu trước khi bắt đầu viết mã.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Extrinsics LiDAR–robot bị sai: có thể gồm góc quay quanh trục đứng và độ dịch ngang. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Sai timestamp giữa lúc LiDAR đo và lúc ảnh được chụp; khi robot chuyển động hai phép đo ứng với hai pose khác nhau. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến tạo Δu xấp xỉ tỉ lệ 1/Z, nên tác động giảm khi vật ở xa; lệch xoay gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do thời gian: độ dịch xấp xỉ v·Δτ, nên tăng theo vận tốc; S1 nhanh gấp đôi S2 thì độ dịch gần gấp đôi. |
| 5 | Đoạn nào đo độ lệch thời gian rõ nhất? | S3 quay tại chỗ, vì chuyển động góc làm sai khác chiếu ảnh nhạy rõ với τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất? | Encoder, vì tích phân gia tốc IMU trôi theo thời gian và giữ GNSS cuối bỏ qua toàn bộ quãng đường. |

## 2. Cảm biến (CP1)

Số liệu từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 khi có ảnh (ms) |
|---|---:|---|---:|
| Camera | 30.002 | 7.741 s, 66.411 ms; 12.740 s, 66.991 ms | — |
| LiDAR | 9.999 | Không có | 95.328 |
| Odom | 100.000 | Không có | 9.856 |
| GNSS | 10.000 | 11.950 s, 3.100 s | 2052.354 |

Sau 30 s mất GNSS, sai số vị trí là IMU **30.324 m**, encoder **0.667 m**, giữ mẫu GNSS cuối **45.000 m**. Bias gia tốc không đổi b tạo sai số vận tốc b·t và sai số vị trí xấp xỉ ½b·t², nên sai số vị trí tăng theo bình phương thời gian.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch trung bình khoảng **20.484 px** | Extrinsics có cả lệch xoay và tịnh tiến ngang | So Δu ở cọc gần/xa: phần 1/Z giảm theo khoảng cách, phần gần hằng số là lệch xoay | Cọc 5.674 m: Δu = 24.127 px; cọc 29.627 m: 18.668 px. Ước lượng θ = **1.237°**, d = **3.769 cm**; RMS trước/sau hiệu chỉnh = **20.484/0.076 px** | Hiệu chuẩn lại extrinsics và xác nhận bằng RMS tái chiếu | Calib `T_B_L`; theo quy ước lab giữ `T_B_C` cố định |
| Khi chạy: lệch khoảng **0.198 m** ở S1 khi dùng τ = 0 | Sai lệch timestamp LiDAR (τ) | So độ dịch thế giới giữa S1 và S2, kiểm tra tỉ lệ theo vận tốc và cực tiểu cost ở các đoạn chuyển động | τ = **132 ms**; ở τ = 0, Δx S1/S2 = **0.198/0.100 m**, tỉ lệ **1.98**; sau hiệu chỉnh τ, còn **0.0005/0.0015 m** | Đồng bộ timestamp đo, nội suy pose đúng thời điểm và đánh giá lại trên S1–S3 | Driver gắn timestamp LiDAR và bước ghép/nội suy thời gian |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Dữ liệu chỉ quan sát phép biến đổi tương đối giữa LiDAR và camera, tức ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nếu thay đổi đồng thời hai extrinsics theo cách giữ nguyên phép biến đổi tương đối thì các phép chiếu vẫn như cũ; do đó không thể quy lỗi riêng cho ᴮT_L hay ᴮT_C nếu không có mốc chuẩn ngoài. Lab chọn quy ước giữ ᴮT_C và sửa ᴮT_L.
2. Cost S0 gần như phẳng theo τ: RMS trên lưới từ khoảng **0.860 đến 0.960 px**, vì robot đứng yên nên đổi timestamp gần như không đổi pose. S2 có độ nhạy thấp hơn (cost nhỏ nhất **0.901 px tại 144 ms**); S1 có cực tiểu **1.016 px tại 130 ms**. S3 cho đáy rõ hơn và cùng tổng cost đạt cực tiểu **1.108 px / 1.011 px tại 132 ms**. Điều này phù hợp với quay tại chỗ tạo thay đổi pixel rõ khi τ thay đổi. (Các đường S0–S3 nằm trong `results/cp5_time.json` và hình cost.)
3. Log đứng yên giúp đo sai lệch hình học tương đối nhưng không xác định được τ, vì không có thay đổi pose theo thời gian. Hiệu chuẩn sau va chạm nên có đoạn đứng yên để ước lượng extrinsics, chạy thẳng ở ít nhất hai vận tốc để kiểm tra dịch chuyển theo v, và quay để ràng buộc τ rõ hơn.
4. Với calib ban đầu, τ = **114 ms**; sau hiệu chỉnh extrinsics, τ = **132 ms**, nên `tau_initial_calib_ms - tau_ms` = **−18 ms**. Sai lệch hình học ban đầu bị gộp vào sai số chiếu ở các đoạn chuyển động, làm lệch ước lượng thời gian; sửa calib giảm phần sai số đó. S0 vẫn ít thông tin về τ.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng trước khi sửa | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Pixel (720, 400) không ra tọa độ chuẩn hoá (0.1, 0.05) với ảnh 1280×720 | Đổi nhầm cx và cy giữa hàng 0 và hàng 1 của K | Dùng `cx = K[0,2]`, `cy = K[1,2]` |
| B2 `frames.chain` | `chain(A, B)` khác `A @ B` | Nhân ma trận đảo thứ tự | Tích luỹ từ trái sang phải: `out = out @ T` |
| B3 `frames.R_B_from_C` | Trục x_C cho y_B sai dấu; điểm ví dụ không ra (10, −1, −0.5) | Sai dấu quy ước `y_B = −x_C` | Sửa hàng thứ hai thành `[−1, 0, 0]` |
| B4 `timing.camera_time` | Timestamp camera bị trễ 30 ms khi ghép cặp | Dùng thời điểm nhận `t_recv` thay vì thời điểm đo `t_meas` | Ghép theo `t_meas` |

## 6. Đối chiếu dự đoán

1. **Đúng:** khi đứng yên RMS ban đầu là 20.484 px; fit cho θ = 1.237° và d = 3.769 cm. Sửa extrinsics giảm RMS còn 0.076 px.
2. **Đúng:** τ ước lượng là 132 ms; với τ = 0, S1 lệch 0.198 m và S2 lệch 0.100 m.
3. **Đúng:** Δu giảm từ 24.127 px ở Z = 5.674 m xuống 18.668 px ở Z = 29.627 m; phần còn lại gần hằng số phù hợp với lệch xoay.
4. **Đúng:** tốc độ S1/S2 là 1.500/0.750 m/s, và độ dịch tại τ = 0 có tỉ lệ 1.98.
5. **Đúng:** cost tổng và cost S3 thấp nhất tại 132 ms; đường S3 nhạy hơn đường S0 gần phẳng.
6. **Đúng:** encoder sai 0.667 m, thấp hơn IMU 30.324 m và giữ GNSS cuối 45.000 m trong bài thử 30 s.

## 7. Deskew

RMS khoảng cách điểm tường tới đường thẳng trước/sau deskew là **0.1404/0.0166 m** (`results/cp5_deskew.json`). Deskew bù chuyển động của robot trong một vòng quét bằng cách quy các điểm về pose tại t0; nó không sửa extrinsics sai, timestamp sai giữa các cảm biến hay chuyển động/vật thể trong cảnh.

## 8. Giới hạn

Đây là log mô phỏng với cọc/tường tĩnh và nhãn điểm đã có sẵn; không có lỗi phân đoạn vật thể cần giải quyết. Odom được coi gần như chuẩn, trong khi robot thật có thể có rung, trượt bánh, nhiễu và trễ biến thiên, rolling shutter, che khuất, hiệu chuẩn camera chưa hoàn hảo và vật thể chuyển động. Vì vậy các xu hướng hình học và thời gian trong bài là hữu ích để chẩn đoán, nhưng độ chính xác số và kết luận về cảm biến cần được kiểm tra lại trên dữ liệu robot thật.
