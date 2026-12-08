# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Phạm Cát Tân  ·  MSSV: 2A202603678  ·  Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, `src/robot/results/*.csv` và `src/robot/results/ground_choice.json`. Sai số chiếu ngược–chiếu xuôi (`roundtrip_max_error_m`) trên ảnh render seed 0 (69.870 pixel hợp lệ) đạt `0.0000` m.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503 m, `xyz_p95_m` = 0.6909 m (predictor `noisy`).

- **Sai số 3D với 95% điểm:** Với 95% điểm 3D được chiếu ngược từ ảnh depth sau căn chỉnh, robot sai tối đa **0.6909 m** (~69,1 cm), gấp khoảng 4,6 lần sai số trung vị (`0.1503 m`). Khi lập kế hoạch tránh va chạm, robot phải dựa vào biên đuôi `xyz_p95_m` (thường tập trung ở các điểm xa hoặc rìa vật) thay vì trung vị.
- **Vì sao phải nhân median khi chấm:** Một ảnh RGB đơn không chứa thông tin thang đo tuyệt đối (scale ambiguity); predictor `noisy` mô phỏng độ sâu bị lệch tỉ lệ toàn cục (`×0.8`) cộng nhiễu 5%. Nhân với `scale = median(gt) / median(pred) = 1.2671` (gần bằng `1/0.8 = 1.25`) giúp loại bỏ độ lệch tỉ lệ toàn cục để đo đúng chất lượng hình học tương đối: AbsRel giảm từ `0.2000` xuống `0.0419`, RMSE giảm từ `1.1610 m` xuống `0.2994 m`, và δ1 tăng từ `0.4993` lên `1.0000` (`0.999971`).
- **Vì sao số sau median scaling không phải độ chính xác khi chạy thật:** Phép nhân median sử dụng toàn bộ ảnh depth nhãn thật (`gt`) của từng khung để tính hệ số `scale` tối ưu (oracle), điều mà robot hoàn toàn không có khi vận hành ngoài thực tế. Nếu không có cảm biến neo tỉ lệ tuyệt đối (LiDAR, stereo, odometry) hoặc mô hình metric đã hiệu chuẩn tốt, sai số thực tế của robot sẽ tương ứng với hàng `none` (AbsRel `0.2000`, RMSE `1.1610 m`) chứ không phải hàng `median`.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

- **Vì sao `lsq_disparity` tốt hơn hẳn:** Các mô hình depth tương đối (như MiDaS hay Depth Anything V2 bản relative, được mô phỏng bởi `relative` với dạng `a/depth + b`, `a = 3.0, b = 0.2`) được huấn luyện với hàm mất mát bất biến theo tỉ lệ và độ dời trong **không gian disparity (nghịch đảo độ sâu)**. Đầu ra của chúng chỉ đúng tới một phép biến đổi affine `s·pred + t ≈ 1/gt`. Phép biến đổi này là phi tuyến trong không gian depth (`1/(s·pred + t)` không thể viết thành `α·(1/pred) + β`). Do đó, `median` (chỉ nhân 1 hệ số tỉ lệ lên `1/pred`, bỏ qua độ dời `b`) để lại sai số hệ thống lớn (AbsRel `0.1222`), `lsq_depth` khớp tuyến tính trong không gian depth vẫn lệch phi tuyến (AbsRel `0.0786`, δ1 giảm xuống `0.9241`). Ngược lại, `lsq_disparity` khớp trực tiếp trên `1/gt` (`scale = 0.3297 ≈ 1/3`, `shift = -0.0635 ≈ -0.2/3`), khôi phục đúng quan hệ sinh dữ liệu nên đưa AbsRel xuống `0.0397`, RMSE xuống `0.2804 m`, δ1 đạt `1.0000` (`0.999971`), và `xyz_p95_m` đạt `0.6856 m`.
- **Mô hình metric cần căn chỉnh thế nào:** Mô hình metric (ví dụ Depth Anything V2 Metric) xuất trực tiếp độ sâu theo mét nên cần đánh giá và báo cáo trước hết hàng `none` (không căn chỉnh) để phản ánh độ chính xác khi triển khai thật. Nếu mô hình chỉ bị lệch thang đo toàn cục nhẹ (ví dụ do khác tiêu cự hoặc miền cảnh), chỉ cần `median` scaling (1 tham số tỉ lệ trên depth) là đủ, không cần khớp affine 2 tham số trong không gian disparity.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình trên seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 | 0.0399 | 0.6944 |

- **Mật độ thấp nhất chấp nhận được:** Trên dữ liệu mô phỏng này, mức mật độ thấp nhất được thử là **1.88%** (mỗi 24 hàng, mỗi 2 cột, ~1.440 pixel neo/khung) đã hoàn toàn chấp nhận được: AbsRel chỉ tăng `0.0001`–`0.0002` (từ `0.0397` lên `0.0399`) và `xyz_p95_m` gần như không đổi (`0.6929 m` vs `0.6944 m`). Lý do là bài toán căn chỉnh chỉ cần ước lượng đúng 2 tham số toàn cục `(s, t)` từ hơn một nghìn điểm mẫu phân bố đều.
- **Vì sao kết luận có thể không giữ trên dữ liệu thật:** Trong mô phỏng, điểm neo trải đều khắp trường nhìn và nhiễu là độc lập từng pixel (i.i.d.) quanh mô hình affine chính xác. Trên robot thật, (1) tia LiDAR tập trung thành vài vòng quét ngang hẹp và bị thiếu trên bề mặt tối/kính hoặc góc cao, dễ gây thiếu đa dạng độ sâu để ràng buộc cả `s` và `t`; (2) sai số của mô hình học sâu có tương quan không gian theo vùng/vật thể chứ không i.i.d.; (3) sai lệch đồng bộ thời gian và hiệu chuẩn ngoại tham (extrinsic) giữa LiDAR–camera sinh ra nhiều điểm ngoại lai tại biên vật thể, khiến hồi quy bình phương tối thiểu thường (OLS) dễ bị kéo lệch khi mật độ điểm neo quá thấp nếu không có lọc ngoại lai (RANSAC/Huber).

## 3. Ngưỡng mặt đường

Trung bình trên tập tuning (seed 0–4, `results/sweep.csv`):

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

- **Nhận xét đánh đổi:** Vì mặt đường tổng hợp hơi dốc và hơi cong, một mặt phẳng RANSAC duy nhất luôn có sai lệch độ cao nhất định ở các vùng xa tâm. Khi tăng `threshold` từ `0.10` lên `0.30 m`, dải inlier `|n·p + d| ≤ threshold` rộng ra nên `ground_recall` tăng từ `0.9665` lên `0.9999`, xóa gần hết các mảng mặt đường sót (giảm mạnh cụm giả ở bước DBSCAN). Ngược lại, dải mặt đường dày hơn sẽ ăn lẹm vào phần chân ô tô/người (`object_points_lost` tăng gần 5 lần từ `0.0270` lên `0.1291`) và đặc biệt **xóa sổ chướng ngại vật thấp** cao `0.20–0.35 m`: `low_obstacle_points_lost` tăng vọt từ `0.2286` (ở `0.10 m`) lên `0.4390` (`0.15 m`), `0.5866` (`0.20 m`) và chạm `0.9798` ở `0.30 m` (gần 98% điểm vật thấp bị coi là mặt đường và bị xóa trước khi gom cụm).
- **Ngưỡng chấp nhận được cho robot phải tránh vật thấp:** Ngưỡng **`0.30 m` không chấp nhận được** vì làm robot gần như mù hoàn toàn với vật thấp. Nếu ưu tiên tối đa bảo toàn chướng ngại vật thấp (và có hậu xử lý lọc cụm mặt đường), nên chọn **`0.15 m`** (giữ được `56.1%` điểm vật thấp, `object_points_lost = 0.0505`); còn với pipeline RANSAC phẳng đơn giản cần cân bằng giữa sạch mặt đường (`ground_recall = 0.9957`) và vẫn giữ lại trên `41%` điểm vật thấp để tránh va chạm, **`0.20 m`** là ngưỡng cao nhất có thể chấp nhận.

## 4. DBSCAN và box

- **Số box mỗi khung so với số box nhãn:** Trên seed giữ lại 5–9 ở cấu hình mặc định (`threshold = 0.15, eps = 0.6`), pipeline sinh trung bình **38.2 box/khung** so với chỉ **9.2 box nhãn/khung** (nhiều gấp ~4,15 lần), làm Precision chỉ đạt `0.1937` dù Recall đạt `0.8043` (`mean_iou = 0.4851`). Trên seed tuning 0–4, cấu hình mặc định sinh **41.8 box/khung** (và lên tới **82.2 box/khung** ở `threshold = 0.10, eps = 0.6`). Ngay cả ở cấu hình chọn `0.20 / 0.8`, số box trên seed 5–9 vẫn là **20.8 box/khung** so với **9.2 box nhãn/khung**. Có bốn nguyên nhân chính: (1) cảnh chứa nhiều vật thể không có box nhãn (cột, bức tường, chướng ngại thấp) nên mọi cụm trên chúng đều bị tính là false positive; (2) các mảng điểm mặt đường sót lại sau RANSAC (đặc biệt khi `threshold` nhỏ) bị gom thành hàng chục cụm nhỏ; (3) một vật thể lớn/xa (ô tô, tường dài) bị tách thành nhiều box con; (4) box thẳng trục (axis-aligned) ôm ô tô xoay chỉ thấy mặt chữ L có BEV IoU thấp hơn ngưỡng `0.3`, khiến vật thể vừa sinh FP vừa sinh FN.
- **Khi nào DBSCAN gộp hai vật hoặc tách một vật:**
  - *Tách một vật (over-segmentation):* xảy ra khi `eps` nhỏ hơn khoảng cách giữa các điểm/vòng quét liên tiếp trên cùng vật thể (xe ở xa, vật bị che khuất một phần, hoặc phần đáy bị RANSAC cắt mất). Trên tập tuning (seed 0–4), khi giảm `eps` từ `0.8` xuống `0.4` (cùng `threshold = 0.20`), Recall giảm từ `0.7368` xuống `0.6316` và `mean_iou` giảm từ `0.4779` xuống `0.4539` vì cụm bị vỡ nhỏ không đủ IoU 0.3 hoặc rơi xuống dưới `min_points = 5`.
  - *Gộp hai vật (under-segmentation):* xảy ra khi `eps` lớn hơn khoảng hở giữa hai vật đứng gần nhau (người đi sát xe, hai xe gần nhau, vật sát tường hoặc dính với mảng mặt đường sót). Trên seed 0–4 ở `threshold = 0.10`, tăng `eps` từ `0.6` lên `0.8` làm Recall giảm từ `0.7105` xuống `0.6579` và `mean_iou` tụt từ `0.4671` xuống `0.4266` do các mảng mặt đường còn sót nối dính vào vật thể thành box quá khổ.
- **`eps` nên đổi theo khoảng cách thế nào:** Vì LiDAR quét theo bước góc phương vị `Δθ` và bước góc cao `Δφ` cố định, khoảng cách hình học giữa hai tia kề nhau tăng tỉ lệ thuận với cự ly `r` (`Δs ≈ r·Δθ`), kéo theo mật độ điểm giảm nhanh theo khoảng cách (`~1/r²`). Do đó **`eps` nên tăng dần theo khoảng cách `r`** (ví dụ tuyến tính `eps(r) = eps_0 + k·r`, phân vùng theo khoảng cách gần/trung/xa, hoặc gom cụm trong không gian ảnh tầm nhìn / tọa độ cầu): giữ `eps` nhỏ ở cự ly gần để tách rõ các vật sát nhau, và tăng `eps` ở cự ly xa để không làm vỡ các phương tiện có điểm thưa.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

*Lý do chọn cấu hình SGBM trên seed 0–4:* Trong các cấu hình đạt độ phủ ≥ `0.80`, cặp **`numDisparities = 32, blockSize = 7`** đạt `xyz_p95_m` thấp nhất (`0.6845 m`, độ phủ `0.8922`, AbsRel `0.0435`). Với `numDisparities = 16`, độ sâu gần nhất đo được là `z_min = f·B/16 = 207.8461 × 0.12 / 16 = 1.5588 m`, lớn hơn vật gần nhất trong cảnh (`1.3785 m`), gây cắt cụt vùng gần và đẩy `xyz_p95` lên `0.7913 m`. Với `numDisparities = 32`, `z_min = 0.7794 m` bao phủ toàn bộ vật thể mà không bị mất thêm dải biên trái như `numDisparities = 48` (độ phủ tụt xuống `0.8456`). `blockSize = 7` cân bằng tốt nhất giữa giảm nhiễu khớp (tốt hơn block 3, 5) và hạn chế làm nhòe biên vật (tốt hơn block 9).

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

- **Vì sao ảnh không kết cấu hỏng:** SGBM tìm độ lệch `d` bằng cách so khớp cường độ sáng của các khối pixel dọc theo cùng hàng ảnh. Trên bề mặt màu phẳng không kết cấu, các khối lân cận có giá trị giống hệt nhau nên hàm chi phí không có cực tiểu rõ rệt. Kiểm tra độ duy nhất (`uniquenessRatio`) loại bỏ nhiều pixel khiến độ phủ giảm từ `0.8935` xuống `0.7721`, còn các pixel khớp nhầm về disparity nhỏ bị khuếch đại thành sai số độ sâu rất lớn theo `Δz ≈ (z²/(f·B))·Δd`, làm AbsRel vọt lên `0.2884` và `xyz_p95` tăng lên `4.7306 m`.
- **Vì sao RMSE và p95 xếp hạng `nearest`/`linear` ngược nhau trên TUM, và robot nên tin chỉ số nào:** Ở cả ba mật độ (1%, 5%, 10%), `linear` có RMSE thấp hơn `nearest` (`0.1268` vs `0.1455 m` ở 1%; `0.0639` vs `0.0718 m` ở 10%) và `xyz_median_m` nhỏ hơn vì trên phần lớn diện tích khung cảnh (mặt bàn, tường nghiêng liên tục), nội suy tuyến tính mô tả độ dốc mượt hơn phép gán bậc thang của `nearest`. Tuy nhiên, `xyz_p95_m` của `linear` lại **xấu hơn xấp xỉ gấp đôi** `nearest` (`0.2621` vs `0.1416 m` ở 1%; `0.0718` vs `0.0329 m` ở 10%), và AbsRel cũng cao hơn. Nguyên nhân là tại mọi biên nhảy bậc độ sâu giữa tiền cảnh và hậu cảnh, `linear` nối thẳng hai giá trị chênh lệch lớn, tạo ra hàng loạt **điểm "bay" (flying pixels)** lơ lửng giữa không trung. Ngược lại, `nearest` chỉ lấy giá trị của một trong hai bề mặt nên không tạo điểm ảo trong khoảng trống. **Robot nên tin `xyz_p95_m` hơn RMSE**, vì trong điều hướng và tránh va chạm, chính các điểm sai ở đuôi p95 (đặc biệt là điểm ảo lơ lửng ngay mép vật cản) mới quyết định nguy cơ va chạm thật hoặc phanh giả.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.2 | 0.8 | 0.3558 | 0.8043 | 0.4933 | 0.6321 |

*(Số liệu của thiết lập tự chọn `threshold = 0.2, eps = 0.8` trên seed 5–9 được lưu tại `src/robot/results/ground_choice.json`: thêm `mean_iou = 0.4911`, `boxes_per_frame = 20.8`, `ground_recall = 0.9971`, `object_points_lost = 0.0968`.)*

- **Lý do chọn trên seed 0–4:** Trên tập tuning (seed 0–4), cấu hình có F1 cao nhất là `threshold = 0.3, eps = 0.8` (`F1 = 0.5045`), nhưng lại xóa mất tới **97.98%** điểm của chướng ngại vật thấp (`low_obstacle_points_lost = 0.9798`, và trên seed 5–9 là `0.9237`) cùng `12.91%` điểm vật thể. F1 tăng cao ở `0.3` chủ yếu vì việc xóa chướng ngại thấp (vốn không có box nhãn) làm giảm giả tạo số false positive — đổi lại robot gần như mù hoàn toàn với vật cản thấp. Do đó tôi chọn **`threshold = 0.2, eps = 0.8`** trên seed 0–4: thiết lập này đạt Recall cao nhất toàn lưới (`0.7368`, bằng `0.3/0.8`) và `mean_iou` cao (`0.4779`), tăng F1 trên tập tuning từ `0.2186` (mặc định) lên `0.3333` nhờ `ground_recall` đạt `0.9957` và `eps = 0.8` giảm vỡ cụm ở xa (giảm box/khung từ `41.8` xuống `26.0`), đồng thời vẫn bảo toàn được trên 41% điểm chướng ngại thấp (`low_obstacle_points_lost = 0.5866`). Khi kiểm chứng độc lập trên seed giữ lại 5–9, cấu hình này nâng Precision từ `0.1937` lên `0.3558` và F1 từ `0.3122` lên `0.4933` trong khi giữ nguyên Recall (`0.8043`) và giữ lại gần 37% điểm vật thấp (`low lost = 0.6321`).
- **Rủi ro còn lại khi chuyển sang dữ liệu thật (KITTI / VinFast):**
  1. *Địa hình không phẳng toàn cục:* Đường thật có độ dốc biến thiên, gờ giảm tốc, vỉa hè, độ nghiêng thân xe khi phanh/rẽ. Một mặt phẳng RANSAC toàn khung duy nhất sẽ hoặc ăn mất vỉa hè/chân người đi bộ, hoặc để sót mảng mặt đường lớn ở xa — cần các thuật toán tách mặt đường theo vùng cục bộ như Patchwork++.
  2. *Giới hạn của DBSCAN `eps` cố định, box thẳng trục và thiếu phân loại:* Mật độ điểm LiDAR giảm theo khoảng cách làm `eps = 0.8 m` dễ gộp người đi bộ đứng gần xe/cột ở cự ly gần và tách xe ở cự ly xa; box thẳng trục không ước lượng góc xoay `yaw` nên IoU thấp với xe chạy chéo; thiếu mô hình phân loại ngữ nghĩa khiến cây cối, biển báo, lan can và tường tạo rất nhiều cảnh báo giả (Precision thấp).

## Bonus (nếu làm)

Không làm phần bonus trong bài nộp này (chỉ hoàn thiện đầy đủ phần bắt buộc 100 điểm).

## Dùng AI

Không dùng
