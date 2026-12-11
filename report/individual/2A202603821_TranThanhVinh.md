# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Trần Thanh Vinh (TranThanhVinh)
- MSSV: 2A202603821
- Repo: https://github.com/vinhs0/K5-L3-Track4-DAY25-TranThanhVinh-2A202603821-AV

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng trong AV-SIM (không suy ra cho xe thật). Khi so sánh hay xếp hạng, ghi rõ **metric** (CTE rms, `jerk_max_settled`, `completed`...) và **điều kiện** (tốc độ m/s, trễ s). Trong báo cáo này, "Đo được" là số đọc từ file kết quả, "Suy luận" là cơ chế tôi đề xuất và chưa kiểm bằng thí nghiệm riêng.

## 0. Dự đoán so với kết quả

Cả ba dự đoán được ghi bằng `run_lab.py predict` trước lượt chạy đầu tiên của thí nghiệm tương ứng (thứ tự trong `results/runs.csv`: predict C, park, predict A, sweep-delay, predict B, tune, eval). Dự đoán A và B được chép nguyên văn; dự đoán C tôi gõ không dấu và cũng chép nguyên văn.

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "Ban tinh tay: R_min = L/tan(0.55) = 2.8/0.613 = 4.57 m (kappa 0.219 1/m) lon hon ban kinh fillet 3 m (kappa 0.333), nen xe khong theo kip cung bo 3 m ma cat goc nhe (max_cte quanh 0.3-1 m). Do cong lon nhat do tren day 1 m se khoang 0.25-0.33, <= 0.40 nen hop le. Voi margin_cells=1 (lam phong 2 o) A* tim duoc duong qua khe 5 o cua hang rao, du doan 3/3 bai do hop le, toi dich, khong va cham; neu co bai that bai thi do cung bo goc o bay nose-in." | `parking.n_ok` = 2/3. Hai bãi thành công có độ cong lớn nhất 0,333 và 0,333 1/m (≤ 0,40) và `max_cte` 0,338 m và 0,341 m. Bãi seed 12317312531476109372 hỏng: đường "hợp lệ" nhưng độ cong 0,462 1/m (> 0,40) và xe va chạm lúc 11,7 s | Đúng một phần, sai ở kết luận 3/3 | Phần bán kính tính tay, độ cong ≈ 0,33 và `max_cte` trong 0,3–1 m đúng. Sai ở chỗ cho rằng không có bãi nào thất bại vì cung bo: bãi hỏng là do hình học lối đi (xem mục 1), không phải do bay nose-in |
| A | "Mình đoán Stanley hỏng trước, ở 30 m/s, trễ 0,2 s (v·τ = 6 m). Cơ chế: số hạng heading của Stanley có hệ số 1, nên vòng heading ψ' = (v/L)δ có băng thông v/L = 10,7 rad/s ở 30 m/s; vòng bậc nhất với trễ τ mất ổn định khi (v/L)τ > π/2, tức τ_crit = 1,57 L/v = 0,29 s (15 m/s), 0,19 s (23 m/s), 0,15 s (30 m/s), và còn thấp hơn vì có thêm vòng CTE. Pure pursuit có l_d = max(4; 0,5 v) = 7,5 / 11,5 / 15 m nên l_d/v = 0,5 s ở cả ba tốc độ: ω_n = √2 v/l_d = 2,8 rad/s, ζ ≈ 0,7, lề trễ ≈ 0,27 s không phụ thuộc tốc độ. Vậy trễ 0,1 s cả hai luật hoàn thành mọi tốc độ (CTE rms vài cm đến dm); trễ 0,2 s Stanley hỏng ở 30 m/s và có thể ở 23 m/s, pure pursuit vẫn hoàn thành nhưng dao động nhiều hơn; trễ 0,3 s cả hai đều hỏng ở mọi tốc độ (lề 0,27 s của pure pursuit bị vượt)." | Ở trễ 0,2 s Stanley `off_road` ở 23 m/s và 30 m/s, còn hoàn thành ở 15 m/s. Pure pursuit hoàn thành ở mọi tốc độ khi trễ ≤ 0,2 s và `off_road` ở cả 3 tốc độ khi trễ 0,3 s. Stanley `off_road` ở cả 3 tốc độ khi trễ 0,3 s | Đúng gần hết | Đúng: Stanley hỏng trước (ở 0,2 s, tốc độ ≥ 23 m/s), pure pursuit hỏng ở 0,3 s ở mọi tốc độ, Stanley ở 15 m/s sống ở 0,2 s. Chi tiết dự đoán nói pure pursuit "dao động nhiều hơn" ở 0,2 s thì không thấy trong số đo: CTE rms của pure pursuit ở 0,2 s bằng ở 0 s (0,015 / 0,023 / 0,027 m) |
| B | "Mình đoán tune ở trễ 0,1 s cho cả 9 cặp (k_lat, k_soft) đều hoàn thành 4/4 seed tuning, và cặp được chọn (ít hỏng, rồi CTE rms trung vị nhỏ nhất) sẽ là cặp cứng về cross-track (k_lat lớn 1,5-2,5, k_soft nhỏ 1-2), vì CTE tính theo tâm làn gần nhất nên chủ yếu do đổi làn và độ cong. Ở trễ 0 controller hoàn thành 4/4 eval và đạt CTE rms ≤ 0,30 m, gia tốc ngang ≤ 3,0 m/s². Ở trễ 0,2 s tham số chọn ở 0,1 s sẽ KHÔNG còn tốt: vòng heading của Stanley mất ổn định khi (v/L)τ > π/2, ở v ≈ 20-23 m/s thì τ_crit ≈ 1,57·2,8/22 ≈ 0,2 s (và k_lat lớn làm lề nhỏ hơn nữa), nên đoán nhiều seed hỏng (off_road do dao động tăng dần) ở 0,2 s và hỏng cả 4/4 ở 0,3 s (v·τ ≈ 6,6-7 m ở 22 m/s)." | `tune`: 9/9 cặp hoàn thành 4/4 ở 0,1 s, chọn `k_lat` = 2,5, `k_soft` = 1,0. `eval` ở trễ 0: 4/4, CTE rms trung vị 0,240 m, gia tốc ngang 1,06 m/s². Trễ 0,2 s: 0/4 hoàn thành; trễ 0,3 s: 0/4 | Đúng | Cơ chế dự đoán (lề trễ của Stanley ở ~22 m/s nhỏ hơn 0,2 s) khớp với bảng TN A. Lưu ý dự đoán "nhiều seed hỏng ở 0,2 s" thực ra là hỏng cả 4/4 |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan δ_max = 2,8 / tan(0,55) = 2,8 / 0,6131 = 4,57 m, tức độ cong 1/R = 0,219 1/m.
- So với bán kính fillet 3 m của `plan_parking` (độ cong 1/3 = 0,333 1/m) và giới hạn độ cong 0,40 1/m của bãi đỗ: cung bo 3 m gắt hơn mức xe quay được (0,333 > 0,219), nhưng vẫn nằm dưới giới hạn kiểm đường 0,40. Đo được: hai bãi thành công có độ cong lớn nhất 0,333 1/m (đúng bằng độ cong cung fillet) và xe vẫn tới đích với `max_cte` 0,338 m và 0,341 m. Suy luận: pure pursuit với khoảng nhìn trước 1 m cắt góc nhẹ nên xe không cần quay đúng bán kính 3 m.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 12317312531476109372 | có (không va chạm, tới đích theo `check_path`), nhưng `curvature_ok` = 0 | 0,462 | 35,4 | không: va chạm lúc 11,7 s |
| 4793966726608957667 | có | 0,333 | 36,8 | có (24,6 s), không va chạm |
| 1595124864958743664 | có | 0,333 | 39,8 | có (26,55 s), không va chạm |

Nhận xét: `parking.n_ok` = 2/3 (đo được). Ở bãi hỏng, suy luận từ độ cong 0,462 1/m: `fillet` không bo được một góc vì đoạn thẳng quanh góc quá ngắn hoặc cung chạm vật cản, nên góc đó giữ nhọn (độ cong 0,462 > 0,40). Xe bám theo, mũi xe đập vào chướng ngại và dừng ở 11,7 s. Suy luận từ bản đồ lưới của seed này: lối đi qua khe 5 ô của hàng rào bị một đảo nhỏ chắn trước khe, nên A* phải đi xiên sát đảo và hàng rào; với bán kính quay tối thiểu 4,57 m và xe dài 4,6 m, tôi nghi ngờ bãi này gần như không có đường đi xe bám được bằng pure pursuit 1,5 m/s. Tôi đã thử thêm lập lại kế hoạch sau khi mô phỏng thấy va chạm (chặn vật cản gần chỗ va) và vẫn không cứu được bãi này; đoạn thử đó nằm trong `plan_parking`, còn kết luận "gần như không khả thi" chưa được chứng minh. Dự đoán C: đúng ở độ cong và `max_cte`, sai ở "3/3".

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (16041498134767529781). Ô "hỏng" ghi lý do dừng và CTE rms tính trên đoạn đã chạy trước khi ra khỏi đường.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | đạt / 0,015 | đạt / 0,015 | đạt / 0,015 | hỏng (off_road) / 0,370 |
| pure pursuit | 23 | đạt / 0,023 | đạt / 0,023 | đạt / 0,023 | hỏng (off_road) / 0,443 |
| pure pursuit | 30 | đạt / 0,028 | đạt / 0,027 | đạt / 0,027 | hỏng (off_road) / 0,503 |
| Stanley | 15 | đạt / 0,058 | đạt / 0,058 | đạt / 0,058 | hỏng (off_road) / 0,315 |
| Stanley | 23 | đạt / 0,083 | đạt / 0,083 | hỏng (off_road) / 0,324 | hỏng (off_road) / 0,326 |
| Stanley | 30 | đạt / 0,097 | đạt / 0,097 | hỏng (off_road) / 0,361 | hỏng (off_road) / 0,347 |

- Luật hỏng trước (nếu có): theo metric `completed`, ở trễ 0,2 s Stanley hỏng ở 23 m/s và 30 m/s trong khi pure pursuit hoàn thành ở cả 3 tốc độ (đo được). Ở trễ 0,3 s cả hai luật hỏng ở cả 3 tốc độ. Stanley 15 m/s hoàn thành ở 0,2 s nhưng `jerk_max_settled` tăng từ 1,2 lên 5,0 m/s³ (so với trễ 0,1 s), dấu hiệu sắp mất ổn định.
- Cơ chế (suy luận từ mô hình, đối chiếu với số đo). Quãng xe đi trong thời gian trễ `v·τ`: ở 23 m/s, τ = 0,2 s là 23 × 0,2 = 4,6 m; ở 30 m/s, τ = 0,2 s là 6,0 m; ở 15 m/s, τ = 0,3 s là 4,5 m; ở 30 m/s, τ = 0,3 s là 9,0 m. Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = 7,5 m (15 m/s), 11,5 m (23 m/s), 15 m (30 m/s), nên tỉ số `v·τ / l_d` = τ / 0,5 = 0,4 ở τ = 0,2 s và 0,6 ở τ = 0,3 s, như nhau ở cả 3 tốc độ: lề trễ của pure pursuit không phụ thuộc tốc độ. Tính tay: vòng kín `e'' + (2v/l_d) e' + (2v²/l_d²) e = 0` có ω_n = √2 v/l_d = 2,83 rad/s và ζ = 0,71 khi l_d = 0,5 v; tần số cắt của vòng hở ≈ 4,4 rad/s, lề pha ≈ 65°, nên lề trễ ≈ 1,14 rad / 4,4 rad/s ≈ 0,26 s. Số đo khớp: pure pursuit sống ở 0,2 s và hỏng ở 0,3 s ở cả 3 tốc độ. Stanley đo sai số ở **trục trước** (cách tâm xe L/2 = 1,4 m) và số hạng heading có hệ số 1, nên vòng heading ψ' = (v/L)δ, δ = −ψ, mất ổn định khi (v/L)·τ > π/2. Tỉ số v·τ/L (L = 2,8 m) ở các ô đã đo: 15 m/s, 0,3 s: 1,61 (hỏng); 23 m/s, 0,2 s: 1,64 (hỏng); 30 m/s, 0,2 s: 2,14 (hỏng); 15 m/s, 0,2 s: 1,07 (sống); 23 m/s, 0,1 s: 0,82 (sống); 30 m/s, 0,1 s: 1,07 (sống). Ngưỡng π/2 = 1,57 tách đúng cả 6 ô. Vì vậy Stanley, vốn có lề trễ tỉ lệ nghịch với tốc độ (L/v), hỏng trước pure pursuit ở tốc độ cao; pure pursuit có l_d tăng theo v nên "mua" thêm lề trễ ở tốc độ cao. Đây là mô hình một vòng heading, bỏ qua vòng CTE, giới hạn tốc độ đổi góc lái 1,2 rad/s và lượng tử hoá trễ 0,05 s; chỉ là suy luận phù hợp với 24 ô đã đo.
- Độ êm: so bằng `jerk_max_settled`, không bằng `jerk_max`, vì khi có trễ, n = round(τ/0,05) bước đầu hàng đợi còn rỗng nên xe chạy không lái rồi lệnh đầu tiên tới như một bước nhảy; `jerk_max` cả lượt khi đó luôn khoảng 36–40 m/s³ với mọi luật (README), không phản ánh độ êm của luật lái. `jerk_max_settled` bỏ 1 giây đầu. Lưu ý đo được: ở 30 m/s, `jerk_max_settled` của pure pursuit và Stanley bằng nhau ở trễ 0 s (7,56 m/s³ cả hai), nên mức này đến từ vòng tốc độ (PI có kẹp ± 2,0 m/s²) và việc giảm tốc vào cua chứ không phải từ luật lái (suy luận).
- Ngoài ra, ở trễ 0 s, CTE rms của Stanley (0,058 / 0,083 / 0,097 m ở 15 / 23 / 30 m/s) lớn hơn của pure pursuit (0,015 / 0,023 / 0,028 m) ở cả 3 tốc độ. Tôi chưa chẩn đoán nguyên nhân.

## 3. Controller cao tốc (TN B)

Thiết kế controller (TODO 7): chọn làn theo `blocked_ahead` và `lane_is_safe` (đổi sang làn kề an toàn có xe dẫn nhanh hơn xe đang chắn ít nhất 1 m/s, về làn phải khi làn phải trống), quỹ đạo `quintic_lane_change` với `T = max(t_lc, min_duration(Δd, 2,0, 4,0))`, bám bằng Stanley trên `d` đã lập kế hoạch (sai số đo ở trục trước, cộng góc hướng của quỹ đạo `atan(ḋ/v)` và feed-forward độ cong `atan(L κ)`). Hai tinh chỉnh không thuộc lưới quét: góc hướng tính từ yaw đường interpolate (không dùng `frenet[2]` vì nó nhảy theo mẫu 1 m trong đoạn cua, làm `jerk_max_settled` lên khoảng 10 m/s³ trong lúc phát triển; số này đọc từ lượt chạy thử trên seed tuning, không nằm trong file kết quả) và lọc bậc nhất lệnh gia tốc (`accel_alpha` = 0,15). Cả hai chỉnh trên seed tuning ở trễ 0 và 0,1 s, không dùng seed eval.

Lý do chạy lại: sau khi `tune` và `eval` xong, tôi chạy `run_lab.py all` một lần để mọi phần (`parking`, `delay_sweep`, `tune`, `eval`) đều sinh từ cùng một `solution.py` cuối (mã `1add83c734c5`); `park` và `sweep-delay` lần 1 chạy bằng bản trước đó. Lượt chạy lại của `tune` và `eval` cho đúng cùng kết quả, cùng tham số chọn.

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `tune.csv`): cả 9 cặp hoàn thành 4/4, nên xếp hạng theo CTE rms trung vị; cặp (2,5; 1,0) nhỏ nhất với 0,2399 m, các cặp khác từ 0,2399 đến 0,2448 m (cặp (0,8; 4,0) lớn nhất). Chênh lệch chỉ khoảng 0,005 m, nên lựa chọn này chỉ hơn kém rất nhỏ (xem giới hạn).
- Seed eval ở trễ 0 (trung vị 4 seed, `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | có |
| CTE rms (m) | 0,240 | ≤ 0,30 | có |
| `jerk_max_settled` (m/s³) | 5,74 | ≤ 8 | có |
| Gia tốc ngang lớn nhất (m/s²) | 1,06 | ≤ 3,0 | có |
| Thời gian hoàn thành (s) | 51,75 | | |

Thêm (đo được, trung vị 4 seed eval, trễ 0 s): khoảng cách nhỏ nhất tới xe khác `min_gap` 1,50 m, tốc độ trung bình 19,4 m/s so với `v_set` = 23 m/s. Xe chạy chậm vì đi theo sau xe cắt làn (17,5 m/s) đến khi nó rời làn, thay vì đổi làn sớm (suy luận từ cách `blocked_ahead` chỉ báo chặn khi xe dẫn chậm hơn v − 1,5 m/s).

- Ở trễ 0,1 / 0,2 / 0,3 s (trung vị 4 seed eval): trễ 0,1 s hoàn thành 4/4, tiến độ 1,00, CTE rms 0,240 m, `jerk_max_settled` 5,74 m/s³; trễ 0,2 s hoàn thành 0/4, tiến độ trung vị 0,080 (khoảng 80 m trên 1000 m), CTE rms 1,001 m, tất cả `off_road`; trễ 0,3 s hoàn thành 0/4, tiến độ 0,059, CTE rms 0,960 m, tất cả `off_road`. Vì sao (suy luận, dùng cơ chế ở mục 2): controller dùng Stanley có hệ số heading 1, tốc độ chạy 20–23 m/s (tốc độ trung bình ở lượt hỏng 21,5 m/s), nên v·τ/L = 23 × 0,2 / 2,8 = 1,64 > π/2 ở 0,2 s; ở 0,3 s còn lớn hơn (2,5). Tham số chọn ở 0,1 s (v·τ/L = 0,82) nằm xa ngưỡng này và không có cặp nào trong lưới nhỏ lề trễ lại; thêm nữa `k_lat` = 2,5 là cặp cứng nhất, càng ít lề. Trong lưới 3×3 mọi cặp đều tốt ở 0,1 s, nên "tham số tốt ở 0,1 s" gần như không mang thông tin về 0,2 s: lỗi nằm ở cấu trúc luật (hệ số heading 1 và trục trước), không nằm ở `k_lat` hay `k_soft`. Tôi không chạy `tune` ở 0,2 s để kiểm điều này, nên phát biểu cuối cùng là suy luận.

## 4. Giới hạn

1. **Chỉ là mô phỏng.** Mọi số là từ AV-SIM 20 Hz với mô hình xe đạp động học và trễ là hàng đợi FIFO thuần tuý (`delay.py`), không có nhiễu trễ, không có động lực học lốp/động cơ, không có cảm biến thật. Không suy ra cho xe thật.
2. **Một seed đường cho TN A và lưới thưa.** TN A chạy một lần trên seed tuning đầu tiên (đường trống nên các seed giống nhau), lưới trễ chỉ có 4 giá trị, tốc độ 3 giá trị, nên ngưỡng "hỏng" chỉ biết nằm giữa hai ô (ví dụ Stanley 23 m/s nằm giữa 0,1 s và 0,2 s). Tôi chưa quét mịn hơn (ví dụ 0,15 s), nên so khớp với ngưỡng v·τ/L = π/2 chỉ dựa trên 6 ô.
3. **Metric chất lượng ở TN B đo ít và lựa chọn tham số gần như hoà.** Chênh lệch CTE rms giữa 9 cặp ở trễ 0,1 s chỉ 0,2399–0,2448 m, trong khi CTE rms 0,24 m của controller chủ yếu đến từ một lần đổi làn (`cte_max` 1,83 m ở trễ 0 s, vì CTE đo theo tâm làn gần nhất), không phải từ độ chính xác bám làn. Ngưỡng CTE ≤ 0,30 m vì vậy không đo độ chính xác bám đường. Controller chỉ được tune và đánh giá ở `v_set` = 23 m/s, trên bốn seed tuning và bốn seed eval có cùng kịch bản (cut-in, xe tải, hai xe nhanh); bãi đỗ thứ nhất (mục 1) cho thấy kế hoạch A* + fillet chưa xử lý được mọi bãi (2/3).

Thảo luận diffusion planner: planner học từ dữ liệu vẫn xuất ra một quỹ đạo, và một controller vẫn phải bám nó qua actuator có trễ, nên cơ chế của TN A (lề trễ của luật lái so với v·τ, l_d và L) không đổi: planner nào cũng không làm mất ổn định vòng bám biến mất. Có thể còn tệ hơn: quỹ đạo sinh bằng khử nhiễu có thể kém trơn (độ cong và jerk dao động), và thời gian suy luận của mô hình cộng vào trễ hiệu dụng τ. Trước khi gửi quỹ đạo diffusion cho xe, tôi sẽ kiểm bằng chính các phép thử của lab: độ cong ≤ 0,40 1/m, không va chạm bằng `check_path`, bám thử trong mô phỏng có trễ như `follow`, và lọc bằng safety filter. Đây là câu trả lời suy luận từ READING.md mục 1, tôi không chạy diffusion.

## Ghi nhận hỗ trợ

Tôi dùng Claude (Claude Code của Anthropic) để viết code các TODO trong `av_lab/solution.py`, chạy các thí nghiệm và soạn nháp báo cáo này, theo README, RUBRIC, RULES và READING.md của lab. Mọi số trong báo cáo lấy từ `results.json` và `results/*.csv` do code nộp sinh ra; các phép tính tay ghi công thức ở trên. Tôi cần tự đọc và giải thích được toàn bộ code khi bảo vệ miệng. Không dùng tài liệu hoặc bạn học khác.
