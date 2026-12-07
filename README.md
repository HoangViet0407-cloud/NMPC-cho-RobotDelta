# Encoder_TXS — ba timer PWM2 + OPM, ba encoder và HOME

**THREE_TIMER_OPM v5 — 25/10/2026** (v6 ngày 27/11/2026: chờ DIR 3 ms chỉ sau arm/đổi chiều; v7 ngày 28/11/2026:
job NMPC phát từng STEP theo lịch thời điểm). NUCLEO-F446RE, driver CZ880, **1600 STEP/vòng động cơ** từ 28/11/2026
(trước đó 800), encoder 4.000 count/vòng, hộp số 10:1.

## NMPC trên NUCLEO-F446RE

Firmware chạy bộ tối ưu trên Cortex-M4F. Mỗi 10 ms firmware lấy ba số đếm encoder, lập 21 nút tham chiếu trên 20 khoảng dự báo, giải cho gia tốc của ba khớp và chuyển tác động đầu tiên thành số STEP có dấu. Đường đi đến điểm dùng nội suy bậc năm trong **không gian khớp** trong 2 s. Tọa độ đích nhập theo CAD, đơn vị mm. Hành trình TCP ở giữa hai đầu phụ thuộc động học thuận.

### Cập nhật 27/11/2026 — `NMPC_CMD v1` + `GROUP_HOME v2`

Lần chạy thật 26/11/2026 (HOME → `@-18,-40,-380/-390/-400`) bị rung mạnh rồi dừng ở 1,82 s / 1,31 s
(`pulse rate…`) và 0,27 s (`HOME / limit / timer fault`). Phân tích log và giả lập cho thấy:

- **NMPC lập kế hoạch trên trạng thái lệnh.** Driver CZ880 là vòng kín và tự bám số STEP đã phát, nhưng trễ.
  Bản cũ cộng phần trễ đó (encoder − STEP đã phát) vào trạng thái của NMPC nên tạo thêm một vòng vị trí
  có trễ chồng lên driver và dao động: đảo DIR liên tục, số STEP mỗi khung tăng tới khi vượt mức phát.
  Bản mới không đưa sai lệch bám vào bài toán. Encoder dùng để giám sát (sai lệch bám ≤ 200 CNT, hành trình,
  ràng buộc từ góc đo) và xác nhận đến đích theo FK từ góc đo, như trước.
- **Bù sai lệch tĩnh khi đứng yên.** Khi hết quỹ đạo, lệnh và tay đều đứng yên đủ 10 khung mà góc đo vẫn lệch
  góc kế hoạch ≥ 1 STEP, firmware bù 1 STEP cho trục đó rồi chờ lại. Trường hợp điển hình: lúc giữ HOME tay nằm
  cao hơn mép CTHT tới 20 CNT (được chiếu về mép), tay sẽ thiếu 4 STEP nếu không bù. Tổng bù mỗi trục tối đa
  5 STEP; vượt mức thì dừng với `static offset beyond HOME tolerance`. Lệnh `i` in `At-rest STEP trim M1/M2/M3`.
- **Chống dội khi rời CTHT.** Sau HOME, một trục chỉ được coi là đã rời công tắc khi công tắc **nhả ổn định 10 ms**
  (có lệnh đi xuống và `down > 0`). Dội ngắn hơn khi nhả, hoặc nhiễu ngắn khi đang giữ HOME, không còn làm mất mốc.
  Sau khi đã rời, chạm lại phải ổn định 10 ms mới khóa NMPC; kiểm tra hành trình bằng encoder mỗi 1 ms vẫn giữ.
  Lệnh chạy tay `g` vẫn dừng ngay ở mẫu thô đầu tiên khi chạm công tắc.

Kiểm chứng trên PC (`tests\run_host_tests.bat`): `nmpc_lag_test` chạy chính vòng `XX_nmpc.cpp` với thời gian
giải 5,6 ms như trên bo và driver trễ bậc nhất τ = 0–80 ms: 4 đích × 5 mức τ và 2 trường hợp tay giữ cao hơn mép
đều `ARRIVED`, **0 lần đảo DIR**, tối đa 2 STEP/khung, sai số TCP cuối 0,07–0,14 mm. Cùng test này làm bản
`XX_nmpc.cpp` cũ thất bại. Build Debug/Release 0 lỗi, 0 cảnh báo. **Chưa nạp và chạy lại trên robot.**

### Cập nhật 27/11/2026 (bước 2) — `NMPC_CMD v2` + `THREE_TIMER_OPM v6`: STEP rải đều

Trước đây xung của mỗi khung bị dồn vào khoảng 0,65 ms cuối khung (sau 5,6 ms giải + 3 ms chờ DIR + 0,75 ms dự phòng):
động cơ nhận một cụm xung rồi đứng yên, lặp lại 100 lần/giây, và mỗi khung chỉ phát được khoảng 5 STEP (≈ 22°/s).

- **Lô xung theo khung:** lô STEP tính trong khung k được xếp hàng; ngắt SysTick ở mốc khung k+1 phát lô đó
  và **rải đều trong 9,5 ms**, xong trước mốc khung kế tiếp. Lệnh xuống driver trễ thêm một khung (10 ms), không
  ảnh hưởng ổn định vì NMPC không còn phản hồi sai lệch bám.
- **Chờ DIR 3 ms chỉ khi cần:** `MultiAxisStep` chỉ kéo dài LOW đầu tiên ≥ 3 ms sau khi arm hoặc khi DIR đổi chiều.
  Các lô cùng chiều nối tiếp thành một chuỗi xung đều. HOME và lệnh `g` cũng theo quy tắc này.
- **Tốc độ:** mỗi khung phát tối đa 76 STEP ở 8 kHz (800 xung/vòng; từ 28/11/2026 là 151 STEP ở 16 kHz và 1600 xung/vòng);
  NMPC giới hạn tốc độ cánh tay ở 75 STEP/khung ≈ 337°/s
  (trước đây thực tế ≈ 22°/s).
- **Giám sát:** sai lệch bám so encoder tại mốc khung với số STEP **đã phát xong** (không tính lô vừa bắt đầu).
  Ngưỡng vẫn 200 CNT. Lỗi tại mốc khung khi lô cũ chưa xong: `previous pulse batch overran`; khi HOME/CTHT từ chối
  lô mới: `STEP commit rejected`; vượt tốc độ phát hoặc hành trình khi lập lô: `pulse rate / travel bound`.

Kiểm chứng trên PC: thêm điểm xa `@-18,-40,-460` cần 6 STEP/khung (bản dồn cụm không phát kịp). Mọi trường hợp
`ARRIVED`, **không có 2 cạnh STEP trong cùng 1 ms**, 0 lần đảo DIR. Bản trước bước 2 thất bại chính test này.
Với τ = 80 ms, điểm xa vượt ngưỡng sai lệch bám 200 CNT và dừng an toàn; ngưỡng này nên chỉnh sau khi đo độ trễ thật
của driver. Build Debug/Release 0 lỗi, 0 cảnh báo.

**Chạy thật ngày 27/11/2026** (bản `THREE_TIMER_OPM v6 … NMPC_CMD v2`): sau HOME nhóm, 4/4 lượt `y` báo `ARRIVED`
khi đi nối tiếp `@-18,-40,-380` → `-400` → `-450` → `-380` (220/220/223/239 khung, solve ≈ 5,0 ms,
sample_to_update ≈ 5,6 ms, 0 trễ khung; lượt cuối bù tĩnh M1 = −1 STEP). Hết rung mạnh; còn rung nhẹ ở đoạn tốc độ
thấp lúc bắt đầu và gần đích. Nguyên nhân (giả lập): dưới khoảng 2 STEP/khung, thời điểm STEP bị làm tròn theo khung
10 ms, nên khoảng cách giữa các bước nhảy 10/20/30 ms thay vì giảm dần đều.

### Cập nhật 27/11/2026 (bộ giải) — `NMPC_CMD v3`: giải nhanh hơn và có giới hạn thời gian

Trên bo, trường hợp không ràng buộc mất ≈ 5,0 ms cho 60 lần tính mô hình (≈ 83 µs/lần). Khi ràng buộc có tác dụng,
bộ giải thử tới 5 phương án, tức tối đa 300 lần tính (ước tính 8–25 ms). Khi đó vòng thực có thể dừng vì
`solver over 8 ms` dù vẫn còn nghiệm an toàn.

- **Mỗi mẫu chỉ tính mô hình một lần.** Mỗi khoảng dự báo được kiểm tra ở đầu, giữa và cuối. Điểm đầu khoảng k+1
  chính là điểm cuối khoảng k, nên bản mới dùng lại FK, Jacobian và kiểm tra hình học của điểm đó, chỉ tính lại
  mô-men với gia tốc mới. Một phương án cần 1 + 2×20 = **41** lần tính thay vì 60. Cả năm phương án cần tối đa
  **201** lần thay vì 300. So sánh trên PC với bản trước, 200.000 trạng thái ngẫu nhiên cho kết quả và gia tốc
  giống hệt từng bit.
- **Giới hạn thời gian giải.** Trước mỗi khoảng dự báo, bộ giải đọc bộ đếm DWT. Khi quá **7,5 ms**, nó bỏ phương án
  đang xét dở và trả phương án tốt nhất đã kiểm tra hết chân trời. Phương án chưa kiểm tra xong không bao giờ được
  dùng. Nếu bước Riccati đầy đủ không khả thi, bộ giải xét dãy của lượt trước, rồi dãy hãm, sau đó mới tới hai bước
  thu nhỏ 0,5 và 0,25. Thứ tự này giúp có sẵn một phương án dự phòng đã kiểm tra trước khi hết giờ. Khi không có ràng
  buộc thời gian, thứ tự xét không làm đổi nghiệm vì bộ giải vẫn chọn phương án khả thi có chi phí nhỏ nhất.
- **Khi hết giờ mà chưa có phương án nào đạt**, vòng thực dừng với `solver time budget, no checked plan`. Hạn cứng
  8 ms (`solver over 8 ms`) vẫn giữ làm lớp bảo vệ sau cùng. Lệnh `i` thêm dòng `Solver budget 7500 us: max N model
  evaluations per solve (41 = one plan, 201 = all five), budget_stops=K`.

Ước tính trên bo, **chưa đo**: thời gian giải chủ yếu nằm ở các lần tính mô hình, nên một phương án còn khoảng
41 × 83 µs ≈ 3,4 ms (trước 5,0 ms). Trường hợp xấu nhất được chặn ở 7,5 ms cộng một khoảng dự báo (2 lần tính,
≈ 0,2 ms). Kiểm chứng trên PC: `nmpc_test` thêm phép thử ngân sách 0/21/1000 bước và
`nmpc_firmware_test` thêm trường hợp hết giờ. Cả bốn test host đều đạt, build Debug/Release 0 lỗi, 0 cảnh báo.
**Chưa nạp bo.**

### Cập nhật 28/11/2026 — `NMPC_CMD v4` + `THREE_TIMER_OPM v7`: STEP đúng thời điểm, driver 1600 xung/vòng

Lượt chạy ngày 27/11/2026 còn rung nhẹ ở đoạn tốc độ thấp. Lô xung của mỗi khung được rải đều trong khung kế tiếp,
nên khi chỉ có 1–2 STEP/khung, một STEP có thể đến sớm hoặc muộn gần một khung so với lệnh liên tục.

- **STEP đặt đúng lúc lệnh đi qua nửa bước (hướng A).** Trong khung k, lệnh đi theo đoạn gia tốc hằng từ trạng thái
  lệnh. Firmware tính thời điểm lệnh vượt từng mốc nửa STEP, rồi phát STEP thứ n đúng thời điểm đó trong khung k+1.
  Lệnh tới driver vẫn trễ đúng một khung như trước. Chỉ hai trường hợp phải dời STEP: chờ DIR/ENA 3 ms sau arm hoặc
  đổi chiều, và STEP rơi vào khoảng 0,5 ms cuối khung, vì lô phải xong trước mốc khung kế tiếp.
- **MultiAxisStep phát theo lịch.** Job của NMPC mang mảng thời điểm cạnh lên của từng STEP, tính bằng µs từ mốc
  khung. Ngắt Update nạp từng shot OPM theo lịch và đặt cạnh lên theo bộ đếm DWT tính từ đầu job, nên trễ ngắt không
  cộng dồn qua các STEP. Hai cạnh lên luôn cách nhau ít nhất 63 µs (16 kHz), xung cao rộng 32 µs. HOME và lệnh `g`
  vẫn phát đều như cũ.
- **Driver 1600 xung/vòng.** DIP CZ880: SW1 ON, SW2 OFF, SW3 ON, SW4 ON (800 xung/vòng là SW1 OFF, SW2 ON, SW3 ON,
  SW4 ON; đối chiếu nhãn trên driver). Một STEP là 0,0225° cánh tay và 2,5 CNT encoder. Mọi phép đổi STEP sang CNT
  dùng phân số 5/2 (`ArmTravel::stepsToCounts`, làm tròn ra xa 0 khi kiểm tra hành trình). Sai lệch bám và bù tĩnh
  tính theo đơn vị 0,5 CNT; bù tĩnh khi đứng yên tối đa 9 STEP (22,5 CNT).
- **Giữ nguyên góc và tốc độ.** `MOTOR_MAX_HZ` = 16 kHz, tức 600 vòng/phút động cơ như giới hạn 8 kHz cũ. Mỗi khung
  chứa tối đa 151 STEP; NMPC giới hạn 150 STEP/khung = 337,5°/s như trước. Các hằng số tính bằng xung đều nhân đôi:
  HOME 200/240/100 Hz, CLEAR 40 xung (0,9°), pha dò cục bộ tối đa 120 xung, `j` tối đa 4000, mặc định `n160`, `t200`.
  **Ngân sách `j` nhập tay phải nhân đôi**, ví dụ `j200` cũ thành `j400`.
- Lệnh `?` in dòng `DRIVER: 1600 STEP/rev; set every CZ880 DIP to …`. Lệnh `i` thêm dòng cấu hình STEP và dòng
  `Max following error M1/M2/M3 (0.1 CNT)`: sai lệch bám lớn nhất giữa encoder và STEP đã phát trong lượt chạy.

Kiểm chứng trên PC: `nmpc_lag_test` đo độ lệch giữa số STEP đã phát và lệnh liên tục (trễ một khung), lấy mẫu mỗi
0,1 ms, bỏ qua lô có chờ DIR và 0,6 ms cuối khung. Với cùng 1600 xung/vòng, cách rải đều cũ lệch tối đa 0,97–1,49 STEP.
Cách mới lệch 0,50 STEP, đúng mức lượng tử hóa, trên mọi đích thử và mọi độ trễ driver τ = 0–80 ms. Mọi lượt đều
`ARRIVED`, 0 lần đảo DIR. `nmpc_firmware_test` kiểm tra thời điểm cạnh của các đoạn tốc độ hằng, gia tốc từ đứng yên
và cuối khung dày. Build Debug/Release 0 lỗi, 0 cảnh báo. Tải ngắt ba trục ở 16 kHz chưa đo.

**Chạy thật ngày 28/11/2026** (driver 1600 xung/vòng; SW6 ON ở vài lượt đầu, OFF ở các lượt sau): người vận hành xác
nhận **chuyển động mượt, hết rung**. 19 lượt `y`: 14 `ARRIVED`, 4 `settle timeout`, 1 `static offset beyond HOME
tolerance`; `missed_slots=0`, `solver_over8ms=0`, solve trung bình 4,40–4,56 ms. Sai lệch bám lớn nhất 4,5–7,5 CNT khi
SW6 ON và 10–30 CNT khi SW6 OFF. So CNT lúc đứng yên với IK của đích: driver dừng đúng lệnh (±1,2 CNT) khi không bù tĩnh;
các lần bù tĩnh lúc driver còn trôi làm tay dừng lệch tới 7,7 CNT và kéo dài thời gian tới `ARRIVED`. HOME nhóm hay lỗi
spread vì CTHT M2 cao hơn M1/M3 8° (889 CNT > 800). Hai vấn đề này được sửa ở bản kế tiếp.

**Trước khi arm bản này, đổi DIP cả ba driver sang 1600 xung/vòng.** Nếu driver còn để 800, mỗi STEP quay gấp đôi góc
firmware tính. Sau khoảng 80 STEP (1,8°), sai lệch bám vượt 200 CNT và firmware dừng. Không dùng cơ chế này để kiểm tra DIP.

**So sánh SW6 ON/OFF.** Nhãn CZ880 ghi SW6 ON cho hành trình ngắn, đáp ứng nhanh, khởi động/dừng thường xuyên; SW6 OFF
cho chuyển động liên tục. Chạy cùng chuỗi đích với mỗi vị trí SW6, sau mỗi lượt gõ `i` và ghi `Max following error`
cùng cảm nhận rung. Nếu SW6 OFF êm hơn nhưng sai lệch bám tăng gần 200 CNT, driver đang lọc mạnh hơn và trễ hơn.

### Cập nhật 28/11/2026 (sau chạy thật) — `GROUP_HOME v3` + `NMPC_CMD v5`: chốt mốc và bù tĩnh khi đứng yên thật

Sửa ba vấn đề thấy trong log chạy thật cùng ngày:

- **HOME chốt mốc khi encoder đứng yên.** Sau lần chạm cuối của pha SLOW, driver còn bám nốt độ trễ: tay trôi lên thêm
  8–10 CNT sau khi đặt CNT = 0, nên lượt `y` đầu tiên phải bù tĩnh. Nay firmware chỉ đặt mốc khi CNT giữ trong ±1
  (`HOME_STILL_COUNTS`) suốt 100 ms (`HOME_STILL_MS`). Quá 1,5 s kể từ lúc dừng (`HOME_STILL_TIMEOUT_MS`) thì vẫn đặt mốc,
  vì driver có thể rung ±1–2 CNT mãi. Giới hạn trôi tại điểm chạm 50 CNT vẫn giữ.
- **Spread nhóm tính đến góc CTHT.** CTHT M2 ở 22°, M1/M3 ở 14°: từ tư thế đều, M2 dừng trước và M1/M3 phải đi thêm
  889 CNT, vượt ngưỡng 800 CNT. Khi một tay đã chạm CTHT trong pha SEEK, các tay có CTHT ở góc nhỏ hơn được đi thêm
  đúng chênh lệch góc đó (`switchAllowance` trong `XX_home.cpp`). Tay đi quá một tay đã dừng mà không do chênh góc CTHT
  vẫn bị dừng ở 800 CNT. Đó là trường hợp M2 phát 2114 xung chưa chạm CTHT trong log, nghi trượt khớp nối.
- **Bù tĩnh khi đứng yên thật** (`NMPC_CMD v5`). Trước đây firmware coi "đứng yên" là tốc độ lọc ≤ 0,5°/s và bù 1 STEP
  mỗi lần. Driver còn trôi hoặc vọt sau khi lệnh dừng nên phép bù sai, có lượt tay dừng lệch 7,7 CNT. Nay:
  - chỉ xét bù khi CNT của cả ba trục giữ trong ±1 suốt 300 ms;
  - chỉ bù sai lệch ≥ 5 CNT khi TCP đã trong dung sai 0,5 mm (ngoài dung sai thì bù từ 1 STEP);
  - bù toàn bộ sai lệch trong một lần quyết định, nhưng đưa vào lệnh **1 STEP mỗi khung** (2,25°/s) để không dồn
    xung. `ARRIVED` chờ tới khi phần bù đã vào hết.

Kiểm chứng trên PC: `nmpc_lag_test` thêm mô hình driver có phần sai lệch bám nhả chậm (trôi theo sau hoặc vọt rồi quay
lại, sai lệch bám 10–80 CNT như khi SW6 OFF). Với logic bù cũ, các ca này bù sai 1–3 STEP, dừng lệch tới 0,21 mm và một ca
đảo DIR. Logic mới không bù, `ARRIVED` sau 220–223 khung, sai số sau khi đứng yên ≤ 0,08 mm. Tay giữ cao hơn mép 20 CNT
vẫn được bù đúng 8 STEP, `ARRIVED` sau 263–269 khung (logic cũ 300–320). `home_test` thêm ca trôi sau điểm chạm, ca
rung không dừng, ca chênh góc CTHT (1790/1460/1800 STEP như robot) và ca M2 đi quá M1/M3 (dừng ở 2111 STEP, robot 2114).
Các test mới đều thất bại với code v4 và đạt với code mới. Build Debug/Release 0 lỗi, 0 cảnh báo. Đã chạy trên robot
cùng bản `NMPC_CMD v6` ngày 30/11/2026 (kết quả ở mục dưới).

### Cập nhật 30/11/2026 — `NMPC_CMD v6`: tham chiếu đi trước một khung

Lô STEP tính từ mẫu khung k chỉ được phát trong khung k+1. Đến v5, bài toán ở mẫu k vẫn bám tham chiếu tại t_k, t_k+10 ms…,
nên chuyển động thực luôn trễ tham chiếu r(t) một khung: mô phỏng gắp–đặt 2 s lệch 1,58 mm RMS so với r(t), dù chỉ lệch
0,002 mm so với r(t − 10 ms). Nay nút j dùng r(t_k + (1 + j)·10 ms) (`referenceLeadFrames` = 1 trong `XX_nmpc.cpp`,
`Nmpc.ref_lead` trong `params/`, kiểm bằng `test_firmware_match`). Trạng thái đầu, ràng buộc, lập lịch STEP, giám sát và
điều kiện `ARRIVED` không đổi.

Kiểm chứng trên PC: `nmpc_lag_test` đo thêm |STEP đã phát − r(t)| cùng thời điểm (ngoài thời gian chờ DIR và cuối khung):
0,500 STEP ở mọi ca, tức chỉ còn làm tròn; cùng test với `referenceLeadFrames` = 0 cho 2,34 STEP và thất bại. 4/4 test host
đạt; build Debug/Release 0 lỗi, 0 cảnh báo.

**Chạy thật ngày 30/11/2026** (log PuTTY, banner `GROUP_HOME v3 + NMPC_CMD v6`, bàn động trống): HOME nhóm chạy 2 lần,
cả hai đạt ngay lần đầu, lần thứ hai ngay sau `d` (ngắt driver). Sau khi chốt mốc, CNT còn trôi 1–3 CNT (trong dung sai
20 CNT). **13/13 lượt `y` ARRIVED, lượt nào cũng đúng 220 khung** (2 s quỹ đạo + 0,2 s giữ), không lượt nào phải bù tĩnh
(trim 0,0,0). Đích nối tiếp nhau, gồm cả điểm lệch tâm: x từ −78 đến 58 mm, y từ −90 đến 64 mm, z từ −386 đến −478 mm.
Solve trung bình 4,42–4,49 ms, lớn nhất 4,59 ms; sample_to_update trung bình 5,12–5,24 ms, lớn nhất 5,35 ms; mỗi lần giải
41 lần tính (chỉ phương án Riccati đầy đủ), `budget_stops=0`, `missed_slots=0`, `solver_over8ms=0`, `cycle_over10ms=0`,
không lượt nào dùng phương án giảm hay hãm. Sai lệch bám lớn nhất mỗi lượt 5,5–16,5 CNT (giới hạn 200), lớn nhất ở M1.
So với v4 (28/11): 14/19 ARRIVED sau 220–468 khung, 4 `settle timeout`, 1 `static offset beyond HOME tolerance`.
Trạng thái SW6 trong lượt này không được ghi lại.

### Cập nhật 30/11/2026 — `NMPC_CMD v7`: đường tròn và gắp–thả như mô phỏng

- `q0` / `q1` / `q2` + Enter chọn chế độ cho `y` (LIVE) và `v` (BENCH): điểm (đích `@`), đường tròn, gắp–thả;
  `x<N>` + Enter đặt số vòng / chu kỳ (1..10, mặc định 3). Nhập `@` là quay về chế độ điểm. `i` in chế độ đang chọn.
- Hai quỹ đạo là `Traj.mode` 1 và 2 của mô phỏng (`lib/RobotDelta_Traj.m`): đường tròn bán kính 60 mm quanh tâm
  (0; 0; −431,35) mm, 2 s mỗi vòng, bán kính tăng dần trong 1 s đầu; gắp–thả A/B = tâm ∓ 60 mm theo x, thấp hơn 20 mm,
  nhấc 40 mm, 2 s mỗi chu kỳ A→B→A, vào A từ tâm trong 1 s. Khi số chu kỳ hữu hạn (mô phỏng: `Traj.cycles`), đường tròn
  thu bán kính về tâm trong 1 s cuối, gắp–thả dừng tại A; cả hai kết thúc với vận tốc và gia tốc bằng 0. Hình dạng chép
  tay ở `DeltaNMPC.h`, `test_firmware_match` so với `params/`.
- Mỗi lượt đi 2 s theo khớp (như chạy điểm) từ tư thế hiện tại tới tâm, rồi chạy quỹ đạo; `ARRIVED` xét tại điểm cuối
  như chạy điểm (0,5 mm, 0,5°/s, 0,2 s; chờ tối đa 3 s sau khi tham chiếu kết thúc). Ba vòng tròn: 2 + 8 s; ba chu kỳ
  gắp–thả: 2 + 7 s.
- Tham chiếu khớp tính bằng IK và đạo hàm chính xác (`DeltaNMPC::jointReference`), không lấy sai phân; cửa sổ dự báo
  dịch một nút mỗi khung nên mỗi khung chỉ tính một nút mới. Trước khi chạy, firmware kiểm tra cả quỹ đạo mỗi 10 ms (IK
  nhánh dưới có FK xác nhận, hành trình khớp đã hiệu chuẩn, vận tốc, gia tốc, hình học, mô-men); vi phạm thì không chạy
  và in thời điểm. Đường tròn cách giới hạn khớp gần nhất 1,77° (M1 tới 48,2° so với 50°), gắp–thả 3,79°; tốc độ khớp
  tới ~58°/s (≤ 26 STEP/khung).
- Một lô STEP chỉ có một chiều: khi một trục đổi chiều giữa khung, phần lệnh vượt qua điểm quay đầu (≤ a·Ts²/8 ≈ 0,19 STEP
  ở 341°/s²) không được phát, nên số STEP lệch lệnh tối đa ~0,56 STEP thay vì 0,50 (≈ 0,004°).

Kiểm chứng trên PC:
- `nmpc_test` so với bảng xuất từ mô phỏng (`tools/export_path_table.m` → `tests/path_table.h`, 29 mẫu, sai phân trung tâm
  h = 1e-4 s): TCP và góc khớp lệch < 1e-3 mm / 1e-3°, vận tốc ~1e-5°/s, gia tốc ~2e-4°/s² (tại điểm nối đoạn tới 0,15°/s²
  vì sai phân của MATLAB vắt qua bước nhảy độ giật); hai quỹ đạo 1 và 3 chu kỳ qua kiểm tra trước với giới hạn hiệu chuẩn.
- `nmpc_lag_test` từ HOME, 2 chu kỳ, driver trễ 0/10/20 ms: đường tròn ARRIVED sau 820–821 khung, gắp–thả 724–728 khung,
  không bù tĩnh, |STEP − r(t)| ≤ 0,56 STEP, sai lệch bám ≤ 131 CNT ở trễ 20 ms (robot đo được ~5 ms). Trễ trên ~30 ms sẽ vượt
  giới hạn 200 CNT ở tốc độ 58°/s.
- `nmpc_firmware_test`: lệnh `q`/`x` (giá trị sai giữ nguyên lựa chọn), `@` trả về chế độ điểm, BENCH đường tròn và gắp–thả.
- Simscape (`test_path_simscape`, cùng quỹ đạo 2 chu kỳ, acados + robot đầy đủ, lệnh trễ 1 khung, tham chiếu sớm 1 khung):
  đường tròn 6 s TCP so với r(t) RMS/max 0,0001/0,0012 mm, |τ| ≤ 0,604 N·m; gắp–thả 5 s 0,0003/0,0022 mm, |τ| ≤ 0,637 N·m;
  không dự phòng/FAULT, dừng đúng điểm cuối (lệch < 1e-5 mm). Các test MATLAB khác vẫn đạt (12, 8, 14, 5, 9).
- Build Debug/Release 0 lỗi, 0 cảnh báo; RAM ~11,9 KB, Flash Release 59 KB.

Lần nạp đầu trên bo (30/11/2026, log PuTTY): chạy điểm vẫn ARRIVED đúng 220 khung (sai lệch bám max 11,5 / 10,5 CNT).
BENCH đường tròn 2 vòng, hai lần cho số giống hệt: ARRIVED sau 820 lần cập nhật, solve TB/max 4324/4384 µs,
`sample_to_update` 4460/4600 µs, 41 lần tính, `budget_stops=0`, `missed_slots=0`. **Chưa chạy LIVE đường tròn**: log chỉ
có `v`, mà BENCH không phát xung nên robot đứng yên là đúng. Phím gõ trong lúc NMPC chạy (BENCH đường tròn dài 8,2 s) bị
bỏ mà không báo gì, nên một `y` gõ trong khoảng đó sẽ mất. Sửa cùng ngày (chưa nạp): firmware đếm các phím bị bỏ (trừ `!`
và `d`, vẫn dừng như cũ) và in `Ignored N key(s) typed during the NMPC run …` sau báo cáo; dòng mở đầu BENCH ghi rõ robot
đứng yên và phải gõ `y` sau báo cáo. Host 4/4, Debug/Release 0 lỗi, 0 cảnh báo.

Cùng log: HOME lại từ (12; −58; −470) mm lỗi spread. Hai tay M1/M3 lệch nhau 7,2° ngay từ đầu (IK 39,8° / 47,0°), đúng bằng
ngưỡng 800 CNT; HOME nhóm cần bắt đầu khi các tay ngang nhau (nằm bàn sau `d`). Từ tâm (0; 0; −431) M1/M3 lệch 810 CNT nên
cũng sẽ lỗi. Trong lần lỗi đó M2 chạm CTHT ở CNT +511, tức tay M2 lệch 4,6° so với động cơ kể từ HOME đầu phiên, trong khi
M1/M3 chỉ lệch 3–4 CNT. Xem mục nghi trượt khớp nối M2 trong `HANDOFF.md`.

Thử trên robot: HOME như thường lệ, `q1` Enter, `x2` Enter, rồi `y`; sau lượt gõ `i`. Muốn đo thời gian giải thì gõ `v`
trước, nhưng chờ báo cáo `NMPC BENCH: …` in xong rồi mới gõ `y`. Tương tự với `q2`. Đường tròn đi sát giới hạn dưới của
M1, sẵn sàng `!`.

### Cập nhật 30/11/2026 — CTHT M2 14° sau khi sửa khớp nối; bù tĩnh lớn trước, nhỏ sau

- Người dùng sửa khớp nối tay M2 (hết trượt) và đo lại góc chạm CTHT của M2: **14°** (trước 22°). Đã sửa ở
  `params/RobotDelta_JointTravel.m` và sinh lại `ArmTravelLimits.h`: CTHT 14/14/14°, khoảng làm việc [14°, 50°] cho cả ba
  tay (M2 thêm 8° phía trên). HOME ở CTHT nay ở TCP ≈ (9,9; −26,6; −354,3) mm (trước (−18,4; −40,2; −363,2) mm).
- HOME nhóm: `switchAllowance` giữ nguyên, nhưng khi ba góc bằng nhau thì không còn phần cộng 889 CNT. Tay nào dừng sớm
  hơn tay khác quá 800 CNT đều báo spread. HOME từ tư thế nằm bàn (sau `d`) vẫn đi đều.
- Bù tĩnh khi đứng yên: khi TCP ngoài dung sai, firmware cũ hạ ngưỡng xuống 1 STEP cho cả ba trục cùng lúc. Với HOME mới,
  ca thử "driver trôi chậm (như SW6 OFF) + M3 bị giữ trên cạnh 20 CNT" làm M2 bị bù nhầm 2 STEP và lệch 0,15 mm sau khi
  đứng yên: M2 nay đi xa hơn 8° nên sau cửa sổ 300 ms còn trôi ~4 CNT. Nay độ lệch ≥ 5 CNT được bù trước rồi chờ cửa sổ
  đứng yên kế tiếp; ngưỡng 1 STEP chỉ dùng khi không còn độ lệch lớn mà TCP vẫn ngoài dung sai. Ca đó nay chỉ bù M3
  (9 STEP), lệch sau khi đứng yên 0,068 mm.
- Test host: `home_test` (góc mặc định 14°; ca chênh góc CTHT đặt rõ 14/22/14° như lệnh `%`; ca mới với ba góc bằng nhau:
  tới CTHT cùng lúc thì đạt, M2 dừng sớm 825 CNT thì báo spread; hành trình M2 4000 CNT), `nmpc_firmware_test` (in
  `1400,1400,1400`, giới hạn hành trình M2 theo `ArmTravel::maxDownCounts`), `nmpc_test` (giới hạn lấy thẳng từ
  `ArmTravelLimits.h`; dự trữ góc đường tròn 1,77°, gắp–thả 3,84°), `nmpc_lag_test` (đường tròn ARRIVED 820–821 khung,
  gắp–thả 724–727, sai lệch bám ≤ 132 CNT ở trễ 20 ms). 4/4 đạt; Debug/Release 0 lỗi, 0 cảnh báo.
- **Chạy thật 30/11/2026 (tối):** người dùng nạp bản này; HOME đưa M2 về đúng CTHT 14°; chạy điểm, đường tròn và gắp–thả
  đều mượt (ghi nhận của người dùng, chưa có log số: cần ARRIVED / số khung, sai lệch bám, thời gian giải cho ĐATN Bảng 4.10).
- MATLAB: solver acados, `RobotDelta_NMPC.slx` và gói mô phỏng sinh lại; 6 test đạt (12, 8, 14, 5, 9, 2). Biên góc tới
  CTHT: đường tròn 9,38°, gắp–thả 9,66° (trước: gắp–thả 3,79° do CTHT M2 22°); tới giới hạn dưới vẫn 1,77° / 3,84°.
- Sau khi nạp: HOME từ bàn; `m` phải thấy `edge=1400 home=1400` ở cả ba tay, `i` in `upper CTHT angles (0.01 deg)=1400,1400,1400`.

### Cập nhật 30/11/2026 — `NMPC_CMD v8`: vẽ chữ UET bằng bút (`q3`)

- **Lệnh:** `@x,y,z` + Enter (tâm dòng chữ; z = độ cao TCP khi bút vừa ép nhẹ giấy), `q3` + Enter, rồi `y`. Có thể
  gõ `y` ngay sau `@` để thử độ cao bút bằng một lượt chạy điểm (bút chấm tại tâm). Nhập `@` là quay về chạy điểm, nên
  luôn nhập `@` trước `q3`. `x<N>` không áp dụng cho `q3`. `v` (BENCH) không cần `@`: dùng tâm mặc định (0; −16; −420) mm.
- **Hình chữ:** "UET" dạng viền kín như mẫu vẽ bằng bút, cao 50 mm, nét rộng 10 mm, chữ rộng 36 / 30 / 36 mm, cách
  nhau 8 mm: dòng chữ 118 × 50 mm, tâm tại đích `@`. Chữ đọc xuôi khi đứng phía M1 nhìn vào robot (x sang phải, y ra
  xa). Mỗi chữ: di chuyển với bút nhấc 10 mm tới góc trên bên trái, hạ bút, vẽ hết viền (đáy chữ U là hai nửa vòng
  tròn), nhấc bút; cuối cùng về lại trên tâm.
- **Quỹ đạo:** 38 đoạn thẳng / cung trong không gian công tác. Mỗi đoạn chạy theo đa thức bậc 5 của độ dài và dừng hẳn ở
  hai đầu, nên góc chữ không bị bo tròn. Tốc độ đỉnh 40 mm/s khi vẽ và khi nhấc / hạ bút, 80 mm/s khi di chuyển với bút
  nhấc. Tổng 36,7 s sau 2 s đi tới trên tâm; ARRIVED xét tại điểm cuối (trên tâm).
- **Một nguồn với mô phỏng:** bảng đoạn sinh từ MATLAB (`Draw` trong `params/RobotDelta_Params.m`,
  `lib/RobotDelta_DrawPath.m`) bằng `tools/export_draw_path.m` thành `App/Libs/DrawPath.h` (không sửa tay). Mô phỏng dùng
  cùng bảng (`Traj.mode` 5). Đổi cỡ chữ, tốc độ hay nội dung: sửa `Draw` / `RobotDelta_DrawPath.m`, chạy
  `export_draw_path` và `export_path_table`, build lại; `test_firmware_match` báo nếu header cũ.
- **Kiểm tra trước khi chạy** như `q1` / `q2`: cả quỹ đạo, mỗi 10 ms. Tâm quá thấp hoặc quá lệch làm chữ ra ngoài vùng
  làm việc thì lượt không bắt đầu và firmware in thời điểm vi phạm. Ở tâm mặc định: biên góc 4,10° tới CTHT, 9,55° tới
  50°; khớp nhanh nhất 12,5°/s.
- **Cơ khí:** giá bút có lò xo (bút cứng tì vào bàn làm sai lệch bám vượt 200 CNT và firmware dừng); bút ở tâm bàn động;
  chọn chiều dài bút để bút chạm giấy khi TCP ở khoảng −420 mm; mặt giấy song song mặt XY của robot (đo z chạm giấy ở
  các góc vùng 118 × 50 mm).

Kiểm chứng trên PC (trước khi nạp bo):
- `nmpc_test`: 18 mẫu của quỹ đạo vẽ khớp MATLAB (tổng 47 mẫu); liên tục và dừng hẳn ở 37 chỗ nối đoạn; kiểm tra trước
  cả quỹ đạo tại tâm mặc định đạt (biên 4,10°).
- `nmpc_firmware_test`: `q3` khi chưa có `@` bị từ chối ở LIVE; BENCH vẽ ARRIVED; tâm (0; −16; −470) bị kiểm tra trước
  từ chối, không phát xung.
- `nmpc_lag_test`: vẽ từ HOME, driver trễ 0 / 20 ms: ARRIVED sau 3894 / 3895 khung, |STEP − r(t)| ≤ 0,505 STEP, sai lệch
  bám ≤ 34 CNT, TCP sau khi dừng lệch 0,084 mm. 4/4 test host đạt.
- Build Debug/Release 0 lỗi, 0 cảnh báo; Flash Release 63,2 KB (+3,4 KB).
- Simscape (`test_draw_simscape`, NMPC acados + robot đầy đủ, tâm mặc định): 36,74 s, TCP so với r(t) RMS / lớn nhất
  0,0001 / 0,0006 mm, cả lúc bút chạm giấy (5953 mẫu) lớn nhất 0,0006 mm; |τ| ≤ 0,669 N·m; không dự phòng / FAULT; dừng
  đúng trên tâm. Các test MATLAB khác vẫn đạt (`test_firmware_match` 6 gồm `DrawPath.h`, 12, 8, 14, 9, đường tròn /
  gắp–thả 2). Chạy trên robot thật ngày 02/12/2026 cùng v9 (mục dưới); nét vẽ thật chưa đo.

### Cập nhật 01/12/2026 — `NMPC_CMD v9`: đường tròn và gắp–thả ở z = −420 mm (chạy thật 02/12/2026)

- Tâm của `q1` / `q2` hạ từ (0; 0; −431,35) xuống **(0; 0; −420) mm**, cùng cao độ với `q3` (tâm mặc định (0; −16; −420)).
  Gắp–thả: A/B = (∓60; 0; −420) mm, tức gắp và thả ở z = −420 mm (trước: thấp hơn tâm 20 mm), nhấc 40 mm (đỉnh z = −380 mm).
  Bán kính 60 mm, 2 s mỗi vòng / chu kỳ, vào / ra 1 s không đổi. Nguồn: `Traj.centre`, `Traj.pA/pB` trong
  `params/RobotDelta_Params.m` (vị trí nghỉ `Traj.home` giữ nguyên); `DeltaNMPC.h` chép tay, `test_firmware_match` kiểm tra.
- Dự trữ góc khớp dọc quỹ đạo (kiểm tra trước mỗi 10 ms) với CTHT 14°: đường tròn 6,21° tới CTHT (M3 lên tới 20,21°) và
  4,33° tới 50° (M1 hạ tới 45,67°); gắp–thả **1,29° tới CTHT** (M3 lên tới 15,29° ở đỉnh nhấc) và 11,49° tới 50°. Với góc
  CTHT hiện tại (02/12/2026, mục dưới): 7,96° / 4,33° và 3,04° / 11,49°. Muốn dư hơn (tính với CTHT 14°):
  nhấc 30 mm → 3,58°, nhấc 20 mm → 5,64°, hoặc A/B thấp hơn tâm 20 mm như cũ → 6,64° / 6,67°.
- Kiểm chứng: host 4/4 (47 mẫu khớp MATLAB; đường tròn ARRIVED 820 khung, gắp–thả 724 khung, tối đa 27 xung/khung; driver
  trễ 20 ms: sai lệch bám 72 / 135 CNT, dưới giới hạn 200); Debug / Release 0 lỗi, 0 cảnh báo (Release text 63 204 B);
  MATLAB `test_firmware_match` 6, `test_joint_travel` 12, `test_nmpc_guard` 8, `test_nmpc_point` 14, `test_path_simscape` 2
  (TCP lớn nhất 0,0012 / 0,0023 mm, |τ| 0,613 / 0,666 N·m). Chạy thật 02/12/2026: mục dưới.
- Sau khi nạp: `?` phải thấy `NMPC_CMD v9`; `q1` in `around (0,0,-420) mm`, `q2` in `A/B=(-60/60,0,-420) mm`.

### Cập nhật 02/12/2026 — góc CTHT từ log encoder: M1/M2/M3 = 13,75° / 11,11° / 12,25° (đã nạp, chạy thật 02/12/2026)

- Người dùng đo bằng encoder (01/12/2026): tay nằm bàn, `z`, `e` + `h` → CNT lúc về HOME 4473 / 4769 / 4640; `d`, giữ
  bàn động hạ về bàn → −4471 / −4763 / −4638. Hai chiều lệch 2 / 6 / 2 CNT; góc = 54° − trung bình × 0,009°/CNT. Bộ số
  14,36° / 11,15° / 12,85° ghi ngày 01/12 là quy đổi nhầm (M1, M3 lệch 0,6°, TCP lệch ~3 mm), đã thay, chưa từng nạp bo.
- Sửa `params/RobotDelta_JointTravel.m`, sinh lại `ArmTravelLimits.h` (`upperSwitch = {1375, 1111, 1225}`, giới hạn dưới
  vẫn 50°), solver acados và `RobotDelta_NMPC.slx`. Hành trình tới 50°: 36,25° / 38,89° / 37,75° (M2 4321 CNT). HOME ở
  CTHT tại TCP ≈ (13,6; −19,6; −348,2) mm.
- HOME nhóm: từ tư thế nằm ngang M1 dừng trước, M3 được đi thêm 166 CNT và M2 thêm 293 CNT (`switchAllowance`). Từ tâm
  (0; 0; −431) quãng đi M1/M3 chênh 644 CNT (với 14°: 810 CNT, vượt 800), nhưng vẫn nên HOME từ bàn.
- Biên góc (kiểm tra trước, tâm `q1`/`q2` −420): đường tròn 7,96° tới CTHT / 4,33° tới 50°; gắp–thả **3,04°** (M3 lên tới
  15,29°) / 11,49°; vẽ chữ 5,85° / 9,55°.
- Test host 4/4: `home_test` lấy góc từ `ArmTravelLimits.h`, ca ba góc bằng nhau đặt rõ 14°, ca góc đo dùng số đếm từ bàn
  của robot (1789/1908/1856 STEP: đạt; M2 trượt 330 STEP: dừng ở ~2227); `nmpc_lag_test` trở lại một ngưỡng 0,12 mm (ca
  tay M3 giữ cao 20 CNT + driver trôi: 0,065 mm; 14°: 0,068 mm). ARM Debug/Release 0 lỗi, 0 cảnh báo (Release text 63 204 B).
- Sau khi nạp: `m` phải thấy `edge=1375 / 1111 / 1225` ở M1/M2/M3; `i` in `upper CTHT angles (0.01 deg)=1375,1111,1225`.

### Chạy thật 02/12/2026 — `NMPC_CMD v9`, CTHT 13,75° / 11,11° / 12,25° (log PuTTY của người dùng)

- Banner `NMPC_CMD v9`; HOME nhóm hoàn tất ngay lần chạy đầu sau khi đặt chiều và `j` (lần gõ `h` trước đó bị từ chối vì
  chưa đặt); `m` thấy `edge=1375 / 1111 / 1225`; sau HOME số đếm M2 / M3 trôi 2 / 3 CNT, bù tĩnh 0.
- 9 lượt LIVE liên tiếp, không HOME lại, tất cả ARRIVED với `reduced=0 brake=0 missed_slots=0 solver_over8ms=0
  cycle_over10ms=0 budget_stops=0`, bù tĩnh 0,0,0: điểm (−60; 8; −466), (74; −44; −402), (0; −16; −420) → 220 khung;
  `q1` ba vòng (3 lượt) → 1020 / 1020 / 1021 khung; `q2` ba chu kỳ (2 lượt) → 924 / 924; `q3` tâm (0; −16; −420) → 3894
  khung (đúng như `nmpc_lag_test`).
- Giải TB 4,37–4,48 ms, lớn nhất 4,60 ms; mẫu → cập nhật lớn nhất 5,45 ms (gắp–thả). Sai lệch bám lớn nhất 18,0 CNT (M1,
  gắp–thả); đường tròn ≤ 17,5 CNT, vẽ chữ ≤ 10,5 CNT (giới hạn 200). TCP vẫn suy từ encoder; nét vẽ thật chưa đo.

### Cập nhật 02/12/2026 — `NMPC_CMD v10`: gắp–thả giữa hai điểm tự nhập (`q4`, chạy thật 02/12/2026)

- **Lệnh** (CAD mm, kết thúc bằng Enter): `<x,y,z` = điểm A (gắp), `>x,y,z` = điểm B (thả), z hai điểm có thể khác nhau;
  `=T,H` = T ms cho một chu kỳ A → B → A (400..20000, làm tròn bội 20 ms) và độ nhấc H mm so với điểm cao hơn (0..100),
  mặc định 2000,40 như `q2`; `q4` chọn chế độ; `x<N>` số chu kỳ; `v` / `y` chạy BENCH / LIVE. Điểm và T, H giữ trong RAM.
- **Quỹ đạo:** cùng nửa chu kỳ với `q2` (`pickHalf`): tiến độ cycloid theo B − A và bướu nhấc 64s³(1−s)³ biên độ
  H + |zB − zA|/2, nên đỉnh cao hơn điểm cao hơn khoảng H (nhỉnh hơn vài mm khi hai độ cao chênh nhiều); vận tốc và gia
  tốc bằng 0 ở A, B. Đi khớp 2 s tới A, `x` chu kỳ, dừng tại A. Với hai điểm của `q2` thì trùng `q2` bỏ 1 s vào từ tâm.
- **Kiểm tra:** mỗi điểm khi nhập (IK nhánh dưới, hành trình đã hiệu chuẩn, khớp cầu / góc thanh truyền / mô-men lúc
  đứng yên; A, B phải khác nhau) → `q4 A/B ... stored` hoặc `rejected` kèm lý do. Sau mỗi thay đổi (`<`, `>`, `=`, `q4`)
  và trước mỗi `v`/`y`: cả quỹ đạo mỗi 10 ms như `q1`–`q3` (một chu kỳ, các chu kỳ giống nhau) cộng **giới hạn riêng
  150°/s cho tốc độ khớp** (ban đầu 120°/s; nâng sau khi chạy thật, mục dưới; giới hạn phát xung 337,5°/s cho phép sai
  lệch bám sát 200 CNT).
  Đạt: `q4 check OK: top z=…; smallest margin (0.1 deg) to CTHT=… (M…), to the lower limit=… (M…); max joint speed=…`.
  Không đạt: thời điểm và lý do (`M3 above its CTHT`, `M1 below its lower limit`, `q4 joint speed above 150 deg/s`,
  `acceleration, torque, ball-joint tilt or link angle`); `y`/`v` từ chối.
- **Cặp điểm gợi ý để thử** (ước tính góc khớp; firmware sẽ kiểm tra lại): `<-50,20,-430` `>50,-20,-430` `=2000,40`
  (cách CTHT ≈ 5,6°, cách 50° ≈ 8,5°, ≈ 58°/s); `<-40,30,-440` `>50,-20,-410` `=2400,30` (B cao hơn 30 mm; ≈ 4,6° / 4,7°,
  ≈ 52°/s; cặp dùng trong test). `<-30,40,-460` bị từ chối (M1 quá 50°). Với nhấc 40 mm và 2 s, cặp thứ hai chỉ còn
  ≈ 2° tới CTHT.
- **MATLAB:** `Traj.mode` 6 trong `lib/RobotDelta_Traj.m` (`Traj.pA/pB/lift/period`, chung `nuaGapDat` với mode 2);
  `export_path_table` thêm 15 mẫu mode 6 và ghi cặp điểm thử `pickSample` vào `tests/path_table.h` (mẫu cũ không đổi).
- **Kiểm chứng (02/12/2026):** host 4/4 — `nmpc_test` (62 mẫu khớp MATLAB; `q4` với điểm `q2` = `q2` bỏ 1 s vào; cặp thử
  dự trữ 4,55°), `nmpc_firmware_test` (điểm ngoài vùng / quá 50° / trùng nhau bị từ chối, T 300 ms ngoài khoảng, T 400 ms
  vượt giới hạn tốc độ, H 100 mm không khả thi, làm tròn 2410 → 2420 ms, BENCH `q4` hai chu kỳ ARRIVED), `nmpc_lag_test` (`q4` từ
  HOME, driver trễ 0 / 10 / 20 ms: ARRIVED 703–707 khung, sai lệch bám ≤ 118 CNT, lệch sau khi dừng ≤ 0,081 mm);
  ARM Debug / Release 0 lỗi, 0 cảnh báo (Release text 67 696 B, +4,5 KB); MATLAB `test_firmware_match` 7, 12, 14, 8,
  `test_path_simscape` 3 (`q4`: TCP RMS / lớn nhất 0,0003 / 0,0036 mm so với r(t), |τ| 0,645 N·m, nghiêng bi ≤ 8,0°,
  không dự phòng, dừng đúng A; đường tròn / `q2` như trước), `test_nmpc_point_simscape` 9, `test_draw_simscape` 1.
- **Chạy thật 02/12/2026 tối (log PuTTY của người dùng, giới hạn 120°/s):** HOME lần đầu; `q0`/`q1`/`q2`/`q3` như trước
  (sai lệch bám ≤ 12 / 14,5 / 18 / 9,5 CNT). `q4` ba chu kỳ, đều ARRIVED, `reduced=0 brake=0 missed_slots=0`, bù tĩnh 0:
  (−50; 20; −430)/(50; −20; −430) 2000 ms, 40 mm (58°/s): 824 khung, sai lệch ≤ 18,5 CNT; (−40; 30; −440)/(50; −20; −410)
  2400 ms, 30 mm (52°/s): 944 khung, ≤ 22 CNT; cặp đầu 1200 ms (96°/s): 587 khung, ≤ 31,5 CNT, mẫu → cập nhật ≤ 5,68 ms;
  (−50; 30; −440)/(50; −30; −400) 1500 ms, 30 mm (96°/s): 677 khung, ≤ 35 CNT, giải ≤ 4,73 ms, mẫu → cập nhật ≤ 5,86 ms.
  Kiểm tra từ chối đúng khi vượt 120°/s (1000 ms + 50 mm; 1200 ms với B ở −400/−410). Người dùng: chạy mượt, không rung.
- **Giới hạn 120 → 150°/s (02/12/2026, người dùng đồng ý nâng):** sai lệch bám tăng ≈ 0,38 CNT mỗi °/s (trễ hiệu dụng
  ≈ 3 ms) → ≈ 55 CNT ở 150°/s. Ở tốc độ cao, các STEP rơi vào ~0,5 ms cuối khung bị dồn sớm để xong trước cửa sổ 9,5 ms:
  `nmpc_lag_test` (cặp đầu, driver trễ 0 / 5 ms) cho STEP đi trước lệnh 0,95 bước ở 1,2 s (96°/s, 43 STEP/khung, như đã
  chạy mượt) và 2,2 bước ở 0,8 s (≈ 144°/s, 64 STEP/khung; sai lệch bám 87 CNT với trễ 5 ms). Nên thử tăng dần (1000 rồi
  800 ms cho cặp đầu) và để ý rung / tiếng kêu. Host 4/4 (ca nhanh có ngưỡng theo gia tốc và mật độ cuối khung), ARM 0/0.

### Cập nhật 03/12/2026 — `NMPC_CMD v11`: lưới chấm hiệu chuẩn (`q5`, chạy thật 04/12/2026)

Lý do: ảnh nét bút ngày 02/12/2026 cho thấy hình vẽ bị kéo xiên có hệ thống (giãn ≈ +5% theo ≈ 36°, co ≈ −5% theo
≈ 126°, hệ trục robot) trong khi robot lặp lại rất tốt; mô hình động học cho thấy lệch góc 0 CTHT chỉ gây 0,6%/°, còn
sai hình học (vị trí mặt phẳng tay dọc trục, gá động cơ xoay, tỉ lệ khớp) mới gây được kiểu méo này
(`Workspace/phan_tich_anh_but_2026-12-03/`). Cần đo vị trí thật của TCP tại nhiều điểm biết trước.

- **Lệnh:** gắn bút như `q3`, dán giấy ô li 1 cm phẳng, tìm độ cao giấy bằng `@0,-8,z` + `y` (hạ z dần tới khi bút chạm,
  ép thêm 1–2 mm), rồi `@0,-8,z`, `q5`, `y`. Robot chấm **5 × 5 điểm cách nhau 25 mm** (±50 mm) quanh đích `@`, theo hàng
  ziczac từ góc trên bên trái (nhìn từ phía M1, x sang phải, y ra xa): đi tới điểm với bút nhấc 10 mm, hạ bút, giữ 0,3 s,
  nhấc bút; 48,3 s sau 2 s đi khớp tới phía trên tâm, kết thúc ở đó. `v` (BENCH) không cần `@`: tâm (0; −8; −420).
- **Một nguồn:** `Calib` trong `params/RobotDelta_Params.m` → `lib/RobotDelta_DotPath.m` (cùng định dạng 14 cột với
  `RobotDelta_DrawPath`) → `Traj.mode` 7 trong mô phỏng và `App/Libs/CalibPath.h` (sinh bằng `export_draw_path`, cùng
  `DrawPath.h`). Firmware đánh giá bảng bằng cùng hàm với `q3` (`segmentPoint`), kiểm tra trước cả lượt mỗi 10 ms.
- **Giới hạn:** bước 30 mm (±60 mm) cần nghiêng khớp cầu 14,05° ở góc lưới (giới hạn 13°) nên dùng 25 mm: nghiêng bi
  ≤ 11,9°, dự trữ góc khớp ≥ 4,79°. Tâm quá thấp / lệch (ví dụ (0; −16; −470)) bị kiểm tra trước từ chối, không phát xung.
- **Kiểm chứng (03/12/2026):** host 4/4 — `nmpc_test` 78 mẫu khớp MATLAB (thêm 15 mẫu mode 7), đúng 25 chấm, bút chỉ chạm
  giấy trong đoạn giữ và đứng yên ở đó; `nmpc_firmware_test` (`q5` BENCH, tâm thấp bị từ chối); `nmpc_lag_test` (`q5` từ
  HOME, driver trễ 0 / 20 ms: ARRIVED 5051 / 5052 khung, ≤ 8 STEP/khung, sai lệch bám ≤ 38 CNT). ARM Debug/Release 0 lỗi,
  0 cảnh báo (Release text 74 132 B, +6,4 KB cho bảng 101 đoạn). MATLAB `test_firmware_match` 8 (`CalibPath.h`), 12, 14, 8;
  Simscape `test_draw_simscape` 2 (lưới chấm 48,3 s: TCP lớn nhất 0,0007 mm, lúc bút chạm giấy 0,0005 mm, |τ| 0,685 N·m,
  nghiêng bi ≤ 11,91°), `test_path_simscape` 3, `test_nmpc_point_simscape` 9 (03/12 máy chậm hơn: hai lần hỏng giả do một
  lần giải acados 8,4 ms > 8 ms, chạy lại khi máy rảnh thì đạt). Nạp bo và chạy thật 04/12/2026 (dưới).
- **Đọc ảnh:** `Workspace/phan_tich_anh_but_2026-12-03/photo_dots.py <ảnh> <png> <csv>` tìm lưới giấy và 25 chấm, bỏ xoay /
  dịch do đặt giấy, in sai số từng chấm và biến dạng affine, ghi CSV cho bước khớp tham số. Thử trên ảnh giả lập có méo
  +5% / −5% theo 36°: tìm lại +5,01% / −5,16% theo 36°, xoay −1,94° (đặt −2°), sai số còn lại 0,25 mm (nhiễu 0,2 mm).
- **Sau khi chấm:** chụp thẳng từ trên xuống, thấy đủ 25 chấm và lưới giấy; phân tích ảnh (mm theo lưới) cho sai số vị trí
  từng chấm → khớp tham số hiệu chuẩn → sửa `params/` và firmware theo quy trình một nguồn.
- **Chạy thật 04/12/2026** (`@0,-16,-420`, giấy đặt theo trục robot, hướng trục: `docs/Huong_XY_ban_ve.png`): 4 hàng đầu
  = 20 chấm, rồi dừng an toàn `measured trajectory violates bounds` (`updates=4026`) khi tới chấm 21 (−50; −66): ở đó kiểm
  tra trước tính nghiêng khớp cầu 12,99° (giới hạn 13°), trạng thái đo vượt một chút. Với tâm (0; −8) (mặc định) nghiêng
  lớn nhất 11,91°. Kiểm tra trước chưa có biên an toàn cho giới hạn mô hình nên đường sát biên vẫn được nhận (thêm ở v12).
- **Kết quả ảnh** (18 chấm ghép được; 2 chấm hàng trên dính vệt kéo nên bị bỏ): coi giấy đúng trục, lệnh theo +x thì bút đi
  lệch +4,6°, tỉ lệ 1,032; lệnh theo +y thì bút đi theo 89,4°, tỉ lệ 1,013. Bỏ xoay giấy: giãn +6,9% theo 39°, co −2,6%
  vuông góc (cùng hướng với méo hình vẽ 02/12), sai số từng chấm TB 2,0 mm / lớn nhất 4,7 mm, còn 0,23 mm / 1,2 mm sau hiệu
  chỉnh tuyến tính. Chấm đứng yên → sai tĩnh, không do động lực học hay điều khiển.
- **Khớp tham số** (`fit_q5_kin.py`, mô hình IK/FK Python khớp MATLAB): lệch góc 0 (CTHT) bị loại (cần M2 +12,6° và khi đó
  độ cao TCP chênh ±10 mm trên lưới). Hai giả thuyết khớp ngang nhau (TB 0,22–0,27 mm) nếu giấy xoay ≈ −2° so với trục
  robot: tỉ lệ khớp (tay M2 quay nhiều hơn tính 9,3%, M3 ít hơn 4,7%, M1 +0,6%) hoặc vị trí trục động cơ khác CAD (theo
  hướng kính: M3 ra ngoài 9 mm, M2 vào trong 20 mm). Ảnh một độ cao không tách được hai giả thuyết. Phép đo góc tay bằng
  điện thoại (mục dưới) tách được: giả thuyết tỉ lệ cho độ đổi góc HOME → `@0,-8,-460` là M1/M2/M3 ≈ 30,1/32,4/25,0°
  thay vì 29,9/29,6/26,3° của firmware; giả thuyết hình học cho đúng số firmware.

### Cập nhật 04/12/2026 — `NMPC_CMD v12`: biên an toàn 0,5° mỗi khớp cho kiểm tra trước (nạp 05/12/2026)

Lý do: lượt `q5` quanh `@0,-16,-420` ngày 04/12/2026 qua kiểm tra trước (nghiêng khớp cầu 12,99°, giới hạn 13°) nhưng
dừng giữa chừng `measured trajectory violates bounds` ở chấm 21. Lúc chạy, firmware so trạng thái đo (góc encoder) với
giới hạn gốc mỗi khung; sai lệch bám chỉ 6,5–11,5 CNT đã đủ vượt, vì gần giới hạn này 1° lệch khớp đổi góc nghiêng tới
~1,55°.

- **Cách làm:** mọi kiểm tra trước — quỹ đạo `q1`–`q5` mỗi 10 ms, điểm A/B của `q4` khi nhập, đích `@` của lượt điểm và tư
  thế cuối — yêu cầu giữ mọi giới hạn khi **mỗi khớp lệch tham chiếu tới ±0,5°** (`checkMargin` trong `XX_nmpc.cpp`,
  ≈ 56 CNT). Hành trình khớp phải cách CTHT và giới hạn dưới ≥ 0,5° suốt khung; nghiêng khớp cầu (13°), góc tay–thanh (20°)
  và mô-men (8,18 N·m, không cho vượt mềm) tính theo trường hợp xấu nhất bậc một trên hộp ±0,5° ở mỗi mẫu
  (`DeltaNMPC::referenceLimit`: f + Σ|f(q + 0,5° e_j) − f(q)|, thêm 3 lần tính động học mỗi mẫu). Kiểm tra lúc chạy giữ
  nguyên giới hạn gốc. 0,5° bằng sai lệch bám dự kiến ở trần 150°/s của `q4` (đo 35 CNT ở 96°/s), gấp 3 lần lượt v9 (18 CNT).
- **Thông báo** nêu giới hạn và động cơ, ví dụ `NMPC path: joint travel or model limits exceeded at t=37950 ms (ball-joint
  tilt of the M3 rods; safety margin 0.5 deg per joint).`; điểm `q4`: `q4 A rejected: M2 at 4976 (0.01 deg), travel
  1161..4950 with the 0.5 deg safety margin.`; đích `@`: `NMPC: target fails the limits (M2 near its lower limit; safety
  margin 0.5 deg per joint).`
- **Ảnh hưởng:** mọi quỹ đạo và điểm đã chạy vẫn qua. Biên khớp mỗi quỹ đạo giữ được: đường tròn 2,70°, gắp–thả 2,70°,
  UET 2,81°, cặp `q4` thử 3,95°, lưới chấm tâm (0; −8; −420) 0,92°; lưới tâm (0; −16; −420) chỉ 0,002° nên nay bị từ chối
  trước khi phát xung. Điểm (−60; 8; −466) (chạy 02/12) vừa đủ: M2 cách giới hạn dưới 0,504°; (−60; 8; −467) bị từ chối.
  Lượt đi khớp 2 s tới điểm đầu không thuộc kiểm tra trước (lúc chạy vẫn giám sát như cũ). Kiểm tra trước trên bo lâu hơn
  khoảng 1,5 lần (ước tính theo số lần tính động học, chưa đo).
- **Kiểm chứng (04/12/2026):** host 4/4. `nmpc_test`: không biên thì trùng `referenceAllowed`; có biên thì cả 8 góc hộp ±0,5°
  quanh mọi mẫu đạt của 6 quỹ đạo đều giữ giới hạn gốc (xấp xỉ bậc một không lạc quan); lưới tâm (0; −16) hỏng ở nghiêng bi
  M3 tại t ≈ 37,95 s. `nmpc_firmware_test`: `q5` tâm (0; −16) bị từ chối, không phát xung; điểm `q4` và đích `@`
  (−60; 8; −467) bị từ chối, (−60; 8; −466) được nhận. `nmpc_lag_test` không đổi. ARM Debug/Release 0 lỗi, 0 cảnh báo
  (Release text 75 004 B, +872 B). MATLAB `test_firmware_match` 8 (đọc hằng `tilt2Limit`, `linkCosLimit`), gói mô phỏng
  `--check` đạt. **Chưa nạp bo, chưa chạy trên robot.**

### Cập nhật 04/12/2026 — `GROUP_HOME v4`: góc CTHT tính lại từ bàn mỗi lần HOME (nạp 05/12/2026)

Lý do: góc tay nằm trên bàn cố định là mốc tuyệt đối tốt hơn điểm tác động của CTHT. Điện thoại đo 04/12/2026: M1/M2/M3 =
52,3 / 53,8 / 54,8°, đế phẳng trong 0,3° dọc cả ba tay. Encoder đếm đúng tỉ số 10:1, còn điểm công tắc tác động xê dịch giữa
các lần HOME (≈ 0,05° trong một buổi, 0,1–0,2° giữa các ngày) nên một góc CTHT cố định trong firmware không theo kịp.

- **Cách làm:** `e` chốt số đếm encoder của mỗi trục vừa được arm, đọc *trước* khi kéo ENA xuống LOW (lúc đó driver giật
  trục động cơ −30 / −13 / −3 CNT trong khe hở hộp số, tay vẫn nằm bàn). Lần HOME kế tiếp bắt đầu từ tư thế đó; khi chốt mốc
  ở lần chạm chậm cuối, **góc CTHT = góc bàn − (số đếm lúc chạm − số đếm đã chốt) × 0,009°**. Ví dụ quãng của robot ngày
  01/12 (4473 / 4770 / 4640 CNT) cho 12,04 / 10,87 / 13,04°. Giới hạn dưới vẫn là bàn − 4° = 48,3 / 49,8 / 50,8°, nên số CNT
  được đi xuống từ CTHT tự đổi theo (M1: 4028 CNT khi CTHT 12,04°). Mỗi số chốt chỉ dùng cho một lần HOME.
- **Dùng góc danh định** (`upper_switch_deg` = 11,65 / 11,00 / 13,15°, người dùng chọn 04/12/2026; hoặc giá trị `%` của
  phiên) và báo lý do khi: không có số chốt (chưa `e` trên bàn, sau `z`, sau STOP/`d`, hoặc đã dùng cho lần HOME trước);
  tay xê dịch quá 60 CNT giữa `e` và `h` (`HOME_TABLE_SETTLE_COUNTS`); quãng lệch quãng danh định (bàn − góc danh định =
  4517 / 4756 / 4628 CNT) quá ±111 CNT = 1° (`HOME_TABLE_WINDOW_COUNTS`; ±56 CNT = 0,5° đến 05/12/2026).
- **Thông báo** sau HOME và mỗi lần `m`, ví dụ:
  `M1 CTHT angle 1204 (0.01 deg) = table 5230 - 4473 CNT travelled up (nominal 1165, 4517 CNT).`;
  `M2 CTHT angle 1100 (0.01 deg) nominal: 4868 CNT from e to the switch, expected 4756 +-111 from the table.`;
  `M2 CTHT angle 1100 (0.01 deg) nominal: the arm moved 61 CNT between e and h.`;
  `M1 CTHT angle 1165 (0.01 deg) nominal: no table count (d, lower the arms gently onto the table, e, h).`;
  `M1 CTHT angle 1190 (0.01 deg) set by %.` (khi `%` đổi góc sau HOME).
- **Trình tự trên robot:** `d` → đỡ và hạ nhẹ ba tay xuống bàn (không thả rơi: tay rơi làm trục động cơ vượt thêm ≈ 30 CNT,
  0,27° ở M1) → `a0`, `e` → `h` → đọc ba dòng `CTHT angle`. HOME lại thì lặp từ `d`. `%a1,a2,a3` vẫn đặt góc cho phiên (cả
  góc đang dùng lẫn góc danh định); lần HOME từ bàn sau đó lại tính góc mới.
- **Spread nhóm:** phần được đi thêm ngoài 800 CNT nay so quãng từ bàn (góc bàn − góc CTHT) của hai tay thay vì góc CTHT, vì
  bàn ba tay khác nhau (bàn bằng nhau thì như cũ). Từ bàn M1 dừng trước; M3 được thêm ≈ 111 CNT, M2 ≈ 238 CNT theo góc danh
  định (167 / 294 CNT theo góc tính từ quãng 01/12).
- **Cửa sổ ±1° (người dùng chọn 05/12/2026, trước đó ±0,5°):** quãng bàn → CTHT của M1 đo được 4473 CNT (01/12) và
  4460 / 4464 CNT (04/12), ngắn hơn quãng danh định 4517 CNT 44–57 CNT (0,39–0,51°). Với ±0,5°, lần HOME nào M1 đi dưới
  4461 CNT sẽ dùng 11,65° thay vì ≈ 12,1° (góc nhảy ≈ 0,5° giữa các lần). Nay M1 chỉ về góc danh định khi quãng dưới
  4406 CNT (CTHT trên ≈ 12,65°).
- **Ảnh hưởng tới quỹ đạo** (giới hạn M1 [11,65; 48,3]°, M2 [11,00; 49,8]°, M3 [13,15; 50,8]°; IK không đổi): cùng một điểm
  Descartes cho cùng góc lệnh nhưng mốc đổi. So với bản 02/12 (CTHT 13,75 / 11,11 / 12,25°), với góc CTHT tính từ bàn như
  01/12, tay M1 xuống thêm ≈ 1,7°, M2 ≈ 0,2°, M3 lên ≈ 0,8°: TCP thật dịch ≈ (+4; −8; +1) mm so với các lượt trước (ước tính
  04/12). Biên khớp của kiểm tra trước (cần 0,5°): đường tròn 2,63°, gắp–thả 2,14°, UET 2,81°, cặp `q4` thử 2,97°, lưới chấm
  (0; −8; −420) 0,92° (khớp cầu, như cũ); lưới (0; −8; −440) chỉ 0,32° (giới hạn dưới M1) nên bị từ chối. Điểm (−60; 8; −466)
  chạy 02/12 nay đặt M1 ở 49,10° > 48,3° nên bị từ chối; theo hướng này (−60; 8; −461) còn nhận (M1 47,77°, dư 0,53°).
- **Kiểm chứng (04/12/2026):** host 4/4. `home_test` thêm `checkTableReference`: quãng robot 01/12 → 1204 / 1087 / 1304;
  giật −30 / −13 / −3 CNT rồi đi bù khe hở → cùng góc; biên cửa sổ hai phía (±56 CNT dùng bàn, ±57 danh định); xê dịch 60 CNT
  dùng bàn, ±61 danh định; STOP sau `e`, chỉ chốt M1/M3, `z`, `%`; mỗi số chốt một lần HOME. Spread theo quãng từ bàn (M2
  trượt bị dừng ở 2205 STEP). `nmpc_firmware_test`: giới hạn 4830 / 4980 / 5080, `%` đặt cả góc danh định, điểm `q4` và đích
  `@` (−60; 8; −462) bị từ chối, (−60; 8; −461) được nhận. `nmpc_test`, `nmpc_lag_test` đạt với giới hạn mới. ARM
  Debug/Release 0 lỗi, 0 cảnh báo (Release text 76 540 B). Chốt số ở `e` (`XX_motor.cpp`) và `z` (`XX_encoder.cpp`) chỉ được
  kiểm bằng build ARM (test PC không biên dịch hai file này). MATLAB (solver acados và `RobotDelta_NMPC.slx` sinh lại với
  giới hạn mới): `test_joint_travel` 12, `test_firmware_match` 8, `test_nmpc_guard` 8, `test_nmpc_point` 14,
  `test_nmpc_point_simscape` 9, `test_path_simscape` 3, `test_draw_simscape` 2, 0 mẫu giảm tốc dự phòng; gói mô phỏng
  `--check` đạt. Mô phỏng dùng góc CTHT danh định (không mô phỏng phép tính từ bàn). **Chưa nạp bo, chưa chạy trên robot.**

### Cập nhật 05/12/2026 — `NMPC_CMD v13`: thí nghiệm nguồn lệnh và trần tốc độ, log theo khung; cửa sổ HOME ±1° (nạp 05/12/2026)

Lý do: phản biện ĐATN (03/12/2026). Khi không giới hạn nào tích cực, lệnh của bộ giải trùng tham chiếu, nên luận văn cần
(G1) một lượt đối chứng phát thẳng tham chiếu, (G2) một lượt có ràng buộc tích cực và (G4) log từng khung để nhận dạng trễ
driver. Cả ba dùng đúng vòng firmware, kiểm tra trước, giám sát, lập lịch xung, ARRIVED và bù tĩnh như v12.

- **Nguồn lệnh `o<N>` + Enter** (mặc định `o0`, reset bo cũng về mặc định):
  - `o0`: bộ giải (như v12);
  - `o1` *phát thẳng*: lệnh khung = tham chiếu ở nút 1, gia tốc trong khung lấy của nút 0, không gọi bộ giải;
  - `o2` *kẹp tốc độ*: tham chiếu nút 1 bị giới hạn tốc độ từng khớp theo trần, tuyến tính trong khung (bộ giới hạn tốc độ
    đơn giản, tốc độ nhảy ở đầu khung).
- **Trần tốc độ `/<deg/s>` + Enter** (5..337; `/0` = không trần): chỉ bộ giải và `o2` dùng trần. Kiểm tra trước và giám sát
  lúc chạy vẫn dùng 337,5°/s, nên tham chiếu nhanh hơn trần vẫn được chạy và ràng buộc tích cực thật. Lượt có thí nghiệm in
  thêm dòng `NMPC EXPERIMENT: command source …` khi bắt đầu.
- **Báo cáo `i`** thêm hai dòng: `Command source=…, speed limit of the solver=… (0.1 deg/s)…; replay/clamp frames=…; max
  joint speed=… (0.1 deg/s, M…), frames above the limit=…` và `Command vs reference: max |command-reference|=… (0.01 deg,
  M…), max speed change in a frame=… (0.1 deg/s), max TCP distance=… um. Frame log: N of 3000 frames (* prints CSV)`. Khoảng
  cách TCP giữa lệnh và tham chiếu chỉ tính trong lượt thí nghiệm (thêm 2 lần FK mỗi khung).
- **Log theo khung (G4):** mỗi khung đã chốt của lượt `y`/`v` gần nhất lưu một bản ghi 32 B trong RAM, tối đa 3000 khung
  (30 s, 96 kB; lượt dài hơn giữ 30 s đầu và báo `truncated`): thời gian giải, mẫu → cập nhật, loại lệnh (Riccati, giảm, hãm,
  phát thẳng, kẹp), cờ (giữ vị trí, dừng vì ngân sách 7,5 ms), số phương án, số lần tính; theo từng động cơ: STEP đã phát xong
  tại mẫu, CNT đi xuống từ mẫu đầu, lệnh và tham chiếu sau khung (1/8 STEP). Bản ghi được chép lúc chốt khung, không gửi UART
  trong lúc chạy, nên không đổi thời gian khung.
- **`*`** in log dạng CSV giữa `LOG begin` và `LOG end` (chỉ khi mọi trục IDLE; `!` dừng giữa chừng); 115200 baud, khoảng
  1000 khung mỗi 6–9 s. Bật PuTTY *Session → Logging → All session output* trước khi gõ `*`.
  `python tools/nmpc_frame_log.py putty.log` tóm tắt khối cuối (`--all`: mọi khối; `--csv out.csv`: góc tuyệt đối theo độ và
  CNT): tốc độ lệnh, thay đổi tốc độ mỗi khung, |lệnh − tham chiếu|, sai lệch bám, và τ của driver khớp theo
  *sai lệch bám = −τ × tốc độ STEP* (driver bậc một).
- **Cửa sổ HOME từ bàn ±1°** (`HOME_TABLE_WINDOW_COUNTS` 56 → 111 CNT), xem mục `GROUP_HOME v4` ở trên.

**Kết quả SIL (05/12/2026, `nmpc_lag_test`, driver trễ bậc một τ = 5 ms, xuất phát từ HOME):**

- **G1** (không trần): bộ giải và phát thẳng cho **cùng số STEP sau mọi khung** ở điểm (−18; −40; −460), `q1` và `q2`
  (0 khung khác); `q3` lệch 1 STEP ở 3/3894 khung, `q4` 2/704, `q5` 7/5051. Số khung tới ARRIVED như nhau. Đây là số liệu cho
  nhận xét "không ràng buộc tích cực thì MPC trùng phát thẳng tham chiếu".
- **G2**: `q1` hai vòng với trần 20°/s (đỉnh tham chiếu 31,5°/s) và `q2` hai chu kỳ với trần 40°/s (đỉnh 59,4°/s). Thời gian
  giải mô phỏng như bo: mỗi bước chân trời 215 µs (một phương án 4,4–4,6 ms đo 30/11), nên khung có trần tích cực thử thêm
  phương án tới hết ngân sách 7,5 ms (7,74 ms < 8 ms trong mô phỏng).

  | Lượt | Nguồn lệnh | Tốc độ khớp lớn nhất (°/s) | Khung vượt trần | max \|lệnh − tham chiếu\| (°) | max khoảng cách TCP (mm) | Đổi tốc độ lớn nhất mỗi khung (°/s) | Đổi số STEP lớn nhất giữa hai khung | Khung chạm ngân sách |
  |---|---|---|---|---|---|---|---|---|
  | `q1`, trần 20 | phát thẳng | 31,5 | 547 | 0,01 | 0,09 | 1,6 | 2 | — |
  | `q1`, trần 20 | bộ giải | 20,0 | 0 | 4,15 | 19,85 | 12,9 | 6 | 625 / 821 |
  | `q1`, trần 20 | kẹp tốc độ | 20,0 | 0 | 4,15 | 19,85 | 30,8 | 7 | — |
  | `q2`, trần 40 | phát thẳng | 59,4 | 228 | 0,01 | 0,02 | 3,1 | 3 | — |
  | `q2`, trần 40 | bộ giải | 40,0 | 0 | 3,64 | 16,97 | 18,9 | 7 | 382 / 730 |
  | `q2`, trần 40 | kẹp tốc độ | 40,0 | 0 | 3,63 | 16,96 | 45,8 | 16 | — |

  Bộ giải giữ trần ở mọi khung, lượt chạy vẫn ARRIVED (`q2`: 730 khung so với 725) và không dùng phương án giảm hay hãm.
  Sai lệch so với tham chiếu của bộ giải và bộ kẹp tốc độ **gần như bằng nhau**: tập phương án hữu hạn cho kết quả như LQ
  bão hòa, không đi trước tham chiếu. Khác biệt đo được là độ trơn: bộ giải đổi tốc độ liên tục (gia tốc không đổi trong
  khung) nên bước nhảy tốc độ mỗi khung nhỏ hơn khoảng 2,4 lần, số STEP giữa hai khung đổi tối đa 7 so với 16 (`q2`).
  Không giới hạn thời gian thì 43 (`q1`) / 21 (`q2`) khung chọn phương án pha trộn nhưng mọi số trong bảng không đổi.
- **G4**: log của lượt điểm (−18; −40; −460) với τ = 20 ms khớp sai lệch bám firmware tự tính ở mọi khung; STEP của khung k
  bằng STEP đã phát sau khung k − 2. `tools/nmpc_frame_log.py` ước lượng τ = 20,0 / 19,9 / 19,9 ms (M1/M2/M3).

**Trên robot (chưa chạy)**, sau khi nạp v13 và HOME từ bàn:

1. G1: `q2`, `x2`, `y`, rồi `*`; `o1`, `y`, `*`; `o0`. So báo cáo `i` và log hai lượt (số STEP mỗi khung, sai lệch bám).
2. G2: `/40`, `y`, `*` (bộ giải); `o2`, `y`, `*` (kẹp tốc độ); `o1`, `y`, `*` (phát thẳng, vượt trần); cuối cùng `o0`, `/0`.
   Với `q1` dùng `/20`. Trong lượt có trần, lệnh trễ tham chiếu tới ≈ 4° và TCP lệch tới ≈ 20 mm khỏi đường đặt: không vẽ bút,
   chạy ở vùng giữa; mọi giới hạn khác vẫn được giám sát lúc chạy.
3. G4: một đích xa trong vùng làm việc (khớp đi 25–35°), `y`, `*`, rồi `python tools/nmpc_frame_log.py putty.log` để có τ.
   Thay τ = 20 ms giả định của SIL và mô phỏng bằng số đo.

**Kiểm chứng (05/12/2026):** host 4/4 (`home_test`: biên cửa sổ ±111 CNT dùng bàn, ±112 danh định, quãng M1 4460 CNT nay
dùng bàn; `nmpc_lag_test`: các ca G1/G2/G4 trên, phím `o`, `/` từ chối giá trị ngoài khoảng và khi đang chạy, `*` khi log rỗng).
ARM Debug/Release 0 lỗi, 0 cảnh báo (Release text 81 656 B, +5,1 kB; bss 107 432 B, +96 kB cho log; RAM còn ≈ 18 kB ngoài
4,5 kB dự trữ heap/stack). MATLAB `test_firmware_match` 8, `test_joint_travel` 12; gói mô phỏng sinh lại (chú thích cửa sổ
trong `RobotDelta_JointTravel.m`), `--check` đạt. Vòng NMPC mặc định không đổi (G1 cho cùng STEP), nên không sửa
`RobotDelta_NMPC.slx`. **Chưa nạp bo, chưa chạy trên robot.**

### Cập nhật 05/12/2026 — `NMPC_CMD v14`: trần mô-men mô hình cho bộ giải (nạp 05/12/2026)

Lý do: G2 của phản biện, phần mô-men. Bộ giải giới hạn mô-men mô hình ở 8,18 N·m (= min(2 × 0,5 × 10 × 0,9; 12)/1,1),
trong khi mọi quỹ đạo hiện có chỉ dùng 6–13 % mức này nên ràng buộc mô-men chưa bao giờ tích cực. v14 cho đặt một trần thấp
hơn, chỉ áp cho bộ giải, để có lượt chạy mà ràng buộc mô-men tích cực thật.

- **Phím `^<0,01 N·m>` + Enter** (10..818, ví dụ `^85` = 0,85 N·m; `^0` = không trần; reset bo về 0; đang chạy thì từ chối).
  Kiểm tra trước khi chạy và giám sát lúc chạy vẫn dùng 8,18 N·m, nên tham chiếu cần nhiều mô-men hơn trần vẫn được chạy. Lượt
  có trần in `NMPC EXPERIMENT: model torque cap … N*m for the solver only …` khi bắt đầu.
- **Cách bộ giải giữ trần** (`DeltaNMPC.cpp`): tại một trạng thái, mô-men mô hình
  τ = (I_b + J_m N²) q̈ − m_r g cos q + m_p Jᵀ(p̈ + g e_z) là hàm affine của q̈. Ở mỗi bước của mỗi phương án, gia tốc được nhân
  với một hệ số chung s ∈ [0; 1] (giữ hướng) để |τ| ở đầu bước không vượt trần. Điểm giữa và cuối bước vẫn kiểm với mức vượt
  0,05 N·m như cũ. Co gia tốc về 0 không làm vượt giới hạn tốc độ.
- **Hệ số mềm hơn khi có trần:** hệ số Riccati và trọng số nỗ lực dùng trọng số gia tốc gấp 10 (1e-2 thay 1e-3). Với hệ số gốc,
  phương án đã bị co hãm quá muộn và ra ngoài hành trình khớp trong chân trời. Khi đó chỉ còn phương án đứng yên, nên tay đứng
  lại sau tham chiếu. Mô phỏng vòng kín bộ giải không giới hạn thời gian, `q4` 0,8 s, trần 0,85 N·m: lệch 21,7° với hệ số gốc,
  1,9° với ×10. Không đặt trần thì vòng NMPC như v13: các ca G1/G2 của v13 cho cùng số liệu.
- **Chặn trước khi chạy:** trần phải lớn hơn mô-men giữ của lượt ít nhất 0,1 N·m. Mô-men giữ là phần trọng lực và vận tốc khi
  gia tốc bằng 0, lấy giá trị lớn nhất dọc quỹ đạo (với một điểm thì lấy tại đích). Nếu không đạt, firmware in
  `NMPC: torque cap … too low: holding this move takes … N*m (M…)…` và không chạy. Ví dụ `q4` 0,8 s cần 0,66 N·m để giữ (M3),
  nên `^70` bị từ chối.
- **Báo cáo `i`** (chỉ lượt thí nghiệm) thêm dòng `Model torque at the frame starts: max=… (0.01 N*m, M…); torque cap of the
  solver=…; frames above the cap=…, frames the cap scaled=…`. Log `*` ghi `NMPC_CMD v14`, meta `torque_cap_cNm`, cờ 4 = khung
  bị trần co gia tốc; `tools/nmpc_frame_log.py` đếm số khung này.
- Nếu đang có trần mà lượt dừng vì không còn phương án kiểm xong, lý do in thêm `(torque cap set: try a higher ^ or ^0)`.

**Kết quả SIL (05/12/2026, driver trễ bậc một τ = 5 ms, thời gian giải mô phỏng như bo):** `q4` A(−50; 20; −430) ↔
B(50; −20; −430) mm, nâng 40 mm, 0,8 s mỗi A–B–A, 2 chu kỳ, xuất phát từ HOME. Tham chiếu cần tới 1,04 N·m (M3), mô-men giữ
0,66 N·m. Ca 0,85 N·m nằm trong `nmpc_lag_test`. Các mức trần khác chạy bằng một bản sao của test trong thư mục tạm, không
nằm trong repo.

| Trần (N·m) | Nguồn lệnh | Kết thúc | Mô-men lớn nhất (N·m) | Khung vượt trần | Khung bị co | max \|lệnh − tham chiếu\| (°) | max khoảng cách TCP (mm) | Đổi tốc độ lớn nhất mỗi khung (°/s) | Đổi số STEP lớn nhất giữa hai khung | Khung chạm ngân sách |
|---|---|---|---|---|---|---|---|---|---|---|
| 0,85 | phát thẳng | ARRIVED, 390 khung | 1,040 | 56 | — | 0,01 | 0,06 | 19,0 | 9 | — |
| 0,85 | bộ giải | ARRIVED, 388 khung | 0,850 | 0 | 97 | 1,90 | 7,93 | 46,5 | 20 | 174 / 388 |
| 0,90 | bộ giải | ARRIVED, 390 khung | 0,900 | 0 (phát thẳng: 48) | 58 | 1,05 | 3,54 | 19,1 | 9 | 171 / 390 |
| 0,95 | bộ giải | ARRIVED, 390 khung | 0,950 | 0 (phát thẳng: 24) | 36 | 0,42 | 1,42 | 19,1 | 9 | 86 / 390 |
| 1,00 | bộ giải | ARRIVED, 390 khung | 1,000 | 0 (phát thẳng: 16) | 24 | 0,10 | 0,37 | 19,0 | 9 | 80 / 390 |
| 0,80 | bộ giải | dừng ở khung 200, đầu quỹ đạo, tay đang đứng yên: `solver time budget, no checked plan` | 0,665 | 0 | 0 | 0,02 | 0,08 | 1,4 | 2 | 19 / 200 |

- Bộ giải giữ trần ở mọi khung (mô-men tính ở đầu khung); lượt vẫn ARRIVED, không dùng phương án giảm hay hãm. Mô-men giữa khung
  được phép vượt tới 0,05 N·m, như ràng buộc mềm vốn có của bộ giải.
- Ở 0,85 N·m, lệnh đuổi theo tham chiếu chủ yếu bằng gia tốc lớn theo chiều tay đi xuống. Mô-men giữ khoảng −0,6 N·m, nên chiều
  này còn dải tới +0,85 N·m (rộng ≈ 1,44 N·m), còn chiều ngược lại chỉ còn ≈ 0,26 N·m. Vì vậy:
  - tốc độ đổi tới 46,5°/s trong một khung (M2), so với 19,0°/s khi phát thẳng;
  - số STEP đổi tới 20 giữa hai khung;
  - DIR đảo chiều 27 lần so với 24 của tham chiếu.
- Từ 0,90 N·m trở lên, độ trơn của lệnh như khi phát thẳng.
- 0,78 và 0,80 N·m qua được bước chặn (giữ 0,66 + 0,1). Tuy vậy, ngay khung đầu của quỹ đạo, phương án đầy đủ không kiểm xong,
  phương án dự phòng không kịp trong 7,5 ms, nên lượt dừng an toàn khi tay còn đứng yên ở A. Nếu bỏ giới hạn thời gian, lượt
  chạy hết nhưng lệch tới 17–19° và TCP xa đường đặt 79–82 mm: trần này quá thấp so với nhu cầu của quỹ đạo, cần chậm lại.

**Trên robot (chưa chạy)**, sau khi nạp v14 và HOME từ bàn: `q4` với A/B và chu kỳ 0,8 s như trên, `^95`, `y`, `*`, rồi `o1`,
`y`, `*` (phát thẳng, vượt trần), cuối cùng `o0`, `^0`. Bắt đầu từ trần 0,95 hoặc 1,00 rồi mới hạ dần xuống 0,85 nếu lượt êm.
Trần chỉ giới hạn mô-men **mô hình** của lệnh, không đo dòng hay mô-men thật. Mọi giới hạn khác vẫn được giám sát lúc chạy.

**Kiểm chứng (05/12/2026):**
- Host 4/4. `nmpc_test`: bước đầu tại đỉnh 1,04 N·m của `q4` có 1,037 N·m khi không trần và 0,850 N·m với trần 0,85, cùng
  hướng trong 1 %. `nmpc_lag_test`: các ca trên, phím `^` (từ chối 9 và 819, từ chối khi đang chạy, `^0`), chặn 0,70 N·m.
- ARM Debug/Release 0 lỗi, 0 cảnh báo (Release text 84 204 B, +2,5 kB; bss 107 960 B, +0,5 kB).
- `sync_joint_limits.py --check` và `package_simulation.py --check` đạt.
- MATLAB `test_firmware_match` 8/8 (hằng số chép tay không đổi), `test_joint_travel` 12/12. Phía MATLAB không sửa: trần là thí
  nghiệm riêng của firmware, `Nmpc.tau_max` của acados vẫn 8,18 N·m.

**Chưa nạp bo, chưa chạy trên robot** (lúc viết mục này).

**Chạy thật 05/12/2026** (bản v14, gồm v12, v13 và `GROUP_HOME v4`; log người dùng chép từ cửa sổ PuTTY, lưu ở
`Workspace/thuc_nghiem_2026-12-05/` cùng `phan_tich_05-12.py`):
- HOME từ bàn ×14 liên tiếp đều hoàn tất; quãng nâng M1/M2/M3 4449–4493 / 4784–4798 / 4622–4642 CNT (σ 13,2 / 4,0 / 6,4),
  góc CTHT TB 12,09 / 10,71 / 13,14°. M1 chia hai nhóm cách 0,24° (nghi khe hở hộp số khi `e` trên bàn, chưa kiểm).
- `q2` x2, `o0`: ARRIVED 724 khung, |lệnh − tham chiếu| ≤ 0,01°, giải 4,45 / 4,55 ms, mẫu → cập nhật 5,26 / 5,49 ms, 41 lần
  đánh giá, `budget_stops=0`; `o1`: 725 khung, mẫu → cập nhật 0,97 / 1,17 ms. Sai lệch bám ≤ 17,5 CNT.
- `q2` x2 với `/40`: `o2` ARRIVED 733 khung, tốc độ ≤ 40,0°/s, lệch 3,63° / 16,96 mm, đổi tốc độ 45,8°/s/khung; `o1` 724 khung,
  228 khung vượt 40°/s; `o0` mất phần đầu log (chỉ còn khung 678–729: giải max 7,68 ms, mẫu → cập nhật max 8,81 ms, 17 khung
  chạm ngân sách), SIL từ cùng HOME trùng hệt 52 khung đó (730 khung, đổi tốc độ 18,9°/s). Người dùng: `o0` và `o2` **rung
  giật**, `o1` êm — do bước đổi tốc độ khi lệnh nhập lại tham chiếu (8 lần mỗi lượt).
- τ_d khớp từ log `*` (4 lượt đủ): M1 3,04–3,07 ms, M2 1,78–1,84 ms, M3 1,73–1,81 ms. Trần mô-men `^` chưa chạy trên robot.

### Kiểm tra tỉ lệ góc từng tay bằng điện thoại (03/12/2026)

Mục đích: tìm tay có góc thật đổi khác góc firmware tính (tỉ số hộp số, khớp nối, góc 0). Dùng ứng dụng đo góc nghiêng
(clinometer) của điện thoại ở chế độ **một trục** (góc theo cạnh dài). Điện thoại đo so với phương trọng lực, còn góc tay
tính so với đế: đế nghiêng làm mỗi tay lệch một hằng số khác nhau (ba tay cách 120° nên tổng ba lệch ≈ 0). Vì vậy hiệu
chỉnh 0 của ứng dụng ngay trên mặt đế (tấm bắt động cơ) sát động cơ đang đo, cạnh dài dọc theo tay, rồi mới đặt lên tay
(hoặc ghi số trên đế và trừ đi); hiệu chỉnh trên mặt bàn làm việc là chưa đủ.
1. Dán một thanh thước thẳng dọc mặt mỗi cánh tay làm chỗ tì: mép dài điện thoại luôn áp vào thước, cùng chỗ, cùng đầu
   hướng về động cơ. Đặt lệch hướng làm số đọc thấp đi (tay nghiêng 12°: lệch 20° → 11,3°, lệch 30° → 10,4°). Chế độ "độ
   nghiêng tổng" (bọt thủy mặt phẳng) thì ngược lại: điện thoại nghiêng ngang 5° / 8° làm 12° đọc thành 13,0° / 14,4° (ở
   54° chỉ +0,2° / +0,4°); mặt tay hẹp hơn điện thoại thì kẹp thêm thước rộng làm mặt tì. Mỗi tư thế đo mỗi tay 3 lần
   (nhấc ra, đặt lại) và ghi cả 3 số: lệch nhau quá 0,2° là cách đặt chưa chắc.
2. HOME nhóm; `m` → ghi `current` của M1/M2/M3 (0,01°); đo góc ba tay bằng điện thoại.
3. `@0,-8,-400` + `y` (chờ ARRIVED); `m`; đo lại ba tay. Firmware dự kiến ≈ 28,58° / 25,22° / 22,73°.
4. `@0,-8,-460` + `y`; `m`; đo ba tay. Firmware dự kiến ≈ 43,66° / 40,70° / 38,53° (từ HOME: đổi 26–30°).
5. Mỗi tay: so độ thay đổi góc giữa các tư thế theo điện thoại với theo firmware. Lệch tỉ lệ 5% ≈ 1,5° trên 30°.
   Điện thoại đo mặt tay nên có thể lệch một hằng số so với θ, nhưng hiệu giữa hai tư thế thì không. Muốn xem khe hở
   hộp số: tới cùng một tư thế từ phía trên rồi từ phía dưới và so hai số đo.
   Tỉ lệ với cánh tay đòn lớn hơn: `d` cho tay nằm bàn (giữ nhẹ điện thoại), đo ba tay, rồi HOME và đo lại. Hiệu
   bàn − HOME phải bằng quãng encoder CTHT ↔ bàn đo ngày 01/12 (4473 / 4769 / 4640 CNT = 40,26 / 42,92 / 41,76°) nếu tỉ số
   truyền đúng 10:1; giả thuyết tỉ lệ từ lưới chấm `q5` cho M2 ≈ 46,9°, M3 ≈ 39,8°.
   Độ lặp của HOME: `m` sau HOME luôn in `edge_CNT=0` (mốc đã đặt lại) nên không so được giữa các lần. Cách đo: sau mỗi lần
   HOME, `s`, `d`, giữ bàn động hạ nhẹ về bàn, đọc `CNT` (= −quãng bàn ↔ công tắc, như 01/12), rồi `z`, `e`, `h` lần sau;
   hoặc chấm `@0,-8,z` lên cùng tờ giấy sau mỗi lần HOME (M3 lệch 1° → TCP dịch ≈ 4,6 mm).
   **Kết quả 04/12/2026** (điện thoại hiệu chỉnh 0 trên mặt bàn, chưa có thanh tì): tay nằm bàn M1 52,2–52,6°, M2 53,7–53,9°,
   M3 54,7–54,9°; HOME ×4 M1 11,93/11,50/11,56/11,32°, M2 11,44/10,63/11,53/11,52°, M3 13,80/13,60/12,08/13,31°. Bàn − HOME
   (TB) = 40,8 / 42,5 / 41,6° so với encoder 40,25 / 42,89 / 41,75° (+1,4 / −0,9 / −0,4%): tỉ số 10:1 hợp cả ba tay, giả
   thuyết tỉ lệ của `q5` (M2 46,9°, M3 39,8°) bị loại. Lệch so với firmware giống nhau ở bàn và HOME (M1 −1,6 / −2,2°, M2
   −0,2 / +0,2°, M3 +0,8 / +1,0°): đế nghiêng ≈ 1,6° (phía M1 cao hơn; đo dọc tay trên đế dự kiến M1 −1,5°, M2 +0,3°,
   M3 +1,2°, dương khi đầu phía ngoài tay thấp hơn) hoặc CTHT thật 12,15 / 10,91 / 13,05° (TCP dịch ≈ (+4; −8; +1) mm, méo
   lưới chỉ ~1%) → chưa sửa CTHT trước khi đo đế (sau đó đế đo phẳng < 0,3°: bàn 52,3 / 53,8 / 54,8° và `GROUP_HOME v4`, mục trên). Encoder cùng ngày (`z` lúc tay nằm bàn, `s`, `e`, `h`): quãng bàn → công
   tắc M1 4460 / 4464 CNT, M3 4620 / ≥ 4617 CNT ở hai lần HOME (01/12: 4473 / 4640) → HOME lặp ~0,05° trong một buổi,
   0,1–0,2° giữa các ngày; dao động 0,6–1,7° ở HOME của điện thoại là do cách đặt. Khi `e` lúc tay nằm bàn, trục động cơ
   nhảy −30 / −13 / −3 CNT mà tay đứng yên (khe hở hoặc đàn hồi hộp số ≥ 0,27° ở M1). Lần HOME đầu bị hủy `switch failed to
   settle/release`: M2 báo chạm ở ≈ 4760 CNT rồi nhả (dò nhanh cùng lượt và lần sau chạm ở ≥ 4780): công tắc M2 chập chờn
   trước điểm chạm; kiểm tra bằng `d`, `w`, nâng tay M2 thật chậm bằng tay (`u` cho `changes`).
6. Độ nghiêng bàn động (đầu bút của giá WB-03 thấp hơn bàn động ~14–15 cm: nghiêng 1° → lệch ~2,5 mm ở đầu bút): đặt điện
   thoại nằm trên bàn động, đo hai trục nghiêng ở tâm lưới `@0,-8,-420` và bốn góc `@-50,42,-420`, `@50,42,-420`,
   `@-50,-58,-420`, `@50,-58,-420`. Bàn động lý tưởng luôn song song đế: độ nghiêng thay đổi > 0,3° giữa các điểm là đáng kể.

### Thử thuật toán và đo thời gian trên bo

1. Dùng bản **Release** của dự án Encoder_TXS, tệp `Release/Encoder_TXS.elf`. Khi nạp, giữ sector cuối dành cho cấu hình CTHT bằng chế độ xóa các sector ứng dụng bị ghi. Mở PuTTY, cổng UART của bo, 115200, 8N1.
2. Gõ **`v`** khi robot đang đứng yên. Bo tự tạo phản hồi từ mô hình, chạy một lượt đi đến điểm và in kết quả. Lệnh này độc lập với HOME, không arm driver và không gửi xung. Trong lượt thử, `!` và `d` vẫn có tác dụng như ở chế độ thủ công; phím khác bị bỏ qua (từ 30/11/2026 firmware in số phím bị bỏ sau báo cáo).
3. Gõ **`i`** để xem lại báo cáo. `solve` là thời gian giải trung bình/lớn nhất, đơn vị µs. `sample_to_update` đo từ đầu lần lấy mẫu trong SysTick đến lúc xác nhận lệnh trong firmware, gồm cả phần giải và kiểm tra. Với `BENCH`, mốc cuối là cập nhật lệnh mô phỏng. Với `LIVE`, mốc cuối bao gồm việc giao lệnh cho timer nếu có STEP. Cạnh STEP vật lý và thời điểm driver đáp ứng đến sau mốc này.
4. Khi lưu log, ghi kèm chế độ, bản build, số lượt cập nhật và ba bộ đếm `solver_over8ms`, `cycle_over10ms`, `missed_slots`. `reduced` đếm lần chọn nghiệm sau khi giảm bước tìm kiếm, `brake` đếm lần chọn dãy giảm tốc. Từ `NMPC_CMD v3` có thêm dòng `Solver budget`: số lần tính mô hình lớn nhất trong một lần giải (41 khi chỉ cần một phương án) và `budget_stops`, số lần giải dừng vì hết 7,5 ms. Một lượt `BENCH` chỉ đo trường hợp tham chiếu và phản hồi tổng hợp của lượt đó.

### Điều khiển điểm trên robot

Khi khởi động, firmware tự gán **M1 (dưới ảnh) → CAD 3, M2 (phải) → CAD 2, M3 (trái) → CAD 1**. Gõ `i` để kiểm tra ngay sau reset. Lệnh nhiều giá trị kết thúc bằng Enter. Các cấu hình NMPC nhập qua UART dùng số nguyên và lưu trong RAM. Cực tính CTHT được lưu trong vùng Flash riêng.

Góc mặc định tại CTHT là **13,75° / 11,11° / 12,25°** cho M1/M2/M3 (đo bằng encoder 01/12/2026, `ArmTravelLimits.h`; 30/11/2026: 14° cả ba tay; trước đó M2 22°), chiều xuống dương so với phương ngang. Ở cuối lượt dò chậm, mỗi tay dừng tại công tắc của mình. Khi cả ba tay đã dừng và cả ba tín hiệu vẫn tác động ổn định, firmware đặt ba số đếm về 0 và giữ nguyên vị trí đó làm HOME. Giới hạn vận hành là **50°**, chừa 4° so với góc chạm bàn đã đo. Encoder nằm trước hộp số. Nếu tay 2 trượt sau khi xác lập mốc, số đếm ở động cơ không đủ để xác định góc thật của tay.

| Lệnh | Nội dung cần nhập |
|---|---|
| `#c1,c2,c3` (tùy chọn) | Đổi thứ tự nhánh trong phiên hiện tại nếu thay đổi cách nối động cơ. Sau reset, firmware tự dùng lại thứ tự 3, 2, 1. |
| `%a1,a2,a3` (tùy chọn) | Thay ba góc tại cạnh CTHT bằng số đo mới theo thứ tự M1, M2, M3, đơn vị 0,01°. Nhập khi robot đứng yên. Sau reset, firmware dùng lại 1375, 1111, 1225. |
| `@x,y,z` | Điểm đích TCP, đơn vị mm. Gốc ở tâm đế theo CAD, z hướng lên. Firmware giải IK và đối chiếu nhánh nghiệm bằng FK. |
| `i` | Xem thứ tự nhánh, ba góc CTHT đang dùng, góc chạm bàn, giới hạn vận hành và đích đã chọn. |
| `y` | Chạy NMPC tới đích hợp lệ khi cả nhóm đã HOME về CTHT trên và cả ba driver đang arm. Trục đang giữ tại CTHT chỉ được phát lệnh theo chiều rời công tắc. |
| `q0` / `q1` / `q2` + Enter | Chọn chế độ cho `y` và `v`: điểm (đích `@`), đường tròn, gắp–thả. Hai quỹ đạo giống mô phỏng (`lib/RobotDelta_Traj.m`, mode 1 và 2), tâm (0; 0; −420) mm từ v9; nhập `@` là quay về chế độ điểm. |
| `x<N>` + Enter | Số vòng tròn hoặc số chu kỳ A→B→A, 1..10, mặc định 3. |
| `q3` + Enter | Vẽ chữ UET cao 50 mm quanh đích `@` (tâm dòng chữ; z = độ cao TCP khi bút chạm giấy). Nhập `@` trước, rồi `q3`, rồi `y`. |
| `<x,y,z` / `>x,y,z` | Điểm A (gắp) / B (thả) của `q4`, mm, z có thể khác nhau; kiểm tra ngay khi nhập. |
| `=T,H` | `q4`: T ms mỗi chu kỳ A→B→A (400..20000) và độ nhấc H mm so với điểm cao hơn (0..100); mặc định 2000,40. |
| `q4` + Enter | Gắp–thả giữa A và B: đi khớp 2 s tới A, `x<N>` chu kỳ, dừng tại A; kiểm tra cả quỹ đạo (biên 0,5°/khớp), tốc độ khớp ≤ 150°/s. |
| `q5` + Enter | Lưới chấm hiệu chuẩn 5 × 5, cách 25 mm quanh đích `@` (z = độ cao TCP khi bút chạm giấy). Nhập `@` trước, rồi `q5`, rồi `y`. |
| `o0` / `o1` / `o2` + Enter | Nguồn lệnh cho `y` và `v` (thí nghiệm, v13): bộ giải (mặc định) / phát thẳng tham chiếu / tham chiếu kẹp tốc độ theo trần. |
| `/<deg/s>` + Enter | Trần tốc độ khớp chỉ cho bộ giải và `o2`, 5..337; `/0` = không trần. Kiểm tra trước và giám sát giữ 337,5°/s. |
| `^<0,01 N·m>` + Enter | Trần mô-men mô hình chỉ cho bộ giải (v14), 10..818, ví dụ `^85` = 0,85 N·m; `^0` = không trần. Kiểm tra trước và giám sát giữ 8,18 N·m; trần phải cao hơn mô-men giữ của lượt ít nhất 0,1 N·m. |
| `*` | In log từng khung của lượt `y`/`v` gần nhất dạng CSV (`LOG begin` … `LOG end`); đọc bằng `tools/nmpc_frame_log.py`. |

Sau khi có mốc HOME và bộ góc hiệu chuẩn, `m` hiển thị góc tay ước lượng theo `q = góc_CTHT + (edge_CNT − CNT) × 360° / 40000`. Cánh tay đi xuống theo `f` và CNT giảm. Biên dưới của từng tay là giá trị nhỏ hơn giữa 50° và góc CTHT cộng 40°. Lệnh `y` dùng biên này khi kiểm tra đích, giải NMPC, duyệt lệnh STEP và giám sát phản hồi encoder mỗi 1 ms. Encoder ở phía động cơ nên độ rơ hoặc trượt đầu ra hộp số vẫn ảnh hưởng góc thật. Cần kiểm tra lại khoảng hở sau khi chỉnh cơ khí. Lệnh `!` dừng STEP và giữ trạng thái ENA. Lệnh `d` nhả driver, cơ cấu có thể tụt. Sau một lần dừng làm mất mốc HOME, cần xác lập lại mốc theo quy trình HOME của dự án.

### Phương pháp số và điều kiện kết thúc

- `App/Libs/DeltaNMPC.cpp` dùng số thực đơn và bộ nhớ có kích thước cố định. Trạng thái gồm ba góc và ba vận tốc, đầu vào gồm ba gia tốc. Trọng số góc, vận tốc và gia tốc lần lượt là 100000, 10 và 0,001. Mô hình tính FK theo giao ba mặt cầu, lập Jacobian và tính mô-men từ bộ tham số CAD cùng quán tính rôto quy đổi. Bộ giải kiểm tra giới hạn góc, vận tốc, gia tốc, hình học, kỳ dị và mô-men trên các nút và giữa mỗi khoảng dự báo.
- Bản nhúng dùng **direct shooting**. Đệ quy Riccati cho nghiệm đề xuất trên toàn chân trời. Khi các giới hạn có tác dụng, bộ giải đánh giá thêm các bước thu nhỏ về dãy gia tốc của lượt trước và một dãy hãm. Nó chọn dãy khả thi có chi phí nhỏ nhất trong các ứng viên đã xét. Mỗi mẫu của một ứng viên chỉ tính mô hình một lần (41 lần cho một ứng viên). Lần giải dừng ở ngân sách 7,5 ms và chỉ dùng ứng viên đã kiểm tra hết chân trời. Đây là cách giải xấp xỉ khi có ràng buộc, khác triển khai SQP-RTI/HPIPM của mô phỏng. Bản acados trên PC yêu cầu 838.184 byte bộ nhớ solver và 76.840 byte workspace ngay ở cấu hình N=20.
- `App/XX_nmpc.cpp` giới hạn tốc độ theo khả năng phát xung của firmware (151 STEP trong 9,5 ms mỗi khung ở 16 kHz), xếp hàng lô xung để ngắt khung kế tiếp phát từng STEP đúng lúc lệnh của khung trước đi qua nửa bước, và tích lũy dịch chuyển nhỏ hơn một STEP. Bộ đếm DWT đo thời gian. Ngắt timer tiếp tục phục vụ STEP trong khi foreground giải. Khi mất mốc, vượt ngân sách, quá hành trình hoặc không tìm được nghiệm khả thi, vòng thực dừng phát xung và giữ ENA. Việc mất mốc hiệu chuẩn sau sự cố tuân theo cơ chế STOP hiện có.
- Sau 2 s quỹ đạo, firmware xét sai số TCP **ước lượng qua FK từ encoder**, ngưỡng 0,5 mm. Khi đã vào vùng này ở tốc độ thấp, firmware giữ vị trí STEP đã lượng tử hóa để tránh đảo chiều quanh một phần bước. Trạng thái `ARRIVED` yêu cầu tốc độ từng khớp ≤ 0,5°/s và đủ 20 mẫu liên tiếp. Hết 3 s chờ ổn định mà chưa đạt thì báo timeout. Độ chính xác TCP thực tế còn phụ thuộc vào hiệu chuẩn góc CTHT, độ rơ và sai số mô hình.

Bổ sung **ENC_DIAG v1 ngày 31/10/2026**: lệnh `k` chẩn đoán đọc encoder, xem mục 9.

Bổ sung **CTHT_3WIRE v1 ngày 08/11/2026**: ba ngõ VCC/GND/SIGNAL, chống dội,
quan sát bằng `u`/`w` và xác nhận cực tính từng công tắc bằng `l0`/`l1`/`l2`.
Đã build Debug/Release, không lỗi/cảnh báo; kiểm thử logic trên máy tính đã đạt.
Chưa nạp bo hay thực nghiệm CTHT trong lần sửa này. Hướng dẫn hiện tại ở mục 3.

## 1. Thay đổi trong bản này

- Phát STEP bằng **ba timer riêng**, mỗi timer dùng **PWM Mode 2 + One-Pulse Mode (OPM) + ngắt Update**.
- Giữ TIM2_CH1 cho trục 1. Trục 2 dùng TIM5_CH2, trục 3 dùng TIM4_CH1.
- Ba encoder vẫn dùng TIM1, TIM3, TIM8, đọc trong tick 1 ms.
- Giữ lệnh chọn trục, số xung, tốc độ, chiều, arm/stop và trình tự tìm HOME.
- CTHT có mức tác động HIGH/LOW cấu hình riêng từng trục.
- Bỏ cơ chế OC Toggle ba kênh dùng chung TIM2 và kiểm tra deadline CCR của v4.

**Build:** Debug và Release thành công, 0 errors, 0 warnings. Chưa nạp/chạy hoặc
đo xung trên phần cứng trong lần sửa này. Kết quả chạy đúng một trục trước đây
thuộc bản v3, không phải kết quả xác nhận ba trục của v5.

## 2. Chân nối dây

| Tín hiệu | Trục 1 | Trục 2 | Trục 3 |
|---|---|---|---|
| STEP → PUL+ | PA0 / TIM2_CH1 / CN7-28 | PA1 / TIM5_CH2 / CN7-30 | PB6 / TIM4_CH1 / CN10-17 |
| DIR → DIR+ | PA4 / CN7-32 | PC0 / CN7-38 | PC2 / CN7-35 |
| ENA → ENA+ | PB0 / CN7-34 | PC1 / CN7-36 | PC3 / CN7-37 |
| Encoder A, mức 3,3 V | PA8 / TIM1_CH1 / CN10-23 | PA6 / TIM3_CH1 / CN10-13 | PC6 / TIM8_CH1 / CN10-4 |
| Encoder B, mức 3,3 V | PA9 / TIM1_CH2 / CN10-21 | PA7 / TIM3_CH2 / CN10-15 | PC7 / TIM8_CH2 / CN10-19 |
| HOME input | PC10 / CN7-1 | PC11 / CN7-2 | PC12 / CN7-3 |

**Nếu đã đấu theo v4: chuyển STEP trục 3 từ PB10 sang PB6 (Arduino D10).**
PA0, PA1, DIR/ENA, encoder và chân HOME giữ nguyên.

TIM5 dùng CH2 vì CH1 trên PA0 sẽ trùng chân TIM2_CH1 của trục 1. Dùng CH2
không làm thay đổi nguyên lý PWM2/OPM; nó có CCR2 riêng trong timer TIM5.

Vị trí header theo bảng 29 của
[ST UM1724, trang 59](https://www.st.com/resource/en/user_manual/um1724-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf#page=59).
CN7-36/38 dùng kết nối PC1/PC0 mặc định; kiểm tra cầu hàn nếu bo đã sửa.
Tên chân MCU trong bảng là căn cứ, không đếm chân theo hướng ảnh.

### Driver và encoder

Dùng cách đấu điều khiển trực tiếp đã chạy được trên trục 1:

```text
STEP_i ───── PUL+          PUL− ─┐
DIR_i  ───── DIR+          DIR− ─┼── GND Nucleo
ENA_i  ───── ENA+          ENA− ─┘
```

ENA RUN = **LOW**. PB0/A3 là ENA+, không còn là OE của TXS.
Nguồn 48 V cấp riêng vào nguồn động lực driver. Không nối bộ phát MKS song song
với STM32 trên cùng tín hiệu. Tắt động lực trước khi đổi dây/nạp.

Ngõ CZ880 ghi 5–24 V; chạy được GPIO 3,3 V là kết quả thử nghiệm của bạn,
chưa xác lập được biên dòng/điện áp cho PCB dùng lâu dài.

Giữ đường encoder gốc tới driver, lấy nhánh qua mạch nhận/chuyển mức đang dùng.
A/B đưa tới STM32 phải là mức 3,3 V. Không nối EA−/EB− xuống GND, không nối chồng
nguồn 5 V của nhiều driver/Nucleo. Nếu dùng một TXS cho sáu tín hiệu encoder,
VB chỉ nhận từ một nguồn phù hợp; TXS không phải bộ thu vi sai.

## 3. CTHT ba dây VCC / GND / SIGNAL — CTHT_3WIRE v1

Bạn đã xác nhận module có ba chân nguồn, đất, tín hiệu và đã thử cấp **3,3 V**.
Chân SIGNAL là **ngõ ra của CTHT**, đưa vào GPIO input của STM32. Số dây và nguồn
cấp chưa xác định mức nhấn HIGH hay LOW; firmware cho phép xác nhận bằng tay,
không suy đoán theo màu dây hoặc tự lấy trạng thái lúc bật nguồn làm mức nhả.

### Nối dây khi đang thử bằng NUCLEO

| CTHT | VCC | GND | SIGNAL |
|---|---|---|---|
| Trục 1 | NUCLEO 3V3 | NUCLEO GND | PC10 / CN7-1 |
| Trục 2 | NUCLEO 3V3 | NUCLEO GND | PC11 / CN7-2 |
| Trục 3 | NUCLEO 3V3 | NUCLEO GND | PC12 / CN7-3 |

Dùng chân có nhãn **3V3** trên CN6 hoặc CN7-16; đất có thể lấy CN7-20.
Nguồn và đất dùng chung cho ba CTHT. Tháo kết nối CTHT với MKS khi chuyển sang
NUCLEO. Không đưa 5/12/24 V vào nhánh CTHT đang thiết kế cho logic 3,3 V.
Không đưa CTHT qua các kênh TXS dành cho encoder. Nếu dùng PCB carrier A3:
J9/J10/J11 lần lượt trục 1/2/3, **1=3V3, 2=SIGNAL, 3=GND**; bo có RC và hai
cổng đảo Schmitt liên tiếp trước GPIO nên không đảo cực tính tổng thể.

GPIO PC10/11/12 đã có sẵn trong CubeMX: **Input + Pull-up**, đọc mỗi 1 ms;
không cần đổi timer hoặc bật EXTI. Đối chiếu chân theo bảng NUCLEO-F446RE trong
[ST UM1724](https://www.st.com/resource/en/user_manual/dm00105823.pdf).

### Nạp và kiểm tra bằng tay, chưa chạy động cơ

1. Tắt nguồn động lực khi đấu dây/nạp; cấp USB NUCLEO để đọc CTHT.
   Trong CubeIDE: F5 project, Build, Debug/Run rồi Resume/F8.
2. Terminal **115200, 8N1, None flow control**, local echo/line editing OFF.
   Gõ `?` và kiểm tra banner có **CTHT_3WIRE v1**.
3. Gõ `!` để dừng/disarm, `p` tắt stream encoder. Gõ `u` để đọc cả ba CTHT;
   `w` bật thông báo khi mức ổn định thay đổi. `w` lần nữa tắt thông báo đó.
   Các lệnh `u`, `w`, `l` không phát STEP và không đổi ENA.
4. Chọn **a1 + Enter**. Thực hiện từng trạng thái riêng, giữ công tắc ổn định
   ít nhất 10 ms (thực tế giữ khoảng 0,5 s để dễ thao tác):

| Thao tác tay | Lệnh rồi Enter | Kết quả mong đợi |
|---|---|---|
| Nhả hoàn toàn CTHT1 | `l0` | RELEASED saved, teach=1 |
| Nhấn và giữ CTHT1 | `l1` | PRESSED saved, teach=2 |
| Nhả lại CTHT1 | `l2` | VERIFIED, verified=1, teach=3 |

`l` là chữ L thường. Không dán liền ba lệnh khi chưa thay đổi trạng thái công tắc.
Nếu nhấn mà tín hiệu không đổi, `l1` bị từ chối; kiểm tra nguồn/đất/tín hiệu, không
tăng số xung động cơ để dò. Lệnh học yêu cầu **tất cả trục IDLE và DISARMED**;
`!` giữ ENA hiện tại, còn `d` đưa ENA HIGH và có thể làm mất lực giữ.

5. Gõ `u`, nhấn/nhả lại: `pressed` phải đổi **0 → 1 → 0**. Lặp lại bước 4 cho
   `a2` và `a3`. Có thể dùng `a0` nhưng phải đồng thời nhả/nhấn cả ba; nên thử từng trục.

Ví dụ sau khi xác nhận một CTHT tác động LOW (chỉ minh họa, chưa phải số đo):

```text
CTHT1 PC10 raw=1 stable=1 settled=1 pressed=0 active_HIGH=0 verified=1 teach=3 changes=2
CTHT1 PC10 raw=0 stable=0 settled=1 pressed=1 active_HIGH=0 verified=1 teach=3 changes=3
```

| Trường | Ý nghĩa |
|---|---|
| raw | Mức logic GPIO ở mẫu 1 ms gần nhất, không phải điện áp đo bằng ADC |
| stable | Mức đã ổn định tối thiểu HOME_DEBOUNCE_MS = 10 ms |
| settled | Mẫu hiện tại đã hết thời gian chống dội; 0 là đang chờ |
| pressed | 1=nhấn, 0=nhả theo mức đã xác nhận; ?=chưa xác nhận |
| active_HIGH | 1=nhấn HIGH, 0=nhấn LOW; trước verified chỉ là giá trị khởi tạo |
| verified / teach | Đã hoàn tất nhả–nhấn–nhả / bước xác nhận 0..3 |
| changes | Tổng số lần mức đã lọc đổi kể từ reset; không phải số cạnh nhiễu |

Thông báo `w` gộp thay đổi trong cửa sổ 100 ms; không phải bản ghi từng cạnh.
`p` chỉ tắt báo encoder, không tắt `w`. Phần đọc CTHT vẫn hoạt động nếu khởi tạo
encoder lỗi, để có thể kiểm tra dây độc lập. HOME yêu cầu cực tính đã xác nhận cho từng trục được chọn.

**Lưu cực tính CTHT.** Sau lần `l2` thành công, bo báo `polarity saved in FLASH` và tự khôi phục cực tính của trục đó sau reset hoặc mất nguồn. Mở lại PuTTY và gửi `u`: trường `verified=1` cho biết đã có hiệu chuẩn, còn `pressed` lấy từ chân GPIO sau chống dội. Mỗi khi đổi công tắc hoặc đấu lại dây, thực hiện lại `l0/l1/l2` trên trục đó. Khi bo chấp nhận `l0`, hiệu chuẩn cũ của trục đã được thu hồi, kể cả khi mất điện giữa chừng. Nếu bo báo `FLASH SAVE FAILED`, kiểm tra lại việc lưu trước khi sử dụng cấu hình sau reset.

Firmware dành riêng sector 7 cho dữ liệu hiệu chuẩn; chọn xóa các sector chương trình khi nạp lại để giữ dữ liệu. Full chip erase sẽ xóa cả hiệu chuẩn. Bản ghi mới được ghi nối tiếp và kiểm tra lại sau khi ghi. Nếu bản ghi mới nhất hỏng, bo yêu cầu học lại. Sector chứa 32.768 bản ghi; khi đầy, cần sao lưu firmware cần thiết, xóa riêng sector hiệu chuẩn rồi học lại. [Sơ đồ Flash STM32F446, bảng 4](https://www.st.com/resource/en/reference_manual/dm00135183.pdf)

Lệnh chạy tay `g` kiểm tra CTHT của các trục đã chọn. Chiều hạ cần bộ góc hiệu chuẩn và mốc HOME trên hợp lệ của từng trục được lệnh. Khi đã có mốc và bộ góc, firmware kiểm tra cả số STEP dự kiến và phản hồi encoder theo giới hạn từng tay. Khi chưa có đủ mốc, chỉ cho phép jog chiều nâng với công tắc đã xác nhận cực tính và đang nhả. Dò HOME bằng `h` có quy trình và ngân sách xung riêng vì chưa biết góc tuyệt đối lúc bắt đầu.

## 4. Build, nạp và lệnh terminal

1. CubeIDE: chọn project `Encoder_TXS`, Refresh/F5; đóng/mở project nếu IDE chưa nhận file mới.
   Không Import thêm nếu project đã tồn tại trong workspace.
   **Bản gốc duy nhất là thư mục này trong repo** (`RobotDelta/firmware/Encoder_TXS`).
   Trên máy hiện tại, `C:\Matlab2025\Cubemx\Encoder_TXS` là *directory junction* trỏ vào đây,
   nên workspace CubeIDE cũ vẫn mở được và mọi chỉnh sửa nằm thẳng trong Git.
   Máy mới: `File → Import → Existing Projects into Workspace`, chọn thư mục này, **không** tick
   *Copy projects into workspace*. `Debug/`, `Release/`, `*.launch` không đưa lên Git.
2. Build Project; chọn đúng Debug/Run của project, nạp rồi Resume/F8.
3. Terminal: **115200, 8N1, Flow control None, local echo OFF, local line editing OFF**.
4. Gõ `?`: phải thấy **THREE_TIMER_OPM v7 … GROUP_HOME v4 + NMPC_CMD v12** cùng ENC_DIAG v1 và CTHT_3WIRE v1,
   và dòng `DRIVER: 1600 STEP/rev`: DIP của cả ba driver phải khớp trước khi arm. Nếu thiếu CTHT_3WIRE thì đang chạy ELF cũ.

Mỗi lệnh có số phải kết thúc bằng Enter. Lệnh một ký tự xử lý ngay.

| Lệnh | Tác dụng |
|---|---|
| `a1`, `a2`, `a3` + Enter | Chọn trục |
| `a0` + Enter | Chọn cả ba |
| `n1600` + Enter | Số xung lần tới, nhận 1–160.000 (1600 xung = 1 vòng động cơ) |
| `t200` + Enter | Tốc độ danh định lần tới, nhận 50–16.000 Hz |
| `+` / `-` | Tăng/giảm 100 Hz khi tất cả trục IDLE |
| `f` / `b` | Chọn chiều. Khi phát xung, `f` (DIR HIGH) hạ cánh tay và CNT giảm, `b` (DIR LOW) nâng cánh tay và CNT tăng. |
| `e` | Arm trục chọn, ENA LOW; chưa phát xung. Trục vừa arm được chốt số đếm encoder làm mốc bàn cho lần HOME kế tiếp (`GROUP_HOME v4`) |
| `g` | Chạy một lượt theo số xung, chiều, tốc độ của từng trục chọn |
| `j400` + Enter | Lưu ngân sách 400 xung (9° ở 1600 xung/vòng) mỗi pha tìm/nhả và chiều f/b hiện tại làm chiều tới HOME |
| `h` | HOME trục chọn. Với `a0`, ba trục cùng bắt đầu mỗi pha và chờ nhau trước khi chuyển pha |
| `u` | Đọc trạng thái cả ba CTHT, không chuyển động |
| `w` | Bật/tắt in thay đổi CTHT đã chống dội; độc lập với s/p |
| `l0` / `l1` / `l2` + Enter | Xác nhận nhả / nhấn / nhả lại cho CTHT trục chọn; tất cả trục phải IDLE và DISARMED |
| `!` | Cắt STEP cả ba, disarm; **giữ mức ENA hiện tại** |
| `d` | Cắt STEP cả ba, disarm, ENA HIGH; có thể mất lực giữ |
| `c` | Xóa cờ lỗi timer khi disarmed; cần e trước chạy tiếp |
| `m` | Trạng thái động cơ và CTHT/HOME |
| `r` | Đọc ba encoder một lượt |
| `k` | Chẩn đoán encoder khi tất cả IDLE: raw timer, mốc zero, phép cộng dồn và cấu hình chân/timer |
| `s` / `p` | Bật/tắt in định kỳ; p không dừng động cơ |
| `z` | Gốc encoder tương đối trục chọn khi đứng yên; hủy HOME |
| `1` / `0` | Bật/tắt LED |
| `?` | Trợ giúp |

Cài đặt mặc định: chọn trục 1, 160 xung, 200 Hz, chưa arm, ngân sách HOME=0.
Số xung, tốc độ, chiều, ngân sách HOME và trục đang chọn chỉ ở RAM. Cực tính CTHT đã học được lưu trong Flash. Lệnh `v` đảo ENA đã bỏ; ENA LOW theo kết quả bạn xác nhận.
Lệnh !/d được xử lý ngay trong RX callback, hủy cả lệnh đang nhập và hàng đợi.
Chúng không cắt nguồn động lực; chưa đọc ALM/trạng thái thực của driver.

### Chạy thử một trục

Với trục tách khỏi cơ cấu, gõ từng lệnh và chờ phản hồi:

```text
a1
n160
t200
f
e
g
```

Sau IDLE, gõ r. Độ lớn thay đổi dự kiến: **400 count = 36° động cơ = 3,6° hộp số**.
Gõ b rồi g để đi ngược. n800 = nửa vòng động cơ; n1600 = một vòng động cơ;
n16000 = một vòng hộp số nếu tỷ số đúng 10:1.

Trên cả ba trục, `ENCODER_SIGN_AXIS1/2/3` bằng −1 theo chiều DIR HIGH. Với 160 xung, HOME kỳ vọng CNT thay đổi khoảng −400 khi hạ bằng `f` và +400 khi nâng bằng `b`. Khi dò công tắc ở phía trên, chọn `b` trước khi lưu ngân sách bằng `j<N>`. Lệnh `m` sẽ hiển thị `home_DIR=-` cho chiều này.

### Chạy HOME cho robot đã nối ba nhánh

Firmware có dòng nhận diện `GROUP_HOME v4` khi khởi động hoặc gửi `?` (v2: chống dội khi rời CTHT, 27/11/2026; v3: chốt mốc khi encoder đứng yên, spread tính chênh góc CTHT, 28/11/2026; v4: góc CTHT tính lại từ bàn mỗi lần HOME, spread so quãng từ bàn, 04/12/2026). Bo khởi động ở trạng thái DISARMED.

**Vị trí công tắc và hành trình.** Một lượt thử trước đây cho độ dịch chuyển quy đổi từ encoder là 41,54°, 42,44° và 42,06°. Bộ góc tuyệt đối cần đo trực tiếp tại từng cạnh CTHT sau khi chỉnh cơ khí. Hành trình làm việc tính xuống từ mỗi cạnh tối đa 40° và kết thúc muộn nhất tại góc tuyệt đối 50°. Ngân sách dò HOME là một thông số riêng vì firmware chưa biết góc tuyệt đối trước khi tìm được mốc.

1. Kiểm tra driver HBS57H của trục 1 với cơ cấu được đỡ và truyền động đã cách ly khỏi tải khi thử riêng. Xác nhận driver nhận tín hiệu STEP/DIR/ENA, mức 1600 xung/vòng (SW1 ON, SW2 OFF, SW3 ON, SW4 ON), chiều tới CTHT và dấu encoder. Tại 10:1, một STEP tương ứng 0,0225° cánh tay và 2,5 count encoder. Kiểm tra lại chiều và tỉ lệ cho cả ba trục trước khi ghép chạy. Dấu encoder khi DIR mức HIGH được đặt tại `ENCODER_SIGN_AXIS1/2/3` trong `App/systemConfig.h`.
2. Trên terminal UART 115200 8N1, gửi `u` để xem hiệu chuẩn. Với trục mới hoặc vừa thay dây, gửi `!`, chọn `a1`, `a2` hoặc `a3`, rồi gửi `l0` khi nhả, `l1` khi nhấn bằng tay và `l2` khi nhả lại. Nhấn Enter sau các lệnh có số. Chờ thông báo lưu Flash rồi kiểm tra từng chân bằng `u`. Sau reset, các trục đã lưu sẽ có `verified=1`; cần xác lập lại mốc HOME trước khi dùng tọa độ theo HOME.
3. Khi còn DISARMED, chọn từng trục bằng `a1`, `a2`, `a3`. Với mỗi trục, gửi `f` hoặc `b` theo **chiều đã kiểm tra** tới CTHT, sau đó gửi `j<N>` để lưu chiều và ngân sách STEP. Thay `<N>` bằng số nguyên. Ví dụ cú pháp `j200` tương ứng 4,5° ở đầu ra (1600 xung/vòng; trước 28/11/2026 là `j100`). Chọn ngân sách đủ chạm CTHT từ tư thế xuất phát và đủ cho lần dò chậm, đồng thời cả đoạn chạy nếu mất tín hiệu vẫn phải nằm trong hành trình đã kiểm tra. `m` hiển thị `home_DIR` và `home_N` của từng trục.
4. Đặt robot ở tư thế ba cánh tay gần cùng góc, có khoảng hở cho cả hướng tìm và hướng nhả. Nếu cả ba CTHT nhả, robot bắt đầu tìm. Nếu cả ba đang nhấn, robot bắt đầu nhả. Nếu chỉ một hoặc hai CTHT đang nhấn, firmware từ chối khởi động. Kiểm tra tư thế và tín hiệu bằng `u` trước khi thử lại.
   Từ `GROUP_HOME v4`: `d`, đỡ và hạ nhẹ ba tay xuống bàn rồi mới `e` (bước 5), để firmware chốt số đếm trên bàn và tính góc CTHT từ góc bàn (mục "GROUP_HOME v4" ở trên).
5. Gửi `a0` + Enter, kiểm tra phản hồi `selected mask=7`, gửi `e`, rồi gửi **một ký tự** `h`. Trong lúc chạy, `!` dừng phát STEP tất cả các trục. Khi chu trình hoàn tất, terminal báo `HOME completed for axis mask (bit0..2): 7`. Gửi `m` để kiểm tra `HOME1`, `HOME2`, `HOME3` cùng báo `DONE homed=1`.

## 5. Trình tự HOME

Nếu đang chạm công tắc: đi ra xa tới khi nhả → lùi thêm 40 xung. Sau đó:

```text
SEEK 240 Hz → BACKOFF tới khi nhả → CLEAR 40 xung
           → SLOW 100 Hz tới khi chạm → dừng, xác nhận còn nhấn → CNT = 0 → DONE
```

Ở 1600 xung/vòng các số xung và tần số trên gấp đôi bản 800 xung/vòng, nên góc và tốc độ HOME giữ nguyên.

Trong chế độ ba trục, trục gặp cạnh công tắc hoàn tất xung đang phát rồi dừng chờ hai trục còn lại. Lượt dò chậm kết thúc tại công tắc. Khi chốt mốc, từng CTHT phải còn tác động ổn định. Chênh lệch tuyệt đối giữa số đếm encoder lúc chốt mốc và lúc bắt cạnh được phép tối đa 50 CNT trên mỗi trục (0,45° theo tỷ số truyền danh định). Lượt dò lỗi giữ trạng thái ENA, hủy mốc và khóa chạy điểm–điểm. Dòng `CTHT active at fault M1/M2/M3` ghi trạng thái ba đầu vào ngay lúc phát hiện lỗi, ví dụ `1,0,1` khi CTHT2 đang nhả.

Sau khi chốt HOME trên, khi CTHT của trục vẫn nhấn, `down = −CNT` từ −20 đến 0 được xử lý như vị trí HOME trong vòng điều khiển. Lệnh `r` vẫn hiển thị CNT đo được. Với `down < −20` firmware hủy mốc. Để xác nhận đã rời CTHT, trục phải có lệnh đi xuống, `down > 0` và công tắc nhả ổn định 10 ms; dội ngắn hơn được bỏ qua.

Pha SEEK dùng ngân sách `j` của từng trục. Ở chế độ nhóm, RELEASE, BACKOFF và SLOW dùng giá trị nhỏ hơn giữa `j` và 120 xung. CLEAR_INITIAL và CLEAR mỗi pha đi cố định 40 xung (0,9°) trước lần dò kế tiếp. Hết xung mà chưa đạt mức yêu cầu làm dừng lỗi.
Trong toàn chu trình HOME nhóm, firmware tính độ dịch chuyển encoder của từng trục từ lúc bắt đầu, quy dấu dương về phía CTHT. Nếu trục đi nhiều nhất và trục đi ít nhất chênh quá 800 count (7,2° ở cánh tay theo tỷ số truyền danh định), cả ba dừng và mất mốc. Từ `GROUP_HOME v3`, khi một trục đã chạm CTHT trong pha SEEK, trục có quãng từ bàn tới CTHT dài hơn được đi thêm đúng phần chênh ngoài 800 count (v3 so góc CTHT, coi bàn 54° cả ba tay: trước 30/11/2026 M2 22° so với M1/M3 14°, 889 count; v4 so góc bàn − góc CTHT với bàn 52,3 / 53,8 / 54,8°: M3 thêm ≈ 111 count, M2 ≈ 238 count so với M1 theo góc danh định). Vì vậy HOME nhóm phải bắt đầu khi ba tay cách CTHT gần như nhau (nằm bàn sau `d`). `HOME_GROUP_MAX_SPREAD_COUNTS` trong `App/systemConfig.h` được đổi từ 300 lên 800 để thử thực tế; có thể đặt lại 300 và build/nạp lại nếu cần. Đây là ngưỡng thử, chưa được xác nhận trên robot. Encoder ở phía động cơ nên phép đo này không xác định được độ trượt đầu ra hộp số hoặc bàn động đã lệch ngay từ đầu. Gửi `?` để xem ngưỡng của bản đang nạp.
Phát hiện mức trong tick 1 ms. Dừng HOME bằng cách kết thúc single shot hiện tại,
không nạp shot tiếp theo; có thể còn tối đa một xung nếu shot đang ở nửa LOW.
! hoặc d cắt ngay, có thể làm ngắn một xung đang HIGH.

Sau dừng: công tắc ổn định 10 ms, chờ cơ cấu 100 ms. Quá 1 s không ổn định/nhả thì lỗi.
Riêng lần chạm cuối (SLOW) chỉ chốt mốc khi CNT giữ trong ±1 suốt 100 ms, chờ tối đa 1,5 s kể từ lúc dừng.
Timeout mỗi pha = thời gian số xung danh định + 2 s.
Giám sát encoder dùng tỷ lệ 2,5 count/STEP (phân số 5/2, CNT gần nhất), ngưỡng sai lệch 200 count;
kiểm tra mất tiến triển mỗi 500 ms nếu đã phát ít nhất 20 xung.
Các ngưỡng ban đầu cần hiệu chỉnh từ thực nghiệm; chưa thay thế ALM/bảo vệ phần cứng.

Gõ `m` sau thông báo hoàn tất HOME nhóm. Mỗi tay phải báo `DONE homed=1`, `active=1`, `CNT=0` tại lần chốt mốc. Góc CTHT (`edge`) do lần HOME từ bàn tính ra (`GROUP_HOME v4`); góc danh định khi không có số đếm bàn là 11,65 / 11,00 / 13,15° (04/12/2026; 02/12: 13,75 / 11,11 / 12,25°; 30/11: 14° cả ba; trước 30/11/2026: 14°, 22°, 14°). Dòng `M<n> CTHT angle` cho biết góc lấy từ đâu. Dòng `edge / home / current` dùng đơn vị 0,01°. Khi di chuyển tiếp, `q = q_HOME − CNT × 0,009°`. Lệnh `r` hiển thị CNT và góc dịch chuyển tương đối, còn `m` hiển thị góc tay ước lượng so với phương ngang.

Ở chuyển động đầu tiên sau HOME, với từng trục còn giữ công tắc, firmware chỉ chấp nhận xung theo chiều hạ và giới hạn tổng số xung trước khi nhả ở 20 STEP. Mất tiếp xúc trước lệnh rời, hết hành trình nhả hoặc chạm lại công tắc trong khi chạy đều làm dừng chuyển động; các trạng thái nhả/nhấn này được xét trên mức đã ổn định 10 ms. Cần xác minh độ lặp lại ở đầu ra hộp số trước khi đánh giá robot thật bằng NMPC.

HOME tự đặt gốc cho các trục được chọn. Để chạy `y` cần một lượt HOME nhóm đủ ba trục theo chiều lên. Lệnh `z` là đặt gốc thủ công và hủy mốc HOME của trục đã chọn. Sau khi HOME thành công, dùng `m` hoặc `r` để kiểm tra. Reset, STOP hoặc lỗi chuyển động cũng yêu cầu HOME lại trước khi chạy điểm–điểm.

## 6. Nguyên lý PWM2 + OPM

| Trục | Phát STEP | Đọc encoder |
|---|---|---|
| 1 | TIM2_CH1 | TIM1_CH1/CH2 |
| 2 | TIM5_CH2 | TIM3_CH1/CH2 |
| 3 | TIM4_CH1 | TIM8_CH1/CH2 |

TIM2/4/5: clock timer 80 MHz, PSC=79 → CNT **1 MHz**.
TIM4 16-bit; thư viện giới hạn chu kỳ cả ba trong 65.536 tick.
CubeMX cấu hình PWM Mode 2, active HIGH và preload.
`MultiAxisStep::init()` bật CR1.OPM và CR1.URS. Không dùng HAL_TIM_OnePulse_Init
để chuyển một kênh thành đầu vào trigger. Chỉ bật Update IRQ (UIE).

```text
period = ceil(1.000.000 / f)
ARR    = period - 1
CCR    = floor(period / 2)

CNT = 0 .. CCR-1 : STEP LOW
CNT = CCR .. ARR : STEP HIGH
Overflow        : CNT về 0, STEP LOW, OPM tự xóa CEN
Update ISR      : completed++; chưa đủ N và chưa dừng → bật CEN
```

Cả cạnh lên và cạnh xuống do phần cứng tạo. CPU chỉ nạp lại lần đếm tiếp theo.
Sau khi arm hoặc khi DIR đổi chiều, shot đầu có LOW ít nhất 3 ms để ổn định DIR/ENA (từ v6, các lô
cùng chiều nối tiếp không chờ lại); các shot sau dùng ARR/CCR đều đặn đã preload. Không dùng HAL_Delay trong đường phát xung.

Nếu ngắt đến chậm, timer đã dừng ở LOW và không tự phát thêm. Tần số thực:

```text
T giữa hai cạnh lên ≈ period / 1.000.000 + thời gian chờ/nạp lại ISR
f thực             ≈ 1 / T
```

- 100 Hz: period=10.000 tick; LOW/HIGH=5 ms/5 ms, cộng trễ ISR giữa shot.
- 8.000 Hz: period=125 tick; LOW/HIGH=62 us/63 us, cộng trễ ISR.
- 16.000 Hz (tối đa từ 28/11/2026): period=63 tick; LOW/HIGH=31 us/32 us, cộng trễ ISR.
- Job NMPC theo lịch: cạnh lên thứ n đặt tại thời điểm đã lập so với đầu job, đo bằng DWT; ISR đến muộn làm
  ngắn LOW kế tiếp thay vì làm trễ cả chuỗi. HIGH 32 us, hai cạnh lên cách nhau ≥ 63 us.
- Hz trong m là danh định, chưa phải kết quả đo analyzer. Chưa có ramp.
- Ba timer có CNT/ARR/CCR riêng. Chạy nhóm dùng ba lần ghi CEN liên tiếp,
  có lệch thời điểm nhỏ và độ trễ nạp lại riêng; **không đồng bộ phần cứng tuyệt đối**.
- Ba trục 16 kHz tương ứng tối đa danh định khoảng 48.000 Update IRQ/s; các lượt chạy điểm hiện tại
  chỉ cần khoảng 1 kHz mỗi trục. Chưa đo tải CPU, jitter và tốc độ thực ba trục.
- TIM2/TIM4/TIM5 ưu tiên 1, UART 2, SysTick 3; số nhỏ ưu tiên cao.
- Nếu Update thấy OPM mất hoặc CEN chưa tự tắt, chốt lỗi và dừng cả ba.
  c chỉ xóa cờ; phải sửa nguyên nhân cấu hình nếu lỗi lặp lại.

Timer encoder và STEP freeze khi debugger halt. Không đặt breakpoint/halt lúc cơ cấu
chạy: phần cơ có thể còn quán tính trong khi bộ đếm bị đóng băng.
Ba encoder được đọc liên tiếp cùng tick 1 ms, không phải chốt đồng thời bằng phần cứng.

## 7. Tổ chức theo guide

| File | Chức năng |
|---|---|
| Core/Src/main.c | Cấu hình ngoại vi; gọi setup/loop |
| App/app.cpp | Điều phối và xử lý lệnh |
| App/systemConfig.h | Hệ số, giới hạn, mức HOME, dấu encoder |
| App/device.h | Device dùng chung |
| App/XX_motor.cpp | Ánh xạ ba timer; arm/move/stop; callback Update |
| App/XX_encoder.cpp | Ba encoder và lấy mẫu 1 ms |
| App/XX_home.cpp | Đọc ba CTHT, xác nhận cực tính, báo trạng thái và máy trạng thái HOME |
| App/Libs/LimitSwitch.h | Chống dội và nhả–nhấn–nhả; nhận mức logic/thời gian, không phụ thuộc HAL |
| App/XX_comm.cpp | RX IRQ, parser; in UART ở foreground |
| App/Libs/MultiAxisStep.* | Thư viện PWM2/OPM, nhận HAL handle, kênh và chân |
| App/Libs/QuadratureEncoder.* | Đọc timer/atomic snapshot; không dùng PRIMASK |
| App/Libs/IrqGuard.h | Khóa ngắt ngắn cho trạng thái chia sẻ và thanh ghi |

HOME cập nhật trong tick, không có vòng chờ công tắc/printf/HAL_Delay trong ISR.
Chỉ một nơi sở hữu callback Update và một nơi sở hữu callback UART.
Encoder không khóa ngắt; motor/HOME/UART vẫn có vùng tới hạn ngắn.

Đã cập nhật `Encoder_TXS.ioc`, GPIO alternate functions, cấu hình TIM2/4/5,
NVIC và các IRQ handler. Generate Code lại phải giữ USER CODE, App source/include
paths và C++17. OPM được App bật lúc setup, không phải ô One Pulse trong CubeMX.

Bản OC trước sửa:
`C:\Matlab2025\Workspace\work\encoder_before_three_timer_opm_20261025`.
Bản PWM một trục cũ:
`C:\Matlab2025\Workspace\work\encoder_before_three_axis_20261024`.

## 8. Trạng thái và phần còn lại

HOME nhóm phối hợp theo các pha và theo dõi độ lệch encoder. Lệnh HOME sử dụng tốc độ cố định theo pha. Sau khi xác lập mốc, lệnh `y` dùng bộ điều khiển ở mục “NMPC trên NUCLEO-F446RE” để đi tới điểm.
G chưa giám sát bám encoder như HOME. CTHT đã xác nhận VCC/GND/SIGNAL, đã thử cấp
3,3 V; cần kiểm tra mức SIGNAL/pressed thực tế bằng mục 3. Chưa có kết quả HOME trên cơ cấu.
Chưa chạy kiểm thử phần cứng trong lần sửa này. Mã nguồn đã đưa vào Git ngày 27/11/2026
(trước đó chỉ nằm ở `Cubemx/Encoder_TXS`); build Debug lại qua đường dẫn junction: 0 errors, 0 warnings.

Log biên dịch:
`C:\Matlab2025\Workspace\work\three_timer_opm_build_20261025.log`.

## 9. Kiểm tra ENC2 và lệnh chẩn đoán ngày 31/10/2026

Banner mới: **THREE_TIMER_OPM v5 + ENC_DIAG v1**. Phần bổ sung chỉ quan sát;
không thay đổi bộ lọc, hệ số encoder, chân, cách phát STEP hay thuật toán cộng dồn.
Không cắt bỏ số đếm lớn hoặc ép encoder bằng số STEP dự kiến.

Đã đối chiếu code: ENC1/TIM1/PA8-PA9, ENC2/TIM3/PA6-PA7,
ENC3/TIM8/PC6-PC7 cùng TI12 (×4), PSC=0, ARR=65535, IC1F=IC2F=12,
không đảo cực tính. Cả ba dùng cùng `QuadratureEncoder`, cập nhật tại SysTick 1 ms.
Không tìm thấy phép nhân riêng cho ENC2 hoặc nhầm timer trong ánh xạ.

Clock TIM1/TIM8 là 160 MHz; TIM3 là 80 MHz. Với CKD=0, filter 12 dùng
8 mẫu liên tiếp tại fDTS/16: thời gian cửa sổ danh định khoảng 0,8 us và 1,6 us.
Đây là thang thời gian lọc, **không phải hệ số nhân số count**; ENC2 không có bộ lọc
yếu hơn do chạy APB1. Thời gian chấp nhận cạnh còn phụ thuộc pha lấy mẫu.
Tham khảo [ST RM0390, encoder interface và IC1F](https://www.st.com/resource/en/reference_manual/rm0390-stm32f446xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf).

### Cách lấy bằng chứng từ firmware

Sau khi nạp đúng bản mới, chờ cơ cấu đứng yên, gõ từng lệnh:

1. `p` để dừng stream; `a0` + Enter rồi `z`. Chờ đủ thông báo ZERO.
2. `r`, sau đó `k`: xác nhận CNT=0 và lưu cả ba khối ENC_DIAG.
3. Chọn/cài lượt thử như trước. Khi tất cả IDLE và trục đã dừng, gõ `r`, `k`, `m`.
   Lưu toàn bộ kết quả cùng số xung n, tần số t, chiều f/b. Không đặt breakpoint lúc chạy.
4. So sánh thử riêng ENC2 và thử ba trục. Chưa chạy HOME trong lúc số đếm còn sai.

`k` không phát xung, không reset timer và không thay trạng thái ENA. Lệnh bị từ chối
khi motor/HOME đang bận hoặc yêu cầu zero chưa hoàn tất. Nó báo cả ba trục, không chỉ trục chọn.

| Trường | Ý nghĩa |
|---|---|
| `CNT` | Vị trí tương đối do phần mềm cộng dồn |
| `RAW` | Thanh ghi CNT phần cứng 16-bit tại cùng mẫu ISR với CNT |
| `ZERO_RAW` | RAW tại lần zero được xác nhận; zero không ghi 0 vào thanh ghi timer |
| `MOD` | Kiểm tra CNT mod 65536 = (RAW − ZERO_RAW) mod 65536; bỏ qua nếu đã tràn 32-bit |
| `dCNT` | Thay đổi ròng giữa hai mẫu ISR gần nhất; sau dừng thường bằng 0 |
| `max_abs_dCNT` | Giá trị tuyệt đối dCNT lớn nhất kể từ init/zero, không phải số cạnh nhiễu |
| `OVF32` | Biến tích lũy vượt int32; `OVF` trong dòng r cũ có cùng ý nghĩa |
| `CFG` | Kiểm tra cấu hình đếm ×4, ARR/PSC, kênh, cực tính, CEN và GPIO alternate function |
| `F` / `CKD` | Hai mã bộ lọc và mã chia clock lấy mẫu thực đọc từ thanh ghi |

`CFG=OK` không kiểm tra chất lượng điện hay đúng dây bên ngoài. `MOD=OK` chỉ xác nhận
tính nhất quán theo modulo, **không chứng minh góc quay đúng hoặc loại trừ mất nguyên
vòng 65536 count**. Thuật toán cần độ dịch chuyển thực nhỏ hơn 32768 count giữa hai
lần lấy mẫu. `OVF=0` không phải kết quả kiểm tra nhiễu/mất xung/tràn timer 16-bit.

Ví dụ: sau zero, một lượt quay thuận thực dưới 32768 count mà CNT=36123 và MOD=OK
cho thấy tổng ròng mà phần mềm nhận từ timer cũng là 36123 theo modulo. Cần đối chiếu
xung A/B thực tế tại PA6/PA7 hoặc thử đổi cả cặp A/B sau TXS với kênh ENC1 khi tắt nguồn;
không tự điều chỉnh CPR để làm số đo khớp. Chưa kết luận riêng TXS, encoder hay dây là nguyên nhân.

Kiểm thử trên máy tính thực thi chính `QuadratureEncoder.cpp` với HAL giả lập:
đứng yên, thuận/nghịch, vượt 0/65535, nhiều vòng, zero từng trục, ba bộ đếm độc lập,
tràn int32 và đọc snapshot đồng thời. Chúng kiểm tra logic phần mềm, không mô phỏng
mạch giải mã A/B/bộ lọc của STM32. Mã kiểm thử, bản sao trước sửa và log nằm ở
`C:\Matlab2025\Workspace\work\encoder_audit_20261031`.

Bản ENC_DIAG đã build Debug và Release thành công, không lỗi/cảnh báo biên dịch.
Chưa nạp bo/chạy phần cứng trong lần kiểm tra này. Các log `build_Debug.log`,
`build_Release.log`, `host_tests_after.log` nằm trong thư mục kiểm tra trên.

## 10. Kiểm chứng phần CTHT_3WIRE ngày 08/11/2026

- Giữ nguyên chân, timer, hệ số và thư viện phát STEP/đếm encoder. Trong hook 1 ms
  chỉ bổ sung đọc CTHT trước bước encoder để chẩn đoán không phụ thuộc encoder init.
- Logic nằm ở `App`; `main.c` vẫn chỉ setup/loop và ngoại vi CubeMX. Thêm thư viện
  header-only `LimitSwitch.h`, không cần thêm source .cpp vào cấu hình build.
- UART chỉ in trong foreground, không printf/HAL_Delay trong tick. Vùng tới hạn
  ngắn khi sao chép/xác nhận trạng thái, không thêm PRIMASK vào thư viện encoder.
- HOME dừng ở mẫu raw đầu tiên khớp mức đích, kết thúc shot OPM hiện tại rồi
  kiểm tra ổn định như trước; không trì hoãn dừng để chờ bộ lọc hiển thị 10 ms.
- Kiểm thử máy tính chạy chính `XX_home.cpp` với GPIO/motor/UART giả lập: chống
  dội, tràn thời gian uint32, hai cực tính, tín hiệu kẹt, từng trục/nhóm trục,
  từ chối học khi armed/busy, h bị chặn khi chưa xác nhận, STOP không tự chạy lại,
  và các lệnh chẩn đoán không phát xung. Đây không phải kiểm thử điện/phần cơ thực.
- Debug/Release build thành công, không lỗi/cảnh báo. Chưa nạp bo hoặc chạy robot.

Mã kiểm thử, log build và bản sao trước sửa:
`C:\Matlab2025\Workspace\work\ctht_3wire_20261108`.
