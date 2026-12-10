# Robot Delta – Mô phỏng & Thực nghiệm

> **Mã nguồn đồ án tốt nghiệp** “Nghiên cứu và triển khai bộ điều khiển dự báo theo mô hình (MPC) thời gian thực cho
> robot Delta”, ngành Kĩ thuật điều khiển và tự động hóa, Trường Đại học Công nghệ – ĐHQGHN.
> Nhánh `datn` là bản dùng trong đồ án: firmware `NMPC_CMD v14` + `GROUP_HOME v4` (nạp và chạy trên robot từ
> 05/12/2026) cùng mô hình MATLAB/Simulink, gói mô phỏng và bộ kiểm thử tương ứng.

| Thư mục | Nội dung |
|---|---|
| `params/`, `lib/` | Tham số robot, giới hạn góc khớp, động học thuận / nghịch, quỹ đạo |
| `nmpc/` | Bài toán NMPC (CasADi / acados) và mô phỏng vòng kín |
| `models/` | Mô hình Simscape Multibody của cơ cấu và mô hình vòng kín NMPC (sinh bằng tập lệnh trong `tools/`) |
| `experiments/` | Kịch bản thí nghiệm và các bài kiểm thử MATLAB |
| `simulation/` | Gói mô phỏng chạy độc lập trên máy khác |
| `firmware/Firmware NMPC cho Robot Delta/` | Firmware NUCLEO-F446RE (STM32CubeIDE): HOME, bộ giải NMPC nhúng, phát xung, nhật ký theo khung; kiểm thử trên máy tính trong `tests/` |
| `cad/` | Mô hình CAD (STEP) của robot, phần cơ khí nhận lại từ phòng thí nghiệm |
| `solieu_encoder/` | Số liệu encoder đo thử (một vòng hộp số, hai vòng động cơ theo hai chiều) |
| `figures/` | Tập lệnh MATLAB vẽ lại 15 đồ thị của đồ án, kèm số liệu mô phỏng và số liệu đo trên robot ([hướng dẫn](figures/README.md)) |
| `media/` | Ảnh, video mô phỏng và thực nghiệm |

Phần dưới là ghi chép kỹ thuật trong quá trình phát triển; các mục có ghi ngày mô tả trạng thái tại thời điểm đó.

Mô hình Simscape Multibody của robot delta (3 động cơ, 6 thanh truyền, khớp cầu bi mắt trâu M6), kèm bộ công cụ để chạy **cùng một quỹ đạo** trên mô phỏng và robot thật rồi so sánh kết quả.

## Tải riêng bộ mô phỏng cho máy khác

**[Tải RobotDelta_Simulation.zip](https://github.com/HoangViet0407-cloud/RobotDelta/raw/refs/heads/datn/simulation/RobotDelta_Simulation.zip)**
hoặc [xem thư mục mô phỏng và hướng dẫn](simulation/RobotDelta_Simulation/README.md).
Giải nén toàn bộ → MATLAB R2025b → mở thư mục `RobotDelta_Simulation` → chạy
`START_HERE`. Gói có model, CAD và mã MATLAB; phần NMPC cần cài acados/CasADi
và chạy `BUILD_NMPC` trên máy nhận. Chi tiết [đóng gói/cập nhật](simulation/README.md).

## Phạm vi và kiến trúc đã chốt — 16/10/2026

- **STM32 đảm nhiệm giải NMPC**, ước lượng trạng thái từ encoder, tạo tham chiếu/nội suy và phát STEP/DIR. Bo hiện có là **NUCLEO-F446RE**; khả năng đáp ứng bài toán đầy đủ ở 10 ms chưa được đo/chứng minh.
- **Raspberry Pi 4 xử lý ảnh**, thuộc phần việc khác, ngoài phạm vi đồ án này. Giao diện dự kiến nhận mục tiêu gắp đã quy đổi về hệ tọa độ robot, mã mục tiêu và timestamp; STM32 tự khép kín vòng điều khiển. Có thể dùng điểm mục tiêu đặt trước từ PC để thực nghiệm phần điều khiển độc lập với xử lý ảnh.
- **Driver CZ880** tiếp tục nhận STEP/DIR và giữ vòng kín động cơ hiện có. Nhánh encoder qua mạch thu/cách ly cấp phản hồi cho STM32; không cần truyền qua Pi để giải NMPC.
- **MATLAB/Simulink trên PC** tiếp tục dùng để xây dựng mô hình, sinh mã và đối chiếu thuật toán. Firmware `Firmware NMPC cho Robot Delta` đã có **bộ giải NMPC nhúng tự viết** (Riccati + direct shooting, số thực đơn), là bản **xấp xỉ**, khác SQP-RTI/HPIPM của acados trong mô phỏng; chưa được đối chiếu định lượng với bản MATLAB và chưa chạy trên robot thật.

Thứ tự triển khai tiếp: tách mã C solver và các hàm mô hình khỏi MEX/S-function → đánh giá RAM/Flash và số học trên F446 → port ước lượng trạng thái/guard → bố trí lịch tính toán cùng timer encoder/STEP → đo thời gian toàn vòng và chất lượng bám. Giữ cấu hình mô phỏng N=20, Ts=10 ms làm mốc so sánh; mọi bản rút gọn phải ghi rõ và được đánh giá lại. Chưa tự động đổi sang TinyMPC hoặc bỏ ràng buộc phi tuyến.

## Firmware NMPC cho Robot Delta

Đây là **firmware chính** của dự án. Mã nguồn và hướng dẫn cho NUCLEO-F446RE nằm tại
[`firmware/Firmware NMPC cho Robot Delta`](firmware/Firmware%20NMPC%20cho%20Robot%20Delta/README.md) (C++17, tổ chức App/Libs, project STM32CubeIDE):

- **Encoder:** 3 kênh TIM1 / TIM3 / TIM8, lấy mẫu mỗi 1 ms trong SysTick, snapshot kiểu seqlock không khóa ngắt.
- **STEP/DIR 3 trục:** TIM2_CH1 (PA0) / TIM5_CH2 (PA1) / TIM4_CH1 (PB6), PWM2 + One-Pulse + ngắt Update (`MultiAxisStep`). Từ 27/11/2026 (`THREE_TIMER_OPM v6`, `NMPC_CMD v2`): lô xung của mỗi khung NMPC được phát ở mốc khung kế tiếp, xong trong 9,5 ms; chờ DIR 3 ms chỉ sau arm hoặc khi đổi chiều. Từ 28/11/2026 (`THREE_TIMER_OPM v7`, `NMPC_CMD v4`, **chưa nạp bo**): mỗi STEP phát **đúng lúc lệnh liên tục đi qua nửa bước** thay vì rải đều, driver đặt **1600 xung/vòng** (DIP SW1 ON, SW2 OFF, SW3 ON, SW4 ON), tối đa 16 kHz, 151 STEP/khung ≈ 337,5°/s.
- **HOME theo nhóm:** công tắc hành trình 3 dây PC10/PC11/PC12, học cực tính bằng `l0/l1/l2` và lưu vào sector Flash cuối, theo dõi bám encoder, độ lệch nhóm và trôi tại điểm chạm.
- **Giới hạn hành trình tay** (`ArmTravel.h`): chạm bàn M1/M2/M3 = 52,3° / 53,8° / 54,8° (điện thoại, đế phẳng < 0,3°, 04/12/2026), khoảng làm việc [CTHT, bàn − 4°] = giới hạn dưới 48,3° / 49,8° / 50,8°. Từ `GROUP_HOME v4` (04/12/2026, chưa nạp) góc CTHT tính lại mỗi lần HOME từ bàn = góc bàn − quãng encoder; góc CTHT danh định (khi không có số đếm bàn) 11,65° / 11,00° / 13,15° chọn 04/12/2026 (02/12: 13,75° / 11,11° / 12,25° với bàn 54°; 30/11: 14° cả ba tay sau khi sửa khớp nối M2, trước đó M2 22°). Số liệu sinh từ `params/RobotDelta_JointTravel.m` (nguồn chung với mô phỏng) bằng `tools/sync_joint_limits.py`.
- **NMPC nhúng** (`DeltaNMPC.cpp`, `XX_nmpc.cpp`): N = 20, Ts = 10 ms; lệnh `v` chạy benchmark không phát xung, `@x,y,z` + `y` đi đến điểm sau khi HOME. Hằng số hình học/động lực học được chép tay từ `params/` — khi sinh lại các file đó phải cập nhật firmware. Từ 27/11/2026 (`NMPC_CMD v1`/`v2`): NMPC lập kế hoạch trên **trạng thái lệnh** gửi cho driver vòng kín; encoder dùng để giám sát (sai lệch bám, hành trình), xác nhận đến đích và bù sai lệch tĩnh khi đứng yên. Từ 27/11/2026 mô phỏng `RobotDelta_NMPC` dùng cùng kiến trúc (xem mục NMPC bên dưới). `NMPC_CMD v3` (27/11/2026, **chưa nạp bo**): mỗi mẫu chỉ tính mô hình một lần (41 lần cho một phương án thay vì 60, tối đa 201 thay vì 300, nghiệm không đổi) và lần giải dừng ở ngân sách 7,5 ms với phương án đã kiểm tra hết chân trời.
- **Giao tiếp:** USART2 qua USB ST-LINK, 115200 8N1, lệnh ASCII một ký tự (xem `?`). Giao thức này **khác** `RobotLink.m`, nên `exp_run(..., 'real')` chưa dùng được với firmware này.

**Mở trong CubeIDE:** `File → Import → Existing Projects into Workspace`, chọn `firmware/Firmware NMPC cho Robot Delta`,
**không** tick *Copy projects into workspace*, để mọi chỉnh sửa nằm thẳng trong repo. Trên máy phát triển
hiện tại, `C:\Matlab2025\Cubemx\Firmware NMPC cho Robot Delta` là directory junction trỏ vào thư mục này để workspace cũ vẫn dùng được.
`Debug/`, `Release/` và `*.launch` không đưa lên Git.

Trạng thái: build Debug/Release 0 lỗi, 0 cảnh báo; logic HOME/NMPC có kiểm thử trên PC
(`tests\run_host_tests.bat`, gồm `nmpc_lag_test` với driver trễ và thời gian giải 5,6 ms như trên bo).
Trên robot thật (26/11/2026): HOME nhóm chạy được; NMPC LIVE tới `@-18,-40,-380/-390/-400` **rung mạnh và dừng**
ở 1,82 / 1,31 / 0,27 s. Nguyên nhân và bản sửa 27/11/2026 ở [README firmware](firmware/Firmware%20NMPC%20cho%20Robot%20Delta/README.md).
Chạy lại bản `NMPC_CMD v2` ngày 27/11/2026: **4/4 lượt ARRIVED** (HOME → −380 → −400 → −450 → −380 mm), hết rung
mạnh; còn rung nhẹ ở đoạn tốc độ thấp lúc bắt đầu và gần đích (STEP lượng tử theo khung 10 ms).
Bản `NMPC_CMD v4` (28/11/2026) sửa nguyên nhân này. Trên PC, độ lệch giữa số STEP đã phát và lệnh giảm từ tối đa
0,97–1,49 STEP xuống 0,50 STEP. Chạy thật cùng ngày (driver 1600 xung/vòng): **hết rung**, 14/19 lượt ARRIVED; các lượt
còn lại do bù tĩnh lúc driver còn trôi và HOME nhóm vướng ngưỡng spread. `GROUP_HOME v3` + `NMPC_CMD v5` (28/11/2026)
sửa hai điểm này: chốt mốc HOME và bù tĩnh chỉ khi encoder đứng yên thật, spread tính chênh góc CTHT.
`NMPC_CMD v6` (30/11/2026): lệnh của khung k phát ở khung k+1, nên bài toán ở mẫu k bám tham chiếu
từ t_k + 10 ms (`Nmpc.ref_lead` = 1, `referenceLeadFrames` trong firmware). Mô phỏng gắp–đặt 2 s: TCP so với r(t)
cùng thời điểm từ 1,580 / 2,400 mm (RMS / max) còn 0,000 / 0,002 mm. **Chạy thật v6 ngày 30/11/2026:** HOME nhóm 2/2
lần đạt ngay; **13/13 lượt ARRIVED, lượt nào cũng 220 khung**, không cần bù tĩnh, solve ≤ 4,59 ms, từ mẫu đến cập nhật
≤ 5,35 ms, sai lệch bám ≤ 16,5 CNT (đích lệch tâm, z từ −386 đến −478 mm). Vị trí TCP vẫn suy từ encoder, chưa đo độc lập.
`NMPC_CMD v7` (30/11/2026; chạy thật cùng ngày sau khi sửa khớp nối M2, CTHT M2 14°: ghi nhận chạy điểm, đường tròn và gắp–thả đều mượt, chưa có log số) thêm hai chế độ của mô phỏng: `q1` đường tròn, `q2` gắp–thả (`x<N>` số vòng /
chu kỳ, `q0` hoặc `@` quay về chạy điểm). Mỗi lượt đi 2 s theo khớp tới tâm rồi chạy đúng `Traj.mode` 1/2 với
`Traj.cycles` hữu hạn (đường tròn thu bán kính về tâm, gắp–thả dừng tại A). Chi tiết và kiểm chứng ở README firmware.

`NMPC_CMD v8` (30/11/2026; nạp cùng v9, `q3` chạy thật 02/12/2026) thêm `q3`: gắn bút vào bàn động và vẽ chữ "UET" cao 50 mm dạng viền kín
quanh đích `@` (tâm dòng chữ; z = độ cao TCP khi bút chạm giấy): `@x,y,z`, `q3`, `y`. 38 đoạn thẳng / cung, mỗi đoạn
dừng hẳn ở hai đầu (góc chữ sắc), 40 mm/s khi vẽ, tổng 36,7 s. Bảng đoạn có một nguồn trong MATLAB (`Draw`,
`lib/RobotDelta_DrawPath.m`, `Traj.mode` 5), sinh `App/Libs/DrawPath.h` bằng `tools/export_draw_path.m`; mô phỏng thử bằng
`test_draw_simscape`. Chi tiết ở README firmware.

`GROUP_HOME v4` (04/12/2026, **nạp bo 05/12/2026**): góc tay nằm bàn (52,3 / 53,8 / 54,8°, điện thoại) làm mốc tuyệt đối. `e`
chốt số đếm encoder khi tay nằm bàn; HOME kế tiếp đặt **góc CTHT = góc bàn − quãng encoder tới lần chạm cuối** (quãng
01/12 cho 12,04 / 10,87 / 13,04°), nên công tắc tác động xê dịch giữa các lần không làm lệch góc. Không có số đếm, tay xê
dịch > 60 CNT giữa `e` và `h`, hoặc quãng lệch quãng danh định quá 1° (05/12/2026; trước đó 0,5°) thì dùng góc danh định 11,65 / 11,00 / 13,15° và báo
lý do. Trình tự: `d`, hạ nhẹ ba tay xuống bàn, `a0`, `e`, `h`. Giới hạn dưới = bàn − 4° (M1 48,3°): điểm (−60; 8; −466)
chạy 02/12 nay bị từ chối. Chi tiết ở README firmware.

`NMPC_CMD v13` (05/12/2026, **nạp bo 05/12/2026**): thí nghiệm cho phản biện ĐATN. `o0`/`o1`/`o2` chọn nguồn lệnh (bộ giải /
phát thẳng tham chiếu / tham chiếu kẹp tốc độ), `/<deg/s>` đặt trần tốc độ chỉ cho bộ giải và bộ kẹp (kiểm tra vẫn giữ
337,5°/s), `*` in log từng khung (RAM, 30 s) dạng CSV, đọc bằng `python tools/nmpc_frame_log.py`. SIL: không trần thì bộ
giải và phát thẳng cho cùng số STEP mỗi khung; có trần thì bộ giải giữ trần, sai lệch bám như bộ kẹp tốc độ nhưng lệnh trơn
hơn. Chi tiết và bảng số ở README firmware.

`NMPC_CMD v14` (05/12/2026, **nạp bo 05/12/2026**): `^<0,01 N·m>` đặt trần mô-men mô hình chỉ cho bộ giải (kiểm tra vẫn giữ
8,18 N·m). Mỗi bước gia tốc được co cùng hệ số để mô-men đầu bước không vượt trần, kèm hệ số Riccati mềm hơn (trọng số gia tốc
×10). Trần phải cao hơn mô-men giữ của lượt ít nhất 0,1 N·m. SIL `q4` 0,8 s (đỉnh tham chiếu 1,04 N·m):
- trần 0,85 N·m: ARRIVED, mô-men lệnh ≤ 0,85 N·m ở mọi khung (phát thẳng vượt trần ở 56 khung), lệnh trễ tham chiếu tới 1,90°,
  TCP xa đường đặt tới 7,9 mm;
- trần 0,90 / 0,95 / 1,00 N·m: trễ 1,05 / 0,42 / 0,10°;
- trần 0,80 N·m: dừng an toàn ở khung đầu quỹ đạo.

Chi tiết ở README firmware.

`NMPC_CMD v12` (04/12/2026, **nạp bo 05/12/2026**): mọi kiểm tra trước (quỹ đạo `q1`–`q5`, điểm `q4`, đích `@`) giữ biên an toàn
0,5° mỗi khớp: quỹ đạo phải còn trong giới hạn khi mỗi khớp lệch tham chiếu ±0,5° (sai lệch bám encoder). Đường sát giới
hạn bị từ chối trước khi chạy thay vì dừng giữa chừng như lượt `q5` tâm (0; −16) ngày 04/12. Mọi quỹ đạo và điểm đã chạy
vẫn qua (lưới chấm tâm (0; −8) còn dư 0,92°). Chi tiết ở README firmware.

`NMPC_CMD v11` (03/12/2026, **chạy thật 04/12/2026**: 20/25 chấm rồi dừng an toàn vì tâm (0; −16) đặt chấm góc dưới
trái sát giới hạn khớp cầu; dùng tâm (0; −8)): `q5` chấm lưới hiệu chuẩn 5 × 5 điểm cách 25 mm quanh đích `@`
(bút như `q3`) để đo vị trí thật của TCP trên giấy ô li; cùng bảng đoạn với mô phỏng (`Traj.mode` 7, `Calib` →
`lib/RobotDelta_DotPath.m` → `CalibPath.h`). Lý do: hình vẽ 02/12 bị kéo xiên có hệ thống ≈ ±5%. Lưới chấm đứng yên
cho cùng kiểu méo (giãn +6,9% theo 39°, co −2,6% vuông góc; còn 0,23 mm sau hiệu chỉnh tuyến tính) → sai tĩnh (hình học
hoặc tỉ lệ khớp), chưa xác định được nguồn. README firmware có cách kiểm tra tỉ lệ góc từng tay bằng điện thoại.

`NMPC_CMD v10` (02/12/2026, **chạy thật 02/12/2026**: 4 lượt `q4` đều ARRIVED, mượt): `q4` gắp–thả giữa hai điểm tự nhập, `<x,y,z` (A) và `>x,y,z` (B),
z được khác nhau; `=T,H` đặt ms mỗi chu kỳ A→B→A và độ nhấc so với điểm cao hơn. Firmware kiểm tra từng điểm khi nhập và
cả quỹ đạo (hành trình, mô-men, khớp cầu, tốc độ khớp ≤ 150°/s) sau mỗi thay đổi và trước `y`/`v`. Mô phỏng: `Traj.mode` 6.
Chi tiết ở README firmware.

`NMPC_CMD v9` (01/12/2026; **chạy thật 02/12/2026**: 9 lượt LIVE gồm `q1` / `q2` / `q3` đều ARRIVED): tâm `q1` / `q2` hạ xuống (0; 0; −420) mm, cùng cao độ với vẽ chữ; gắp–thả
gắp và thả ở z = −420 mm, nhấc 40 mm (đỉnh nhấc cách CTHT của M3 2,14° với CTHT danh định 13,15° từ 04/12/2026; 3,04° với 12,25°; 1,29° với 14°). Tâm riêng là `Traj.centre` trong params
(vị trí nghỉ `Traj.home` không đổi). Chi tiết ở README firmware.

## Bắt đầu nhanh

1. Trong MATLAB, mở project: nhấp đúp `RobotDelta.prj`, hoặc chạy `openProject('<thư mục dự án>')`. Thư mục dự án đặt ở đâu cũng được.
   Project sẽ tự thêm đường dẫn, đưa cache vào `work/`, kiểm tra MATLAB/toolbox và tạo cài đặt riêng cho máy. Nếu mở thẳng file `.slx`, model cũng tự thêm đường dẫn.
   Máy mới: xem mục [Làm việc nhóm trên nhiều máy](#làm-việc-nhóm-trên-nhiều-máy).
2. **Mô phỏng:** mở `RobotDelta_Sim` (có trong mục Shortcuts của project) → Run. Muốn đổi quỹ đạo, sửa `params/RobotDelta_Params.m`.
3. **Thực nghiệm:**
   ```matlab
   exp_precheck                          % E0: kiểm tra offline trước khi chạy robot
   exp_run('E2_DuongTron', 'dry')        % tạo + kiểm tra quỹ đạo khớp, xuất lenh_khop.csv
   exp_run('E2_DuongTron', 'sim')        % chạy trên mô phỏng
   exp_run('E2_DuongTron', 'real')       % chạy trên robot thật (cần firmware, xem bên dưới)
   exp_run('E2_DuongTron', 'sim', 'period', 1)   % đổi tham số riêng của thí nghiệm
   ```

### Nếu MATLAB báo không tìm thấy `rd_nmpc_assert_config`

Hàm nằm trong `nmpc/`; lỗi này có thể xảy ra khi MATLAB mới thêm `params/` nhưng thiếu đường dẫn NMPC. Bản sửa 15/10/2026 cho cả hai mô hình tự nạp đầy đủ đường dẫn ở `PostLoadFcn` và mỗi lần `InitFcn`, dựa trên vị trí file `.slx`. Project startup cũng gọi cùng `rd_addpath`.

Nếu mô hình đang mở từ trước khi cập nhật, chạy một lần trong Command Window (thay đường dẫn bằng vị trí dự án trên máy):

```matlab
addpath(fullfile('<thu muc du an>', 'tools'));
rd_addpath;
```

Sau đó bấm Run. Không tạo biến cùng tên hàm và không xóa lời gọi kiểm tra cấu hình. `rd_nmpc_assert_config` vẫn kiểm tra tham số có khớp binary solver; nếu nó báo thiếu hoặc lệch cấu hình build thì xử lý theo thông báo build riêng, không phải lỗi tìm đường dẫn.

## Cấu trúc thư mục

```
RobotDelta/
├── RobotDelta.prj              mở file này trước
├── models/
│   ├── RobotDelta_Sim.slx      model mô phỏng chính (sinh bởi tools/build_RobotDelta_Sim.m)
│   └── import/                 model import gốc từ SolidWorks + smiData (không sửa tay)
├── cad/
│   ├── export/                 RobotDelta.xml + *.STEP (xuất bằng Simscape Multibody Link)
│   └── solidworks/             Khung.STEP (khung, xuất tay từ cụm lắp; Khung.SLDPRT cũ không dùng)
├── params/                     thông số DÙNG CHUNG cho cả nhóm
│   ├── RobotDelta_Params.m     ← thông số mô phỏng, quỹ đạo, driver, giới hạn an toàn
│   ├── RobotDelta_Real.m       ← hình học robot thật (đã đo: giống CAD → Greal = G), θ_home
│   ├── RobotDelta_Local_template.m  mẫu cài đặt riêng từng máy
│   └── RobotDelta_Geometry.m   hình học đo từ CAD (tự sinh, không sửa)
├── local/                      cài đặt RIÊNG của máy này: cổng COM, người dùng, thư mục dữ liệu (không chia sẻ)
├── lib/                        dùng chung cho sim và robot thật
│   ├── RobotDelta_Traj.m       quỹ đạo TCP (4 chế độ)
│   ├── RobotDelta_IK.m / _FK.m động học ngược / thuận
│   ├── RobotDelta_Metrics.m    góc nghiêng bi mắt trâu, góc tay–thanh truyền
│   └── RobotDelta_GeomIdeal.m  hình học đối xứng từ kích thước đo
├── experiments/
│   ├── exp_precheck.m          E0 – kiểm tra trước thực nghiệm
│   ├── exp_run.m               chạy 1 thí nghiệm: dry | sim | real
│   ├── exp_analyze.m           vẽ, so sánh, tính AP/RP
│   ├── exp_jointtraj.m         quỹ đạo TCP → quỹ đạo khớp + kiểm tra giới hạn
│   ├── exp_simulate.m          chạy model với quỹ đạo tùy ý
│   ├── tests/                  E1_DoChinhXac, E2_DuongTron, E3_GapDat
│   └── hardware/RobotLink.m    giao tiếp PC ↔ vi điều khiển (khung mẫu)
├── tools/
│   ├── build_RobotDelta_Sim.m  tạo lại model mô phỏng từ model import
│   ├── rd_fixpaths.m           bỏ đường dẫn tuyệt đối trong model (sau khi import CAD), ưu tiên file STEP
│   ├── rd_checkgeom.m          kiểm tra file CAD thêm tay có đúng phiên bản cụm lắp (so trọng tâm)
│   ├── rd_package.m            đóng gói dự án thành 1 file .mlproj để gửi máy khác
│   ├── rd_startup.m            tự chạy khi mở project (kiểm tra môi trường, cài đặt máy)
│   └── rd_root, rd_local, rd_checkenv, rd_addpath   hàm tiện ích
├── nmpc/                       NMPC acados (build, mô phỏng, kiểm tra nghiệm, đi đến điểm)
├── figures/                    tập lệnh MATLAB vẽ lại 15 đồ thị của đồ án, kèm số liệu (xem figures/README.md)
├── firmware/
│   ├── Firmware NMPC cho Robot Delta/            FIRMWARE CHÍNH: project STM32CubeIDE, 3 trục, HOME, NMPC nhúng
│   └── stm32f446/              nguyên mẫu bare-metal cũ (đọc encoder, console), không phát triển tiếp
├── data/                       kết quả: mỗi lần chạy 1 thư mục, không ghi đè
├── work/                       cache Simulink (xóa thoải mái)
└── .gitignore, .gitattributes  cấu hình sẵn cho Git
```

## Làm việc nhóm trên nhiều máy

Các đường dẫn model và CAD được quản lý theo thư mục dự án:
- Mọi đường dẫn đều tính từ vị trí của thư mục dự án.
- File CAD được MATLAB tìm theo path của project.

Có thể chép toàn bộ thư mục sang ổ khác/máy khác rồi nạp lại path. Mô phỏng
IK/Simscape đã được kiểm tra ở thư mục có dấu cách. **Riêng build NMPC bằng
acados yêu cầu đường dẫn không có dấu cách**; nên đặt dự án và các thư viện ở
đường dẫn không dấu, ví dụ `D:/DeltaShare/RobotDelta_Simulation`. Trên máy nhận
cần cài thư viện và biên dịch lại solver; không dùng cache/binary của máy cũ.

| Loại | Ở đâu | Chia sẻ? |
|---|---|---|
| Code, model, CAD, thông số robot | `models/ cad/ params/ lib/ experiments/ tools/` | **Có**, cả nhóm dùng chung |
| Cài đặt riêng của máy: cổng COM, tên người dùng, thư mục dữ liệu | `local/RobotDelta_Local.m` (tự tạo lần đầu mở project) | **Không** |
| Cache Simulink | `work/` | Không (tự sinh lại) |
| Kết quả thí nghiệm | `data/` hoặc thư mục chung `Local.dataDir` | Tùy chọn, xem bên dưới |

### Chia sẻ dự án

- **Cách 1 – Git (nên dùng khi từ 2 người trở lên cùng sửa):** cài Git (hoặc GitHub Desktop), rồi đưa thư mục `RobotDelta/` lên một repo private trên GitHub/GitLab.
  - `.gitignore` đã loại sẵn `local/`, `work/` và `data/`.
  - Mỗi người `git clone` về chỗ bất kỳ, rồi mở `RobotDelta.prj`.
  - Tab Project của MATLAB có sẵn các nút Commit/Push/Pull.
- **Cách 2 – Gửi file:** chạy `rd_package` để tạo `RobotDelta_<ngày>.mlproj` (khoảng 5 MB, không gồm `local/`, `work/`, `data/`). Bên nhận nhấp đúp file trong MATLAB, chọn nơi giải nén, và project sẽ tự mở.
- **Không nên:** nhiều người cùng mở một thư mục dự án trên Google Drive/OneDrive. Rất dễ xung đột file `.slx` và cache.

### Lần đầu mở trên máy mới

1. Mở `RobotDelta.prj`. Project tự kiểm tra MATLAB/toolbox và tạo `local/RobotDelta_Local.m`, `work/`, `data/`.
2. Sửa `local/RobotDelta_Local.m`:
   - `Local.port`: cổng nối vi điều khiển (xem bằng `serialportlist("available")`).
   - `Local.user`: tên người chạy.
   - `Local.dataDir`: thư mục lưu kết quả.
3. Chạy thử: `exp_run('E2_DuongTron','sim')`.

### Chia sẻ kết quả thí nghiệm

- Mỗi lần chạy tạo một thư mục `<thời gian>_<thí nghiệm>_<backend>_<người chạy>`, nên nhiều người ghi chung một chỗ cũng không bị trùng. `run.mat` lưu cả tên người, tên máy và phiên bản MATLAB.
- Muốn dùng chung: trên mọi máy, đặt `Local.dataDir` trỏ tới cùng một thư mục đồng bộ (ví dụ Google Drive).
- Xem lại kết quả của người khác: `exp_analyze('<tên thư mục>')`.

### Quy tắc tránh xung đột

- **Không sửa tay** `models/RobotDelta_Sim.slx` và `params/RobotDelta_Geometry.m`, vì đây là file sinh tự động. Hãy sửa `params/*.m` hoặc `tools/build_RobotDelta_Sim.m` rồi chạy build. File `.slx` là file nhị phân, hai người cùng sửa thì rất khó gộp.
- Cả nhóm dùng **cùng MATLAB R2025b** (kèm Simulink, Simscape, Simscape Multibody). Máy dùng bản cũ hơn không mở được `.slx`; `rd_checkenv` sẽ cảnh báo khi mở project.
- Khi thêm file CAD: đặt vào `cad/export/` hoặc `cad/solidworks/`, và trong model **chỉ ghi tên file**. Có thể chạy `rd_fixpaths('<tên model>')` để tự sửa.
- Nên xuất `Khung` sang STEP như các chi tiết khác. STEP là định dạng trung gian an toàn nhất khi đổi máy hoặc hệ điều hành.
- Linux/macOS phân biệt chữ hoa/thường trong tên file: giữ đúng tên như trong model.

## Quy ước

- **Hệ tọa độ robot:** gốc O ở tâm đế, ngang cao độ trục động cơ, **z hướng lên**. Vị trí nghỉ (home) là (0, 0, −431.4) mm.
- **Góc tay θ:** góc của cánh tay trên so với phương ngang, **dương khi cúi xuống**. Mô phỏng, `lenh_khop.csv` và giao thức với vi điều khiển đều dùng chung quy ước này.
- **Quỹ đạo** (`Traj.mode`): `0` đứng yên · `1` đường tròn · `2` gắp–đặt A↔B · `3` đi qua danh sách điểm.
  Các đoạn khởi động/chuyển tiếp có vận tốc và gia tốc bằng 0 ở hai đầu (không giật, tránh mất bước).

## Kiến trúc thực nghiệm

```
RobotDelta_Traj ──► RobotDelta_IK ──► exp_jointtraj ──► kiểm tra giới hạn ──► lenh_khop.csv
 (tham chiếu TCP)    (G | Greal)       θ(t), ω, xung      (bi mắt trâu, góc,
                                                            kỳ dị, tốc độ)
                                              ├─ dry : dừng ở đây
                                              ├─ sim : RobotDelta_Sim.slx  → góc, mô-men, TCP
                                              └─ real: RobotLink ─USB─► MCU ─► driver ─► 3 động cơ
                                                         ▲── góc đo (đếm bước / encoder) ──┘
exp_analyze ◄── run.mat : so sánh đặt / mô phỏng / thật, AP–RP, báo cáo + hình
```

- Mô phỏng dùng hình học CAD (`G`). Robot thật dùng hình học đối xứng lấy từ kích thước đo (`Greal`).
- Quỹ đạo vi phạm giới hạn sẽ **không được gửi xuống robot thật** (có thể ép gửi bằng `'force', true`, nhưng không nên).

## Quy trình thực nghiệm đề xuất

| Bước | Mục tiêu | Cách làm | Kết quả / tiêu chí |
|---|---|---|---|
| **E0** Kiểm tra offline | Phát hiện sai CAD, vùng làm việc, mô-men cần | `exp_precheck` | Không có cảnh báo nghiêm trọng |
| **B1** Đo & hiệu chuẩn | Đưa kích thước thật vào mô hình | Đo R, r, La, Lr, φ (thước cặp); đo θ_home khi chạm công tắc (thước đo góc); nhập vào `RobotDelta_Real.m`; khai báo `Lim.torque`, `Lim.omega` theo datasheet | Chạy lại `exp_precheck` |
| **B2** Chạy khô + mô phỏng | Duyệt quỹ đạo trước khi chạy máy | `exp_run(..., 'dry')` rồi `'sim'` | Đạt giới hạn, mô-men < mô-men cho phép |
| **E1** Độ chính xác & lặp lại | AP, RP (theo ISO 9283) | `E1_DoChinhXac`: 5 điểm × 10 chu kỳ, bút chấm lên giấy; đo vết, điền vào `do_tay.csv` → `exp_analyze(thư_mục)` | Gợi ý: RP ≤ 1 mm |
| **E2** Đường tròn theo tốc độ | Sai số đường đi, ngưỡng mất bước | `E2_DuongTron` với `'period'` = 4, 2, 1 s; so vết vẽ với đường tròn đặt | Vết không trôi qua các vòng |
| **E3** Gắp–đặt | Chu kỳ, tỉ lệ thành công, mô-men | `E3_GapDat`, giảm dần `'period'` | Về đúng home sau N chu kỳ |

Nên chạy chậm trước (`period` dài, không tải), luôn có **nút dừng khẩn** cắt nguồn driver, và cài thêm giới hạn góc mềm trong firmware.

### Dữ liệu mỗi lần chạy (`<thư mục dữ liệu>/<yyyyMMdd_HHmmss>_<thí nghiệm>_<backend>_<người chạy>/`)

- `run.mat`: toàn bộ cấu hình, quỹ đạo, dữ liệu đo và thông tin người/máy chạy.
- `lenh_khop.csv`: bảng (t, θ1, θ2, θ3, io) gửi cho firmware.
- `do_tay.csv`: chỉ có ở E1, là bảng để điền số đo bằng tay.
- `quy_dao.png`, `khop.png`, `kiem_tra.png`, `bao_cao.txt`.

## Nguyên mẫu firmware bare-metal `stm32f446` (15/10/2026, không phát triển tiếp)

> Firmware đang dùng là [`firmware/Firmware NMPC cho Robot Delta`](#firmware-nmpc-cho-robot-delta). Phần dưới chỉ mô tả nguyên mẫu cũ.

Nguyên mẫu ở [firmware/stm32f446](firmware/stm32f446/README.md): đọc 3 encoder bằng timer, console USB ST-LINK, UART dành cho giao tiếp ngoài, CRC/heartbeat và thử STEP hữu hạn có lịch bắt đầu. Không có solver.

Hai biến thể đã build thành công: `encoder_only` khóa STEP để đọc encoder trước; `bench_step` cho thử xung trên logic analyzer/động cơ tháo tải sau khi xác nhận mạch giao tiếp. **Chưa nạp hoặc đo trên bo, chưa có homing, nội suy NMPC liên tục và điều khiển ENA/ALM.**

Giao thức firmware mới được mô tả ở [PROTOCOL.md](firmware/stm32f446/PROTOCOL.md). Nó **chưa tương thích `RobotLink.m` bên dưới**, nên chưa dùng `exp_run(..., 'real')` để điều khiển bản firmware này. Dùng `tools/console.py` trong thư mục firmware để đưa bo vào hoạt động từng bước.

## Giao thức PC ↔ vi điều khiển (`RobotLink`)

ASCII, mỗi lệnh 1 dòng, vi điều khiển trả lời đúng 1 dòng. Firmware cần viết theo giao thức này (hoặc sửa `RobotLink.m` cho khớp firmware có sẵn).

| PC → MCU | Ý nghĩa | MCU → PC |
|---|---|---|
| `E 1` / `E 0` | bật / tắt driver | `ok` |
| `H` | chạy về công tắc home | `ok` (khi xong) |
| `T <ms>` | chu kỳ nội suy | `ok` |
| `P <θ1> <θ2> <θ3> <io>` | thêm 1 điểm vào bộ đệm | `S <ms> <θ1> <θ2> <θ3> <chỗ trống>` |
| `?` | hỏi trạng thái | `S <ms> <θ1> <θ2> <θ3> <chỗ trống>` |

Firmware cần có:
- Bộ đệm ≥ 32 điểm, mỗi `T` ms lấy ra 1 điểm và nội suy.
- Đổi góc sang bước: `bước = (θ − θ_home) · bước/độ · chiều`.
- Homing bằng công tắc hành trình, và cổng IO cho bơm hút.

Giao thức đã được thử với một vi điều khiển giả lập (có cả trường hợp bộ đệm đầy), **nhưng chưa thử với phần cứng thật**.

## Kết quả E0 hiện tại (2026-09-30, `data/20260930_162108_precheck_nguye`)

| Hạng mục | Kết quả | Ý nghĩa |
|---|---|---|
| Vị trí 3 trục động cơ | R = 32.3 / 48.8 / 81.4 mm tính từ tâm | **Không đối xứng**, đã đo xác nhận robot thật giống CAD → robot thật dùng hình học CAD (`Real.dung_CAD = true`), IK tính riêng từng chân |
| Hình bình hành | CAD: 2 bi trên tay cách 66 mm, trên bàn động 68 mm. Build script đã dời bi trên trục ren để cả hai bằng 68 mm (`W_ARM`); IK giờ khớp tuyệt đối với Simscape | Trên robot thật: chỉnh đai ốc để 2 bi trên trục ren cách 68 mm; sửa luôn trong SolidWorks |
| Thanh truyền | Dài 374.2 mm tâm–tâm (tên file ghi `450mm` là tên cũ); vật liệu **nhôm** (`VatLieu.rho_thanh = 2700`): 45.3 g/thanh, 6 thanh 0.27 kg (thép: 0.79 kg) | Khối lượng tính từ hình học STEP |
| Vùng làm việc an toàn | Tròn R ≈ **82 mm** quanh tâm, z = −382 … −482 mm | Bị giới hạn bởi **góc nghiêng bi mắt trâu**, chốt ≤ 13° ngày 01/12/2026 (không có datasheet; đo trên STEP được 21,35°, xem ĐATN mục 2.5.1) |
| Động cơ thật (đo 2026-09-30, `solieu_encoder/`) | Động cơ bước lai có encoder, driver HDB CZ880 đặt **1600 xung/vòng** từ 28/11/2026 (lúc đo 2026-09-30 là 800), hộp số **1:10**, encoder **1000 vạch (4000 đếm/vòng động cơ, 40 000 đếm/vòng cánh tay)**, lệch pha A–B ±86–90°, xung rộng 51% | Phân tích bằng `experiments/hardware/encoder_phan_tich.m` (lọc gai nhiễu 1 µs, giải mã vuông pha); 3 lần đo đều đúng 4000 đếm/vòng |
| Độ phân giải | **0.10–0.11 mm** TCP mỗi xung lệnh (0.0225° cánh tay, 1600 xung/vòng; 800 xung/vòng: 0.20–0.22 mm); encoder đọc được **0.04 mm** (0.009°) | Đủ cho gắp–đặt |
| Mô-men cần (mô phỏng, thanh nhôm) | Tại cánh tay: giữ tĩnh 0.45–0.51 N·m; tròn R60/2 s: 0.60 N·m; gắp–đặt 2 s: 0.67 N·m. **Quy về trục động cơ (÷10): 0.05–0.07 N·m** (chưa tính hiệu suất hộp số) | Rất thấp so với mô-men của động cơ bước lai cỡ 57–60 mm; cần khai báo `Lim.torque` theo datasheet |
| Tần số xung | Tối đa khoảng 1.3 kHz (gắp–đặt 2 s/chu kỳ) | Bo MKS DLC32 và các vi điều khiển thông dụng đều đáp ứng |
| Lệnh động cơ trong mô phỏng | Khối IK xuất θ; θ̇, θ̈ được xấp xỉ bằng sai phân trung tâm h = 10⁻⁴ s (`RobotDelta_IKd`); SPS ở chế độ 3 cổng (*Provide signal and derivatives*) | Sai số bám TCP 0.000 mm khi làm tròn trong phép thử cũ (chế độ lọc 5 ms: 1.89 mm do trễ); mô-men không đổi |
| Khung | **Đã sửa (2026-09-28):** `Khung.SLDPRT` cũ là phiên bản khác (trọng tâm cao hơn 68.2 mm) nên tấm đế trông như tụt xuống. Model giờ dùng `Khung.STEP` xuất từ cụm lắp, `rd_checkgeom` báo lệch 0.1 mm | Không cần làm gì thêm; có thể xóa `Khung.SLDPRT` cũ. Khung gắn cứng với đất nên các kết quả động lực học không đổi |

## Bộ điều khiển dự báo NMPC (`nmpc/`)

Bản hiện tại chạy trong MATLAB/Simulink trên PC; đích triển khai mới là **STM32**, theo quyết định 16/10/2026. NMPC tối ưu gia tốc khớp, sau đó nội suy thành lệnh vị trí/vận tốc và STEP/DIR cho driver bước vòng kín. Mô hình dự báo trạng thái là bộ tích phân kép tuyến tính; mô hình động lực học và hình học tạo ràng buộc phi tuyến về mô-men/vùng làm việc. Pi không giải NMPC.

| Thành phần | Chức năng |
|---|---|
| `lib/RobotDelta_Dyn.m` | Động lực học ngược rút gọn (Codourey): τ = I_b·q̈ − g·m_r·cos q + Jᵀ·m_p·(p̈ − g). Tuyến tính theo 3 tham số |
| `tools/rd_identdyn.m` | Nhận dạng `[I_b m_r m_p]` từ mô-men Simscape, ghi vào `params/RobotDelta_DynParams.m`. Sai số kiểm chứng 2.1 % |
| `nmpc/rd_dyn_sym.m` | Cùng mô hình, viết để chạy được với CasADi |
| `nmpc/rd_workspace_sym.m` | Ràng buộc vùng làm việc Descartes: góc nghiêng bi mắt trâu, góc cánh tay–thanh truyền, viết không dùng asin/acos (tránh điểm gãy cho SQP) |
| `nmpc/RobotDelta_NMPC_build.m` | Tạo bài toán OCP bằng acados và sinh mã C vào `work/nmpc_c` |
| `nmpc/nmpc_sim.m` | Mô phỏng vòng kín trong MATLAB: sai số TCP, mô-men, thời gian giải |
| `tools/rd_acados.m` | Nạp acados và CasADi. Đường dẫn đặt trong `local/RobotDelta_Local.m` |
| `tools/build_RobotDelta_NMPC.m` | Tạo `models/RobotDelta_NMPC.slx` từ `RobotDelta_Sim.slx`: thay khối IK bằng subsystem NMPC (ChuanBi → S-function acados → NoiSuy) |
| `nmpc/nmpc_simscape.m` | Chạy NMPC với robot Simscape đầy đủ, so với IK truyền thẳng. Mô-men lấy từ Simscape |

**Subsystem NMPC** (`RobotDelta_NMPC.slx`, cùng kiến trúc firmware `NMPC_CMD v2` từ 27/11/2026):
- **ChuanBi** (rời rạc, Ts): **x0 = trạng thái lệnh** x_c (nối tiếp chu kỳ trước). Driver bước vòng kín tự bám vị trí, nên góc đo không đưa vào bài toán. Phương án cũ x0 = x_c + [d; v_error] chạy tốt với khớp Simscape lý tưởng (d ≈ 0) nhưng tạo vòng kín kép có trễ và dao động trên robot (26/11/2026); bản đó được gắn nhãn git `sim-nmpc-feedback`. Góc đo (Simscape) và góc lệnh đã gửi driver qua cùng một khối Memory để tính sai lệch bám, chỉ dùng giám sát. Dịch chuỗi gia tốc đã chấp nhận một bước và tích phân lại từ x0 để khởi tạo solver.
- **acados_NMPC**: S-function `work/acados_solver_sfunction_robotdelta`, tạo bằng `RobotDelta_NMPC_build(true)`.
- **KiemTraNghiem**: nhận toàn bộ X/U, kiểm tra status, thời gian solver, tính hữu hạn, dynamics, trạng thái, hình học, gần kỳ dị và mô-men dự báo. Kiểm tra tại đầu/giữa/cuối mỗi đoạn, gồm nút cuối. Nếu từ chối nghiệm, thử giảm tốc đã kiểm tra; không có phương án thì Assertion dừng mô phỏng. **Sai lệch bám > 1,8° (200 CNT encoder, như firmware) cũng dừng** (`guard_info` lý do 8). Đây chưa phải cơ chế an toàn đã xác nhận trên phần cứng.
- **NoiSuy** (liên tục): lệnh cho driver **trễ 1 khung** như firmware: đoạn q = q_c + q̇_c·τ + u·τ²/2 tính ở khung k được chạy trong khung k+1 (ba khối Unit Delay). Trên robot, firmware rải đều lô STEP tương ứng trong 9,5 ms của khung kế tiếp.

Giới hạn tốc độ `Nmpc.omega_max` = 337,5°/s lấy từ khả năng phát xung của firmware (151 STEP/khung ở 16 kHz và 1600 xung/vòng, giữ 1 STEP dư; trước 28/11/2026 là 76 STEP/khung ở 8 kHz và 800 xung/vòng, cùng tốc độ). `test_firmware_match` đọc mã nguồn firmware và kiểm tra các hằng số chép tay (hình học, động lực học rút gọn, trọng số, giới hạn, quỹ đạo 2 s, điều kiện ARRIVED, tốc độ phát xung, ngưỡng sai lệch bám) khớp với `params/`.
Khác biệt còn lại so với robot: mô phỏng giải bằng acados (SQP-RTI + HPIPM, số thực kép), firmware bằng bộ giải Riccati/direct shooting số thực đơn; mô phỏng chưa có lượng tử STEP 800 xung/vòng và động lực driver CZ880 (khớp Simscape bám lệnh lý tưởng), nên bù sai lệch tĩnh của firmware không có tác dụng trong mô phỏng.

Lần đầu trên máy mới: `RobotDelta_NMPC_build(true); build_RobotDelta_NMPC; nmpc_simscape()`.

### Giới hạn góc cánh tay — một nguồn cho mô phỏng và firmware

**Nguồn duy nhất:** `params/RobotDelta_JointTravel.m`. Số đo cơ khí thực tế (04/12/2026: góc tay nằm bàn đo bằng điện
thoại, đế phẳng < 0,3°; góc CTHT danh định được chọn; 02/12/2026: CTHT 13,75 / 11,11 / 12,25° từ encoder với bàn
coi là 54°; 30/11/2026: 14° cả ba tay sau khi sửa khớp nối tay M2, 27/11/2026: M2 22°), theo thứ tự động cơ M1/M2/M3, θ đo
từ phương ngang và **dương khi cúi xuống**:

| | M1 | M2 | M3 |
|---|---|---|---|
| Giới hạn trên: chạm CTHT, danh định (`upper_switch_deg`) | 11,65° | 11,00° | 13,15° |
| Giới hạn dưới: chạm bàn (`table_contact_deg`) | 52,3° | 53,8° | 54,8° |
| **Khoảng làm việc** | **[11,65°, 48,3°]** | **[11,00°, 49,8°]** | **[13,15°, 50,8°]** |

Firmware (`GROUP_HOME v4`) thay góc CTHT danh định bằng góc tính từ bàn ở mỗi lần HOME bắt đầu trên bàn (góc bàn − quãng
encoder), trong ±1° quanh danh định (05/12/2026; trước đó ±0,5°); giới hạn dưới giữ bàn − 4°. Mô phỏng dùng góc danh định.

```text
θ_min = góc CTHT
θ_max = min(góc CTHT + 40°, góc chạm bàn − 4°)      (max_span_deg = 40, clearance_deg = 4)
```

Ánh xạ động cơ → chân CAD (`motor_to_cad`): M1 = CAD 3, M2 = CAD 2, M3 = CAD 1. MATLAB
(`lib/rd_joint_travel_limits.m`) đổi sang thứ tự CAD để ra `Lim.theta` 3×2. Firmware dùng cùng công thức
trong `App/Libs/ArmTravel.h`, số liệu lấy từ header sinh tự động `App/Libs/ArmTravelLimits.h`.

Sau khi sửa số đo:

```powershell
python tools/sync_joint_limits.py           # sinh lại header firmware (--check để kiểm tra lệch)
python tools/package_simulation.py          # cập nhật gói mô phỏng
```
```matlab
rd_joint_limits_status        % giới hạn từng chân (CAD + động cơ) và góc tại G.home
RobotDelta_NMPC_build(true)   % sinh lại solver acados với giới hạn mới
```

`Lim.theta` được dùng trong ràng buộc trạng thái và nút cuối của acados, bộ kiểm tra nghiệm NMPC,
kiểm tra điểm/đường đi, bản đồ vùng làm việc và đồ thị kết quả. `RobotDelta_Sim` dừng khi lệnh góc
vượt giới hạn, không tự kẹp góc. Đây là giới hạn lệnh/kiểm tra, **chưa mô phỏng va chạm hay cữ chặn cơ khí**.
Lệnh `%a1,a2,a3` trên firmware chỉ ghi đè góc CTHT trong RAM cho phiên hiện tại (cả góc danh định của HOME không có số
đếm bàn); số chính thức phải sửa ở file nguồn.

Kiểm chứng 27/11/2026 với giới hạn mới: `test_joint_travel` 12, `test_nmpc_guard` 8, `test_nmpc_point` 12,
`test_nmpc_point_simscape` 4 tình huống đạt (đích `[30 0 −420]` mm ARRIVED tại 2,20 s, `[−25 20 −440]` mm tại 1,70 s);
test firmware trên PC (`tests/`) và build Debug/Release đều đạt. HOME (30,3° / 32,6° / 37,6° theo CAD) và đường tròn
mặc định nằm trong giới hạn. Gắp–đặt mặc định đã chọn lại cho vừa giới hạn: **A/B = HOME ∓ 60 mm theo x,
thấp hơn HOME 20 mm (z = −451,4 mm), nhấc 40 mm**. Biên góc còn 3,8° tới cả giới hạn trên và dưới; NMPC trên
Simscape (chu kỳ 2 s): TCP max 0,002 mm, |τ| max 0,637 N·m, 0 lần giảm tốc dự phòng. Chu kỳ 1 s và 0,6 s vẫn đạt
kiểm tra giới hạn (tốc độ tay 116 / 193 °/s). Đặt A/B ngang HOME với nhấc 40 mm sẽ vượt giới hạn trên 1,4°.

Kiểm chứng 04/12/2026 với bàn 52,3 / 53,8 / 54,8° và CTHT danh định 11,65 / 11,00 / 13,15° (giới hạn dưới 48,3 / 49,8 /
50,8°): solver acados và `RobotDelta_NMPC.slx` sinh lại; MATLAB `test_joint_travel` 12, `test_firmware_match` 8,
`test_nmpc_guard` 8, `test_nmpc_point` 14, `test_nmpc_point_simscape` 9, `test_path_simscape` 3 (TCP max 0,0012 / 0,0023 /
0,0036 mm), `test_draw_simscape` 2 (TCP max 0,0006 mm), 0 mẫu dự phòng; host 4/4; gói mô phỏng `--check` đạt. Biên góc:
đường tròn 7,06° tới CTHT (M3) / 2,63° tới giới hạn dưới (M1), gắp–thả 2,14° / 11,29°, vẽ chữ 4,95° / 9,35°, lưới chấm
3,89° / 5,00°. Mọi quỹ đạo vẫn giữ biên 0,5° của kiểm tra trước; điểm (−60; 8; −466) chạy 02/12 nay vượt giới hạn dưới M1.

Kiểm chứng 02/12/2026 với CTHT 13,75 / 11,11 / 12,25° (tính lại từ log encoder; bộ 14,36 / 11,15 / 12,85° ghi ngày
01/12 là quy đổi nhầm): solver acados và `RobotDelta_NMPC.slx` sinh lại; MATLAB `test_joint_travel` 12,
`test_firmware_match` 6, `test_nmpc_guard` 8, `test_nmpc_point` 14, `test_nmpc_point_simscape` 9 (từ HOME mới, ARRIVED
2,200 s), `test_path_simscape` 2, `test_draw_simscape` 1; host 4/4. Biên góc (tâm `q1`/`q2` −420): đường tròn 7,96° tới
CTHT / 4,33° tới 50°, gắp–thả 3,04° / 11,49°, vẽ chữ 5,85° / 9,55°. Các test Simscape so thời gian giải acados đo thật
với ngân sách 8 ms: khi máy bận, một lần giải 13,4 ms làm `test_draw_simscape` báo một mẫu dự phòng; chạy lại khi máy
rảnh thì đạt (lâu nhất 3,4 ms).

Kiểm chứng 30/11/2026 sau khi CTHT M2 đổi 22° → 14°: biên góc tới CTHT tăng lên 9,4° (đường tròn) và 9,7° (gắp–đặt),
biên tới giới hạn dưới không đổi (đường tròn 1,77° ở M1, gắp–đặt 3,84° ở M2). Solver acados và `RobotDelta_NMPC.slx` sinh lại; `test_joint_travel` 12,
`test_nmpc_guard` 8, `test_nmpc_point` 14, `test_firmware_match` 5, `test_nmpc_point_simscape` 9 (bắt đầu từ HOME mới
14/14/14°, các đích ARRIVED 2,20 s), `test_path_simscape` 2 (TCP max 0,0012 / 0,0022 mm, |τ| ≤ 0,604 / 0,637 N·m).

### Chọn một điểm rồi di chuyển đến đó (mô phỏng)

Mở `RobotDelta.prj`, sau đó tại Command Window:

```matlab
nmpc_move_point                                   % hộp nhập X, Y, Z theo mm và thời gian di chuyển
R = nmpc_move_point([-18 -40 -380], 2);           % như lệnh @-18,-40,-380 + y trên robot
R = nmpc_move_point([-18 -40 -400], 2, 'start', [-18 -40 -380]);   % lượt nối tiếp như trên robot
R = nmpc_move_point([30 0 -420], 2, 'start','home', 'profile','cartesian');   % cách cũ (trước 27/11)
```

Tọa độ dùng hệ robot: gốc ở tâm đế, ngang cao độ trục động cơ; Z hướng lên nên bàn động ở Z âm.
**Mặc định giống lệnh `y` của firmware:** bắt đầu tại **HOME ở CTHT** (góc tay = giới hạn trên danh định
11,65/11,00/13,15°, TCP ≈ (17,1; −28,3; −346,2) mm; trên robot `GROUP_HOME v4` dùng góc tính từ bàn nên HOME thật lệch vài
phần mười độ; 02/12/2026 là 13,75/11,11/12,25°, TCP ≈ (13,6; −19,6; −348,2) mm; 30/11/2026 là 14/14/14°, TCP ≈ (9,9; −26,6; −354,3) mm; trước đó 14/22/14°,
TCP ≈ (−18,4; −40,2; −363,2) mm) và đi theo **nội suy bậc 5 trong không gian khớp** (`Traj.mode=4`), thời gian mặc định 2 s
như firmware. `'start'` nhận `'ctht'`, `'home'` (`G.home`) hoặc một TCP [mm]; `'profile'` nhận `'joint'` hoặc
`'cartesian'` (cycloid đường thẳng, `Traj.mode=3`). Mỗi lần gọi là một lượt mô phỏng mới từ điểm đầu,
không nối tiếp trạng thái lượt trước. Chức năng này không mở cổng serial, không phát lệnh xuống STM32 và không
thay đổi mặc định gắp–đặt trong `RobotDelta_Params.m`.

Luồng xử lý: kiểm tra điểm/đường đi → quỹ đạo điểm đầu→A → NMPC → robot Simscape → khối `DenDiem`.
Tham chiếu giữ tại A sau khi hết thời gian di chuyển. Trước khi chạy, chương trình kiểm tra IK/FK, giới hạn góc,
vận tốc, gia tốc, hình học, gần kỳ dị và mô men trên các mẫu đường đi. Đây là kiểm tra theo mô hình/lấy mẫu,
không chứng minh tránh mọi va chạm hoặc phù hợp với robot thật chưa hiệu chuẩn HOME.

`DenDiem` lấy **TCP và góc đo từ Simscape**, ước lượng vận tốc bằng chênh lệch góc đo mỗi 10 ms.
Chỉ báo `ARRIVED` khi đoạn quỹ đạo đã kết thúc, sai số đến A ≤ **0,5 mm**, tốc độ lớn nhất của ba cánh tay
≤ **0,5°/s**, và cả hai điều kiện giữ liên tục **0,2 s** với nghiệm NMPC được chấp nhận.
Các ngưỡng là mặc định thử mô phỏng, có thể thay đổi; không phải kết quả độ chính xác của phần cứng.
Mất điều kiện, có mẫu gián đoạn hoặc dùng giảm tốc dự phòng thì thời gian xác nhận được tính lại.

```matlab
R = nmpc_move_point([30 0 -420], 2, ...
    'pos_tol_mm',0.5,'speed_tol_deg_s',0.5, ...
    'dwell_s',0.2,'settle_timeout_s',3);
R.arrived               % true chỉ khi trạng thái kết thúc là ARRIVED
R.error_mm(end)         % sai số đo đến điểm A, mm
R.arrival_time_s        % thời điểm mô phỏng xác nhận đã đến
R.folder               % thư mục lưu result.mat và hình kết quả
```

Mặc định **dừng mô phỏng sau khi xác nhận đã đến**; NMPC vẫn tính đến thời điểm đó, không dừng sớm 0,2 s.
Nếu sau thời gian di chuyển + 3 s vẫn chưa đạt, báo `TIMEOUT`, không báo thành công.
Để quan sát giữ vị trí, thêm `'stop_on_arrival',false`: NMPC tiếp tục giữ A tới hết thời gian mô phỏng.
Thêm `'plot',false,'show_model',false` khi chạy kiểm thử tự động.

Khối `TrangThai_DenDiem` và `out.point_status` hiển thị/lưu bốn giá trị:
`[status; sai số đến A (mm); max tốc độ đo (deg/s); thời gian ổn định (s)]`.
Mã trạng thái: **0 OFF; 1 MOVING; 2 SETTLING; 3 ARRIVED; 4 TIMEOUT; 5 FAULT**.
Ở các chế độ tròn/gắp–đặt mặc định, `PointMove.enabled=false`, khối này không yêu cầu dừng.
Nếu dùng một bản `.slx` cũ chưa có khối `DenDiem`, chạy `build_RobotDelta_NMPC` một lần.
Đổi điểm đích không cần sinh lại S-function. Kiểm tra logic bằng `test_nmpc_point`.
Nếu model đang mở từ trước khi cập nhật, lưu riêng những chỉnh sửa cần giữ rồi đóng và mở lại
`models/RobotDelta_NMPC.slx` để nạp bản mới. Gọi `nmpc_move_point` cho mỗi lượt chọn điểm;
nhấn Run trực tiếp sau đó vẫn dùng quỹ đạo mặc định trong `RobotDelta_Params.m`.

Kiểm chứng 27/11/2026 (kiến trúc giống firmware): `test_nmpc_point` 14 tình huống logic, `test_firmware_match`
4 nhóm hằng số, `test_nmpc_point_simscape` 9 phép thử Simscape đạt. Chuỗi lệnh đã chạy trên robot cùng ngày, mô phỏng
lại từ cùng điểm đầu:

| Lượt (2 s, theo khớp) | Tốc độ tay max | Mô phỏng ARRIVED | Robot thật ARRIVED |
|---|---|---|---|
| HOME (CTHT) → `-18,-40,-380` | 4,1°/s | 2,200 s | 2,20 s (220 khung) |
| `-380` → `-400` | 4,8°/s | 2,200 s | 2,20 s (220 khung) |
| `-400` → `-450` | 12,3°/s | 2,200 s | 2,23 s (223 khung) |
| `-450` → `-380` | 17,1°/s | 2,200 s | 2,39 s (239 khung, bù tĩnh M1 −1 STEP) |

Sai số TCP cuối trong mô phỏng < 0,001 mm, không dùng giảm tốc dự phòng. Robot chậm hơn ở các lượt nhanh hơn và có bù
tĩnh: phần này đến từ driver CZ880 và sai lệch tĩnh mà khớp Simscape lý tưởng không có. Các phép thử cũ (`[30 0 -420]`
trong 2 s, `[-25 20 -440]` trong 1,5 s, giữ vị trí, chế độ gắp–đặt khi tắt giám sát điểm, và cách cũ
`'start','home','profile','cartesian'`) vẫn đạt với thời điểm xác nhận 2,20 / 1,70 s.
Đây là kết quả mô phỏng với khớp áp đặt chuyển động, không phải sai số đo trên robot thật.

Bài toán: trạng thái x = [q; q̇], đầu vào u = q̈, mô hình ẋ = [q̇; u].
- Chi phí bám theo q_r, q̇_r, q̈_r lấy từ IK của quỹ đạo.
- Ràng buộc: góc, vận tốc, gia tốc; mô-men mềm; nghiêng bi và góc tay–thanh truyền cứng. Nút cuối có giới hạn góc, vận tốc và hình học. Làm mềm mô-men không bảo đảm toàn bài toán luôn có nghiệm; các giới hạn cơ khí và thông số động cơ vẫn cần xác nhận thực nghiệm.
- Bộ giải: SQP-RTI + HPIPM, Ts = 10 ms, N = 20, chuyển trạng thái chính xác `DISCRETE`. Một bước SQP không bảo đảm thời gian cố định. Chi phí bước nhân Ts, chi phí cuối nhân 1. Đạo hàm tham chiếu dùng sai phân trung tâm, là xấp xỉ số. Các tham số nằm trong `RobotDelta_Params.m` → `Nmpc`.
- `RobotDelta_NMPC_build(true, tau_max, tilt_max, gamma_lim)`: ghi đè từng giới hạn khi build để thử nghiệm (không cần sửa `RobotDelta_Params.m`).
- S-function và khối kiểm tra dùng chung cấu hình lưu ở `work/nmpc_build_config.mat`. Đổi `Nmpc`, `Lim`, động cơ hoặc hình học thì phải build lại; đổi quỹ đạo `Traj` không cần build lại solver.
- `test_nmpc_guard`: kiểm tra lỗi solver, trễ, NaN, sai dynamics, vi phạm nút cuối, vi phạm giữa mẫu và trạng thái không thể phục hồi. `nmpc_sim(...,'fault_steps',[80 81 120])` cố ý từ chối nghiệm ở các mẫu này để thử giảm tốc (chỉ mô phỏng).

### Kiểm chứng 30/11/2026 — tham chiếu đi trước một khung (`nmpc_simscape`, robot Simscape đầy đủ)

Lệnh tới khớp vẫn trễ 1 khung như firmware, nhưng bài toán bám tham chiếu sớm 1 khung (`Nmpc.ref_lead` = 1), nên TCP
trùng tham chiếu **cùng thời điểm**; so với tham chiếu **trễ 10 ms** thì nay lệch đúng một khung chuyển động.

| Gắp–đặt (A/B = HOME ∓ 60 mm, −20 mm, nhấc 40 mm) | TCP so với ref(t) RMS/max | TCP so với ref(t − 10 ms) RMS/max | max\|τ\| Simscape | Solver TB/max | Dự phòng / FAULT |
|---|---|---|---|---|---|
| Chu kỳ 2 s | 0,000 / 0,002 mm | 1,580 / 2,400 mm | 0,637 N·m | 0,69 / 3,15 ms | 0 / 0 |
| Chu kỳ 0,6 s | 0,018 / 0,068 mm | 4,870 / 7,984 mm | 1,305 N·m | 0,65 / 1,67 ms | 0 / 0 |

Chuỗi đến điểm như robot (HOME → −380 → −400 → −450 → −380 mm) vẫn ARRIVED ở 2,200 s mỗi lượt. Test MATLAB:
`test_joint_travel` 12, `test_nmpc_guard` 8, `test_nmpc_point` 14, `test_firmware_match` 4, `test_nmpc_point_simscape` 9.
Thời gian giải đo trên máy chạy mô phỏng, khác máy đo ngày 27/11.

### Kiểm chứng 27/11/2026 — kiến trúc giống firmware, chưa bù trễ (lịch sử)

Lệnh tới khớp trễ 1 khung như firmware, nên sai số so với tham chiếu **cùng thời điểm** gồm cả độ trễ 10 ms có chủ đích;
so với tham chiếu **trễ 10 ms** thì còn lại sai lệch hình dạng đường đi.

| Gắp–đặt (A/B = HOME ∓ 60 mm, −20 mm, nhấc 40 mm) | TCP so với ref(t) RMS/max | TCP so với ref(t − 10 ms) RMS/max | max\|τ\| Simscape | Solver TB/max | Dự phòng / FAULT |
|---|---|---|---|---|---|
| Chu kỳ 2 s | 1,580 / 2,400 mm | 0,000 / 0,002 mm | 0,637 N·m | 1,63 / 2,52 ms | 0 / 0 |
| Chu kỳ 0,6 s | 4,830 / 8,002 mm | 0,017 / 0,068 mm | 1,306 N·m | 1,62 / 2,33 ms | 0 / 0 |

Hình dạng đường đi giống kết quả trước 27/11 (0,002 mm; 0,017/0,068 mm); khác biệt chỉ là độ trễ 1 khung giống robot thật.
Các bảng dưới đây là kết quả với **kiến trúc cũ** (x0 = x_c + [d; v_error], lệnh không trễ), giữ để đối chiếu lịch sử.

### Cập nhật kiểm chứng ngày 13/10/2026 (kiến trúc cũ)

| Phép thử | Kết quả |
|---|---|
| Kiểm tra logic bảo vệ | 8 tình huống đạt; không dùng nghiệm bị từ chối |
| MATLAB, gắp–đặt 2 s, 300 mẫu | TCP max 0,002 mm; solver TB/max 0,933/2,075 ms; không dùng dự phòng |
| MATLAB, gắp–đặt 0,6 s, tiêm lỗi mẫu 80/81/120 | 3/220 mẫu giảm tốc; TCP RMS/max 0,176/1,694 mm; không FAULT |
| Simscape, gắp–đặt 0,6 s, 221 mẫu | TCP RMS/max 0,019/0,068 mm; torque Simscape max 1,307 N·m; solver TB/max 1,610/3,556 ms; không dùng dự phòng |

**Giới hạn của kết quả:** thời gian toàn vòng MATLAB (bao gồm chuẩn bị và kiểm tra nghiệm) ở phép thử 2 s là TB/max 11,47/155,44 ms, vượt chu kỳ thiết kế 10 ms. MATLAB chạy mô phỏng theo thời gian ảo; kết quả này không phải số đo thời gian thực trên STM32. Kiểm tra giới hạn lấy mẫu không chứng minh giới hạn liên tục hay tính khả thi đệ quy. `Nmpc.solve_budget=8 ms` chỉ xét thời gian solver và từ chối kết quả sau khi solver trả về; không hủy tính toán đúng deadline. Robot thật cần timer/giám sát hạn chót, phản ứng khi lệnh không cập nhật, dấu thời gian và đo toàn bộ thời gian xử lý; IWDG reset đơn thuần không phải phương án giảm tốc an toàn.

**Cài đặt, mỗi máy một lần.** Cần MATLAB, Visual Studio 2022 (trình biên dịch C) và git.
```powershell
mkdir C:\Matlab2025\tools_ext; cd C:\Matlab2025\tools_ext     # thư mục cạnh dự án
# CasADi 3.7.2 (acados chưa kiểm thử với bản 3.8)
Invoke-WebRequest https://github.com/casadi/casadi/releases/download/3.7.2/casadi-3.7.2-windows64-matlab2018b.zip -OutFile casadi.zip
Expand-Archive casadi.zip casadi
git clone --recurse-submodules https://github.com/acados/acados.git
cd acados; mkdir build; cd build
$cm = "C:\Program Files\Microsoft Visual Studio\2022\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
& $cm -G "Visual Studio 17 2022" -A x64 -DACADOS_INSTALL_DIR="C:/Matlab2025/tools_ext/acados" -DBUILD_SHARED_LIBS=OFF -DBLASFEO_TARGET=GENERIC -DHPIPM_TARGET=GENERIC ..
& $cm --build . -j 8 --target INSTALL --config Release
```
Nếu đặt ở chỗ khác, khai báo `Local.acadosDir` và `Local.casadiDir`. Sau đó chạy trong MATLAB: `R = nmpc_sim();`

Kết quả mô phỏng (2026-10-11, máy VO1HV, driver lý tưởng):

| Trường hợp | Sai số TCP | max \|τ\| | Thời gian giải trung bình / lớn nhất |
|---|---|---|---|
| Đường tròn R60, 2 s/vòng | < 0.001 mm | 0.60 N·m | 0.44 / 1.3 ms |
| Gắp–đặt 0.6 s/chu kỳ, τ_max = 2 | RMS 0.017 mm | 1.33 N·m | 0.44 / 0.9 ms |
| Gắp–đặt 0.6 s/chu kỳ, **τ_max = 0.8** | RMS 22.6 mm (chủ động chậm lại) | **0.82 N·m** (giữ giới hạn) | 1.0 / 2.7 ms |

Trên robot Simscape đầy đủ (`nmpc_simscape`, mô-men đo từ Simscape):

| Trường hợp | IK truyền thẳng: TCP / max\|τ\| | NMPC: TCP RMS / max | NMPC max\|τ\| | Thời gian giải TB / max |
|---|---|---|---|---|
| Đường tròn R60, 2 s/vòng | 0 mm / 0.60 N·m | < 0.001 / < 0.001 mm | 0.60 N·m | 0.41 / 1.0 ms |
| Gắp–đặt 0.6 s/chu kỳ | 0 mm / 1.25 N·m | 0.017 / 0.068 mm | 1.26 N·m | 0.43 / 1.1 ms |
| Gắp–đặt 0.6 s/chu kỳ, τ_max = 0.8 | 0 mm / 1.25 N·m | 23.9 / 60.2 mm | **0.84 N·m** (vượt 5 % do mô hình rút gọn sai 2 % và RTI) | 1.0 / 2.5 ms |

Kiểm chứng ràng buộc vùng làm việc Descartes (2026-10-11, 500 chu kỳ liên tục, `nmpc_sim`):

| Trường hợp | Giá trị đo được | Sai số TCP (RMS/max) | Thời gian giải TB/max | Chu kỳ > 10 ms |
|---|---|---|---|---|
| Mặc định (β_max = 13°, γ ∈ [20°, 160°]) | β 9.53° \| γ 81.8–105.9° | 0.017 / 0.066 mm | 0.94 / 2.48 ms | 0 / 500 |
| Siết β_max = 7° (ép chạm biên) | β 7.00° (đúng giới hạn) | 11.3 / 16.7 mm | 2.74 / 14.1 ms | 2 / 500 |
| Siết γ ∈ [83°, 90°] (ép chạm biên) | γ 83.0–86.8° (chạm biên dưới) | 1.34 / 3.61 mm | 1.52 / 10.4 ms | 1 / 500 |

Các bảng phía trên là kết quả lịch sử trước sửa đổi ngày 13/10/2026. Không có status khác 0 trong hai phép thử siết giới hạn, nhưng RTI status 0 chưa chứng minh mọi ràng buộc phi tuyến đều thỏa. Đã ghi nhận thời gian solver vượt 10 ms; không thể suy ra sẽ không trễ ở tải/quỹ đạo khác. Chương NMPC trong Workspace giải thích giới hạn này và cập nhật cơ chế kiểm tra nghiệm.

## Khi sửa CAD

1. Trong SolidWorks, xuất lại bằng Simscape Multibody Link vào `cad/export/` (XML + STEP).
2. Trong MATLAB: `cd models/import`, rồi chạy `smimport(fullfile('..','..','cad','export','RobotDelta.xml'))`. Lệnh này ghi đè `RobotDelta.slx` và `RobotDelta_DataFile.m`.
   Sau đó chạy `rd_fixpaths('RobotDelta'); save_system('RobotDelta')` để bỏ đường dẫn tuyệt đối của máy vừa import. Chi tiết nào SolidWorks không xuất được (như `Khung`) sẽ được tự tìm trong `cad/`.
3. Chạy `build_RobotDelta_Sim`. Script tạo lại `RobotDelta_Sim.slx`, `RobotDelta_Geometry.m` và in phần kiểm tra IK.
   Script dựa vào tên block do smimport sinh ra (`Revolute15`, `Part1_1_RIGID`, …). Nếu mate trong SolidWorks thay đổi, cần cập nhật các danh sách tên trong script.

## Thông tin còn thiếu để hoàn thiện phần robot thật

- Đã chốt STM32 giải NMPC, Pi 4 xử lý ảnh ngoài phạm vi đồ án; bo hiện có NUCLEO-F446RE, driver CZ880 1600 xung/vòng (từ 28/11/2026, trước đó 800), hộp số 1:10, encoder 4000 count x4/vòng động cơ. Firmware `Firmware NMPC cho Robot Delta` đã có HOME nhóm và NMPC nhúng (bản xấp xỉ). Còn cần: chạy HOME và NMPC LIVE trên cơ cấu thật, đo thời gian thực trên bo, đối chiếu bộ giải nhúng với acados, và chạy thử gắp–đặt (A/B = HOME ∓ 60 mm, −20 mm, nhấc 40 mm) trên robot thật.
- Động cơ HS57-64, thân dài 76 mm, hộp số 57PX10 (1:10). **Chưa có datasheet đúng mã.** Đang dùng giá trị điển hình của dòng 57 mm dài 76 mm: mô-men giữ 2,0 N·m, quán tính rôto 4,8·10⁻⁵ kg·m² (quy về cánh tay gần bằng I_b), suy ra `Nmpc.tau_max = Lim.torque` ≈ 8,2 N·m. Cần datasheet hoặc đo thực nghiệm: mô-men giữ, đường mô-men–tốc độ, quán tính rôto.
- ~~Datasheet bi mắt trâu M6 (góc nghiêng cho phép) → `Lim.tilt_rodend`~~: không có datasheet; ngày 01/12/2026 chốt 13° (góc đo trên STEP `cad/export` là 21,35°, 13° chừa dự phòng cho gờ giữ bi và sai số lắp).
- Góc tay khi chạm công tắc home → `Real.theta_home` trong `params/RobotDelta_Real.m`.
