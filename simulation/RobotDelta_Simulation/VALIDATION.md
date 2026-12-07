# Kiểm chứng gói mô phỏng — 14/11/2026

Các phép thử dưới đây đã hoàn thành trên Windows x64, MATLAB R2025b,
Simulink, Simscape và Simscape Multibody; CasADi 3.7.2, acados commit
`f186f2a5c044efe4231d9d91404bc6d03d0ffb08`, Microsoft Visual C++ 2022.

## Cách kiểm tra tính di chuyển giữa thư mục

Giải nén ZIP sang thư mục mới, mở MATLAB ở chế độ batch với path mặc định,
chạy `START_HERE`. Thư mục mới chưa có cache, cấu hình build hay S-function.
Kiểm tra các hàm và 12 file STEP được lấy từ bản giải nén, sau đó sinh lại
solver, MEX/S-function và model NMPC bằng `BUILD_NMPC`.

Thử nghiệm này dùng lại thư viện acados/CasADi đã cài trên cùng máy qua file
cấu hình `local/` mới. Đây là kiểm tra bản sao độc lập về mã nguồn/CAD và cache,
chưa phải kiểm chứng cài MATLAB cùng mọi thư viện trên một máy hoàn toàn mới.
File cấu hình riêng của phép thử không được đưa vào gói phát hành.

## Kết quả

| Hạng mục | Kết quả thực hiện |
|---|---|
| Tạo solver và S-function từ thư mục `work/` chưa tồn tại | Thành công |
| Kiểm tra logic giới hạn hành trình từng khớp | 12 kiểm tra đạt |
| Kiểm tra nghiệm NMPC, lỗi solver và điều kiện từ chối nghiệm | 8 kiểm tra đạt |
| Kiểm tra logic di chuyển đến điểm và xác nhận đến đích | 14 kiểm tra đạt (27/11/2026) |
| `RobotDelta_Sim`, thời gian mô phỏng 2 s | Hoàn thành; TCP, góc khớp và mô-men không có NaN/Inf |
| Đi từ HOME tới `[30, 0, -420]` mm, thời gian tham chiếu 2 s | `ARRIVED` tại thời gian mô phỏng 2,20 s |
| 27/11/2026, kiến trúc giống firmware: HOME (CTHT) → −380 → −400 → −450 → −380 mm như trên robot | Mô phỏng `ARRIVED` 2,20 s mỗi lượt; robot 2,20 / 2,20 / 2,23 / 2,39 s |
| Sai số và tốc độ tại thời điểm `ARRIVED` của phép thử | Log hiển thị `0.000000 mm` và `0.000000 deg/s` ở độ chính xác in 6 chữ số thập phân |
| Bản giải nén ở đường dẫn có dấu cách | `START_HERE`, kiểm tra giới hạn/guard và 2 s Simscape cơ bản đều chạy được |
| Build NMPC ở đường dẫn có dấu cách | Được chặn sớm bằng `RobotDelta:NmpcBuildPath`, hướng dẫn chuyển thư mục |

`ARRIVED` chỉ được xác nhận sau thời gian tham chiếu khi sai số TCP không quá
0,5 mm và tốc độ góc không quá 0,5°/s liên tục 0,2 s. Các con số trên là
kết quả của mô hình áp chuyển động lý tưởng, không phải sai số robot thật.

## Điều kiện còn chưa xác nhận

- Giới hạn góc tay lấy từ số đo cơ khí 27/11/2026 (CTHT 14°/22°/14°, chạm bàn 54°); CTHT M2 đo lại
  30/11/2026 sau khi sửa khớp nối: 14°/14°/14°.
  Ngày 27/11/2026 chạy lại `test_joint_travel`, `test_nmpc_guard`, `test_nmpc_point`,
  `test_nmpc_point_simscape` với giới hạn này: đạt. Gắp–đặt mặc định đã chọn lại (A/B thấp hơn HOME 20 mm, nhấc 40 mm) và đạt.
- Chưa kiểm chứng bộ giải trên STM32, vòng điều khiển driver thật, độ rơ
  hộp số, nhiễu encoder hoặc khả năng đáp ứng deadline trên MCU.
- Các phiên bản MATLAB/hệ điều hành khác và cài đặt mới toàn bộ phụ thuộc
  cần chạy kiểm tra riêng. Không phân phối MEX/DLL của máy thử.

## Chạy lại trên máy nhận

```matlab
START_HERE
report = VERIFY_PACKAGE(false);  % logic giới hạn/guard + 2 s Simscape
% Cài acados/CasADi và trình biên dịch theo README trước bước tiếp theo.
BUILD_NMPC
report = VERIFY_PACKAGE(true);   % thêm test điểm và chạy NMPC đến điểm A
```

Kết quả được lưu ở `work/package_verification.mat`. File `MANIFEST.json`
ghi kích thước và SHA-256 của các file trong gói. Trong repository đầy đủ,
`python tools/package_simulation.py --check` kiểm tra bản sao và ZIP khớp
mã nguồn hiện tại, không lẫn file local hay cache chạy mô phỏng.
