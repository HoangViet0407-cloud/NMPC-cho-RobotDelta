# Đồ thị của đồ án

Thư mục này có 15 tập lệnh MATLAB vẽ các đồ thị trong đồ án và số liệu mà chúng đọc.

## Cách chạy

Mở MATLAB, chuyển vào thư mục `figures/` rồi gọi:

```matlab
ve_tat_ca                              % vẽ cả 15 hình, khoảng 1 phút
ve_tat_ca('den_diem', 'g5_acados')     % chỉ vẽ một số hình: tên tập lệnh bỏ "ve_" ở đầu
```

Hình được ghi vào `figures/out/` (PNG, 400 dpi). Muốn ghi ra thư mục khác thì đặt biến môi trường `DATN_FIG_OUT` trước
khi chạy. Mỗi tập lệnh còn in ra cửa sổ lệnh các số dùng để đối chiếu với lời văn của đồ án.

Đã chạy với MATLAB R2025b trên Windows. Không cần toolbox, không cần mở `RobotDelta.prj`.

## Hình, tập lệnh và số liệu

Số hình theo bản đồ án tháng 12/2026. Tệp số liệu nằm trong `so_lieu/`.

| Hình | Nội dung | Tập lệnh | Số liệu |
|---|---|---|---|
| 2.6 | Ba biên dạng chuyển động chuẩn hóa | `ve_da_thuc.m` | Tính từ công thức |
| 3.6 | Sai số theo thời gian và sai số đường đi (MIL) | `ve_duong_tron_saiso.m` | `mil_bam_duong/circle_*.csv` |
| 3.7 | Mô phỏng lượt vẽ chữ UET | `ve_ve_chu_uet.m` | `mil_bam_duong/draw_*.csv` |
| 3.8 | Mô phỏng lượt từ HOME đến (30; 0; −420) mm | `ve_den_diem.m` | `mil_den_diem/point.json` |
| 3.9 | Tác động của trần mô-men trong MIL | `ve_gioi_han_momen_80.m` | `mil_tran_momen/*.csv` |
| 4.1 | Hai cách lập lịch xung trong một khung | `ve_lap_lich_step.m` | Tính từ hai cách lập lịch xung |
| 4.2 | Bộ giải nhúng và acados SQP-RTI trong vòng kín (SIL) | `ve_g5_acados.m` | `sil_acados/*.csv` |
| 5.3 | Vùng làm việc lý thuyết và các mức thu hẹp | `ve_hinh_xuyen.m` | Tính từ kích thước robot và hành trình khớp |
| 5.4 | Mặt cắt vùng làm việc theo giới hạn đã hiệu chuẩn | `ve_mien_lam_viec.m` | Tính từ kích thước robot và hành trình khớp |
| 5.5 | Đối chiếu TCP Simscape với TCP tính từ encoder | `ve_doi_chieu_q1_q3.m` | `robot_doi_chieu/q*` |
| 5.10 | Lệnh của `q2` khi trần tốc độ 40°/s tích cực | `ve_tran_toc_do_robot.m` | `robot_tran_toc_do/*.log` |
| 5.11 | Lệnh của `q4` khi chỉ có trần mô-men | `ve_tran_momen_robot.m` | `robot_tran_momen/*.log` |
| 5.15 | Sai số vị trí 25 chấm, đã loại phần dịch và quay | `ve_luoi_cham_saiso.m` | `robot_luoi_cham/q5_cham.csv` |
| 5.16 | Chấm bút vào cùng một điểm từ hai phía | `ve_lap_lai_dau_but.m` | `robot_lap_lai/*.png`, `robot_lap_lai/vong_tron_khop.csv` |
| 5.17 | Đường hạ bút trong 3 mm cuối, tính từ encoder | `ve_ha_but_encoder.m` | `robot_lap_lai/chay_lai_co_log.log` |

`datn_hinh.m`, `datn_luu.m` và `datn_gon.m` là các hàm dùng chung: kiểu hình, xuất PNG và rút gọn đường gấp khúc.

## Nguồn gốc số liệu

Tiền tố của thư mục cho biết loại số liệu: `mil_` là mô phỏng, `sil_` là kiểm thử mã firmware trên máy tính, `robot_` là
số đo khi robot chạy thật.

| Thư mục trong `so_lieu/` | Nội dung | Ngày |
|---|---|---|
| `mil_bam_duong/` | Mô hình `RobotDelta_NMPC` (acados + Simscape): đường tròn hai vòng và vẽ chữ UET | 01/12/2026 |
| `mil_den_diem/` | Cùng mô hình với cấu hình ban đầu: bốn lượt đến điểm, hình dùng lượt cuối | 13/11/2026 |
| `mil_tran_momen/` | Cùng mô hình: gắp – đặt chu kỳ 0,6 s với trần mô-men 8,18 N·m và 1,251 N·m | 07/12/2026 |
| `sil_acados/` | Vòng kín trên máy tính của bộ giải nhúng và của acados thay vào chỗ bộ giải nhúng | 07/12/2026 |
| `robot_doi_chieu/` | TCP tính từ encoder của bốn lượt `q1`, `q2`, `q3`, `q5` và mô phỏng Simscape chạy cùng lệnh | 07/12/2026 |
| `robot_tran_toc_do/` | Nhật ký theo khung của `q2` với trần tốc độ 40°/s: phát thẳng tham chiếu, bộ kẹp tốc độ, bộ giải nhúng | 05/12 và 06/12/2026 |
| `robot_tran_momen/` | Nhật ký theo khung của `q4`: phát thẳng tham chiếu, bộ giải nhúng với trần 0,95 và 0,85 N·m | 07/12/2026 |
| `robot_luoi_cham/` | Tâm 25 chấm bút của lưới `q5`, đo trên ảnh chụp | 05/12/2026 |
| `robot_lap_lai/` | Ảnh vết mực khi chấm bút vào cùng một điểm, các hình tròn khớp vào vết mực và nhật ký của lượt chạy lại | 07/12/2026 |

Ý nghĩa các cột được ghi ở đầu tập lệnh đọc tệp đó. Các tệp `.log` là chữ firmware in qua UART, gồm nhật ký theo khung
của lệnh `*`; `tools/nmpc_frame_log.py` cũng đọc được các tệp này.
