# Tải riêng bộ mô phỏng Robot Delta

- **[Tải RobotDelta_Simulation.zip](https://github.com/HoangViet0407-cloud/RobotDelta/raw/refs/heads/main/simulation/RobotDelta_Simulation.zip)**
- [Xem thư mục và hướng dẫn](RobotDelta_Simulation/README.md).

Giải nén ZIP vào đường dẫn không có dấu cách (để build được NMPC), mở MATLAB
R2025b, chuyển Current Folder vào `RobotDelta_Simulation`
và chạy `START_HERE`. Bản này chứa model, CAD, thông số, mã MATLAB và kiểm thử;
không cần tải firmware hoặc báo cáo của toàn bộ repository.

Mô phỏng IK/Simscape chạy với các toolbox MATLAB cần thiết. NMPC cần cài
acados, CasADi và trình biên dịch rồi chạy `BUILD_NMPC` trên máy nhận.
Hướng dẫn chi tiết nằm ngay trong ZIP. Không phải bộ cài MATLAB độc lập.

## Cập nhật gói (người duy trì repository)

Chỉ sửa mã gốc ở `models/`, `cad/`, `params/`, `lib/`, `nmpc/`, `experiments/`,
`tools/`; sửa hướng dẫn/entry point của gói ở `tools/simulation_bundle/`.
Thêm file mã mới vào Git trước khi đóng gói. Sau đó:

```powershell
python tools/package_simulation.py
python tools/package_simulation.py --check
```

Script chỉ lấy các loại file mô phỏng từ danh sách Git, bỏ cấu hình riêng,
cache, kết quả đo và binary solver. `MANIFEST.json` chứa SHA-256 từng file.
ZIP và folder được kiểm tra khớp nhau; không sửa trực tiếp bản sao sinh ra.
Hãy giải nén ra thư mục khác để thử chạy, tránh sinh `work/local/data` trong
thư mục phát hành. Commit cả mã gốc, thư mục sinh ra và ZIP cùng một lần cập nhật.
