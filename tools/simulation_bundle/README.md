# Robot Delta — Bộ mô phỏng tải riêng

Gói này gồm toàn bộ **mã nguồn mô phỏng, hai model sử dụng, model import gốc,
dữ liệu hình học và 12 file STEP**. Có thể đặt thư mục ở vị trí khác trên máy nhận.
Không cần SolidWorks để chạy các model đã có. Không cần kết nối STM32 hoặc robot.

**Môi trường đã dùng:** Windows x64, MATLAB R2025b, Simulink, Simscape,
Simscape Multibody. Các phiên bản/hệ điều hành khác chưa được kiểm chứng cho gói này.
MATLAB và toolbox có bản quyền không nằm trong ZIP. acados/CasADi cũng cài riêng;
binary S-function được tạo lại theo máy nhận để tránh sai phiên bản và đường dẫn.

Xem [kết quả kiểm chứng gói ngày 14/11/2026](VALIDATION.md), gồm build từ cache
trống, chạy Simscape và chạy NMPC tới một điểm đích.

## 1. Chạy mô phỏng cơ khí trước (không cần acados)

1. Giải nén **toàn bộ** ZIP vào thư mục có quyền ghi; giữ nguyên các thư mục con.
   Nếu dùng NMPC, chọn đường dẫn không có dấu cách, nên dùng chữ không dấu,
   ví dụ `D:/DeltaShare/RobotDelta_Simulation`. acados không hỗ trợ build trong
   đường dẫn có dấu cách; mô phỏng Simscape cơ bản không có hạn chế này trong phép thử.
2. Mở một phiên MATLAB mới. Không mở đồng thời bản RobotDelta khác có model cùng tên.
3. Chuyển Current Folder đến thư mục có `START_HERE.m`, chạy:

   ```matlab
   START_HERE
   open_system('RobotDelta_Sim')
   ```

4. Trong Simulink, đặt Stop Time = `10` rồi bấm **Run**. Mặc định là gắp–đặt,
   chu kỳ tham chiếu 2 s, có đoạn chuyển tiếp từ tư thế ban đầu.
5. Xem chuyển động trong Mechanics Explorer, góc ở `Scope_Goc`, mô-men ở
   `Scope_MoMen`, vị trí bàn động ở `Scope_TCP`.

`START_HERE` tự thêm path và tạo `work/`, `local/` khi cần. Gói tải riêng dùng
script này thay cho MATLAB Project; **không có file `.prj`**. Chỉ mở file SLX
rời mà không mang theo CAD/mã nguồn sẽ không đủ để chạy.

Có thể chạy không mở giao diện:

```matlab
START_HERE
in = Simulink.SimulationInput('RobotDelta_Sim');
in = in.setModelParameter('StopTime','2','SimMechanicsOpenEditorOnUpdate','off');
out = sim(in);
```

## 2. Cài phụ thuộc NMPC trên Windows (một lần cho mỗi máy)

NMPC sử dụng acados + CasADi để sinh C và biên dịch MEX/S-function. Dự án này
đã dùng CasADi **3.7.2** và acados tại commit
`f186f2a5c044efe4231d9d91404bc6d03d0ffb08`.
Ưu tiên đúng bộ phiên bản trước khi thử nâng cấp.

Cài Git, CMake và Visual Studio 2022 với thành phần **Desktop development with C++**.
Trong MATLAB chọn trình biên dịch Microsoft Visual C++ 2022:

```matlab
mex -setup C
mex -setup C++
```

Đặt `tools_ext` cạnh thư mục mô phỏng; đường dẫn các thư viện cũng nên không có
dấu cách/chữ có dấu để phù hợp công cụ sinh mã/biên dịch, chẳng hạn:

```text
D:/DeltaShare/
├── RobotDelta_Simulation/   ← thư mục giải nén, có START_HERE.m
└── tools_ext/
    ├── acados/             ← sau build có lib/link_libs.json
    └── casadi/             ← chứa trực tiếp thư mục +casadi
```

Ví dụ lệnh PowerShell cho **thư mục mới** (thay `D:/DeltaShare` theo máy):

```powershell
$deltaShare = 'D:/DeltaShare'
New-Item -ItemType Directory -Force -Path "$deltaShare/tools_ext"
Set-Location "$deltaShare/tools_ext"
Invoke-WebRequest 'https://github.com/casadi/casadi/releases/download/3.7.2/casadi-3.7.2-windows64-matlab2018b.zip' -OutFile 'casadi.zip'
Expand-Archive -LiteralPath 'casadi.zip' -DestinationPath 'casadi'
git clone https://github.com/acados/acados.git
git -C acados checkout f186f2a5c044efe4231d9d91404bc6d03d0ffb08
git -C acados submodule update --init --recursive
cmake -S acados -B acados/build -G 'Visual Studio 17 2022' -A x64 "-DACADOS_INSTALL_DIR=$deltaShare/tools_ext/acados" -DBUILD_SHARED_LIBS=OFF -DBLASFEO_TARGET=GENERIC -DHPIPM_TARGET=GENERIC
cmake --build acados/build --config Release --target INSTALL --parallel 4
```

Thực hiện từng lệnh; chỉ tiếp tục khi lệnh trước thành công. Nếu `cmake` không
được nhận diện, dùng đường dẫn đầy đủ đến `cmake.exe` đã cài hoặc thêm thư mục
chứa nó vào PATH. Lần sinh solver đầu tiên có thể tải trình kết xuất `t_renderer`
của acados; cần Internet và cho phép tải theo thông báo của acados.

Nếu đã có thư viện ở nơi khác, chạy `START_HERE`, mở
`local/RobotDelta_Local.m`, chỉ sửa các đường dẫn phù hợp:

```matlab
Local.acadosDir = "D:/MyLibraries/acados";
Local.casadiDir = "D:/MyLibraries/casadi";
Local.cmakeDir  = "";   % để trống khi cmake đã có trong PATH
```

Giữ các trường khác của file. Sau đổi thư viện, khởi động lại MATLAB để tránh
giữ DLL hoặc cấu hình persistent cũ. Không chép file local của người khác.

Tài liệu nhà phát triển để đối chiếu cài đặt:
[acados Windows/CMake](https://docs.acados.org/installation/index.html),
[giao diện MATLAB/Simulink](https://docs.acados.org/matlab_octave_interface/index.html),
[CasADi 3.7.2](https://github.com/casadi/casadi/releases/tag/3.7.2).
Lệnh Windows ở trên dùng cấu hình static/GENERIC của bản dự án đã chạy thử.

## 3. Biên dịch và chạy NMPC

Trong thư mục mô phỏng, chạy:

```matlab
BUILD_NMPC
open_system('RobotDelta_NMPC')
```

`BUILD_NMPC` gọi `RobotDelta_NMPC_build(true)` để sinh solver rồi
`build_RobotDelta_NMPC` để dựng model tương ứng. File MEX và cấu hình nằm trong
`work/`. Không dùng MEX từ một bản cấu hình khác hoặc máy khác.

Bấm Run để chạy quỹ đạo mặc định, hoặc chọn một điểm:

```matlab
nmpc_move_point                           % hộp nhập tọa độ và thời gian
R = nmpc_move_point([-18 -40 -380], 2);    % X/Y/Z theo mm, thời gian theo s (như lệnh y trên robot)
R = nmpc_move_point([-18 -40 -400], 2, 'start', [-18 -40 -380]);   % lượt nối tiếp
```

Hệ tọa độ robot có Z hướng lên; bàn động ở Z âm. Mặc định giống firmware Firmware NMPC cho Robot Delta:
bắt đầu tại HOME ở công tắc hành trình (góc tay 14/14/14°), nội suy bậc 5 trong không gian
khớp, NMPC lập kế hoạch trên trạng thái lệnh và lệnh tới khớp trễ 1 khung 10 ms. Cách cũ
(`G.home` + cycloid thẳng) dùng `'start','home','profile','cartesian'`. Mỗi lệnh bắt đầu một lượt
mô phỏng mới từ điểm đầu, không tiếp nối trạng thái cuối của lượt trước. Trạng thái
`ARRIVED` đòi hỏi TCP đo trong mô phỏng nằm trong sai số 0,5 mm, tốc độ góc ba
cánh tay không quá 0,5°/s trong 0,2 s liên tiếp, sau khi kết thúc tham chiếu.
Kết quả lưu dưới `data/point_.../result.mat`; đây không phải lệnh chạy robot thật.

## 4. File nào dùng để làm gì?

| File/thư mục | Nội dung |
|---|---|
| `START_HERE.m` | Thiết lập path và kiểm tra MATLAB/toolbox |
| `BUILD_NMPC.m` | Sinh solver/S-function và model NMPC trên máy nhận |
| `VERIFY_PACKAGE.m` | Kiểm tra logic, mô phỏng cơ khí và tùy chọn NMPC |
| `models/RobotDelta_Sim.slx` | IK + robot Simscape, không cần acados |
| `models/RobotDelta_NMPC.slx` | ChuanBi → acados → kiểm tra nghiệm → nội suy (trễ 1 khung) → robot, kiến trúc như firmware |
| `models/import/` | Model import SolidWorks và dữ liệu khối lượng/quán tính |
| `cad/export/`, `cad/solidworks/` | XML và hình học STEP, gồm khung robot |
| `params/RobotDelta_Params.m` | Quỹ đạo, driver, vật liệu, trọng số/giới hạn NMPC |
| `params/RobotDelta_JointTravel.m` | Giới hạn góc tay đo thực tế (CTHT 14/14/14°, chạm bàn 54°), nguồn chung với firmware |
| `params/RobotDelta_Geometry.m` | Hình học dùng chung cho IK/FK, lấy từ model CAD |
| `lib/` | Quỹ đạo, IK/FK, động lực học, kiểm tra hình học và giới hạn |
| `nmpc/` | Định nghĩa OCP, kiểm tra nghiệm, mô phỏng và di chuyển đến điểm |
| `tools/` | Dựng model, xử lý path, cấu hình máy và nhận dạng động lực học |
| `experiments/` | Chạy/đánh giá thí nghiệm mô phỏng và các bài kiểm thử |
| `MANIFEST.json` | Danh sách file, kích thước và SHA-256 của gói phát hành |

Các helper thực nghiệm có cả nhánh phần cứng để giữ đầy đủ phụ thuộc nguồn;
gói này chỉ dùng `exp_run(...,'dry')` hoặc `exp_run(...,'sim')`. Nhánh `'real'`
cần giao thức/firmware riêng và không được kiểm chứng bởi các phép thử gói.

Muốn đổi quỹ đạo, sửa `Traj` trong `params/RobotDelta_Params.m`:
`mode=0` đứng yên, `1` đường tròn, `2` gắp–đặt, `3` qua danh sách điểm, `4` đi tới một điểm như firmware,
`5` vẽ chữ "UET" cao 50 mm bằng bút như lệnh `q3` của firmware (hình chữ trong `Draw`, `lib/RobotDelta_DrawPath.m`;
tâm `Traj.draw_origin`). Thử trên Simscape: `test_path_simscape` (mode 1, 2) và `test_draw_simscape` (mode 5, ~37 s).
Tham số chiều dài ở file này dùng **mét**, góc lệnh giao diện dùng **độ**;
trạng thái trong solver dùng radian. Đổi thông số solver, giới hạn, hình học,
động cơ hoặc động lực học cần `BUILD_NMPC` lại khi kiểm tra cấu hình yêu cầu.

## 5. Những giới hạn phải đọc trước khi dùng kết quả

- **Giới hạn góc tay theo số đo 27/11/2026** (CTHT M2 đo lại 30/11/2026 sau khi sửa khớp nối,
  22° → 14°): CTHT 14° cả ba tay, chạm bàn 54°, chừa 4° → khoảng làm việc [14°,50°]
  (θ dương xuống dưới).
  Gắp–đặt mặc định: A/B = HOME ∓ 60 mm theo x, thấp hơn HOME 20 mm, nhấc 40 mm (biên
  góc còn khoảng 3,8°). Xem `rd_joint_limits_status`.
- Hộp số 1:10 có trong quy đổi xung/encoder và quán tính rôto quy đổi;
  model đang áp chuyển động lý tưởng tại khớp cánh tay, chưa mô phỏng đầy đủ
  vòng điều khiển driver, độ rơ hộp số hay nhiễu encoder.
- Tham số mô-men/quán tính động cơ và giới hạn nghiêng bi còn có giá trị ước
  lượng. Mô-men trong ràng buộc là dự báo từ mô hình rút gọn.
- `Ts=10 ms`, `N=20` cho tầm dự báo 0,2 s. MATLAB mô phỏng theo thời gian ảo;
  thời gian solver trên PC không chứng minh deadline thời gian thực trên STM32.
  Bộ kiểm tra nghiệm có thể từ chối nghiệm chậm hoặc vi phạm giới hạn.
- Không có firmware NMPC hoàn chỉnh trong gói này. Các kết quả mô phỏng không
  thay cho hiệu chuẩn cơ khí, HOME và kiểm chứng robot thật.

## 6. Kiểm tra sau khi tải và xử lý lỗi

```matlab
START_HERE
report = VERIFY_PACKAGE(false);  % các test logic + 2 s Simscape
% Sau khi BUILD_NMPC thành công:
report = VERIFY_PACKAGE(true);   % thêm di chuyển đến [30 0 -420] mm
```

| Thông báo | Cách xử lý |
|---|---|
| Không tìm thấy `rd_nmpc_assert_config` hoặc hàm `RobotDelta_...` | Chạy `START_HERE` trong đúng thư mục giải nén; không trộn hai bản dự án trên path |
| Không tìm thấy STEP | Giải nén đầy đủ, giữ nguyên thư mục `cad`; chạy `START_HERE` |
| Thiếu `nmpc_build_config.mat` hoặc S-function | Cài phụ thuộc và chạy `BUILD_NMPC` |
| `NmpcBuildPath` / `Path should not contain spaces` | Chuyển cả thư mục đến đường dẫn không có dấu cách, mở MATLAB mới rồi chạy `START_HERE` và `BUILD_NMPC` |
| Cấu hình không khớp binary solver | Dựng lại bằng `BUILD_NMPC` sau thay đổi thông số |
| `link_libs.json` không tồn tại | acados chưa build/install xong, hoặc `Local.acadosDir` sai |
| Không tìm thấy `casadi.SX` | `Local.casadiDir` phải là thư mục chứa trực tiếp `+casadi` |
| DLL bị khóa khi build lại | Lưu công việc, đóng phiên MATLAB đang giữ solver, mở phiên mới rồi build |
| Mô phỏng dừng vì "vượt giới hạn góc cánh tay" | Quỹ đạo ra ngoài `Lim.theta`; chọn lại điểm/quỹ đạo, không nới giới hạn trong `RobotDelta_JointTravel.m` |
| Nghiệm bị guard từ chối hoặc không đến điểm | Đọc status/timing/guard và kiểm tra mục tiêu, quỹ đạo, giới hạn; không bỏ guard để ép chạy |

Muốn gửi tiếp cho người khác: gửi ZIP gốc hoặc thư mục sạch, bỏ `local/`,
`work/`, `data/`, `slprj/` và cache `*.slxc` phát sinh sau khi chạy.
Mã gốc và gói cập nhật nằm tại
[GitHub RobotDelta](https://github.com/HoangViet0407-cloud/RobotDelta).
