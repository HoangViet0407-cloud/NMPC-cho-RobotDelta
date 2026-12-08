%% RobotDelta_Params.m  --  THONG SO chung cho mo phong va thuc nghiem
% Tu chay khi mo model (PostLoadFcn) va moi lan bam Run (InitFcn).
% Chi can sua cac gia tri trong phan "NGUOI DUNG SUA" ben duoi.
%
% He toa do robot: goc O = tam de, o cao do truc dong co; z huong LEN (ban dong nam o z < 0).

RobotDelta_DataFile;   % smiData : khoi luong, quan tinh cac chi tiet tu SolidWorks (khong sua)
RobotDelta_Geometry;   % G       : hinh hoc dong hoc do tu CAD (tu sinh boi tools/build_RobotDelta_Sim.m)

%% ====================== NGUOI DUNG SUA ======================

% --- Quy dao TCP (xem lib/RobotDelta_Traj.m) ---
%   0 dung yen | 1 duong tron | 2 gap-dat A <-> B | 3 di qua danh sach diem
%   4 di toi 1 diem nhu firmware (noi suy bac 5 trong khong gian khop, xem nmpc_move_point)
%   5 ve chu UET (firmware q3) | 6 gap-tha giua hai diem tu nhap (firmware q4, NMPC_CMD v10)
%   7 luoi cham hieu chuan (firmware q5, NMPC_CMD v11)
Traj.mode     = 5;
Traj.home     = G.home;                  % [m] vi tri nghi (giua vung lam viec)
% mode 1, 2 (firmware q1/q2): tam quy dao, diem bat dau cua duong tron va gap-dat. Tu 01/12/2026 (NMPC_CMD v9)
% o z = -420 mm, cung cao do voi ve chu (Draw.origin); truoc do la G.home (z = -431.35 mm), cac luot chay
% that ngay 30/11/2026 dung tam cu.
Traj.centre   = [0 0 -0.42];             % [m]
Traj.t_ramp   = 1.0;                     % [s] mode 1, 2: thoi gian di tu tu tu tam vao quy dao
Traj.radius   = 0.06;                    % [m] mode 1
Traj.period   = 2.0;                     % [s] mode 1: 1 vong | mode 2: 1 chu ky A->B->A
% mode 2: A/B cung cao do voi tam (gap va tha o z = -420 mm), cach tam -/+60 mm theo x; nhac 40 mm (dinh
% z = -380 mm). Doi tam/A/B/lift thi chay lai test_path_simscape va host test (du tru goc in ra).
Traj.pA       = Traj.centre + [-0.06 0 0]; % [m] mode 2
Traj.pB       = Traj.centre + [ 0.06 0 0]; % [m] mode 2
Traj.lift     = 0.04;                     % [m] mode 2: do cao nhac
% mode 6 (firmware q4, gap-tha hai diem tu nhap: <A, >B, =T,H) dung chung pA, pB, lift, period nhu tren; test
% dat gia tri rieng (A, B khac do cao). Gia tri mac dinh = q2 nhung bat dau tai A (khong co t_ramp).
% mode 1, 2: so vong / chu ky. Inf = chay mai (cac ket qua mo phong cu). Huu han = nhu firmware
% Firmware NMPC cho Robot Delta (lenh q1/q2, x<N>): duong tron thu ban kinh ve tam trong t_ramp cuoi, gap-dat dung tai A.
% Firmware chep tay centre/radius/period/t_ramp/pA/pB/lift (DeltaNMPC.h), test_firmware_match kiem tra.
Traj.cycles   = Inf;
Traj.wp       = G.home + [0.05 0 0; -0.05 0 0];   % [m] mode 3: moi hang 1 diem
Traj.wp_T     = 1.0;                     % [s] mode 3: thoi gian di moi doan
Traj.wp_dwell = 0.5;                     % [s] mode 3: thoi gian dung tai moi diem
% mode 4 (giong firmware Firmware NMPC cho Robot Delta): rd_point_prepare dat qA/qB/joint_T cho tung luot
Traj.qA       = RobotDelta_IK(G.home, G).';  % [deg] goc khop dau, thu tu chan CAD
Traj.qB       = Traj.qA;                     % [deg] goc khop dich
Traj.joint_T  = 2.0;                         % [s] thoi gian di chuyen (firmware: co dinh 2 s)
Traj.G        = G;                           % hinh hoc cho FK trong RobotDelta_Traj (mode 4)

% --- Ve chu UET (Traj.mode 5, firmware Firmware NMPC cho Robot Delta lenh q3; lib/RobotDelta_DrawPath.m) ---
% Chu dang vien kin, toa do so voi tam dong chu; firmware lay tam = dich @ (z = TCP khi but cham giay).
% Doi cac so duoi day thi chay lai tools/export_draw_path.m (sinh App/Libs/DrawPath.h) va
% tools/export_path_table.m; test_firmware_match kiem tra DrawPath.h khop.
Draw.height   = 0.05;                   % [m] chieu cao chu
Draw.stroke   = 0.01;                   % [m] be rong net chu (khoang giua hai duong vien)
Draw.width    = [0.036 0.030 0.036];    % [m] be rong chu U, E, T
Draw.e_middle = 0.026;                  % [m] chieu dai thanh giua cua E
Draw.gap      = 0.008;                  % [m] khoang trong giua hai chu
Draw.lift     = 0.01;                   % [m] nhac but khi di chuyen giua cac chu
Draw.v_draw   = 0.04;                   % [m/s] toc do dinh khi ve, nhac va ha but
Draw.v_travel = 0.08;                   % [m/s] toc do dinh khi di ngang voi but nhac
Draw.t_min    = 0.2;                    % [s] thoi gian toi thieu cua mot doan
Draw.origin   = [0 -0.016 -0.42];       % [m] tam dong chu cho mo phong / BENCH (vung lam viec rong nhat)
Traj.draw_seg    = RobotDelta_DrawPath(Draw);   % bang doan (14 cot), xem RobotDelta_DrawPath
Traj.draw_origin = Draw.origin;
% Luoi cham hieu chuan (Traj.mode 7, firmware q5, NMPC_CMD v11): Calib.n x Calib.n diem cach Calib.step quanh tam
% (dich @, z = TCP khi but cham giay), cham muc tung diem; anh chup tren giay o li cho sai so vi tri that cua TCP.
% 5 x 5 buoc 25 mm (+/-50 mm) quanh (0; -8; -420): nghieng khop cau lon nhat ~11,9 deg (gioi han 13; buoc 30 mm
% cho 14,05 deg o goc luoi), bien goc khop >= ~4,8 deg.
% firmware/Firmware NMPC cho Robot Delta/App/Libs/CalibPath.h sinh bang tools/export_draw_path.m (cung DrawPath.h).
Calib.n        = 5;                      % so diem moi canh
Calib.step     = 0.025;                  % [m] khoang cach giua hai diem ke nhau
Calib.lift     = 0.01;                   % [m] nhac but khi di chuyen giua cac diem
Calib.t_dot    = 0.3;                    % [s] giu but tren giay tai moi diem
Calib.v_draw   = Draw.v_draw;            % [m/s] toc do dinh khi ha / nhac but
Calib.v_travel = Draw.v_travel;          % [m/s] toc do dinh khi di ngang voi but nhac
Calib.t_min    = Draw.t_min;             % [s] thoi gian toi thieu cua mot doan
Calib.origin   = [0 -0.008 -0.42];       % [m] tam luoi cho mo phong / BENCH (giua tam q1 va tam chu q3)
Traj.calib_seg    = RobotDelta_DotPath(Calib);   % bang doan (14 cot), xem RobotDelta_DotPath
Traj.calib_origin = Calib.origin;

% --- Dong co & driver ---
% Dong co buoc lai co encoder + driver HDB CZ880 + hop so 1:10 (do ngay 30/09/2026, solieu_encoder/)
Motor.steps_rev   = 200;    % buoc / vong cua dong co (1.8 deg/buoc)
% Driver dat 1600 xung / vong truc dong co = 200 x 8 (DIP SW1 ON, SW2 OFF, SW3 ON, SW4 ON; tu 28/11/2026,
% truoc do 800 = 200 x 4). 1 xung = 0.0225 deg canh tay = 2.5 dem encoder.
Motor.microstep   = 8;
Motor.gear        = 10;     % hop so 1:10 -> 1 vong canh tay = 10 vong dong co = 16000 xung
Motor.encoder_ppr = 1000;   % encoder 1000 vach -> 4000 dem/vong dong co -> 40000 dem/vong canh tay
% [Hz] tan so STEP toi da cua firmware (MOTOR_MAX_HZ trong systemConfig.h): 16 kHz = 600 v/ph dong co,
% cung toc do voi gioi han 8 kHz cu o 800 xung/vong.
Motor.step_hz_max = 16000;
% Dong co HS57-64, than dai 76 mm (do tren CAD 11/10/2026) -> hang 57HS76. CHUA CO DATASHEET dung ma:
% so lieu duoi la gia tri dien hinh cua dong 57 mm dai 76 mm -> thay khi co datasheet / do thuc nghiem
Motor.T_hold      = 2.0;    % [N*m] mo-men giu (dien hinh 2.0-2.2, lay can duoi)
Motor.J_rotor     = 4.8e-5; % [kg*m^2] quan tinh roto (dien hinh 480 g*cm^2). Quy ve canh tay x gear^2 = 4.8e-3
Motor.eta_gear    = 0.9;    % hieu suat hop so hanh tinh 57PX10 (1 cap: 0.90-0.92)
Motor.T_gear_max  = 12;     % [N*m] mo-men ra cho phep cua hop so (dien hinh dong 57 mm 10:1)

% --- Vat lieu ---
VatLieu.rho_thanh = 2700;   % [kg/m^3] 6 thanh truyen: nhom (thep ~7850). Khoi luong tinh tu hinh hoc STEP

% --- Gioi han an toan (KIEM TRA / DO LAI tren robot that) ---
% Gioi han goc canh tay: NGUON DUY NHAT params/RobotDelta_JointTravel.m (dung chung voi firmware).
RobotDelta_JointTravel;
Lim.theta = rd_joint_travel_limits(JointTravel);   % 3x2 [min max] deg, hang = chan CAD
Lim.tilt_rodend = 13;         % [deg] goc nghieng toi da cua bi mat trau M6, CHOT 13 (01/12/2026): khong co datasheet;
                              % do tren STEP cad/export (co bi cham mep mieng o) duoc 21.35 deg -> 13 chua du phong cho
                              % go giu bi, sai so lap, o xoay quanh truc thanh truyen. Firmware: 0.05060298 = sin(13 deg)^2
Lim.gamma       = [20 160];   % [deg] goc giua canh tay va thanh truyen (xa vung ky di)
Lim.omega       = NaN;        % [deg/s] toc do toi da cua dong co   (NaN = chua khai bao)
Lim.torque      = 8.2;        % [N*m]   mo-men cho phep tai truc canh tay (= Nmpc.tau_max, xem duoi)

% --- Bo dieu khien du bao NMPC (nmpc/, phuong an A: NMPC xuat goc/van toc dat cho driver) ---
Nmpc.Ts        = 0.01;       % [s] chu ky dieu khien (100 Hz)
Nmpc.N         = 20;         % so buoc du bao -> tam nhin N*Ts = 0.2 s
Nmpc.Wq        = 1e5;        % trong so sai so goc
Nmpc.Wdq       = 10;         % trong so sai so van toc goc
Nmpc.Wu        = 1e-3;       % trong so gia toc goc (dau vao) -> muot
% Lenh tinh tu mau khung k chi duoc phat trong khung k+1 (firmware XX_nmpc.cpp, mo hinh NoiSuy).
% Bai toan o mau k vi vay bam tham chieu tai t+(ref_lead+j)*Ts: chuyen dong thuc trung r(t), khong tre
% 1 khung (truoc 30/11/2026: bam r(t+j*Ts), TCP tre r(t) 10 ms, gap-dat 2 s lech 1,58 mm RMS).
Nmpc.ref_lead  = 1;          % [khung] so khung tham chieu di truoc trang thai lenh
% mo-men cho phep tai truc canh tay = min(T_hold * 0.5 * gear * eta, T_gear_max) / 1.1
%   0.5: mo-men con lai o ~1000 v/ph dong co (toc do lon nhat) | 1.1: du 10 % cho sai so mo hinh + RTI
Nmpc.tau_max   = min(Motor.T_hold*0.5*Motor.gear*Motor.eta_gear, Motor.T_gear_max)/1.1;   % = 8.2 N*m
% Firmware phat lo STEP cua khung k o khung KE TIEP, moi xung dung luc lenh lien tuc qua nua buoc
% (XX_nmpc.cpp). Xung phai xong trong 9.5 ms (batchWindowUs), cach nhau >= 1 chu ky o MOTOR_MAX_HZ
% (63 us, xung cao 32 us) -> toi da floor((9500-32-1)/63)+1 = 151 STEP/khung; giu 1 STEP du lam tron
% -> 150 x 0.0225 deg / 10 ms. (800 xung/vong, 8 kHz: 76 STEP/khung, 75 x 0.045 deg: cung 337.5 deg/s.)
Nmpc.step_window = 0.0095;   % [s]
step_period_us = ceil(1e6/Motor.step_hz_max);
step_high_us = step_period_us - floor(step_period_us/2);
step_batch_max = floor((round(Nmpc.step_window*1e6) - step_high_us - 1)/step_period_us) + 1;
Nmpc.omega_max = min(600, (step_batch_max-1) ...
    *360/(Motor.steps_rev*Motor.microstep*Motor.gear)/Nmpc.Ts);   % [deg/s] = 337.5 (600 = 1000 v/ph dong co)
clear step_period_us step_high_us step_batch_max
Nmpc.acc_max   = 2e4;        % [deg/s^2] gia toc canh tay
% Kiem tra nghiem va du phong (can kiem chung lai tren IPC + driver that).
Nmpc.solve_budget = 0.008;   % [s] ngan sach solver; KHONG phai deadline toan vong
Nmpc.qp_iter_max = 50;
Nmpc.state_tol = 1e-6;      % [rad, rad/s] dung sai gioi han trang thai
Nmpc.dyn_tol = 1e-7;        % sai so rang buoc chuyen trang thai [rad, rad/s]
Nmpc.geom_tol = 1e-6;       % dung sai cac bat dang thuc hinh hoc khong thu nguyen
Nmpc.tau_slack_max = 0.05;  % [N*m] muc vuot duoc chap nhan cua mo-men DU BAO
Nmpc.min_rcond = 1e-5;      % nguong loai tu the gan ky di cua Jacobian
Nmpc.check_substeps = 2;    % kiem tra dau/cuoi va diem giua moi khoang Ts
Nmpc.brake_acc = 4000;      % [deg/s^2] gia toc giam toc du phong, duoc kiem tra lai
% Giam sat nhu firmware: goc do lech goc lenh da phat qua 200 CNT encoder (HOME_FOLLOW_ERROR_COUNTS) -> dung.
% Goc do KHONG dua vao bai toan NMPC (firmware NMPC_CMD: lap ke hoach tren trang thai lenh).
Nmpc.follow_max = 200*360/(4*Motor.encoder_ppr*Motor.gear);   % [deg] = 1.8

% --- Giam sat di den MOT diem (chi mo phong; nmpc_move_point ghi de theo luot) ---
PointMove.enabled = false;       % khong anh huong che do tron / gap-dat cu
PointMove.target = G.home;       % [m] he toa do robot
PointMove.move_time = 2.0;       % [s] ket thuc quy dao tham chieu
PointMove.pos_tol = 0.0005;      % [m] 0.5 mm, nguong thu mo phong, chua hieu chuan robot that
PointMove.speed_tol = 0.5;       % [deg/s] max toc do DO cua ba canh tay
PointMove.dwell = 0.2;           % [s] lien tuc dat ca vi tri va toc do
PointMove.settle_timeout = 3.0;  % [s] cho them sau move_time, qua han bao TIMEOUT
PointMove.stop_on_arrival = true;% dung MO PHONG khi da den; khong gui lenh phan cung
PointMove.sample_time = Nmpc.Ts;

%% ============================================================
RobotDelta_DynParams;  % Dyn.phi : tham so dong luc hoc rut gon (tu sinh boi tools/rd_identdyn.m)
