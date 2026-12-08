function build_RobotDelta_NMPC()
%BUILD_ROBOTDELTA_NMPC  Tao models/RobotDelta_NMPC.slx: robot Simscape dieu khien bang NMPC (acados).
%   Sao chep RobotDelta_Sim.slx, thay khoi IK (truyen thang) bang subsystem NMPC, CUNG KIEN TRUC
%   firmware Firmware NMPC cho Robot Delta (NMPC_CMD v6, 30/11/2026):
%     ChuanBi   (roi rac, Ts) : x0 = trang thai LENH; tham chieu N buoc tu quy dao (IK), di truoc
%                               Nmpc.ref_lead khung de bu tre phat lenh -> chuyen dong trung r(t);
%                               sai lech goc do - goc lenh chi de giam sat (khong vao bai toan)
%     acados    (S-function)  : giai OCP SQP-RTI -> toan bo chuoi X, U
%     KiemTraNghiem          : chap nhan nghiem / giam toc da kiem tra / FAULT (+ sai lech bam > 1.8 deg)
%     NoiSuy    (lien tuc)    : lenh cho driver TRE 1 KHUNG: doan tinh o khung k chay trong khung k+1,
%                               q = qc + dqc*tau + u*tau^2/2 (firmware dat STEP luc lenh qua nua buoc)
%   Can chay truoc: RobotDelta_NMPC_build(true)  (tao work/acados_solver_sfunction_robotdelta)
%   Chay lai script nay moi khi build_RobotDelta_Sim tao lai RobotDelta_Sim.slx.

rd_addpath();
src = 'RobotDelta_Sim'; m = 'RobotDelta_NMPC';
sfun = 'acados_solver_sfunction_robotdelta';
assert(exist(sfun, 'file') == 3 || isfile(fullfile(rd_root(), 'work', [sfun '.' mexext])), ...
    'Chua co S-function: chay RobotDelta_NMPC_build(true) truoc');
if bdIsLoaded(m), close_system(m, 0); end
load_system(src);
fn = fullfile(rd_root(), 'models', [m '.slx']);
% Bo callback luc sao chep; PostLoadFcn cua file moi se dung TEN DICH.
% Neu giu nguyen, ban sao se tham chieu RobotDelta_Sim sau khi model nay dong.
set_param(src,'PreLoadFcn','','PostLoadFcn','','InitFcn','');
save_system(src, fn); close_system(src, 0);        % src van giu nguyen tren dia
load_system(m);
% Ban sao se duoc cai callback NMPC o cuoi; file nguon tren dia khong bi sua.

% ---- go khoi IK, nho noi den cua 3 cong ra ----
ik = [m '/IK'];
pos = get_param(ik, 'Position');
ph = get_param(ik, 'PortHandles');
dst = cell(1,3);
for k = 1:3
    l = get_param(ph.Outport(k), 'Line');
    dst{k} = get_param(l, 'DstPortHandle');
    delete_line(l);
end
delete_line(get_param(ph.Inport(1), 'Line'));
delete_block(ik);

% ---- subsystem NMPC ----
s = [m '/NMPC'];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos + [0 0 40 40]);
Simulink.SubSystem.deleteContents(s);
blk = @(lib, name, p, varargin) add_block(lib, [s '/' name], 'Position', p, varargin{:});
blk('simulink/Sources/In1', 't',        [20 40 50 54]);
blk('simulink/Sources/In1', 'theta_do', [20 120 50 134], 'Port', '2');
blk('simulink/Signal Routing/Mux', 'Mux_do_lenh', [70 105 75 165], 'Inputs', '2');
% goc do + goc lenh qua CUNG 1 khoi Memory -> sai so bam lay dung cung thoi diem (Memory tranh vong dai so)
blk('simulink/Discrete/Memory', 'Mem', [95 120 125 150], ...
    'InitialCondition', 'repmat(RobotDelta_IK(RobotDelta_Traj(0, Traj), G), 2, 1)');
[~, ch] = addMatlabFcn([s '/ChuanBi'], [160 30 330 190], chuanBiCode(), {'G','Traj','Nmpc'});
ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = 'Nmpc.Ts';
hS = blk('simulink/User-Defined Functions/S-Function', 'acados', [400 30 540 190], 'FunctionName', sfun);
set_param(hS, 'Name', 'acados_NMPC');
blk('simulink/Discrete/Unit Delay', 'U_truoc', [400 340 440 370], 'InitialCondition', 'zeros(3,Nmpc.N)', 'SampleTime', 'Nmpc.Ts');
blk('simulink/Discrete/Unit Delay', 'Lenh_truoc', [400 270 440 300], 'InitialCondition', '[RobotDelta_IK(RobotDelta_Traj(0, Traj), G)*pi/180; 0; 0; 0]', 'SampleTime', 'Nmpc.Ts');
[~, guardChart] = addMatlabFcn([s '/KiemTraNghiem'],[580 320 760 450], guardCode(), {'G','Dyn','Motor','Lim','Nmpc'});
guardChart.ChartUpdate = 'DISCRETE'; guardChart.SampleTime = 'Nmpc.Ts';
blk('simulink/Model Verification/Assertion', 'DungKhiKhongCoLenh', [830 410 865 440]);
addMatlabFcn([s '/NoiSuy'], [620 40 760 160], noiSuyCode(), {'Nmpc'});
% Firmware phat lo STEP cua khung k o khung k+1: giu doan lenh (tk, xc, u) them 1 khung.
blk('simulink/Discrete/Unit Delay', 'tk_khung_truoc', [570 40 600 60], 'InitialCondition', '-Nmpc.Ts', 'SampleTime', 'Nmpc.Ts');
blk('simulink/Discrete/Unit Delay', 'xc_khung_truoc', [570 80 600 100], 'InitialCondition', ...
    '[RobotDelta_IK(RobotDelta_Traj(0, Traj), G)*pi/180; 0; 0; 0]', 'SampleTime', 'Nmpc.Ts');
blk('simulink/Discrete/Unit Delay', 'u_khung_truoc', [570 120 600 140], 'InitialCondition', 'zeros(3,1)', 'SampleTime', 'Nmpc.Ts');
outN = {'theta_dat', 'dtheta_dat', 'ddtheta_dat'};
for k = 1:3
    blk('simulink/Sinks/Out1', outN{k}, [820 50+40*(k-1) 850 64+40*(k-1)], 'Port', num2str(k));
end
blk('simulink/Sinks/Out1', 'guard_info', [820 230 850 244], 'Port', '4');
blk('simulink/Sinks/To Workspace', 'log_trangthai', [620 210 700 230], 'VariableName', 'nmpc_trangthai', 'SaveFormat', 'Timeseries');
blk('simulink/Sinks/To Workspace', 'log_tgian',     [620 250 700 270], 'VariableName', 'nmpc_tgian',     'SaveFormat', 'Timeseries');
blk('simulink/Sinks/To Workspace', 'log_guard', [820 320 900 345], 'VariableName','nmpc_guard','SaveFormat','Timeseries');
L = @(a, b) add_line(s, a, b, 'autorouting', 'on');
L('t/1', 'ChuanBi/1'); L('theta_do/1', 'Mux_do_lenh/1'); L('NoiSuy/1', 'Mux_do_lenh/2'); L('Mux_do_lenh/1', 'Mem/1');
L('Mem/1', 'ChuanBi/2'); L('Lenh_truoc/1', 'ChuanBi/3'); L('U_truoc/1', 'ChuanBi/4');
L('ChuanBi/1', 'acados_NMPC/1'); L('ChuanBi/1', 'acados_NMPC/2');            % lbx_0 = ubx_0 = x0
L('ChuanBi/2', 'acados_NMPC/3'); L('ChuanBi/3', 'acados_NMPC/4'); L('ChuanBi/4', 'acados_NMPC/5');
L('ChuanBi/7','acados_NMPC/6'); L('ChuanBi/8','acados_NMPC/7');
L('ChuanBi/1','KiemTraNghiem/1'); L('ChuanBi/6','KiemTraNghiem/2');
L('acados_NMPC/2','KiemTraNghiem/3'); L('acados_NMPC/1','KiemTraNghiem/4');
L('acados_NMPC/3','KiemTraNghiem/5'); L('acados_NMPC/4','KiemTraNghiem/6');
L('ChuanBi/9','KiemTraNghiem/7');                                            % sai lech bam (giam sat)
L('KiemTraNghiem/2','Lenh_truoc/1'); L('KiemTraNghiem/3','U_truoc/1');
L('KiemTraNghiem/4','log_guard/1'); L('KiemTraNghiem/5','DungKhiKhongCoLenh/1');
L('KiemTraNghiem/4','guard_info/1');
L('t/1', 'NoiSuy/1');
L('ChuanBi/5','tk_khung_truoc/1'); L('tk_khung_truoc/1','NoiSuy/2');
L('ChuanBi/6','xc_khung_truoc/1'); L('xc_khung_truoc/1','NoiSuy/3');
L('KiemTraNghiem/1','u_khung_truoc/1'); L('u_khung_truoc/1','NoiSuy/4');
L('acados_NMPC/3', 'log_trangthai/1'); L('acados_NMPC/4', 'log_tgian/1');
L('NoiSuy/1', 'theta_dat/1'); L('NoiSuy/2', 'dtheta_dat/1'); L('NoiSuy/3', 'ddtheta_dat/1');

% ---- noi lai tang tren ----
sp = get_param(s, 'PortHandles');
add_line(m, 'Clock/1', 'NMPC/1', 'autorouting', 'on');
add_line(m, 'Robot_Delta/1', 'NMPC/2', 'autorouting', 'on');
for k = 1:3
    for d = dst{k}(:)', add_line(m, sp.Outport(k), d, 'autorouting', 'on'); end
end
set_param(get_param(sp.Outport(1), 'Line'), 'Name', 'theta_dat');
% Giam sat hoan thanh MOT diem: mac dinh OFF, bat bang nmpc_move_point.
[~, arrivalChart] = addMatlabFcn([m '/DenDiem'], [510 500 720 630], arrivalCode(), 'PointMove');
arrivalChart.ChartUpdate = 'DISCRETE'; arrivalChart.SampleTime = 'Nmpc.Ts';
add_block('simulink/Sinks/To Workspace',[m '/log_point_status'], ...
    'VariableName','point_status','SaveFormat','Timeseries','Position',[820 560 930 590]);
add_block('simulink/Sinks/Display',[m '/TrangThai_DenDiem'],'Position',[820 480 950 540]);
add_block('simulink/Sinks/Stop Simulation',[m '/DungKhiDenDiem'],'Position',[820 620 865 650]);
add_line(m,'Clock/1','DenDiem/1','autorouting','on');
add_line(m,'Robot_Delta/3','DenDiem/2','autorouting','on');
add_line(m,'Robot_Delta/1','DenDiem/3','autorouting','on');
add_line(m,'NMPC/4','DenDiem/4','autorouting','on');
add_line(m,'DenDiem/1','log_point_status/1','autorouting','on');
add_line(m,'DenDiem/1','TrangThai_DenDiem/1','autorouting','on');
add_line(m,'DenDiem/2','DungKhiDenDiem/1','autorouting','on');
a = Simulink.Annotation(m, ['DenDiem: [status; error_mm; speed_deg_s; dwell_s]' newline ...
    '0 OFF | 1 MOVING | 2 SETTLING | 3 ARRIVED | 4 TIMEOUT | 5 FAULT' newline ...
    'Chon diem (mm): nmpc_move_point   |   Moi luot khoi dau tai HOME mo phong']);
a.Position = [510 690];
rd_model_callbacks(m, true);
set_param(s, 'BackgroundColor', 'lightBlue');
save_system(m);
close_system(m);
fprintf('==> Da tao %s\n', fn);
end

function c = arrivalCode()
c = strjoin({ ...
'function [info, stop] = DenDiem(t, tcp, theta_do, guard, PointMove)'
'% Doc goc/TCP MO PHONG, chi xac nhan sau khi quy dao ket thuc va dung yen du lau.'
'persistent state'
'if isempty(state), state = [-1;0;0;0;-1]; end'
'[info, stop, state] = rd_point_arrival_step(t,tcp,theta_do,guard(1),PointMove,state);'
'end'}, newline);
end

function c = chuanBiCode()
c = strjoin({ ...
'function [x0, yref0, yref, yrefe, tk, xc, Xinit, Uinit, follow] = ChuanBi(t, q_do_lenh, xc_in, Uw, G, Traj, Nmpc)'
'% Moi chu ky Ts, cung kien truc firmware Firmware NMPC cho Robot Delta (NMPC_CMD v6):'
'%   x0 = xc = trang thai LENH tai t (noi tiep chu ky truoc). Driver vong kin tu bam vi tri;'
'%   dua sai lech bam vao x0 tao vong kin kep co tre va da dao dong tren robot (26/11/2026).'
'%   follow = max |goc do - goc lenh da gui driver| [rad], CHI de giam sat (firmware: 200 CNT).'
'%   tham chieu tu IK cua quy dao: [q; dq; ddq] tai t+L*Ts, ..., t+(L+N)*Ts, L = Nmpc.ref_lead.'
'%   Doan lenh tinh o khung nay chay trong khung sau (NoiSuy), nen phai bam r tu t+Ts: neu bam r(t)'
'%   thi chuyen dong thuc tre tham chieu 1 khung (gap-dat 2 s: 1,58 mm RMS, truoc 30/11/2026).'
'd2r = pi/180; N = Nmpc.N; Ts = Nmpc.Ts; t0 = t + Nmpc.ref_lead*Ts;'
'follow = max(abs(q_do_lenh(1:3) - q_do_lenh(4:6)))*d2r;'
'xc = xc_in(:); x0 = xc;'
'Xinit = reshape(rd_nmpc_rollout(x0,Uw,Ts),[],1); Uinit = Uw(:);'
'tk = t;'
'Y = zeros(9, N);'
'for j = 0:N-1'
'    [th, dth, ddth] = RobotDelta_IKd(t0 + j*Ts, Traj, G);'
'    Y(:, j+1) = [th; dth; ddth]*d2r;'
'end'
'[th, dth] = RobotDelta_IKd(t0 + N*Ts, Traj, G);'
'yref0 = Y(:, 1);'
'yref  = reshape(Y(:, 2:N), [], 1);'
'yrefe = [th; dth]*d2r;'
'end'}, newline);
end

function c = guardCode()
c = strjoin({ ...
'function [u, xcnext, Unext, info, valid] = KiemTraNghiem(x0, xc, Xvec, Uvec, status, solveTime, follow, G, Dyn, Motor, Lim, Nmpc)'
'X = reshape(Xvec,6,Nmpc.N+1); U = reshape(Uvec,3,Nmpc.N);'
'[Usafe,~,info] = rd_nmpc_guard(x0,xc,X,U,status,solveTime,G,Dyn,Motor,Lim,Nmpc);'
'% Giam sat nhu firmware: goc do lech goc lenh qua Nmpc.follow_max -> FAULT, ly do 8.'
'if follow > Nmpc.follow_max*pi/180, info(1) = 2; info(2) = 8; end'
'valid = info(1) ~= 2;'
'u = Usafe(:,1); Ts = Nmpc.Ts;'
'xcnext = [xc(1:3)+Ts*xc(4:6)+0.5*Ts^2*u; xc(4:6)+Ts*u];'
'Unext = [Usafe(:,2:end),Usafe(:,end)];'
'end'}, newline);
end

function c = noiSuyCode()
c = strjoin({ ...
'function [theta_dat, dtheta_dat, ddtheta_dat] = NoiSuy(t, tk, xc, u, Nmpc)'
'% Lenh lien tuc cho driver, TRE 1 KHUNG nhu firmware: tk, xc, u la cua khung TRUOC (qua Unit Delay),'
'% doan [tk, tk+Ts) duoc phat trong [tk+Ts, tk+2Ts). Gia toc u (tu NMPC) khong doi trong doan'
'% -> goc / van toc / gia toc dat [deg, deg/s, deg/s^2] cho 3 cong cua khoi SPS.'
'% Tren robot that: firmware dat tung STEP cua doan nay luc lenh qua nua buoc, trong khung ke tiep.'
'tau = t - tk - Nmpc.Ts;'
'r2d = 180/pi;'
'theta_dat   = (xc(1:3) + xc(4:6)*tau + u(:)*tau^2/2)*r2d;'
'dtheta_dat  = (xc(4:6) + u(:)*tau)*r2d;'
'ddtheta_dat = u(:)*r2d;'
'end'}, newline);
end

function [h, ch] = addMatlabFcn(path, pos, code, param)
h = add_block('simulink/User-Defined Functions/MATLAB Function', path, 'Position', pos);
ch = sfroot().find('-isa','Stateflow.EMChart','Path',path);
ch.Script = code;
for p = cellstr(param)                 % tham so lay tu workspace, co dinh (kich thuoc mang theo Nmpc.N)
    if isempty(p{1}), continue; end
    d = ch.find('-isa','Stateflow.Data','Name',p{1}); d.Scope = 'Parameter'; d.Tunable = false;
end
end
