function report = test_firmware_match()
%TEST_FIRMWARE_MATCH  Hang so dung chung giua mo phong (params/) va firmware Firmware NMPC cho Robot Delta phai khop.
% Doc ma nguon firmware (khong can bo mach): App/systemConfig.h, App/XX_nmpc.cpp, App/Libs/DeltaNMPC.*.
% Firmware CHEP TAY cac so nay; sinh lai RobotDelta_Geometry (build_RobotDelta_Sim) hoac
% RobotDelta_DynParams (rd_identdyn), doi trong so/gioi han NMPC... ma quen sua firmware -> test bao lech.
% Gioi han goc canh tay duoc kiem tra rieng: python tools/sync_joint_limits.py --check
RobotDelta_Params;
fw = fullfile(rd_root(),'firmware','Firmware NMPC cho Robot Delta','App');
if ~isfolder(fw)
    report = struct('skipped',true);
    disp('test_firmware_match: khong co thu muc firmware (goi chi gom mo phong) -> bo qua.'); return;
end
cfg = fileread(fullfile(fw,'systemConfig.h'));
nmpc = fileread(fullfile(fw,'XX_nmpc.cpp'));
dh = fileread(fullfile(fw,'Libs','DeltaNMPC.h'));
dc = fileread(fullfile(fw,'Libs','DeltaNMPC.cpp'));
names = {};

% --- Dong co, encoder, phat STEP, giam sat ---
def = @(n) num(cfg,['#define\s+' n '\s+(-?[\d.]+)'],n);
check(def('ENC_COUNTS_PER_MOTOR_REV'),4*Motor.encoder_ppr,0,'encoder dem/vong dong co');
check(def('ENC_GEAR_RATIO'),Motor.gear,0,'ti so hop so');
check(def('MOTOR_STEPS_PER_REV'),Motor.steps_rev*Motor.microstep,0,'xung/vong dong co (DIP driver)');
check(def('MOTOR_MAX_HZ'),Motor.step_hz_max,0,'tan so STEP toi da');
check(num(nmpc,'batchWindowUs=(\d+)','batchWindowUs'),round(Nmpc.step_window*1e6),0,'cua so rai lo STEP [us]');
countsPerDeg = 4*Motor.encoder_ppr*Motor.gear/360;
check(def('HOME_FOLLOW_ERROR_COUNTS'),Nmpc.follow_max*countsPerDeg,1e-9,'nguong sai lech bam [CNT]');
% So STEP toi da mot khung: canh len cach nhau >= 1 chu ky o MOTOR_MAX_HZ, xung cao bang nua chu ky,
% xung cuoi xong truoc batchWindowUs (XX_nmpc.cpp: stepPeriodUs, stepHighUs, maxBatchPulses).
formulas = {'stepPeriodUs=(MOTOR_COUNTER_HZ+MOTOR_MAX_HZ-1U)/MOTOR_MAX_HZ', ...
    'stepHighUs=stepPeriodUs-stepPeriodUs/2U', 'maxBatchPulses=(batchWindowUs-stepHighUs-1U)/stepPeriodUs+1U', ...
    'limits.speed=fminf(600*rad,(maxBatchPulses-1U)*stepRad/dt)'};
for k = 1:numel(formulas)
    assert(contains(nmpc,formulas{k}), ...
        'Cong thuc "%s" trong XX_nmpc.cpp da doi: cap nhat Nmpc.omega_max va test nay.', formulas{k});
end
check(def('MOTOR_COUNTER_HZ'),1e6,0,'dem timer 1 MHz (1 tick = 1 us)');
period = ceil(1e6/def('MOTOR_MAX_HZ')); high = period - floor(period/2);
batch = floor((num(nmpc,'batchWindowUs=(\d+)','w') - high - 1)/period) + 1;
fwSpeed = min(600,(batch-1)*360/(def('MOTOR_STEPS_PER_REV')*def('ENC_GEAR_RATIO'))/num(dh,'dt\s*=\s*([\d.]+)f','dt'));
check(fwSpeed,Nmpc.omega_max,1e-9,'toc do canh tay toi da [deg/s]');
names{end+1} = 'STEP/encoder/gear, STEP timing window, speed limit and following limit';

% --- Bai toan NMPC ---
check(num(dh,'horizon\s*=\s*(\d+)','horizon'),Nmpc.N,0,'so buoc du bao N');
check(num(dh,'dt\s*=\s*([\d.]+)f','dt'),Nmpc.Ts,1e-12,'chu ky Ts');
% Lenh cua khung k phat o khung k+1: tham chieu cua bai toan di truoc trang thai lenh ref_lead khung.
check(num(nmpc,'referenceLeadFrames=(\d+)','referenceLeadFrames'),Nmpc.ref_lead,0,'so khung tham chieu di truoc');
assert(contains(nmpc,'moveReference(referenceLeadFrames+k,refs[k])') && ...
    contains(nmpc,'moveReference(sample+referenceLeadFrames+horizon,refs[horizon])'), ...
    'XX_nmpc.cpp phai lap tham chieu tu sample+referenceLeadFrames (nhu ChuanBi).');
check(num(dc,'qWeight=([\d.eE+-]+)f','qWeight'),Nmpc.Wq,1e-6,'trong so goc');
check(num(dc,'vWeight=([\d.eE+-]+)','vWeight'),Nmpc.Wdq,1e-6,'trong so van toc');
check(num(dc,'aWeight=([\d.eE+-]+)f','aWeight'),Nmpc.Wu,1e-6,'trong so gia toc');
check(num(dc,'accLimit=([\d.eE+-]+)f\*rad','accLimit'),Nmpc.acc_max,1e-6,'gia toc toi da [deg/s^2]');
tl = str2double(regexp(dc,'torqueLimit=([\d.]+)f/([\d.]+)f','tokens','once'));
assert(numel(tl)==2,'Khong doc duoc torqueLimit trong DeltaNMPC.cpp');
check(tl(1)/tl(2),Nmpc.tau_max,1e-6,'mo-men toi da [N*m]');
check(num(dc,'brakeAcc=([\d.]+)\*rad','brakeAcc'),Nmpc.brake_acc,1e-6,'gia toc giam toc du phong');
check(num(dc,'excess>([\d.]+)f','excess'),Nmpc.tau_slack_max,1e-6,'muc vuot mo-men chap nhan');
check(num(nmpc,'solverHardLimitUs=(\d+)','solverHardLimitUs'),Nmpc.solve_budget*1e6,1e-9,'han cung thoi gian giai [us]');
assert(num(nmpc,'solverBudgetUs=(\d+)','solverBudgetUs') < Nmpc.solve_budget*1e6, ...
    'Ngan sach anytime cua firmware phai nho hon han cung de con thoi gian tra ket qua.');
check(num(dc,'tilt2Limit=([\d.]+)f','tilt2Limit'),sind(Lim.tilt_rodend)^2,1e-5,'gioi han nghieng bi (sin^2)');
assert(abs(sum(Lim.gamma)-180)<1e-9,'Firmware dung |cos(gamma)| doi xung: Lim.gamma phai la [g, 180-g].');
check(num(dc,'linkCosLimit=([\d.]+)f','linkCosLimit'),cosd(Lim.gamma(1)),1e-5,'gioi han goc tay-thanh (cos)');
names{end+1} = 'NMPC horizon, reference lead, weights, acceleration/torque/braking limits, workspace limits';

% --- Mo hinh dong luc hoc rut gon va hinh hoc (chan CAD, F - b; ez thang dung) ---
tq = str2double(regexp(dc,['out\[i\]=\(([\d.]+)f\+([\d.]+)f\)\*a\[i\]-gravity\*([\d.]+)f\*k\.cosine\[i\]' ...
    '\s*\+([\d.]+)f\*k\.diagonal'],'tokens','once'));
assert(numel(tq)==4,'Khong doc duoc bieu thuc mo-men trong DeltaNMPC.cpp');
check(tq(1),Dyn.phi(1),1e-5,'Ib'); check(tq(2),Motor.J_rotor*Motor.gear^2,1e-5,'quan tinh roto quy doi');
check(tq(3),Dyn.phi(2),1e-5,'mr'); check(tq(4),Dyn.phi(3),1e-5,'mp');
base = vec(dc,'base\[3\]=\{(.*?)\};','base'); horiz = vec(dc,'horizontal\[3\]=\{(.*?)\};','horizontal');
for i = 1:3
    fb = G.F(i,:) - G.b(i,:);
    assert(all(abs(base(i,:)-fb) <= 1e-9) && abs(fb(3)) < 1e-6, ...
        'Chan %d: F-b firmware %s khac CAD %s', i, mat2str(base(i,:)), mat2str(fb,10));
    assert(all(abs(horiz(i,:)-G.e1(i,:)) <= 1e-8), 'Chan %d: e1 firmware khac CAD', i);
    assert(norm(G.ez(i,:)-[0 0 1]) < 1e-9, 'Chan %d: firmware gia su ez thang dung', i);
end
check(num(dc,'arm=([\d.]+)f','arm'),G.La(1),1e-8,'La'); assert(max(G.La)-min(G.La)<1e-9,'Firmware dung 1 La chung');
check(num(dc,'rod=([\d.]+)f','rod'),mean(G.Lr),1e-6,'Lr'); assert(max(G.Lr)-min(G.Lr)<1e-6,'Firmware dung 1 Lr chung');
names{end+1} = 'reduced dynamics parameters and CAD geometry (F-b, e1, La, Lr)';

% --- Di toi diem (lenh y) va dieu kien ARRIVED ---
check(num(dc,'duration=([\d.]+);','duration'),PointMove.move_time,1e-12,'thoi gian quy dao diem [s]');
check(num(nmpc,'d2<=([\d.]+)f\*','pos_tol'),PointMove.pos_tol,1e-9,'sai so TCP den dich [m]');
check(num(nmpc,'x\.v\[j\]\)<=([\d.]+)f\*rad','speed_tol'),PointMove.speed_tol,1e-9,'toc do dung yen [deg/s]');
check(num(nmpc,'arrived=dwell>=(\d+)','dwell')*Nmpc.Ts,PointMove.dwell,1e-9,'thoi gian on dinh [s]');
check(num(nmpc,'approachFrames=(\d+)','approachFrames')*Nmpc.Ts,PointMove.move_time,1e-9,'doan vao bang khop [s]');
check(num(nmpc,'settleFrames=(\d+)','settleFrames')*Nmpc.Ts,PointMove.settle_timeout,1e-9,'han cho sau quy dao [s]');
assert(contains(nmpc,'bool settled=sample>=moveFrames;') && contains(nmpc,'timeout=sample>=moveFrames+settleFrames'), ...
    'XX_nmpc.cpp: xet den dich tu cuoi tham chieu (moveFrames), het han sau settleFrames.');
names{end+1} = 'point move duration and ARRIVED/TIMEOUT conditions';

% --- Duong tron va gap-dat (lenh q1/q2): firmware chep tay Traj (lib/RobotDelta_Traj.m) ---
tok = regexp(dh,'pathCentre\[3\]\s*=\s*\{([^}]*)\}','tokens','once');
assert(~isempty(tok),'Khong doc duoc pathCentre trong DeltaNMPC.h');
pc = str2double(regexp(tok{1},'-?[\d.]+(?:[eE][-+]?\d+)?','match'));
assert(numel(pc)==3,'pathCentre phai co 3 so');
for k = 1:3, check(pc(k),Traj.centre(k),1e-9,sprintf('tam quy dao (%d)',k)); end
check(num(dh,'pathRadius\s*=\s*([\d.]+)f','pathRadius'),Traj.radius,1e-9,'ban kinh duong tron [m]');
check(num(dh,'pathPeriod\s*=\s*([\d.]+)f','pathPeriod'),Traj.period,1e-9,'chu ky quy dao [s]');
check(num(dh,'pathRamp\s*=\s*([\d.]+)f','pathRamp'),Traj.t_ramp,1e-9,'thoi gian vao/ra quy dao [s]');
dx = num(dh,'pickOffsetX\s*=\s*([\d.]+)f','pickOffsetX'); dz = num(dh,'pickOffsetZ\s*=\s*(-?[\d.]+)f','pickOffsetZ');
check(norm(Traj.pA - (Traj.centre + [-dx 0 dz])),0,0,'diem A = centre + [-pickOffsetX 0 pickOffsetZ]');
check(norm(Traj.pB - (Traj.centre + [dx 0 dz])),0,0,'diem B = centre + [pickOffsetX 0 pickOffsetZ]');
check(num(dh,'pickLift\s*=\s*([\d.]+)f','pickLift'),Traj.lift,1e-9,'do nhac gap-dat [m]');
names{end+1} = 'circle and pick-place path shape (centre, radius, period, ramp, A/B, lift)';

% --- Ve chu UET (lenh q3): DrawPath.h sinh tu Draw qua tools/export_draw_path.m, khong chep tay ---
want = export_draw_path('text');
have = fileread(fullfile(fw,'Libs','DrawPath.h'));
assert(strcmp(strrep(have,sprintf('\r'),''), want), ...
    'DrawPath.h khong khop Draw / RobotDelta_DrawPath: chay export_draw_path (va export_path_table) roi build lai');
assert(contains(dh,'#include "DrawPath.h"') && contains(dh,'Draw = 3'), 'DeltaNMPC.h phai dung DrawPath.h cho Path::Draw');
names{end+1} = 'UET drawing table (DrawPath.h generated from Draw)';

% --- Luoi cham hieu chuan (lenh q5): CalibPath.h sinh tu Calib qua tools/export_draw_path.m, khong chep tay ---
want = export_draw_path('text', 'calib');
have = fileread(fullfile(fw,'Libs','CalibPath.h'));
assert(strcmp(strrep(have,sprintf('\r'),''), want), ...
    'CalibPath.h khong khop Calib / RobotDelta_DotPath: chay export_draw_path (va export_path_table) roi build lai');
assert(contains(dh,'#include "CalibPath.h"') && contains(dh,'Calib = 5'), 'DeltaNMPC.h phai dung CalibPath.h cho Path::Calib');
names{end+1} = 'calibration dots table (CalibPath.h generated from Calib)';

% --- Gap-tha hai diem tu nhap (lenh q4, NMPC_CMD v10) = Traj.mode 6: cung nua chu ky voi q2 (pickHalf /
% nuaGapDat); hinh dang so tai cac mau cua path_table.h trong nmpc_test.cpp, o day chi kiem tra ten va mac dinh ---
assert(contains(dh,'PickPlaceAB = 4') && contains(dh,'pickDefault'), 'DeltaNMPC.h phai co Path::PickPlaceAB = 4 va pickDefault');
tr = fileread(fullfile(rd_root(),'lib','RobotDelta_Traj.m'));
assert(contains(tr,'case 6') && contains(tr,'function q = nuaGapDat'), 'RobotDelta_Traj.m phai co mode 6 (q4) dung nuaGapDat');
assert(contains(fileread(fullfile(fw,'..','tests','path_table.h')),'pickSample'), ...
    'path_table.h chua co mau q4: chay export_path_table');
names{end+1} = 'q4 pick-place between entered points (Path::PickPlaceAB = Traj.mode 6, default = q2 points)';

report.passed = numel(names); report.checks = names; disp(report);
end

function v = num(text,pattern,label)
t = regexp(text,pattern,'tokens','once');
assert(~isempty(t),'Khong tim thay "%s" trong ma nguon firmware (mau %s).',label,pattern);
v = str2double(t{1});
end

function M = vec(text,pattern,label)
t = regexp(text,pattern,'tokens','once');
assert(~isempty(t),'Khong tim thay %s trong DeltaNMPC.cpp',label);
v = str2double(regexp(t{1},'-?[\d.]+(?:[eE][-+]?\d+)?','match'));
assert(numel(v)==9,'%s phai co 3x3 so',label);
M = reshape(v,3,3).';
end

function check(fwValue,simValue,relTol,label)
% Sai so TUONG DOI (relTol = 0: phai bang nhau). Firmware ghi so float32 bang chu so thap phan.
ok = abs(fwValue-simValue) <= relTol*abs(simValue) + 1e-12;
assert(ok,'Firmware va mo phong lech o "%s": firmware %.10g, mo phong %.10g.',label,fwValue,simValue);
end
