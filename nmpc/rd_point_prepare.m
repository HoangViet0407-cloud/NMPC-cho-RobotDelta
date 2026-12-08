function [Traj, PointMove, check] = rd_point_prepare(target_mm, move_time, options)
%RD_POINT_PREPARE  Quy dao diem dau -> A, kiem tra TRUOC khi mo phong.
% Mac dinh GIONG firmware Firmware NMPC cho Robot Delta (lenh y): bat dau tai HOME o CTHT (goc tay = gioi han tren
% Lim.theta(:,1), vd 14/14/14 deg), noi suy bac 5 trong KHONG GIAN KHOP trong move_time (firmware: 2 s).
% options.start   : 'ctht' (mac dinh) | 'home' (G.home, cach cu) | [x y z] mm (vd diem dich luot truoc)
% options.profile : 'joint' (mac dinh, nhu firmware) | 'cartesian' (cycloid duong thang, cach cu)
% Toa do dau vao mm. Chi dung hinh hoc/gioi han MO PHONG hien tai.
% Kiem tra lay mau 5 ms (hoac Ts/2 neu nho hon), KHONG chung minh mien lien tuc.
if nargin < 3, options = struct(); end
validateattributes(target_mm,{'numeric'},{'real','finite','vector','numel',3});
validateattributes(move_time,{'numeric'},{'real','finite','scalar','>=',0.05,'<=',60});
RobotDelta_Params;
[Nmpc, Lim] = rd_nmpc_assert_config();
names = {'pos_tol_mm','speed_tol_deg_s','dwell_s','settle_timeout_s','stop_on_arrival','start','profile'};
defaults = {PointMove.pos_tol*1e3,PointMove.speed_tol,PointMove.dwell,PointMove.settle_timeout,true,'ctht','joint'};
for k = 1:numel(names)
    if ~isfield(options,names{k}), options.(names{k}) = defaults{k}; end
end
for k = 1:4
    validateattributes(options.(names{k}),{'numeric'},{'real','finite','scalar','positive'});
end
validateattributes(options.stop_on_arrival,{'logical'},{'scalar'});
assert(options.settle_timeout_s > options.dwell_s+Nmpc.Ts, ...
    'RobotDelta:PointOptions','settle_timeout_s phai lon hon dwell_s + Ts.');
profile = validatestring(options.profile,{'joint','cartesian'});
target = reshape(double(target_mm),1,3)/1e3;

% Diem dau: HOME tai CTHT cua firmware, G.home cua mo phong cu, hoac mot diem TCP cho truoc.
[lo,hi] = rd_theta_bounds(Lim.theta);
if isnumeric(options.start)
    validateattributes(options.start,{'numeric'},{'real','finite','vector','numel',3});
    startTCP = reshape(double(options.start),1,3)/1e3; startLabel = 'Diem dau';
else
    switch validatestring(options.start,{'ctht','home'})
        case 'ctht', startTCP = reshape(RobotDelta_FK(lo,G),1,3); startLabel = 'HOME (CTHT)';
        case 'home', startTCP = G.home; startLabel = 'HOME (G.home)';
    end
end
checkPose(startTCP,startLabel,G,lo,hi);
checkPose(target,'Diem dich',G,lo,hi);
Traj.home = startTCP;
if strcmp(profile,'joint')
    Traj.mode = 4;
    Traj.qA = reshape(RobotDelta_IK(startTCP,G),1,3);
    Traj.qB = reshape(RobotDelta_IK(target,G),1,3);
    Traj.joint_T = double(move_time);
else
    Traj.mode = 3;
    Traj.wp = target; Traj.wp_T = double(move_time); Traj.wp_dwell = 0;
end
PointMove.enabled = true; PointMove.target = target;
PointMove.move_time = double(move_time); PointMove.sample_time = Nmpc.Ts;
PointMove.pos_tol = options.pos_tol_mm/1e3; PointMove.speed_tol = options.speed_tol_deg_s;
PointMove.dwell = options.dwell_s; PointMove.settle_timeout = options.settle_timeout_s;
PointMove.stop_on_arrival = options.stop_on_arrival;

% Khong chap nhan IK bao hoa hoac nhanh FK khong trung voi toa do yeu cau.
dt = min(0.005,Nmpc.Ts/2);
times = unique([0:dt:move_time move_time]);
check.samples = numel(times); check.max_speed_deg_s = 0; check.max_acc_deg_s2 = 0;
for k = 1:numel(times)
    t = times(k); p = RobotDelta_Traj(t,Traj);
    checkPose(p,sprintf('Duong di t=%.3f s',t),G,lo,hi);
    [q,dq,ddq] = RobotDelta_IKd(t,Traj,G);
    x = [q;dq]*pi/180; u = ddq*pi/180;
    xn = [x(1:3)+Nmpc.Ts*x(4:6)+0.5*Nmpc.Ts^2*u; x(4:6)+Nmpc.Ts*u];
    [ok,reason] = rd_nmpc_validate([x xn],u,G,Dyn,Motor,Lim,Nmpc);
    if ~ok
        error('RobotDelta:PointPath', ...
            ['Duong di khong dat kiem tra tai t=%.3f s (ma %d: 5=goc/toc do/gia toc, ' ...
            '6=hinh hoc/ky di, 7=mo-men). Chon diem khac hoac tang thoi gian di chuyen.'],t,reason);
    end
    check.max_speed_deg_s = max(check.max_speed_deg_s,max(abs(dq)));
    check.max_acc_deg_s2 = max(check.max_acc_deg_s2,max(abs(ddq)));
end
check.start_mm = startTCP*1e3; check.target_mm = target_mm(:)';
check.start_label = startLabel; check.profile = profile;
check.sample_interval_s = dt;
end

function checkPose(p,label,G,lo,hi)
[q,ikOK] = RobotDelta_IK(p,G);
if ~all(ikOK) || any(~isfinite(q))
    error('RobotDelta:PointUnreachable','%s ngoai mien IK: [%.3f %.3f %.3f] mm.', ...
        label,p(1)*1e3,p(2)*1e3,p(3)*1e3);
end
[pf,fkOK] = RobotDelta_FK(q,G);
if ~fkOK || norm(pf(:)-p(:)) > 1e-6
    error('RobotDelta:PointBranch','%s khong khop nhanh lap rap FK/IK.',label);
end
tol = 1e-6;   % [deg] HOME o CTHT nam DUNG tren gioi han tren; FK/IK lam tron ~1e-12
i = find(q < lo-tol | q > hi+tol,1);
if ~isempty(i)
    error('RobotDelta:PointJointLimits', ...
        '%s: goc truc %d = %.3f deg ngoai [%.3f, %.3f] deg. Chon lai diem/tu the bat dau.', ...
        label,i,q(i),lo(i),hi(i));
end
end
