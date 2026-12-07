function R = nmpc_move_point(target_mm, move_time, varargin)
%NMPC_MOVE_POINT  Chon diem TCP (mm), chay Simscape GIONG lenh y cua firmware va xac nhan da den.
%   nmpc_move_point                         hop nhap X/Y/Z (mm) va thoi gian (s)
%   R = nmpc_move_point([-18 -40 -380], 2)   HOME (CTHT) -> A trong 2 s, cho on dinh
%   R = nmpc_move_point([-18 -40 -400], 2, 'start',[-18 -40 -380])   luot noi tiep nhu tren robot
%   R = nmpc_move_point([30 0 -420], 2, 'plot',false,'show_model',false)
%   ... 'start','ctht'|'home'|[x y z]      diem dau: HOME tai CTHT (mac dinh), G.home (cu), TCP mm
%   ... 'profile','joint'|'cartesian'      bac 5 theo khop nhu firmware (mac dinh) | cycloid thang (cu)
%   ... 'pos_tol_mm',0.5,'speed_tol_deg_s',0.5,'dwell_s',0.2,'settle_timeout_s',3
%   ... 'stop_on_arrival',false             tiep tuc NMPC giu A den het StopTime
% Moi lan goi la MOT lan mo phong moi tu diem dau, KHONG noi tiep trang thai luot cu.
% KHONG dieu khien STM32/robot that. Mo project RobotDelta truoc khi goi.
rd_addpath();
RobotDelta_Params;
if nargin < 2 || isempty(move_time), move_time = 2; end
p = inputParser;
p.addParameter('pos_tol_mm',PointMove.pos_tol*1e3);
p.addParameter('speed_tol_deg_s',PointMove.speed_tol);
p.addParameter('dwell_s',PointMove.dwell);
p.addParameter('settle_timeout_s',PointMove.settle_timeout);
p.addParameter('stop_on_arrival',true,@(x)islogical(x)&&isscalar(x));
p.addParameter('plot',true,@(x)islogical(x)&&isscalar(x));
p.addParameter('show_model',true,@(x)islogical(x)&&isscalar(x));
p.addParameter('start','ctht');
p.addParameter('profile','joint');
p.parse(varargin{:}); opt = p.Results;
if nargin < 1 || isempty(target_mm)
    if isnumeric(opt.start), def = reshape(opt.start,1,3);
    elseif strcmpi(opt.start,'home'), def = G.home*1e3 + [30 0 10];
    else, def = round(RobotDelta_FK(Lim.theta(:,1),G).'*1e3) + [0 0 -17];   % ~ -18,-40,-380 nhu robot
    end
    answer = inputdlg({'X [mm]','Y [mm]','Z [mm] (duoi de: am)', ...
        'Thoi gian di chuyen [s]'},'NMPC: diem dau -> diem A (chi mo phong)',[1 55], ...
        {num2str(def(1)),num2str(def(2)),num2str(def(3),'%.3f'),num2str(move_time)});
    if isempty(answer), R = struct('cancelled',true); return; end
    target_mm = cellfun(@str2double,answer(1:3)); move_time = str2double(answer{4});
end
[Traj, PointMove, precheck] = rd_point_prepare(target_mm,move_time,opt);
fprintf('\nNMPC point (%s, %s): [%.3f %.3f %.3f] -> A [%.3f %.3f %.3f] mm\n', ...
    precheck.start_label,precheck.profile,precheck.start_mm,precheck.target_mm);
fprintf('Precheck: %d samples, move %.3f s, tolerance %.3f mm / %.3f deg/s, dwell %.3f s\n', ...
    precheck.samples,move_time,opt.pos_tol_mm,opt.speed_tol_deg_s,opt.dwell_s);
mdl = 'RobotDelta_NMPC';
load_system(mdl);
assert(getSimulinkBlockHandle([mdl '/DenDiem']) > 0,'RobotDelta:PointModel', ...
    ['Model dang mo chua co DenDiem. Luu cac chinh sua can giu sang tep rieng, dong va mo lai ' ...
    'models/RobotDelta_NMPC.slx. Neu tep tren dia cung cu, chay build_RobotDelta_NMPC.']);
assert(strcmp(get_param(mdl,'SimulationStatus'),'stopped'),'RobotDelta:PointBusy', ...
    'Hay dung luot mo phong dang chay truoc khi chon diem moi.');
mechanics = 'off';
if opt.show_model, open_system(mdl); mechanics = 'on'; end
in = Simulink.SimulationInput(mdl);
% SimulationInput override chi co hieu luc trong luot nay, khong doi Params/mac dinh gap-dat.
in = in.setVariable('Traj',Traj);
in = in.setVariable('PointMove',PointMove);
in = in.setModelParameter('StopTime',num2str(move_time+PointMove.settle_timeout,17), ...
    'SimMechanicsOpenEditorOnUpdate',mechanics,'ReturnWorkspaceOutputs','on');
out = sim(in);
R.cancelled = false; R.target_mm = reshape(double(target_mm),1,3);
R.precheck = precheck; R.options = opt; R.Traj = Traj; R.PointMove = PointMove;
R.t = out.tcp.Time; R.tcp_mm = rows(out.tcp)*1e3;
R.theta_deg = rows(out.theta_do);
R.monitor_t = out.point_status.Time; monitor = rows(out.point_status);
R.status = monitor(:,1); R.error_mm = monitor(:,2);
R.speed_deg_s = monitor(:,3); R.settled_s = monitor(:,4);
R.solver_time_s = rows(out.nmpc_tgian); R.solver_status = rows(out.nmpc_trangthai);
R.guard = rows(out.nmpc_guard);
% Phat hien override quy dao bi callback/model khac ghi de, tranh bao hoan thanh sai dich.
reference = rows(out.tcp_dat)*1e3;
assert(norm(reference(end,:)-R.target_mm)<1e-5,'RobotDelta:PointReference', ...
    'Tham chieu cuoi khong trung diem da chon. Kiem tra callbacks/Traj cua model.');
R.arrived = R.status(end)==3;
labels = {'OFF','MOVING','SETTLING','ARRIVED','TIMEOUT','FAULT'};
R.result = labels{R.status(end)+1}; R.simulated_end_s = R.t(end);
k = find(R.status==3,1); R.arrival_time_s = NaN;
if ~isempty(k), R.arrival_time_s = R.monitor_t(k); end
fprintf('%s at %.3f s: TCP [%.3f %.3f %.3f] mm | error %.6f mm | speed %.6f deg/s\n', ...
    R.result,R.simulated_end_s,R.tcp_mm(end,:),R.error_mm(end),R.speed_deg_s(end));
L = rd_local(); folder = fullfile(char(L.dataDir), ...
    ['point_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
if ~isfolder(folder), mkdir(folder); end
R.folder = folder;
save(fullfile(folder,'result.mat'),'R');
fprintf('Ket qua: %s\n',fullfile(folder,'result.mat'));
if ~R.arrived, warning('RobotDelta:PointNotArrived','Chua xac nhan den dich: %s.',R.result); end
if opt.plot
    f = figure('Name',['NMPC point - ' R.result],'Position',[80 80 1080 650]);
    subplot(2,2,[1 3]); plot3(R.tcp_mm(:,1),R.tcp_mm(:,2),R.tcp_mm(:,3),'b-'); hold on;
    plot3(R.target_mm(1),R.target_mm(2),R.target_mm(3),'rx','MarkerSize',12,'LineWidth',2);
    plot3(R.tcp_mm(1,1),R.tcp_mm(1,2),R.tcp_mm(1,3),'ko');
    grid on; axis equal; xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]');
    legend('TCP Simscape','Diem A','HOME','Location','best'); title(R.result);
    subplot(2,2,2); plot(R.monitor_t,R.error_mm); hold on; yline(opt.pos_tol_mm,'r--');
    grid on; ylabel('Sai so den A [mm]'); xlabel('t [s]');
    subplot(2,2,4); plot(R.monitor_t,R.speed_deg_s); hold on; yline(opt.speed_tol_deg_s,'r--');
    grid on; ylabel('max |dq do| [deg/s]'); xlabel('t [s]');
    exportgraphics(f,fullfile(folder,'point_result.png'));
end
end

function d = rows(ts)
% Timeseries vector duoc Simulink luu NxC hoac Cx1xN.
d = ts.Data;
if ndims(d)==3, d = reshape(permute(d,[3 1 2]),numel(ts.Time),[]);
else, d = reshape(d,numel(ts.Time),[]); end
end
