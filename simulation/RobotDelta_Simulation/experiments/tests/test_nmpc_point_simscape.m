function report = test_nmpc_point_simscape()
%TEST_NMPC_POINT_SIMSCAPE  Tich hop point mode (giong lenh y cua firmware) + che do cu. Khong noi phan cung.
% Mac dinh: HOME tai CTHT, noi suy bac 5 theo khop, NMPC lap ke hoach tren trang thai lenh,
% lenh toi driver tre 1 khung (nhu firmware NMPC_CMD v2).
R = nmpc_move_point([30 0 -420],2,'plot',true,'show_model',false);
assert(R.arrived && R.arrival_time_s >= 2.2-1e-9);
assert(R.error_mm(end)<=0.5 && R.speed_deg_s(end)<=0.5);
assert(norm(R.tcp_mm(1,:)-R.precheck.start_mm)<0.01);
assert(R.simulated_end_s<5 && max(R.status)==3);
report.point = brief(R);

R = nmpc_move_point([-25 20 -440],1.5,'plot',false,'show_model',false);
assert(R.arrived && R.arrival_time_s>=1.7-1e-9 && R.simulated_end_s<4.5);
assert(norm(R.tcp_mm(1,:)-R.precheck.start_mm)<0.01);
report.second_point = brief(R);

RobotDelta_Params;
R = nmpc_move_point(G.home*1e3,0.1,'plot',false,'show_model',false,'start','home', ...
    'dwell_s',0.05,'settle_timeout_s',0.3,'stop_on_arrival',false);
assert(R.arrived && R.arrival_time_s>=0.15-1e-9 && abs(R.simulated_end_s-0.4)<1e-9);
report.hold = brief(R);

% Cach cu (G.home + cycloid Descartes) van chay duoc de doi chieu ket qua lich su.
R = nmpc_move_point([30 0 -420],2,'plot',false,'show_model',false,'start','home','profile','cartesian');
assert(R.arrived && R.arrival_time_s>=2.2-1e-9 && norm(R.tcp_mm(1,:)-G.home*1e3)<0.01);
report.legacy_cartesian = brief(R);

% Chuoi lenh da chay tren robot ngay 27/11/2026 (log PuTTY): HOME -> -380 -> -400 -> -450 -> -380 mm.
% Robot bao ARRIVED sau 220 / 220 / 223 / 239 khung (2,20 / 2,20 / 2,23 / 2,39 s).
chain = [-18 -40 -380; -18 -40 -400; -18 -40 -450; -18 -40 -380];
robotArrival = [2.20 2.20 2.23 2.39];
start = 'ctht';
for k = 1:size(chain,1)
    R = nmpc_move_point(chain(k,:),2,'plot',false,'show_model',false,'start',start);
    assert(R.arrived && R.arrival_time_s>=2.2-1e-9 && R.error_mm(end)<=0.5);
    assert(~any(R.guard(:,2)==8));   % sai lech bam khong vuot 1.8 deg
    b = brief(R); b.robot_arrival_s = robotArrival(k);
    report.robot_chain(k) = b; %#ok<AGROW>
    start = chain(k,:);
end

% SimInput overrides cua point mode khong duoc ro sang lan Run che do cu.
RobotDelta_Params;
in=Simulink.SimulationInput('RobotDelta_NMPC');
in=in.setVariable('Traj',Traj); in=in.setVariable('PointMove',PointMove);
in=in.setModelParameter('StopTime','0.4','SimMechanicsOpenEditorOnUpdate','off');
out=sim(in);
assert(all(out.point_status.Data(:)==0) && abs(out.tcp.Time(end)-0.4)<1e-9);
report.legacy_mode_passed=true;
report.passed=9;
disp(report);
end

function b=brief(R)
b.target_mm=R.target_mm; b.start_mm=R.precheck.start_mm; b.arrived=R.arrived; b.arrival_time_s=R.arrival_time_s;
b.simulated_end_s=R.simulated_end_s; b.final_error_mm=R.error_mm(end);
b.final_speed_deg_s=R.speed_deg_s(end); b.folder=R.folder;
b.fallback_samples=nnz(R.guard(:,1)==1);
b.max_speed_deg_s=R.precheck.max_speed_deg_s;
end
