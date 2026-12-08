function report = test_path_simscape()
%TEST_PATH_SIMSCAPE  Duong tron va gap-dat voi so chu ky huu han nhu firmware Firmware NMPC cho Robot Delta (lenh q1/q2 +
% x<N>, NMPC_CMD v7; tam Traj.centre o z = -420 mm tu v9) va gap-dat giua hai diem tu nhap khac do cao (lenh q4,
% Traj.mode 6, v10: cap diem cua export_path_table) tren robot Simscape day du voi NMPC (acados): TCP bam
% tham chieu cung thoi diem,
% khong du phong / FAULT, mo-men duoi gioi han, ket thuc dung yen tai diem cuoi (tam / A).
% Can solver da build (RobotDelta_NMPC_build(true)) va models/RobotDelta_NMPC.slx.
RobotDelta_Params;
names = {'duong tron', 'gap-dat', 'gap-dat hai diem (q4)'};
q4A = [-0.04 0.03 -0.44]; q4B = [0.05 -0.02 -0.41];      % nhu export_path_table: B cao hon A 30 mm
ends = {Traj.centre, Traj.pA, q4A};
for k = 1:3
    mode = k + 3*(k == 3);                               % 1, 2, 6
    Tj = Traj; Tj.mode = mode; Tj.cycles = 2;
    if mode == 6, Tj.pA = q4A; Tj.pB = q4B; Tj.lift = 0.03; Tj.period = 2.4; end
    T = Tj.cycles*Tj.period + (mode == 1)*2*Tj.t_ramp + (mode == 2)*Tj.t_ramp;   % 6 s, 5 s, 4,8 s
    R = nmpc_simscape(Tj, T + 0.5, 've', false);
    % Sau khi quy dao ket thuc (cho 50 ms): goc khop dung yen quanh tu the cuoi. Khong lay sai phan
    % giua hai mau log sat nhau (buoc bien thien cua Simscape khuech dai nhieu so thanh "toc do").
    rest = R.t >= T + 0.05;
    drift = max(abs(R.theta(rest,:) - R.theta(end,:)), [], 'all');   % [deg]
    r.name = names{k}; r.duration_s = T;
    r.tcp_rms_mm = rms(R.e_tcp)*1e3; r.tcp_max_mm = max(R.e_tcp)*1e3;
    r.torque_max_Nm = max(abs(R.torque(:))); r.solver_mean_max_ms = [mean(R.tgian) max(R.tgian)]*1e3;
    r.end_error_mm = norm(R.tcp(end,:) - ends{k})*1e3; r.end_drift_deg = drift;
    assert(nnz(R.guard(:,1) ~= 0) == 0, '%s: co mau giam toc du phong / FAULT', names{k});
    assert(r.tcp_max_mm < 0.1, '%s: sai so TCP so voi tham chieu cung thoi diem %.3f mm', names{k}, r.tcp_max_mm);
    assert(r.torque_max_Nm < Nmpc.tau_max, '%s: mo-men %.3f N*m', names{k}, r.torque_max_Nm);
    assert(r.end_error_mm < 0.01 && drift < 1e-3, '%s: chua dung yen tai diem cuoi (%.4f mm, troi %.5f deg)', ...
        names{k}, r.end_error_mm, drift);
    report.path(k) = r; %#ok<AGROW>
end
report.passed = 3;
disp(report.path(1)); disp(report.path(2)); disp(report.path(3));
end
