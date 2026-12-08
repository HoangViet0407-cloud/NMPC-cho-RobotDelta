function report = test_draw_simscape()
%TEST_DRAW_SIMSCAPE  Ve bang but tren robot Simscape day du voi NMPC (acados), nhu firmware Firmware NMPC cho Robot Delta:
% chu UET (Traj.mode 5, lenh q3) quanh Draw.origin va luoi cham hieu chuan (Traj.mode 7, lenh q5, NMPC_CMD v11)
% quanh Calib.origin. TCP bam tham chieu cung thoi diem, dac biet khi but cham giay (z = 0 so voi tam), khong
% du phong / FAULT, mo-men duoi gioi han, ket thuc dung yen tren tam.
% Can solver da build (RobotDelta_NMPC_build(true)) va models/RobotDelta_NMPC.slx. Mo phong ~37 s va ~53 s (vai
% phut moi luot). Kiem tra nghiem so thoi gian giai acados DO THAT voi ngan sach 8 ms: may ban co the lam hong
% gia, chay lai khi may ranh.
RobotDelta_Params;
cases = {5, 've chu', 'draw_seg', 'draw_origin', Draw.lift
         7, 'luoi cham', 'calib_seg', 'calib_origin', Calib.lift};
for c = 1:size(cases, 1)
    [mode, name, segField, originField, lift] = cases{c, :};
    Tj = Traj; Tj.mode = mode;
    S = Tj.(segField); o = Tj.(originField);
    T = S(end,13) + S(end,14);
    R = nmpc_simscape(Tj, T + 0.5, 've', false);
    % Mau but cham giay: z tham chieu bang z cua tam (sai lech do cao duoi 1 um)
    zr = zeros(numel(R.t),1);
    for i = 1:numel(R.t), p = RobotDelta_Traj(R.t(i), Tj); zr(i) = p(3); end
    down = abs(zr - o(3)) < 1e-6;
    rest = R.t >= T + 0.05;
    r = struct();
    r.duration_s = T;
    r.tcp_rms_mm = rms(R.e_tcp)*1e3; r.tcp_max_mm = max(R.e_tcp)*1e3;
    r.pen_down_max_mm = max(R.e_tcp(down))*1e3; r.pen_down_samples = nnz(down);
    r.torque_max_Nm = max(abs(R.torque(:))); r.solver_mean_max_ms = [mean(R.tgian) max(R.tgian)]*1e3;
    r.end_error_mm = norm(R.tcp(end,:) - (o + [0 0 lift]))*1e3;
    r.end_drift_deg = max(abs(R.theta(rest,:) - R.theta(end,:)), [], 'all');
    assert(nnz(R.guard(:,1) ~= 0) == 0, '%s: co mau giam toc du phong / FAULT', name);
    assert(r.pen_down_samples > 100, '%s: khong co mau nao but cham giay', name);
    assert(r.tcp_max_mm < 0.1, '%s: sai so TCP so voi tham chieu cung thoi diem %.3f mm', name, r.tcp_max_mm);
    assert(r.torque_max_Nm < Nmpc.tau_max, '%s: mo-men %.3f N*m', name, r.torque_max_Nm);
    assert(r.end_error_mm < 0.01 && r.end_drift_deg < 1e-3, '%s: chua dung yen tren tam (%.4f mm, troi %.5f deg)', ...
        name, r.end_error_mm, r.end_drift_deg);
    if mode == 5, report.draw = r; else, report.calib = r; end
    disp(r);
end
report.passed = 2;
end
