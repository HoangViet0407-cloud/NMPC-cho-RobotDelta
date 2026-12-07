function R = nmpc_sim(TrajIn, T, varargin)
%NMPC_SIM  Mo phong vong kin NMPC trong MATLAB (driver ly tuong bam lenh vi tri).
%   R = nmpc_sim()                       quy dao trong RobotDelta_Params, 2 chu ky
%   R = nmpc_sim(Traj, T, 'tau_max', 0.5) doi gioi han mo-men khi chay (khong can build lai)
%   Ket qua: sai so bam TCP, mo-men du bao, thoi gian giai moi chu ky.
%   Doi tuong: x(k+1) = tich phan chinh xac dx = [dq; u] trong Ts (driver vong kin bam lenh).

RobotDelta_Params;                               % G, Dyn, Nmpc, Motor (+ Traj mac dinh)
if nargin >= 1 && ~isempty(TrajIn), Traj = TrajIn; end
if nargin < 2 || isempty(T), T = Traj.t_ramp + 2*Traj.period; end
o = inputParser; o.addParameter('tau_max', Nmpc.tau_max); o.addParameter('solver', []);
o.addParameter('tilt_max', Lim.tilt_rodend); o.addParameter('gamma_lim', Lim.gamma);
o.addParameter('fault_steps', []); % tiem loi solver co chu dich de kiem tra du phong
o.addParameter('ve', true); o.parse(varargin{:}); o = o.Results;
S = o.solver; if isempty(S), S = RobotDelta_NMPC_build(); end
N = Nmpc.N; Ts = Nmpc.Ts; d2r = pi/180;
Nmpc.tau_max = o.tau_max; Lim.tilt_rodend = o.tilt_max; Lim.gamma = o.gamma_lim;
% h = [tau(3); h_tilt2(3); c_gamma(3)] (rd_workspace_sym.m). Cac gia tri nay phai KHOP voi gia tri
% da dung luc build S (tau_max, tilt_max, gamma_lim trong RobotDelta_NMPC_build), neu khong se ghi
% de rang buoc that su cua S bang gia tri sai.
tilt_lim2 = (G.Lr(:).*sin(o.tilt_max*d2r)).^2;
gam_lo = cos(o.gamma_lim(2)*d2r); gam_hi = cos(o.gamma_lim(1)*d2r);
lh = [-o.tau_max*[1;1;1]; -1e3*[1;1;1]; gam_lo*[1;1;1]];
uh = [ o.tau_max*[1;1;1];  tilt_lim2;    gam_hi*[1;1;1]];
for j = 0:N-1
    S.set('constr_lh', lh, j); S.set('constr_uh', uh, j);
end
S.set('constr_lh', lh(4:9), N); S.set('constr_uh', uh(4:9), N);

K = round(T/Ts);
x = [RobotDelta_IKd(0, Traj, G)*d2r; 0; 0; 0];
R.t = (0:K-1)'*Ts; R.q = zeros(K,3); R.qr = R.q; R.tau = R.q; R.e_tcp = zeros(K,1); R.tcp = zeros(K,3);
R.t_giai = zeros(K,1); R.status = zeros(K,1);
R.t_vong = zeros(K,1); R.qp_iter = zeros(K,1); R.guard = zeros(K,6); R.gate_status=zeros(K,1);
Uw = zeros(3,N);
for k = 1:K
    cycleStart = tic;
    t = R.t(k);
    for j = 0:N
        [th, dth, ddth] = RobotDelta_IKd(t + j*Ts, Traj, G);
        if j < N, S.set('cost_y_ref', [th; dth; ddth]*d2r, j);
        else,     S.set('cost_y_ref_e', [th; dth]*d2r); end
    end
    S.set('constr_x0', x);
    S.set('init_x', rd_nmpc_rollout(x,Uw,Ts)); S.set('init_u',Uw);
    S.solve();
    R.status(k) = S.get('status');
    R.t_giai(k) = S.get('time_tot');
    qi = S.get('qp_iter_all'); R.qp_iter(k) = max(qi(:));
    X = S.get('x'); U = S.get('u');
    gateStatus = R.status(k);
    if R.qp_iter(k) >= Nmpc.qp_iter_max, gateStatus = 4; end
    if any(k == o.fault_steps), gateStatus = 4; end
    R.gate_status(k)=gateStatus;
    [Usafe,~,gi] = rd_nmpc_guard(x,x,X,U,gateStatus,R.t_giai(k),G,Dyn,Motor,Lim,Nmpc);
    R.guard(k,:) = gi';
    assert(gi(1) ~= 2, 'NMPC: khong co lenh hop le o mau %d (reason=%d). Dung mo phong.',k,gi(2));
    u = Usafe(:,1);
    Uw = [Usafe(:,2:end),Usafe(:,end)];
    R.q(k,:) = x(1:3)'/d2r; R.qr(k,:) = RobotDelta_IKd(t, Traj, G)';
    R.tau(k,:) = rd_dyn_sym(x(1:3), x(4:6), u, G, Dyn.phi)' + Motor.J_rotor*Motor.gear^2*u';
    R.tcp(k,:) = reshape(RobotDelta_FK(R.q(k,:)', G), 1, 3);
    R.e_tcp(k) = norm(R.tcp(k,:)' - reshape(RobotDelta_Traj(t, Traj),3,1));
    x = [x(1:3) + x(4:6)*Ts + u*Ts^2/2; x(4:6) + u*Ts];   % lenh gui xuong driver o chu ky sau
    R.t_vong(k) = toc(cycleStart);
end
M = RobotDelta_Metrics(R.tcp, R.q, G);
R.tilt = M.tilt; R.gamma = M.gamma;
fprintf('NMPC (N = %d, Ts = %g ms, tau_max = %.2f N*m): sai so TCP RMS %.3f mm, max %.3f mm | |tau| max %.3f N*m\n', ...
    N, Ts*1e3, o.tau_max, rms(R.e_tcp)*1e3, max(R.e_tcp)*1e3, max(abs(R.tau(:))));
fprintf('  vung lam viec: nghieng bi mat trau max %.2f deg (gioi han %.1f) | goc canh tay-thanh truyen %.1f..%.1f deg (gioi han %s)\n', ...
    max(R.tilt(:)), o.tilt_max, min(R.gamma(:)), max(R.gamma(:)), mat2str(o.gamma_lim));
fprintf('  thoi gian giai: trung binh %.3f ms, max %.3f ms (may nay) | loi solver: %d chu ky\n', ...
    mean(R.t_giai)*1e3, max(R.t_giai)*1e3, nnz(R.status ~= 0));
fprintf('  Du phong %d/%d | vuot ngan sach solver %d | toan vong MATLAB TB/max %.2f/%.2f ms (khong phai lich real-time)\n', ...
    nnz(R.guard(:,1)==1),K,nnz(R.t_giai>Nmpc.solve_budget),mean(R.t_vong)*1e3,max(R.t_vong)*1e3);
if o.ve
    figure('Name', 'NMPC');
    subplot(4,1,1); plot(R.t, R.qr, '--', R.t, R.q); grid on; ylabel('\theta [deg]'); title('goc tay: dat (--) / NMPC');
    subplot(4,1,2); plot(R.t, R.tau); yline(o.tau_max*[-1 1], 'r:'); grid on; ylabel('\tau [N m]');
    subplot(4,1,3); plot(R.t, R.tilt); yline(o.tilt_max, 'r:'); grid on; ylabel('nghieng bi [deg]');
    subplot(4,1,4); plot(R.t, R.gamma); yline(o.gamma_lim, 'r:'); grid on; ylabel('\gamma [deg]'); xlabel('t [s]');
end
end
