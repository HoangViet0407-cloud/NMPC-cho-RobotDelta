function solver = RobotDelta_NMPC_build(simulink, tau_max, tilt_max, gamma_lim)
%ROBOTDELTA_NMPC_BUILD  Tao bo giai NMPC bang acados (sinh ma C + bien dich).
%   solver = RobotDelta_NMPC_build()        -> AcadosOcpSolver dung trong MATLAB
%   RobotDelta_NMPC_build(true)             -> them S-function cho Simulink
%                                              (work/acados_solver_sfunction_robotdelta.mexw64)
%   RobotDelta_NMPC_build(true, 0.8)        -> gioi han mo-men khac Nmpc.tau_max (thu nghiem)
%   RobotDelta_NMPC_build(true, [], 5)      -> gioi han nghieng bi khac Lim.tilt_rodend [deg] (thu nghiem)
%   RobotDelta_NMPC_build(true, [], [], [60 120])  -> gioi han goc canh tay-thanh truyen [deg] (thu nghiem)
%
%   Bai toan (phuong an A: driver buoc vong kin nhan lenh vi tri):
%     trang thai x = [q; dq] (3 goc tay [rad] + van toc),  dau vao u = ddq [rad/s^2]
%     mo hinh     dx = [dq; u]   (driver bam lenh vi tri)
%     muc tieu    sum ||q - q_r||^2_Wq + ||dq - dq_r||^2_Wdq + ||u - ddq_r||^2_Wu
%     rang buoc   goc tay, van toc, gia toc trong gioi han;
%                 |tau(q,dq,u)| <= tau_max  voi tau tu mo hinh dong luc hoc rd_dyn_sym
%                 (+ quan tinh roto quy doi) -- rang buoc MEM (soft), vi mo-men chi la UOC LUONG
%                 giam nguy co vo nghiem do mo-men; cac rang buoc cung van co the vo nghiem.
%                 vung lam viec Descartes (rd_workspace_sym): goc nghieng bi mat trau
%                 <= Lim.tilt_rodend, goc canh tay - thanh truyen trong Lim.gamma -- rang buoc
%                 CUNG (hard), ca o nut cuoi. Gioi han vat ly van can do/xac nhan.
%   Nghiem RTI phai qua rd_nmpc_guard truoc khi dung; status=0 chua chung minh
%   hoi tu NLP, tinh kha thi de quy hay dap ung deadline tren phan cung.
%   Ma C sinh ra o work/nmpc_c (khong dua len Git). Dich moi 16/10/2026: STM32.
%   Pi chi xu ly anh. Port MCU can cross-compile acados/HPIPM/BLASFEO, quan ly
%   bo nho va do deadline; lenh build nay hien chi tao solver/MEX tren PC.

if nargin < 1, simulink = false; end
% acados checks/uses unquoted build paths; report this before code generation.
assert(isempty(regexp(rd_root(),'\s','once')), 'RobotDelta:NmpcBuildPath', ...
    ['acados khong build duoc trong duong dan co dau cach. ' ...
     'Chuyen TOAN BO thu muc mo phong den duong dan khong co dau cach ' ...
     '(vi du D:/DeltaShare/RobotDelta_Simulation), mo MATLAB moi va build lai.']);
rd_acados();
import casadi.*
RobotDelta_Params;
source.Nmpc = Nmpc; source.Lim = Lim;
P = Nmpc;
if nargin >= 2 && ~isempty(tau_max), P.tau_max = tau_max; end
if nargin >= 3 && ~isempty(tilt_max), Lim.tilt_rodend = tilt_max; end
if nargin >= 4 && ~isempty(gamma_lim), Lim.gamma = gamma_lim; end

q = SX.sym('q', 3); dq = SX.sym('dq', 3); u = SX.sym('u', 3);
[tau0, ~, ~, s] = rd_dyn_sym(q, dq, u, G, Dyn.phi);
tau = tau0 + Motor.J_rotor*Motor.gear^2*u;
[h_tilt2, c_gamma] = rd_workspace_sym(q, s, G);        % vung lam viec Descartes, chi theo q (khong can dq/u)

model = AcadosModel();
model.name = 'robotdelta';
model.x = [q; dq];
model.u = u;
model.f_expl_expr = [dq; u];
model.disc_dyn_expr = [q + P.Ts*dq + 0.5*P.Ts^2*u; dq + P.Ts*u];
h = [tau; h_tilt2; c_gamma];                            % 3 mo-men + 3 nghieng bi + 3 goc canh tay-thanh truyen
model.con_h_expr   = h;
model.con_h_expr_0 = h;
model.con_h_expr_e = [h_tilt2; c_gamma]; % nut cuoi khong co u -> khong gan mo-men

ocp = AcadosOcp();
ocp.model = model;
ocp.name = 'robotdelta';                       % ten co dinh -> S-function acados_solver_sfunction_robotdelta
ocp.code_export_directory = fullfile(rd_root(), 'work', 'nmpc_c');
ocp.json_file = fullfile(rd_root(), 'work', 'robotdelta_ocp.json');

% chi phi LINEAR_LS: y = [x; u]
ocp.cost.cost_type_0 = 'LINEAR_LS'; ocp.cost.cost_type = 'LINEAR_LS'; ocp.cost.cost_type_e = 'LINEAR_LS';
W = diag([P.Wq*[1 1 1], P.Wdq*[1 1 1], P.Wu*[1 1 1]]);
Vx = [eye(6); zeros(3,6)]; Vu = [zeros(6,3); eye(3)];
ocp.cost.Vx_0 = Vx; ocp.cost.Vu_0 = Vu; ocp.cost.W_0 = W; ocp.cost.yref_0 = zeros(9,1);
ocp.cost.Vx = Vx;   ocp.cost.Vu = Vu;   ocp.cost.W = W;     ocp.cost.yref = zeros(9,1);
ocp.cost.Vx_e = eye(6); ocp.cost.W_e = W(1:6,1:6); ocp.cost.yref_e = zeros(6,1);

% rang buoc
d2r = pi/180;
ocp.constraints.x0 = [G.th0(:)*d2r; 0; 0; 0];
ocp.constraints.idxbx = 0:5;
[thetaMin,thetaMax] = rd_theta_bounds(Lim.theta);
ocp.constraints.lbx = [thetaMin; -P.omega_max*ones(3,1)]*d2r;
ocp.constraints.ubx = [thetaMax;  P.omega_max*ones(3,1)]*d2r;
ocp.constraints.idxbx_e = 0:5;
ocp.constraints.lbx_e = ocp.constraints.lbx;
ocp.constraints.ubx_e = ocp.constraints.ubx;
ocp.constraints.idxbu = 0:2;
ocp.constraints.lbu = -P.acc_max*d2r*[1 1 1]';
ocp.constraints.ubu =  P.acc_max*d2r*[1 1 1]';
% h = [tau(3); h_tilt2(3); c_gamma(3)] (xem rd_workspace_sym.m)
tilt_lim2 = (G.Lr(:).*sin(Lim.tilt_rodend*d2r)).^2;     % (Lr_i sin(tilt_max))^2, 1 phia (h_tilt2 >= 0 dung)
gam_lo = cos(Lim.gamma(2)*d2r); gam_hi = cos(Lim.gamma(1)*d2r);   % cos giam theo gamma -> dao thu tu
ocp.constraints.lh = [-P.tau_max*[1 1 1]'; -1e3*[1 1 1]'; gam_lo*[1 1 1]'];
ocp.constraints.uh = [ P.tau_max*[1 1 1]';  tilt_lim2;     gam_hi*[1 1 1]'];
ocp.constraints.lh_0 = ocp.constraints.lh; ocp.constraints.uh_0 = ocp.constraints.uh;
ocp.constraints.lh_e = ocp.constraints.lh(4:9);
ocp.constraints.uh_e = ocp.constraints.uh(4:9);
% Chi mem hoa mo-men. Kiem tra vi pham phi tuyen sau RTI bang rd_nmpc_guard.
ocp.constraints.idxsh = 0:2; ocp.constraints.idxsh_0 = 0:2;
z = 1e6*[1 1 1]'; Z = 1e4*[1 1 1]';   % phat slack, khong bao dam slack luon bang 0
ocp.cost.zl = z; ocp.cost.zu = z; ocp.cost.Zl = Z; ocp.cost.Zu = Z;
ocp.cost.zl_0 = z; ocp.cost.zu_0 = z; ocp.cost.Zl_0 = Z; ocp.cost.Zu_0 = Z;

o = ocp.solver_options;
o.N_horizon = P.N;
o.tf = P.N*P.Ts;
o.nlp_solver_type = 'SQP_RTI';                  % 1 SQP; so vong QP va thoi gian van thay doi
o.qp_solver = 'PARTIAL_CONDENSING_HPIPM';
o.qp_solver_cond_N = 5;
o.hessian_approx = 'GAUSS_NEWTON';
o.integrator_type = 'DISCRETE';                % chuyen trang thai chinh xac, khong can ERK
o.qp_solver_iter_max = P.qp_iter_max;

if simulink
    % vao: x0, tham chieu, Xinit/Uinit | ra: U/X toan tam nhin, status, time_tot
    % chu ky mau = buoc dau cua tam du bao = Nmpc.Ts
    so = AcadosOcpSimulinkOptions();
    for f = string(properties(so.inputs))',  if isnumeric(so.inputs.(f)),  so.inputs.(f) = 0;  end, end
    for f = string(properties(so.outputs))', if isnumeric(so.outputs.(f)), so.outputs.(f) = 0; end, end
    so.inputs.lbx_0 = 1; so.inputs.ubx_0 = 1;
    so.inputs.y_ref_0 = 1; so.inputs.y_ref = 1; so.inputs.y_ref_e = 1;
    so.inputs.x_init = 1; so.inputs.u_init = 1;
    so.outputs.utraj = 1; so.outputs.xtraj = 1;
    so.outputs.solver_status = 1; so.outputs.CPU_time = 1;
    ocp.simulink_opts = so;
end

here = pwd; cleanup = onCleanup(@() cd(here));
cd(fullfile(rd_root(), 'work'));               % acados de file tam o thu muc hien hanh
solver = AcadosOcpSolver(ocp);
if simulink
    cd(ocp.code_export_directory);
    make_sfun;
    movefile(['acados_solver_sfunction_' ocp.name '.' mexext], fullfile(rd_root(), 'work'), 'f');
end
% Gan cau hinh voi binary: model kiem tra khi mo, tranh doi Params nhung quen build.
if simulink
    cfg.source = source; cfg.Nmpc = Nmpc; cfg.Nmpc.tau_max = P.tau_max;
    cfg.Lim = Lim; cfg.G = G; cfg.Motor = Motor; cfg.Dyn = Dyn;
    save(fullfile(rd_root(), 'work', 'nmpc_build_config.mat'), 'cfg');
end
end
