function [Uuse, Xuse, info] = rd_nmpc_guard(x, xc, X, U, status, solveTime, G, Dyn, Motor, Lim, P)
%#codegen
%RD_NMPC_GUARD  Chan lenh loi/tre/vi pham; thu giam toc duoc kiem tra lai.
% info = [mode; reason; stateViolation; geometryViolation; torqueExcess; dynamicsResidual].
% mode: 0 NMPC chap nhan, 1 giam toc, 2 FAULT (caller phai dung mo phong/bao MCU).
% reason: 1 status, 2 nonfinite, 3 deadline, 4 dynamics, 5 state, 6 geometry, 7 torque.
% Khong dua ra bao dam phan cung; deadline day chi tinh time_tot cua solver.
Uuse = zeros(3,P.N); Xuse = repmat(x,1,P.N+1); info = zeros(6,1);
valid = false; reason = 0; v = zeros(4,1);
if any(~isfinite(x)) || any(~isfinite(xc))
    info(1:2) = [2;2]; return;
elseif ~isfinite(status) || ~isfinite(solveTime)
    reason = 2;
elseif status ~= 0
    reason = 1;
elseif solveTime < 0 || solveTime > P.solve_budget
    reason = 3;
elseif any(~isfinite(X(:))) || any(~isfinite(U(:)))
    reason = 2;
elseif max(abs(X(:,1)-x)) > P.dyn_tol
    reason = 4;
else
    [valid, reason, v] = rd_nmpc_validate(X,U,G,Dyn,Motor,Lim,P);
    if valid && max(abs(x-xc)) > P.state_tol
        [valid, reason, v] = rd_nmpc_validate(rd_nmpc_rollout(xc,U,P.Ts),U,G,Dyn,Motor,Lim,P);
    end
end
info(2:6) = [reason;v];
if valid
    Uuse = U; Xuse = X; return;
end
% Giam toc LENH lien tuc den dung trong tam nhin. Thu 4 muc gia toc.
% Moi phuong an duoc kiem tra tu ca trang thai uoc luong va trang thai lenh.
for b = 0:3
    ab = min(P.brake_acc/2^b,P.acc_max)*pi/180;
    Ub = zeros(3,P.N); vel = xc(4:6);
    for j = 1:P.N
        Ub(:,j) = -sign(vel).*min(abs(vel)/P.Ts,ab);
        vel = vel+P.Ts*Ub(:,j);
    end
    if max(abs(vel)) > P.state_tol, continue; end
    Xb = rd_nmpc_rollout(x,Ub,P.Ts);
    [good,~,~] = rd_nmpc_validate(Xb,Ub,G,Dyn,Motor,Lim,P);
    if good
        [good,~,~] = rd_nmpc_validate(rd_nmpc_rollout(xc,Ub,P.Ts),Ub,G,Dyn,Motor,Lim,P);
    end
    if good
        Uuse = Ub; Xuse = Xb; info(1) = 1; return;
    end
end
info(1) = 2; % Khong co phuong an da kiem tra -> khong su dung Uuse de chay tiep.
end
