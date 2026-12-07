function [ok, reason, v] = rd_nmpc_validate(X, U, G, Dyn, Motor, Lim, P)
%#codegen
%RD_NMPC_VALIDATE  Kiem tra NGHIEM PHI TUYEN, nut cuoi va cac diem giua mau.
% v = [vi pham trang thai(rad/rad/s); hinh hoc(khong thu nguyen);
%      mo-men vuot gioi han(N*m); sai so dynamics(rad/rad/s)].
% reason: 2 NaN/Inf, 4 dynamics, 5 state/input, 6 geometry/domain, 7 torque.
% Day la kiem tra lay mau + mo hinh danh dinh, khong phai chung minh an toan lien tuc.
ok = false; reason = 2; v = zeros(4,1); d2r = pi/180;
[thetaMin,thetaMax] = rd_theta_bounds(Lim.theta);
if any(~isfinite(X(:))) || any(~isfinite(U(:))), v(:) = inf; return; end
accViolation = max(abs(U(:))) - P.acc_max*d2r;
v(1) = max(0, accViolation);
if accViolation > P.state_tol, reason = 5; return; end
for j = 1:size(U,2)
    xn = [X(1:3,j)+P.Ts*X(4:6,j)+0.5*P.Ts^2*U(:,j); X(4:6,j)+P.Ts*U(:,j)];
    v(4) = max(v(4), max(abs(xn-X(:,j+1))));
end
if v(4) > P.dyn_tol, reason = 4; return; end
for j = 1:size(U,2)
    for z = 0:P.check_substeps
        dt = P.Ts*z/P.check_substeps;
        q = X(1:3,j)+dt*X(4:6,j)+0.5*dt^2*U(:,j);
        dq = X(4:6,j)+dt*U(:,j);
        sv = max([thetaMin*d2r-q; q-thetaMax*d2r; abs(dq)-P.omega_max*d2r]);
        v(1) = max(v(1), sv);
        if sv > P.state_tol, reason = 5; return; end
        [p, fkOK] = RobotDelta_FK(q/d2r, G);
        if ~fkOK || any(~isfinite(p)), reason = 6; v(2) = inf; return; end
        S = zeros(3); Dq = zeros(3);
        for i = 1:3
            e = G.e1(i,:)'; ez = G.ez(i,:)';
            a = cos(q(i))*e - sin(q(i))*ez;
            s = p+G.b(i,:)'-G.F(i,:)'-G.La(i)*a;
            S(i,:) = s'; Dq(i,i) = s'*(-G.La(i)*(sin(q(i))*e+cos(q(i))*ez));
            gv = max([(cross(e,ez)'*s/G.Lr(i))^2-sind(Lim.tilt_rodend)^2; ...
                cosd(Lim.gamma(2))-a'*s/G.Lr(i); a'*s/G.Lr(i)-cosd(Lim.gamma(1))]);
            v(2) = max(v(2), gv);
        end
        if v(2) > P.geom_tol || rcond(S) < P.min_rcond || ...
                min(abs(diag(Dq))./(G.La(:).*G.Lr(:))) < P.min_rcond
            reason = 6; return;
        end
        tq = RobotDelta_Dyn(q/d2r, dq/d2r, U(:,j)/d2r, G, Dyn) + Motor.J_rotor*Motor.gear^2*U(:,j);
        if any(~isfinite(tq)), reason = 2; v(3) = inf; return; end
        v(3) = max(v(3), max(abs(tq))-P.tau_max);
        if v(3) > P.tau_slack_max, reason = 7; return; end
    end
end
ok = true; reason = 0;
end
