function [q,dq,ddq] = RobotDelta_IK_command(t,Traj,G,Lim)
%#codegen
%ROBOTDELTA_IK_COMMAND  Lenh IK truyen thang, dung mo phong neu vuot goc tay.
% Khong kep goc: kep rieng q se lam q/dq/ddq khong con nhat quan.
[q,dq,ddq] = RobotDelta_IKd(t,Traj,G);
[lo,hi] = rd_theta_bounds(Lim.theta);
assert(all(isfinite(q)) && all(q >= lo-1e-6 & q <= hi+1e-6), ...
    'Quy dao IK vuot gioi han goc canh tay. Chon lai diem/quy dao hoac tu the bat dau.');
end
