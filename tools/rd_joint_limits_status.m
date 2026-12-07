function S = rd_joint_limits_status()
%RD_JOINT_LIMITS_STATUS  In gioi han goc dang dung (thu tu CAD va dong co) va kiem tra HOME.
RobotDelta_Params;
[lo,hi] = rd_theta_bounds(Lim.theta);
S.joint_travel = JointTravel;
S.theta_bounds_deg = [lo hi];
[q,ok] = RobotDelta_IK(G.home,G);
S.home_theta_deg = q;
S.home_in_joint_limits = all(ok) && all(q >= lo & q <= hi);
fprintf('Nguon: params/RobotDelta_JointTravel.m (firmware: App/Libs/ArmTravelLimits.h)\n');
fprintf('Chan CAD  Dong co  theta_min(CTHT)  theta_max  theta_HOME [deg]\n');
for c=1:3
    m = find(JointTravel.motor_to_cad==c);
    fprintf('   %d        M%d     %9.3f     %9.3f    %9.3f\n',c,m,lo(c),hi(c),q(c));
end
fprintf('HOME nam trong gioi han goc: %d\n',S.home_in_joint_limits);
if ~S.home_in_joint_limits
    fprintf('Can chon lai tu the bat dau phu hop truoc khi mo phong; khong tu kep goc.\n');
end
fprintf('Thay gioi han -> python tools/sync_joint_limits.py va build lai S-function truoc khi chay NMPC.\n');
end
