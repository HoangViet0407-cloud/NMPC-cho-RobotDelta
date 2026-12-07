function report = VERIFY_PACKAGE(withNmpc)
%VERIFY_PACKAGE  Offline checks; never opens a serial connection.
%   START_HERE; report=VERIFY_PACKAGE(false)  -- no acados needed
%   BUILD_NMPC; report=VERIFY_PACKAGE(true)   -- also simulate one point move
if nargin<1, withNmpc=false; end
bundleRoot=fileparts(mfilename('fullpath'));
addpath(fullfile(bundleRoot,'tools')); rd_addpath;
assert(strcmp(rd_root(),bundleRoot),'A different copy of the project is on the path.');
report.joint_travel=test_joint_travel();
report.guard=test_nmpc_guard();
report.limits=rd_joint_limits_status();
RobotDelta_Params;
in=Simulink.SimulationInput('RobotDelta_Sim');
in=in.setModelParameter('StopTime','2', 'SimMechanicsOpenEditorOnUpdate','off');
out=sim(in);
assert(abs(out.tcp.Time(end)-2)<1e-8 && all(isfinite(out.tcp.Data),'all'));
assert(all(isfinite(out.theta_do.Data),'all') && all(isfinite(out.momen.Data),'all'));
report.simscape_completed=true;
report.nmpc_tested=logical(withNmpc);
if withNmpc
    report.point_logic=test_nmpc_point(); % includes checks against built solver config
    R=nmpc_move_point([-18 -40 -380],2,'plot',false,'show_model',false);   % like command y on the robot
    assert(R.arrived,'NMPC did not confirm arrival. Inspect logs, timing and limits.');
    report.nmpc_arrived=R.arrived;
    report.nmpc_arrival_time_s=R.arrival_time_s;
end
save(fullfile(bundleRoot,'work','package_verification.mat'),'report');
disp(report);
end
