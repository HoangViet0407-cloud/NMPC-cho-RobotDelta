function report = test_joint_travel()
%TEST_JOINT_TRAVEL  Gioi han goc tu nguon chung (CTHT / cham ban), doi thu tu dong co -> CAD.
% Cac so trong JT gia lap ben duoi la SO LIEU GIA LAP; so do that nam o params.
RobotDelta_Params; names={};
% Ban 52.3/53.8/54.8 (dien thoai 04/12/2026), CTHT danh dinh nguoi dung chon 11.65/11.00/13.15 (04/12/2026)
% -> thu tu CAD [M3; M2; M1], gioi han duoi = ban - 4 (02/12: [12.25 50;11.11 50;13.75 50] voi ban 54)
assert(max(abs(Lim.theta(:)-[13.15;11.00;11.65;50.8;49.8;48.3]))<1e-12);
names{end+1}='table 52.3/53.8/54.8 and CTHT 11.65/11.00/13.15 give [13.15 50.8;11.00 49.8;11.65 48.3] in CAD order';
JT=struct('motor_to_cad',[3 2 1],'upper_switch_deg',[10 20 30], ...
    'table_contact_deg',[60 70 55],'clearance_deg',4,'max_span_deg',40);
B=rd_joint_travel_limits(JT);
assert(isequal(B,[30 51;20 60;10 50]));
names{end+1}='motor order mapped to CAD rows; min(span, table-clearance) per axis';
bad=JT; bad.motor_to_cad=[1 1 2]; assertThrows(@()rd_joint_travel_limits(bad));
bad=JT; bad.upper_switch_deg=[10 NaN 30]; assertThrows(@()rd_joint_travel_limits(bad));
bad=JT; bad.table_contact_deg=[60 70 34]; assertThrows(@()rd_joint_travel_limits(bad));
bad=JT; bad.upper_switch_deg=[-200 20 30]; assertThrows(@()rd_joint_travel_limits(bad));
names{end+1}='bad map, nonfinite, empty travel and wrapped limits rejected';
[lo,hi]=rd_theta_bounds([-20 80]); assert(all(lo==-20) && all(hi==80));
assertThrows(@()rd_theta_bounds([1 2;3 4]));
assertThrows(@()rd_theta_bounds([10 10]));
assertThrows(@()rd_theta_bounds([NaN 80]));
names{end+1}='legacy common bounds supported and malformed bounds rejected';

q=RobotDelta_IK(G.home,G); x=[q*pi/180;zeros(3,1)]; U=zeros(3,Nmpc.N);
X=rd_nmpc_rollout(x,U,Nmpc.Ts); L=Lim;
L.theta=[q-20 q+20];
[ok,~]=rd_nmpc_validate(X,U,G,Dyn,Motor,L,Nmpc); assert(ok);
T=Traj; T.mode=0; T.home=G.home;
J=exp_jointtraj(T,0.1,G,L,Motor,0.01,false); assert(J.pass);
RobotDelta_IK_command(0,T,G,L);
names{end+1}='in-range pose accepted by NMPC guard trajectory and feedforward IK';

% Moi lan chi mot truc sai can duoi/can tren. Hai truc con lai van hop le.
for axis=1:3
    for side=1:2
        bad=L;
        if side==1, bad.theta(axis,1)=q(axis)+0.01;
        else, bad.theta(axis,2)=q(axis)-0.01; end
        [ok,reason]=rd_nmpc_validate(X,U,G,Dyn,Motor,bad,Nmpc);
        assert(~ok && reason==5);
        J=exp_jointtraj(T,0.1,G,bad,Motor,0.01,false);
        assert(~J.pass && any(contains(J.issues,sprintf('truc %d',axis))));
        assertThrows(@()RobotDelta_IK_command(0,T,G,bad));
        names{end+1}=sprintf('axis %d bound %d violation rejected consistently',axis,side); %#ok<AGROW>
    end
end
% Tai dung bien van hop le; sai so cho phep theo Nmpc.state_tol.
for side=1:2
    B=L; B.theta(:,side)=q;
    [ok,~]=rd_nmpc_validate(X,U,G,Dyn,Motor,B,Nmpc); assert(ok);
end
names{end+1}='stationary poses on either boundary accepted';
report.passed=numel(names); report.checks=names; disp(report);
end

function assertThrows(f)
thrown=false;
try
    f();
catch
    thrown=true;
end
assert(thrown,'Expected invalid input/command to be rejected.');
end
