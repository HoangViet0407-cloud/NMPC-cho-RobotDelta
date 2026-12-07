function report = test_nmpc_point()
%TEST_NMPC_POINT  Logic hoan thanh + kiem tra quy dao, khong noi phan cung.
RobotDelta_Params;
P=PointMove; P.enabled=true; P.move_time=0.05; P.dwell=0.03; P.settle_timeout=0.2;
q=RobotDelta_IK(G.home,G); p=G.home(:); init=[-1;0;0;0;-1]; names={};
s=init;
for t=0:0.01:0.07
    [info,stop,s]=rd_point_arrival_step(t,p,q,0,P,s);
    assert(~stop && info(1)~=3);
end
[info,stop,s]=rd_point_arrival_step(0.08,p,q,0,P,s);
assert(stop && info(1)==3); names{end+1}='arrives only after end time and full dwell';

% Di ngang qua dich nhung van chay: khong duoc bao ARRIVED.
s=init;
for t=0:0.01:0.15
    [info,stop,s]=rd_point_arrival_step(t,p,q+10*t,0,P,s);
    assert(info(1)~=3 && ~stop);
end
names{end+1}='position alone cannot complete while moving';

% Mat nguong vi tri thi dwell phai tinh lai tu dau.
s=init;
for t=0:0.01:0.07, [~,~,s]=rd_point_arrival_step(t,p,q,0,P,s); end
[info,~,s]=rd_point_arrival_step(0.08,p+[0.01;0;0],q,0,P,s);
assert(info(4)==0);
for t=0.09:0.01:0.11
    [info,stop,s]=rd_point_arrival_step(t,p,q,0,P,s); assert(~stop);
end
[info,stop,~]=rd_point_arrival_step(0.12,p,q,0,P,s);
assert(stop && info(1)==3); names{end+1}='leaving tolerance resets continuous dwell';

s=init;
for t=0:0.01:0.1
    [info,stop,s]=rd_point_arrival_step(t,p,q,1,P,s); assert(~stop && info(1)~=3);
end
[info,stop,~]=rd_point_arrival_step(0.11,p,q,2,P,s);
assert(stop && info(1)==5); names{end+1}='fallback cannot announce arrival and fault stops';
[info,stop,~]=rd_point_arrival_step(0.11,[NaN;0;0],q,0,P,s);
assert(stop && info(1)==5); names{end+1}='invalid measurement faults';

s=init;
for t=0:0.01:0.07, [~,~,s]=rd_point_arrival_step(t,p,q,0,P,s); end
[info,stop,~]=rd_point_arrival_step(0.20,p,q,0,P,s);
assert(~stop && info(4)==0); names{end+1}='measurement gap cannot count as settled time';
[info,stop,~]=rd_point_arrival_step(0.25,p+[0.01;0;0],q,0,P,s);
assert(stop && info(1)==4); names{end+1}='timeout is not successful arrival';

P.stop_on_arrival=false; s=init;
for t=0:0.01:0.1, [info,stop,s]=rd_point_arrival_step(t,p,q,0,P,s); assert(~stop); end
assert(info(1)==3); names{end+1}='hold mode reports arrival without stopping simulation';
P.enabled=false;
[info,stop,~]=rd_point_arrival_step(10,p,q,2,P,init);
assert(all(info==0) && ~stop); names{end+1}='disabled monitor preserves other trajectory modes';

[T,C,check]=rd_point_prepare([30 0 -420],2);
qH=Lim.theta(:,1); qB=RobotDelta_IK([0.03 0 -0.42],G);
assert(C.enabled && T.mode==4 && check.samples>=401 && strcmp(check.profile,'joint'));
assert(norm(RobotDelta_Traj(0,T)-RobotDelta_FK(qH,G))<1e-9);       % HOME at the CTHT, like the firmware
assert(norm(RobotDelta_IKd(1,T,G)-(qH+qB)/2)<1e-6);                % h(0.5)=0.5: joint-space midpoint
assert(norm(RobotDelta_Traj(2,T)-[0.03;0;-0.42])<1e-9);
assert(norm(RobotDelta_Traj(3,T)-[0.03;0;-0.42])<1e-9);
names{end+1}='firmware-like point move: CTHT HOME, joint-space quintic, holds target';
[T,~,check]=rd_point_prepare([-18 -40 -400],2,struct('start',[-18 -40 -380]));
assert(T.mode==4 && norm(check.start_mm-[-18 -40 -380])<1e-9 && norm(RobotDelta_Traj(0,T)-[-0.018;-0.04;-0.38])<1e-9);
names{end+1}='chained move starts at the previous target like the robot';
[T,~,check]=rd_point_prepare([30 0 -420],2,struct('start','home','profile','cartesian'));
assert(T.mode==3 && norm(RobotDelta_Traj(0,T)-G.home(:))<1e-12 && norm(RobotDelta_Traj(2,T)-[0.03;0;-0.42])<1e-12);
assert(strcmp(check.profile,'cartesian'));
names{end+1}='legacy G.home start with Cartesian cycloid still available';
assertThrows(@()rd_point_prepare([1000 0 -420],2),'RobotDelta:PointUnreachable');
names{end+1}='unreachable target rejected before simulation';
assertThrows(@()rd_point_prepare([30 0 -420],0.05),'RobotDelta:PointPath');
names{end+1}='excessive reference acceleration or torque rejected';
report.passed=numel(names); report.checks=names; disp(report);
end

function assertThrows(f,id)
didThrow=false;
try, f(); catch e, didThrow=true; assert(strcmp(e.identifier,id),'Unexpected error: %s',e.message); end
assert(didThrow,'Expected error %s was not raised.',id);
end
