function report = test_nmpc_guard()
%TEST_NMPC_GUARD  Thu loi co chu dich; khong ket noi phan cung.
RobotDelta_Params; P=Nmpc;
x = [RobotDelta_IK(G.home,G)*pi/180;zeros(3,1)]; U=zeros(3,P.N);
X=rd_nmpc_rollout(x,U,P.Ts); names={};
[~,~,d]=rd_nmpc_guard(x,x,X,U,0,0,G,Dyn,Motor,Lim,P);
assert(d(1)==0); names{end+1}='valid equilibrium accepted';
for kind=1:3
    st=0; tm=0; XX=X;
    if kind==1, st=4; elseif kind==2, tm=P.solve_budget+0.001; else, XX(2,2)=NaN; end
    [UU,~,d]=rd_nmpc_guard(x,x,XX,U,st,tm,G,Dyn,Motor,Lim,P);
    assert(d(1)==1 && all(isfinite(UU(:))) && max(abs(UU(:)))==0);
    expected=[1 3 2]; assert(d(2)==expected(kind));
end
names{end+1}='solver error deadline NaN rejected with checked stop';
xb=x; xb(1)=pi;
[~,~,d]=rd_nmpc_guard(xb,xb,rd_nmpc_rollout(xb,U,P.Ts),U,4,0,G,Dyn,Motor,Lim,P);
assert(d(1)==2); names{end+1}='invalid measured state faults';
% Chi co nut cuoi vuot can tren; phuong trinh chuyen trang thai van dung.
[~,i]=max(x(1:3)); LL=Lim; PP=P; PP.tau_max=1e6;
[lo,hi]=rd_theta_bounds(Lim.theta); LL.theta=[lo hi];
LL.theta(i,2)=(x(i)+0.00195)*180/pi; xx=x; xx(i+3)=0.01;
[ok,reason]=rd_nmpc_validate(rd_nmpc_rollout(xx,U,P.Ts),U,G,Dyn,Motor,LL,PP);
assert(~ok && reason==5); names{end+1}='terminal state violation rejected';
% Hai dau doan deu hop le, cuc dai parabol nam o giua mau.
LL.theta(i,2)=(x(i)+0.0001)*180/pi; xx=x; xx(i+3)=0.1;
UU=U; UU(i,1)=-20;
[ok,reason]=rd_nmpc_validate(rd_nmpc_rollout(xx,UU,P.Ts),UU,G,Dyn,Motor,LL,PP);
assert(~ok && reason==5); names{end+1}='intersample peak rejected';
XX=X; XX(1,4)=XX(1,4)+1e-4;
[ok,reason]=rd_nmpc_validate(XX,U,G,Dyn,Motor,Lim,P);
assert(~ok && reason==4); names{end+1}='inconsistent predicted dynamics rejected';
report.passed=numel(names)+2; report.checks=names;
disp(report);
end
