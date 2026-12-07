function [info, stop, state] = rd_point_arrival_step(t, tcp, theta, guardMode, P, state)
%#codegen
%RD_POINT_ARRIVAL_STEP  Xac nhan diem dich tu TCP va goc DO, khong dung goc lenh.
% state = [thoi diem truoc; 3 goc truoc (deg); moc bat dau on dinh]. Khoi tao [-1;0;0;0;-1].
% info = [status; sai so den DICH (mm); max toc do do (deg/s); thoi gian on dinh (s)].
% status: 0 OFF, 1 MOVING, 2 SETTLING, 3 ARRIVED, 4 TIMEOUT, 5 FAULT.
% Du lieu thieu/khong huu han, lay mau gian doan hoac guard du phong se xoa dwell.
info = zeros(4,1); stop = false;
if ~P.enabled, return; end
dt = t-state(1);
sampleOK = state(1) >= 0 && dt > 0 && dt <= 1.5*P.sample_time;
speed = inf;
if sampleOK, speed = max(abs((theta(:)-state(2:4))/dt)); end
err = norm(tcp(:)-P.target(:));
state(1:4) = [t; theta(:)];
info(2) = err*1e3; info(3) = speed;
if ~isfinite(t) || any(~isfinite(tcp(:))) || any(~isfinite(theta(:))) || ...
        ~isfinite(guardMode) || guardMode < 0 || guardMode >= 2
    state(5) = -1; info(1) = 5; stop = true; return;
end
eligible = t >= P.move_time && sampleOK && guardMode == 0 && ...
    err <= P.pos_tol && speed <= P.speed_tol;
if eligible
    if state(5) < 0, state(5) = t; end
    info(4) = max(0,t-state(5));
else
    state(5) = -1;
end
if eligible && info(4)+1e-9 >= P.dwell
    info(1) = 3; stop = P.stop_on_arrival;
elseif t+1e-9 >= P.move_time+P.settle_timeout
    info(1) = 4; stop = true;
elseif t < P.move_time
    info(1) = 1;
else
    info(1) = 2;
end
end
