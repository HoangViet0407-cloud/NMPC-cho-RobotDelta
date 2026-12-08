function S = RobotDelta_DotPath(C)
%ROBOTDELTA_DOTPATH  Bang doan cua luoi cham hieu chuan (firmware Firmware NMPC cho Robot Delta lenh q5, Traj.mode 7).
%   S = RobotDelta_DotPath(Calib)        (Calib trong params/RobotDelta_Params.m)
%   Luoi C.n x C.n diem cach nhau C.step quanh tam (dich @ cua firmware, z = do cao TCP khi but cham
%   giay), di theo hang kieu ziczac tu goc tren ben trai (hang 1 trai -> phai, hang 2 phai -> trai...):
%   toi diem voi but nhac C.lift, ha but, giu C.t_dot de cham muc, nhac but. Anh chup cac cham tren
%   giay o li cho vi tri that cua TCP tai cac diem biet truoc (hieu chuan hinh hoc).
%   Toa do so voi tam [m]: x sang phai, y len (nhu RobotDelta_DrawPath). Bat dau va ket thuc tai
%   [0 0 C.lift] (tren tam). Cung dinh dang 14 cot voi RobotDelta_DrawPath, chi co doan thang; doan
%   giu but la doan do dai 0 trong C.t_dot:
%     [loai x0 y0 z0 x1 y1 z1 cx cy r phi0 dphi t0 T]
%   Tien do moi doan theo do dai la da thuc bac 5 b(tau/T) (dung han o hai dau), T = max(C.t_min,
%   1,875*L/v) voi v = C.v_travel khi di ngang voi but nhac, v = C.v_draw khi ha / nhac but.
%   firmware/Firmware NMPC cho Robot Delta/App/Libs/CalibPath.h sinh tu bang nay bang tools/export_draw_path.m.

assert(C.n >= 2 && C.step > 0 && C.lift > 0 && C.t_dot > 0, 'Calib: thong so luoi cham khong hop le');
h = (C.n - 1)/2*C.step; zl = C.lift;
S = zeros(0, 14);
cur = [0 0 zl];          % tren tam luoi
tNow = 0;
for iy = 1:C.n
    y = h - (iy - 1)*C.step;
    xs = -h + (0:C.n - 1)*C.step;
    if mod(iy, 2) == 0, xs = fliplr(xs); end
    for x = xs
        line3([x y zl], C.v_travel);             % di ngang voi but nhac
        line3([x y 0], C.v_draw);                % ha but
        add([0 cur cur 0 0 0 0 0], C.t_dot);     % giu but tren giay
        line3([x y zl], C.v_draw);               % nhac but
    end
end
line3([0 0 zl], C.v_travel);                     % ve lai tren tam

    function line3(p1, v)
        L = norm(p1 - cur);
        if L < 1e-12, return; end
        add([0 cur p1 0 0 0 0 0], max(C.t_min, 1.875*L/v));
    end

    function add(row, T)
        S(end+1, :) = [row tNow T];
        tNow = tNow + T;
        cur = row(5:7);
    end
end
