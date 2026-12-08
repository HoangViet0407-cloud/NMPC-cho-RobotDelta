function S = RobotDelta_DrawPath(D)
%ROBOTDELTA_DRAWPATH  Bang doan cua che do ve chu (firmware Firmware NMPC cho Robot Delta lenh q3, Traj.mode 5).
%   S = RobotDelta_DrawPath(Draw)        (Draw trong params/RobotDelta_Params.m)
%   Chu "UET" dang vien kin (nhu mau ve chu bang but): moi chu mot duong vien, ha but o goc tren
%   ben trai, ve het vien roi nhac but, di chuyen voi but nhac sang chu ke tiep.
%   Toa do so voi tam dong chu [m]: x sang phai, y len (doc xuoi khi dung phia M1 nhin vao robot),
%   z = 0 la TCP khi but cham giay, z = D.lift la but nhac. Bat dau va ket thuc tai [0 0 D.lift].
%   Moi hang mot doan, 14 cot:
%     [loai x0 y0 z0 x1 y1 z1 cx cy r phi0 dphi t0 T]
%     loai 0: doan thang (x0,y0,z0) -> (x1,y1,z1)
%     loai 1: cung tron tam (cx,cy) ban kinh r, goc phi0 -> phi0 + dphi [rad], o do cao z0;
%             (x0,y0) va (x1,y1) la hai dau cung (chi de doc bang)
%     t0: thoi diem bat dau doan [s], T: thoi gian doan [s].
%   Tren moi doan, tien do theo do dai la da thuc bac 5 b(tau/T): van toc va gia toc bang 0 o hai
%   dau (dung han tai moi goc chu), toc do dinh 1,875*L/T. T = max(D.t_min, 1,875*L/v) voi
%   v = D.v_travel khi di ngang voi but nhac, v = D.v_draw khi ve va khi nhac / ha but.
%   firmware/Firmware NMPC cho Robot Delta/App/Libs/DrawPath.h sinh tu bang nay bang tools/export_draw_path.m.

h = D.height; s = D.stroke; zl = D.lift;
wU = D.width(1); wE = D.width(2); wT = D.width(3);
W = wU + wE + wT + 2*D.gap;
yt = h/2; yb = -h/2;
xU = -W/2; xE = xU + wU + D.gap; xT = xE + wE + D.gap;
assert(s < min(D.width)/2 && 3*s < h && D.e_middle > s && D.e_middle <= wE, 'Draw: kich thuoc chu khong hop le');

S = zeros(0, 14);
cur = [0 0 zl];          % tren tam dong chu
tNow = 0;

% U: hai canh dung, day tron (ban kinh ngoai wU/2, trong wU/2 - s)
ro = wU/2; ri = ro - s; yc = yb + ro; xc = xU + ro;
letter([xU yt], {
    {'L', [xU yc]}
    {'A', [xc yc], ro, pi, pi}
    {'L', [xU+wU yt]}
    {'L', [xU+wU-s yt]}
    {'L', [xU+wU-s yc]}
    {'A', [xc yc], ri, 0, -pi}
    {'L', [xU+s yt]}
    {'L', [xU yt]}});
% E: ba thanh ngang, thanh giua dai D.e_middle, nam giua chieu cao
letter([xE yt], {
    {'L', [xE+wE yt]}
    {'L', [xE+wE yt-s]}
    {'L', [xE+s yt-s]}
    {'L', [xE+s s/2]}
    {'L', [xE+D.e_middle s/2]}
    {'L', [xE+D.e_middle -s/2]}
    {'L', [xE+s -s/2]}
    {'L', [xE+s yb+s]}
    {'L', [xE+wE yb+s]}
    {'L', [xE+wE yb]}
    {'L', [xE yb]}
    {'L', [xE yt]}});
% T: thanh ngang tren, than o giua
letter([xT yt], {
    {'L', [xT+wT yt]}
    {'L', [xT+wT yt-s]}
    {'L', [xT+(wT+s)/2 yt-s]}
    {'L', [xT+(wT+s)/2 yb]}
    {'L', [xT+(wT-s)/2 yb]}
    {'L', [xT+(wT-s)/2 yt-s]}
    {'L', [xT yt-s]}
    {'L', [xT yt]}});
line3([0 0 zl]);         % ve lai tren tam

    function letter(start, parts)
        line3([start zl]);               % di chuyen voi but nhac
        line3([start 0]);                % ha but
        for k = 1:numel(parts)
            e = parts{k};
            if e{1} == 'L'
                line3([e{2} 0]);
            else
                arc(e{2}, e{3}, e{4}, e{5});
            end
        end
        line3([start zl]);               % nhac but
    end

    function line3(p1)
        L = norm(p1 - cur);
        if L < 1e-12, return; end
        if cur(3) == zl && p1(3) == zl, v = D.v_travel; else, v = D.v_draw; end
        add([0 cur p1 0 0 0 0 0], L, v);
    end

    function arc(c, r, phi0, dphi)
        p0 = [c + r*[cos(phi0) sin(phi0)] 0];
        assert(norm(p0 - cur) < 1e-9, 'Draw: cung khong noi tiep doan truoc');
        p1 = [c + r*[cos(phi0 + dphi) sin(phi0 + dphi)] 0];
        add([1 cur p1 c r phi0 dphi], r*abs(dphi), D.v_draw);
    end

    function add(row, L, v)
        T = max(D.t_min, 1.875*L/v);
        S(end+1, :) = [row tNow T];
        tNow = tNow + T;
        cur = row(5:7);
    end
end
