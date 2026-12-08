function p = RobotDelta_Traj(t, Traj)
%#codegen
%ROBOTDELTA_TRAJ  Quy dao TCP [m] (3x1, he toa do robot) tai thoi diem t [s].
%   Dung chung cho mo phong (khoi Quy_Dao) va robot that (exp_run) -> cung mot tham chieu.
%   Traj.mode 0: dung yen tai Traj.home
%             1: duong tron ban kinh Traj.radius quanh Traj.centre, 1 vong / Traj.period
%             2: gap-dat A <-> B (Traj.pA, Traj.pB), nhac Traj.lift, 1 chu ky / Traj.period, bat dau tu
%                Traj.centre (tu 01/12/2026 tam q1/q2 rieng: z = -420 mm; truoc do dung Traj.home)
%             Mode 1, 2 voi Traj.cycles huu han (nhu firmware Firmware NMPC cho Robot Delta, lenh q1/q2 + x<N>):
%             duong tron thu ban kinh ve tam trong Traj.t_ramp sau vong cuoi (dai 2*t_ramp +
%             cycles*period), gap-dat dung yen tai A sau chu ky cuoi (dai t_ramp + cycles*period).
%             Traj.cycles = Inf (hoac khong co truong nay): chay mai nhu truoc.
%             3: di lan luot qua cac diem Traj.wp (Nx3): moi doan Traj.wp_T [s],
%                dung Traj.wp_dwell [s] tai moi diem (bat dau tu Traj.home)
%             4: di toi MOT diem nhu firmware Firmware NMPC cho Robot Delta: noi suy bac 5 trong KHONG GIAN KHOP
%                tu goc Traj.qA den Traj.qB [deg, thu tu chan CAD] trong Traj.joint_T [s];
%                TCP = FK(q) voi hinh hoc Traj.G (duong TCP khong thang)
%             5: ve chu UET nhu firmware Firmware NMPC cho Robot Delta (lenh q3): bang doan Traj.draw_seg
%                (lib/RobotDelta_DrawPath.m: doan thang / cung, moi doan da thuc bac 5 theo do dai,
%                dung yen o hai dau) quanh tam Traj.draw_origin; ket thuc dung yen tren tam
%             7: luoi cham hieu chuan nhu firmware Firmware NMPC cho Robot Delta (lenh q5, NMPC_CMD v11): bang doan
%                Traj.calib_seg (lib/RobotDelta_DotPath.m) quanh Traj.calib_origin, cung cach tinh mode 5
%             6: gap-dat giua hai diem tu nhap nhu firmware Firmware NMPC cho Robot Delta (lenh q4, NMPC_CMD v10):
%                Traj.pA, Traj.pB (z co the khac nhau), bat dau ngay tai A (khong vao tu tam), moi chu ky
%                A -> B -> A trong Traj.period, nhac Traj.lift so voi diem cao hon; dung yen tai A sau
%                Traj.cycles chu ky. Mode 2 va 6 dung chung nua chu ky: tien do cycloid theo B - A va
%                buou nhac 64 s^3 (1-s)^3 bien do Traj.lift + |zB - zA|/2 (A, B cung z: dung Traj.lift).

t = max(t, 0);                                           % truoc t = 0: dung yen o diem dau
r = ramp(t/Traj.t_ramp);                                 % tang dan 0 -> 1, van toc & gia toc = 0 o 2 dau
cycles = Inf;
if isfield(Traj, 'cycles'), cycles = Traj.cycles; end
switch Traj.mode
    case 1
        T = 2*Traj.t_ramp + cycles*Traj.period;          % Inf: khong ket thuc
        t = min(t, T);
        if t > T - Traj.t_ramp, r = ramp((T - t)/Traj.t_ramp); end   % thu ban kinh ve tam
        w = 2*pi/Traj.period;
        q = Traj.centre + r*Traj.radius*[cos(w*t) sin(w*t) 0];
    case 2
        if t < Traj.t_ramp
            q = Traj.centre + r*(Traj.pA - Traj.centre);
        elseif t >= Traj.t_ramp + cycles*Traj.period
            q = Traj.pA;                                 % dung yen tai A sau chu ky cuoi
        else
            s = mod(t - Traj.t_ramp, Traj.period)/(Traj.period/2);   % 0..2
            if s < 1, a = Traj.pA; b = Traj.pB; else, a = Traj.pB; b = Traj.pA; s = s - 1; end
            q = nuaGapDat(a, b, Traj.lift, s);
        end
    case 6
        if t >= cycles*Traj.period
            q = Traj.pA;                                 % dung yen tai A sau chu ky cuoi
        else
            s = mod(t, Traj.period)/(Traj.period/2);     % 0..2
            if s < 1, a = Traj.pA; b = Traj.pB; else, a = Traj.pB; b = Traj.pA; s = s - 1; end
            q = nuaGapDat(a, b, Traj.lift, s);
        end
    case 3
        n  = size(Traj.wp, 1);
        Ts = Traj.wp_T + Traj.wp_dwell;
        k  = floor(t/Ts);                                    % doan thu k (0 = tu home)
        if k >= n
            q = Traj.wp(n,:);
        else
            if k == 0, a = Traj.home; else, a = Traj.wp(k,:); end
            s = min((t - k*Ts)/Traj.wp_T, 1);
            q = a + cyc(s)*(Traj.wp(k+1,:) - a);
        end
    case 4
        % Cung bieu thuc voi DeltaNMPC::reference() trong firmware: h = r^3(10 - 15r + 6r^2),
        % van toc va gia toc khop bang 0 o hai dau. Bat dau ngay tai t = 0 (khong co t_ramp).
        rj = min(t/Traj.joint_T, 1); hj = rj^3*(10 - 15*rj + 6*rj^2);
        q = RobotDelta_FK(Traj.qA(:) + (Traj.qB(:) - Traj.qA(:))*hj, Traj.G).';
    case 5
        q = bangDoan(Traj.draw_seg, Traj.draw_origin, t);
    case 7
        q = bangDoan(Traj.calib_seg, Traj.calib_origin, t);
    otherwise
        q = Traj.home;
end
p = q(:);
end

function u = cyc(s)
% cycloid 0 -> 1: van toc va gia toc bang 0 o hai dau
u = s - sin(2*pi*s)/(2*pi);
end

function q = bangDoan(S, o, t)
% Bang doan cua but (mode 5 ve chu, mode 7 luoi cham) quanh tam o, cung bieu thuc voi DeltaNMPC::pathPoint
% (Path::Draw, Path::Calib): doan k chua t, tien do b((t-t0)/T) theo do dai (thang) hoac goc (cung).
k = 1;
while k < size(S, 1) && t >= S(k+1, 13)
    k = k + 1;
end
hk = ramp((t - S(k, 13))/S(k, 14));
if S(k, 1) == 0
    q = o + S(k, 2:4) + hk*(S(k, 5:7) - S(k, 2:4));
else
    ph = S(k, 11) + hk*S(k, 12);
    q = o + [S(k, 8) + S(k, 10)*cos(ph), S(k, 9) + S(k, 10)*sin(ph), S(k, 4)];
end
end

function q = nuaGapDat(a, b, lift, s)
% nua chu ky gap-dat a -> b (s = 0..1), mode 2 va 6 nhu DeltaNMPC::pickHalf: tien do cycloid theo b - a,
% buou nhac 64 s^3 (1-s)^3 (gia toc = 0 o a, b) bien do lift + |zb - za|/2 -> dinh cao hon diem cao hon ~lift
h = lift + abs(b(3) - a(3))/2;
q = a + cyc(s)*(b - a) + [0 0 h*64*s^3*(1-s)^3];
end

function u = ramp(x)
% da thuc bac 5 0 -> 1 tren x cat trong [0, 1]: van toc va gia toc bang 0 o hai dau
x = min(max(x, 0), 1);
u = x^3*(10 - 15*x + 6*x^2);
end
