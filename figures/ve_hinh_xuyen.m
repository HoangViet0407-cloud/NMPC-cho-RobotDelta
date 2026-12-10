% Hinh "Vung lam viec ly thuyet va cac muc thu hep" cua do an.
% Tinh tu kich thuoc robot va hanh trinh khop, khong doc so lieu do. Hinh hoc va IK nhu
% firmware DeltaNMPC.cpp: moi nhanh i co diem vai ao base_i = F_i - b_i (da tru vi tri khop tren ban dong), phuong
% ngang hor_i, canh tay L, thanh truyen l. Nhanh i voi toi p khi |k_i| <= 1 (p nam trong hinh xuyen sinh boi mat cau
% ban kinh l co tam chay tren duong tron ban kinh L). Ba muc tren luoi 1 mm:
%   r1 = giao ba hinh xuyen;
%   r2 = r1 + khop cau nghieng <= 13 deg va goc canh tay - thanh truyen gamma tu 20 den 160 deg;
%   r3 = r2 + hanh trinh khop tu goc CTHT danh dinh toi gioi han ha da hieu chuan (04/12/2026).
% (a) mat cat dung qua x cua TCP tai HOME, (b) mat cat ngang z = -420 mm; net dut = bien |k_i| = 1 cua tung nhanh.
% In ra: TCP tai HOME va khi ca ba tay o gioi han ha, dien tich mat cat ngang,
% doan z tren duong thang dung qua HOME, dien tich khi gioi han khop cau la 15 va 18 deg.
G = struct();
G.base = [-0.0009670901 0.00285620382 0; 0.01723473693 0.00765262593 0; -0.00199 -0.05135640646 0];  % [m]
G.hor = [-0.866025404 0.5 0; 0.866025404 0.5 0; 0 -1 0];
G.arm = 0.1941648784; G.rod = 0.374235;                         % L, l [m]
G.tilt2 = sin(13 * (pi / 180))^2; G.gcos = cos(20 * (pi / 180));
% theo thu tu CAD [M3 M2 M1]: goc CTHT danh dinh va gioi han ha da hieu chuan (04/12/2026:
% M1/M2/M3 = 11,65/11,00/13,15 deg va 48,3/49,8/50,8 deg)
G.lo = [13.15 11.00 11.65]; G.hi = [50.8 49.8 48.3];

home = fk_duoi(G.lo, G); thap = fk_duoi(G.hi, G);
fprintf('TCP tai HOME (CTHT) = [%.1f %.1f %.1f] mm; ca ba tay o gioi han ha = [%.1f %.1f %.1f] mm\n', ...
    1e3 * home, 1e3 * thap);
ys = -460:460; zs = -640:0;                 % luoi 1 mm
XH = round(home(1) * 1e3, 1);
[Yv, Zv] = meshgrid(ys, zs);
[v1, v2, v3, kv] = vung(XH * 1e-3 + 0 * Yv, Yv * 1e-3, Zv * 1e-3, G);
xs = -460:460;
[X2, Y2] = meshgrid(xs, xs);
ZC = -420;
[h1, h2, h3, kh] = vung(X2 * 1e-3, Y2 * 1e-3, ZC * 1e-3 + 0 * X2, G);
cm2 = 0.01;                                 % dien tich mot o 1 mm x 1 mm
fprintf(['mat cat ngang z = %.0f mm: giao hinh xuyen %.0f cm2, + khop cau/gamma %.0f cm2, ' ...
    '+ CTHT..gioi han ha %.1f cm2\n'], ZC, nnz(h1) * cm2, nnz(h2) * cm2, nnz(h3) * cm2);
[~, jh] = min(abs(ys - home(2) * 1e3));
ten = {'giao hinh xuyen', '+ khop cau/gamma', '+ CTHT..gioi han ha'};
V = {v1, v2, v3};
for i = 1:3
    zz = zs(V{i}(:, jh));
    fprintf('duong thang dung qua HOME: %s: z tu %.0f den %.0f mm\n', ten{i}, max(zz), min(zz));
end
fprintf('mat cat doc x = %.1f: vung ly thuyet z %.0f..%.0f mm, y %.0f..%.0f mm\n', XH, ...
    min(Zv(v1)), max(Zv(v1)), min(Yv(v1)), max(Yv(v1)));
fprintf('mat cat doc x = %.1f: vung da hieu chuan z %.0f..%.0f mm, y %.0f..%.0f mm\n', XH, ...
    min(Zv(v3)), max(Zv(v3)), min(Yv(v3)), max(Yv(v3)));
fprintf('l sin 13 deg = %.1f mm\n', 1e3 * G.rod * sin(13 * (pi / 180)));
for gh = [15 18]                            % cung mat cat khi gioi han khop cau la 15 va 18 deg
    G2 = G; G2.tilt2 = sin(gh * (pi / 180))^2;
    [~, a2, a3] = vung(X2 * 1e-3, Y2 * 1e-3, ZC * 1e-3 + 0 * X2, G2);
    fprintf('khop cau <= %d deg: mat cat ngang z = %.0f mm %.0f cm2, + hanh trinh khop %.0f cm2\n', ...
        gh, ZC, nnz(a2) * cm2, nnz(a3) * cm2);
end

mau = lines(7);
nen = [1 1 1; 1 - 0.2 * (1 - mau(1, :)); 1 - 0.55 * (1 - mau(1, :)); mau(1, :)];  % trang + ba muc dam dan cua mau xanh
xam = [0.4 0.4 0.4];
f = datn_hinh(15, 7.75);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% (a) mat cat dung x = XH
ax1 = nexttile(tl);
imagesc(ax1, ys, zs, double(v1) + v2 + v3);
hold(ax1, 'on');
for i = 1:3
    contour(ax1, Yv, Zv, abs(kv{i}), [1 1], '--', 'LineColor', xam, 'LineWidth', 0.8);
end
yline(ax1, ZC, ':', 'Color', 'k', 'LineWidth', 0.8);
hm = plot(ax1, home(2) * 1e3, home(3) * 1e3, '^', 'MarkerSize', 5, 'MarkerFaceColor', 'w', ...
    'MarkerEdgeColor', 'k', 'LineWidth', 0.8);
axis(ax1, 'equal');
xlim(ax1, [-460 460]); ylim(ax1, [-640 0]);
xticks(ax1, -400:200:400); yticks(ax1, -600:100:0);
xlabel(ax1, 'y (mm)'); ylabel(ax1, 'z (mm)');
title(ax1, ['(a) Mặt cắt đứng x = ' strrep(sprintf('%.1f', XH), '.', ',') ' mm']);

% (b) mat cat ngang z = ZC
ax2 = nexttile(tl);
imagesc(ax2, xs, xs, double(h1) + h2 + h3);
hold(ax2, 'on');
for i = 1:3
    contour(ax2, X2, Y2, abs(kh{i}), [1 1], '--', 'LineColor', xam, 'LineWidth', 0.8);
end
axis(ax2, 'equal');
xlim(ax2, [-460 460]); ylim(ax2, [-460 460]);
xticks(ax2, -400:200:400); yticks(ax2, -400:200:400);
xlabel(ax2, 'x (mm)'); ylabel(ax2, 'y (mm)');
title(ax2, ['(b) Mặt cắt ngang z = ' strrep(sprintf('%.0f', ZC), '-', '−') ' mm']);
for ax = [ax1 ax2]
    set(ax, 'YDir', 'normal', 'Layer', 'top');
    colormap(ax, nen); clim(ax, [-0.5 3.5]);
end

hl = gobjects(1, 5);
for i = 1:3
    hl(i) = patch(ax1, NaN, NaN, nen(i + 1, :), 'EdgeColor', 'none');
end
hl(4) = plot(ax1, NaN, NaN, '--', 'Color', xam, 'LineWidth', 0.8);
hl(5) = hm;
lg = legend(ax1, hl, {'Giao ba hình xuyến', '+ khớp cầu ≤ 13°, \it\gamma\rm từ 20° đến 160°', ...
    '+ hành trình khớp đã hiệu chuẩn', 'Biên hình xuyến từng nhánh', 'TCP tại HOME'}, 'NumColumns', 3, ...
    'FontSize', 8);                     % 9 pt thi ba cot rong hon hinh 15 cm
lg.ItemTokenSize = [18 18];
lg.Layout.Tile = 'south';
datn_luu(f, 'hinh_xuyen');

function [r1, r2, r3, ks] = vung(X, Y, Z, G)
% X, Y, Z [m] cung kich thuoc -> r1 giao ba hinh xuyen, r2 = r1 + khop cau/gamma, r3 = r2 + hanh trinh khop;
% ks{i} = k_i cua nhanh i (bien hinh xuyen la |k_i| = 1)
r1 = true(size(X)); r2 = r1; r3 = r1; ks = cell(1, 3);
for i = 1:3
    wx = G.base(i, 1) - X; wy = G.base(i, 2) - Y; wz = G.base(i, 3) - Z;
    a = 2 * G.arm * (wx * G.hor(i, 1) + wy * G.hor(i, 2) + wz * G.hor(i, 3));
    b = -2 * G.arm * wz;
    k = (G.rod^2 - (wx.^2 + wy.^2 + wz.^2) - G.arm^2) ./ max(hypot(a, b), 1e-12);
    ks{i} = k;
    ok = abs(k) <= 1;
    q = atan2(b, a) + acos(min(max(k, -1), 1));
    q = mod(q + pi, 2 * pi) - pi;
    lx = G.hor(i, 1) * cos(q); ly = G.hor(i, 2) * cos(q); lz = -sin(q);
    sx = X - (G.base(i, 1) + lx * G.arm); sy = Y - (G.base(i, 2) + ly * G.arm); sz = Z - (G.base(i, 3) + lz * G.arm);
    tilt = (G.hor(i, 2) * sx - G.hor(i, 1) * sy) / G.rod;
    gc = (lx .* sx + ly .* sy + lz .* sz) / G.rod;
    geo = ok & tilt.^2 <= G.tilt2 & abs(gc) <= G.gcos;
    qd = q * (180 / pi);
    r1 = r1 & ok; r2 = r2 & geo; r3 = r3 & geo & qd >= G.lo(i) & qd <= G.hi(i);
end
end

function p = fk_duoi(theta_deg, G)
% TCP [m] (hang) khi canh tay ba nhanh o goc theta_deg (thu tu CAD): giao ba mat cau ban kinh l, nghiem duoi
C = zeros(3, 3);
for i = 1:3
    t = theta_deg(i) * (pi / 180);
    C(i, :) = G.base(i, :) + G.arm * (G.hor(i, :) * cos(t) + [0 0 -sin(t)]);
end
d = norm(C(2, :) - C(1, :)); ex = (C(2, :) - C(1, :)) / d;
ii = dot(ex, C(3, :) - C(1, :));
ey = C(3, :) - C(1, :) - ii * ex; ey = ey / norm(ey); ez = cross(ex, ey);
jj = dot(ey, C(3, :) - C(1, :));
x = d / 2; y = (ii^2 + jj^2) / (2 * jj) - ii * x / jj;
z = sqrt(G.rod^2 - x^2 - y^2);
p1 = C(1, :) + x * ex + y * ey + z * ez; p2 = C(1, :) + x * ex + y * ey - z * ez;
if p1(3) < p2(3), p = p1; else, p = p2; end
end
