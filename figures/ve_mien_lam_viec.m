% Hinh "Mat cat vung lam viec theo gioi han da hieu chuan" cua do an.
% Tinh tu kich thuoc robot va hanh trinh khop, khong doc so lieu do: goc CTHT danh dinh M1 M2 M3 va gioi han ha da
% hieu chuan M1 M2 M3 (04/12/2026), ghi cung ben duoi.
% IK va rang buoc hinh hoc nhu firmware DeltaNMPC.cpp (hang so float cua firmware): khop cau nghieng
% tilt^2 <= 0,05060298 (13 deg), |cos gamma| <= 0,9396936 (gamma tu 20 den 160 deg).
% Luoi 2 mm, x va y tu -100 den 100 mm, hai cao do z = -380 va -400 mm. Mau = khoang du tru goc nho nhat toi mot trong
% sau bien khop, min(theta_i - theta_H,i; theta_L,i - theta_i); o trang = IK hoac rang buoc hinh hoc khong dat, hoac
% du tru am. Duong lien den = muc du tru 3 deg.
% In ra: so o trong gioi han, so o du tru >= 3 deg, goc khop va du tru tai sau dich thuc nghiem x = -18, y = -40 mm.
thH = [11.65 11.00 13.15];      % goc CTHT danh dinh M1 M2 M3 (deg), 04/12/2026
thL = [48.3 49.8 50.8];         % gioi han ha da hieu chuan M1 M2 M3 (deg), 04/12/2026
cad = [3 2 1];                  % nhanh CAD 1, 2, 3 = M3, M2, M1 (va nguoc lai)
G = struct();
G.base = [-0.0009670901 0.00285620382 0; 0.01723473693 0.00765262593 0; -0.00199 -0.05135640646 0];  % [m]
G.hor = [-0.866025404 0.5 0; 0.866025404 0.5 0; 0 -1 0];
G.arm = 0.1941648784; G.rod = 0.374235;                         % L, l [m]
G.tilt2 = 0.05060298; G.gcos = 0.9396936;
G.lo = thH(cad); G.hi = thL(cad);

xv = -100:2:100;                % luoi 2 mm
[X, Y] = meshgrid(xv, xv);
zc = [-380 -400];
M = cell(1, 2);
for i = 1:2
    m = du_tru([X(:) Y(:) zc(i) + 0 * X(:)] * 1e-3, G);
    m(~(m >= 0)) = NaN;         % bo diem khong dat va diem vuot bien
    M{i} = reshape(m, size(X));
    fprintf('z=%d: %d o trong gioi han, %d o du tru >= 3 deg; du tru lon nhat %.2f deg\n', zc(i), ...
        nnz(m >= 0), nnz(m >= 3), max(m));
end
for z = [-380 -390 -400 -450 -460 -470]     % cac dich o bang "Goc khop va khoang du tru" cua do an
    [m, q] = du_tru([-18 -40 z] * 1e-3, G);
    fprintf('(-18; -40; %d) mm: M1 %.3f, M2 %.3f, M3 %.3f deg, du tru %.3f deg\n', z, q(cad), m);
end

cmax = ceil(max([M{1}(:); M{2}(:)]));
f = datn_hinh(15, 6.25);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for i = 1:2
    ax = nexttile(tl);
    imagesc(ax, xv, xv, M{i}, 'AlphaData', ~isnan(M{i}));
    hold(ax, 'on');
    [~, hc] = contour(ax, X, Y, M{i}, [3 3], '-', 'LineColor', 'k', 'LineWidth', 0.8);
    set(ax, 'YDir', 'normal', 'Layer', 'top');
    axis(ax, 'equal');
    xlim(ax, [-100 100]); ylim(ax, [-100 100]);
    xticks(ax, -100:50:100); yticks(ax, -100:50:100); xtickangle(ax, 0);   % khong de MATLAB tu xoay nhan truc x
    clim(ax, [0 cmax]);
    xlabel(ax, 'x (mm)'); ylabel(ax, 'y (mm)');
    title(ax, ['z = ' strrep(sprintf('%d', zc(i)), '-', '−') ' mm']);
end
colormap(f, parula);
cb = colorbar(ax);
cb.Layout.Tile = 'east';
cb.Label.String = 'Dự trữ góc nhỏ nhất (°)';
lg = legend(ax, hc, 'Dự trữ góc 3°');
lg.Layout.Tile = 'south';
datn_luu(f, 'mien_lam_viec');

function [m, qd] = du_tru(P, G)
% P: N x 3 [m] -> m: du tru goc nho nhat toi sau bien khop (deg; NaN neu IK hoac rang buoc hinh hoc khong dat),
% qd: N x 3 goc khop (deg, thu tu CAD)
n = size(P, 1);
m = inf(n, 1); qd = nan(n, 3); hong = false(n, 1);
for i = 1:3
    w = G.base(i, :) - P;
    a = 2 * G.arm * (w * G.hor(i, :)');
    b = -2 * G.arm * w(:, 3);
    k = (G.rod^2 - sum(w .* w, 2) - G.arm^2) ./ hypot(a, b);
    q = atan2(b, a) + acos(min(max(k, -1), 1));
    q = q - 2 * pi * round(q / (2 * pi));         % dua goc ve [-pi, pi]
    lk = [G.hor(i, 1) * cos(q), G.hor(i, 2) * cos(q), -sin(q)];
    s = P - (G.base(i, :) + G.arm * lk);
    tilt = (G.hor(i, 2) * s(:, 1) - G.hor(i, 1) * s(:, 2)) / G.rod;
    gc = sum(lk .* s, 2) / G.rod;
    hong = hong | abs(k) > 1 | ~(tilt .* tilt <= G.tilt2 & abs(gc) <= G.gcos);
    qd(:, i) = q * (180 / pi);
    m = min(m, min(qd(:, i) - G.lo(i), G.hi(i) - qd(:, i)));
end
m(hong) = NaN;
end
