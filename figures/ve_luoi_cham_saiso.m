% Hinh "Sai so vi tri 25 cham, da loai phan dich va quay" cua do an.
% So lieu: so_lieu/robot_luoi_cham/q5_cham.csv, tam cham do tren anh chup luoi cham q5 ma robot cham ngay 05/12/2026
% (5 x 5 diem cach 25 mm quanh (0; -8; -420) mm, du 25 cham). Moi dong la mot cham: x/y_lenh_mm = vi tri lenh so voi tam
% luoi; x/y_giay_mm = tam cham quy ra mm theo luoi in tren giay (chua bo quay); x/y_do_mm = toa do do da dua ve he truc
% robot bang phep dich + quay khop tot nhat (do lech dau but so voi tam ban dong va cach dat giay deu chua biet).
% Tinh: vecto sai so tung cham (ve phong dai 5 lan), goc quay da loai, sai so khi chi loai phan dich, bien dang afin.
goc = fileparts(mfilename('fullpath'));
c = readtable(fullfile(goc, 'so_lieu', 'robot_luoi_cham', 'q5_cham.csv'));
lenh = [c.x_lenh_mm, c.y_lenh_mm];
pdo = [c.x_do_mm, c.y_do_mm];
giay = [c.x_giay_mm, c.y_giay_mm];
ok = ~isnan(pdo(:, 1));
ss = pdo - lenh;
e = vecnorm(ss(ok, :), 2, 2);
K = 5;
mau = lines(7);

% phep dich + quay khop tot nhat tu luoi lenh sang toa do tren giay va sai so khi chi bo phan dich
lc = lenh(ok, :) - mean(lenh(ok, :));
gc = giay(ok, :) - mean(giay(ok, :));
H = lc' * gc;
quay = atan2d(H(1, 2) - H(2, 1), H(1, 1) + H(2, 2));
e_dich = vecnorm(gc - lc, 2, 2);
% x/y_do_mm phai dung bang toa do giay da bo phep dich + quay nay
assert(max(abs(gc * [cosd(quay) -sind(quay); sind(quay) cosd(quay)] + mean(lenh(ok, :)) - pdo(ok, :)), [], 'all') ...
    < 1e-6, 'x/y_do_mm khong khop phep dich + quay khop tot nhat');
% bien dang afin trong he robot: A = R * S (R quay, S doi xung), tri rieng cua S = ti le theo hai huong chinh
X = [lenh(ok, :), ones(nnz(ok), 1)];
sol = X \ pdo(ok, :);
A = sol(1:2, :)';
[U, Sg, V] = svd(A);
R = U * V';
[evc, ev] = eig(V * Sg * V');
[ev, i] = sort(diag(ev));
evc = evc(:, i);
con = vecnorm(pdo(ok, :) - X * sol, 2, 2);
% anh cua lenh +x / +y khi coi giay dat dung truc (afin tren toa do giay)
Ag = (X \ giay(ok, :))';
Ag = Ag(:, 1:2);

f = datn_hinh(9, 9.4);
tl = tiledlayout(f, 1, 1, 'Padding', 'compact');
ax = nexttile(tl);
hold(ax, 'on');
hc = gobjects(1, 3);
hc(1) = plot(ax, lenh(:, 1), lenh(:, 2), '+', 'Color', 'k', 'MarkerSize', 8, 'LineWidth', 0.9);
hc(2) = plot(ax, pdo(ok, 1), pdo(ok, 2), 'o', 'Color', mau(1, :), 'MarkerFaceColor', mau(1, :), 'MarkerSize', 3);
% quiver: dau mui ten dai 0,33 chieu dai mui ten, toi da 0,33 * MaxHeadSize * be rong vung du lieu (~142 mm)
% -> MaxHeadSize 0,08: dau mui ten dai khong qua ~3,8 mm, mui ten dai khong bi dau qua to
hc(3) = quiver(ax, lenh(ok, 1), lenh(ok, 2), K * ss(ok, 1), K * ss(ok, 2), 0, 'Color', mau(2, :), ...
    'LineWidth', 0.9, 'MaxHeadSize', 0.08);
dau = [lenh; lenh(ok, :) + K * ss(ok, :)];
axis(ax, 'equal');
xlim(ax, [min(-72, min(dau(:, 1)) - 6), max(78, max(dau(:, 1)) + 6)]);
ylim(ax, [min(-62, min(dau(:, 2)) - 6), max(66, max(dau(:, 2)) + 6)]);
xticks(ax, -50:25:50); yticks(ax, -50:25:50);
xlabel(ax, 'Δx (mm)'); ylabel(ax, 'Δy (mm)');
lg = legend(ax, hc, {'Vị trí lệnh', 'Chấm đo trên giấy', 'Sai số (phóng đại 5 lần)'}, 'NumColumns', 2);
lg.ItemTokenSize = [18 18];             % mau ky hieu ngan hon de chu giai vua be rong 9 cm
lg.Layout.Tile = 'south';

lk = lenh(ok, :);
[emax, imax] = max(e);
fprintf('%d cham ghep duoc; bo dich + quay %+.2f deg: sai so TB %.2f mm, lon nhat %.2f mm tai lenh (%g; %g)\n', ...
    nnz(ok), quay, mean(e), emax, lk(imax, 1), lk(imax, 2));
fprintf('chi bo dich (giay dung truc): sai so TB %.2f mm, lon nhat %.2f mm\n', mean(e_dich), max(e_dich));
fprintf('afin: quay %+.2f deg; ti le %.4f theo %.0f deg, %.4f vuong goc; con lai TB %.2f, max %.2f mm\n', ...
    atan2d(R(2, 1), R(1, 1)), ev(2), mod(atan2d(evc(2, 2), evc(1, 2)), 180), ev(1), mean(con), max(con));
fprintf('giay dung truc: lenh +x -> %+.2f deg ti le %.4f; lenh +y -> %.2f deg ti le %.4f\n', ...
    atan2d(Ag(2, 1), Ag(1, 1)), norm(Ag(:, 1)), atan2d(Ag(2, 2), Ag(1, 2)), norm(Ag(:, 2)));
datn_luu(f, 'luoi_cham_saiso');
