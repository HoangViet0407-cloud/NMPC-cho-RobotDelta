% Hinh "Mo phong luot ve chu UET" cua do an.
% So lieu: so_lieu/mil_bam_duong, mo phong ngay 01/12/2026 voi mo hinh RobotDelta_NMPC (acados + Simscape), duong ve chu
% nhu lenh q3 cua firmware, tham chieu di truoc mot khung (delta = 1). draw_L1_log.csv = mau log Simscape; draw_L1.csv =
% luoi 1 ms kem tham chieu va kich ban driver tre bac nhat tau_d = 20 ms. Tam dong chu (x0; y0; z0) = (0; -16; -420) mm,
% z0 la mat giay.
% In ra: so mau khi but cham giay va sai so duong di lon nhat.
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'mil_bam_duong');
d = readtable(fullfile(src, 'draw_L1_log.csv'));
dl = readtable(fullfile(src, 'draw_L1.csv'));
x0 = 0; y0 = -16; z0 = -420;
mau = lines(7);
xam = [0.72 0.74 0.77];

f = datn_hinh(15, 11.65);
tl = tiledlayout(f, 9, 21, 'TileSpacing', 'compact', 'Padding', 'compact');   % cot 11 de trong giua (b) va (c)

% (a) net chu: tham chieu khi but cham giay (net day xam), di chuyen khi nhac but (cham cham), TCP Simscape
ax = nexttile(tl, 1, [5 21]);
hold(ax, 'on');
ru = abs(dl.zr - z0) < 1e-3;
xr = dl.xr - x0; yr = dl.yr - y0;
xn = xr; yn = yr; xn(ru) = NaN; yn(ru) = NaN;
xc = xr; yc = yr; xc(~ru) = NaN; yc(~ru) = NaN;
[xc, yc] = datn_gon(xc, yc, 0.002);               % net day: chi ve cac dinh, sai khac <= 2 um
h(1) = plot(ax, xn, yn, ':', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.7);
h(2) = plot(ax, xc, yc, '-', 'Color', xam, 'LineWidth', 4.5);
pen = abs(d.z - z0) < 0.5;
xs = d.x - x0; ys = d.y - y0; xs(~pen) = NaN; ys(~pen) = NaN;
h(3) = plot(ax, xs, ys, '-', 'Color', mau(1, :), 'LineWidth', 1.0);
axis(ax, 'equal');
xlim(ax, [-66 66]); ylim(ax, [-31 31]);
xlabel(ax, 'x − x_0 (mm)'); ylabel(ax, 'y − y_0 (mm)');
title(ax, '(a) Nét chữ trên mặt giấy');
lg = legend(ax, h, {'Di chuyển khi nhấc bút', 'Nét vẽ tham chiếu', 'TCP Simscape khi bút chạm giấy'}, ...
    'NumColumns', 3, 'Location', 'southoutside');
lg.ItemTokenSize = [20 18];                       % mau net ngan hon mac dinh (30) de ba muc vua be rong 15 cm

% (b) do cao dau but so voi mat giay (tham chieu)
axb = nexttile(tl, 106, [4 10]);
plot(axb, dl.t, dl.zr - z0, '-', 'Color', 'k', 'LineWidth', 1.0);
xlim(axb, [0 37.5]); ylim(axb, [-1 11.5]);
xlabel(axb, 'Thời gian (s)'); ylabel(axb, 'z − z_{giấy} (mm)');
title(axb, '(b) Độ cao đầu bút');

% (c) sai so duong di: driver ly tuong (log Simscape) va kich ban driver tre 20 ms
axc = nexttile(tl, 117, [4 10]);
hold(axc, 'on');
plot(axc, d.t, d.e_p, '-', 'Color', mau(1, :));
plot(axc, dl.t, dl.e_p_lag, '-.', 'Color', mau(5, :));
xlim(axc, [0 37.5]); ylim(axc, [0 0.07]); yticks(axc, 0:0.02:0.06);   % chu giai nam tren dinh 0,04 mm
xlabel(axc, 'Thời gian (s)'); ylabel(axc, 'Sai số đường đi (mm)');
title(axc, '(c) Sai số đường đi');
lgc = legend(axc, {'driver lý tưởng', 'driver trễ \it\tau\rm_d = 20 ms'}, 'Location', 'northeast');
lgc.ItemTokenSize = [20 18];

fprintf('net ve: mau but cham giay %d / %d (TCP / tham chieu log), e_p max %.5f mm, tre max %.4f mm\n', ...
    nnz(pen), nnz(abs(d.zr - z0) < 1e-3), max(d.e_p), max(dl.e_p_lag));
datn_luu(f, 've_chu_uet');
