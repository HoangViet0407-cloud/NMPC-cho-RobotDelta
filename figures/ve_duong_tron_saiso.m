% Hinh "Sai so theo thoi gian va sai so duong di (MIL)" cua do an.
% So lieu: so_lieu/mil_bam_duong, mo phong ngay 01/12/2026 voi mo hinh RobotDelta_NMPC (acados + Simscape), duong tron
% hai vong. circle_L0_log.csv va circle_L1_log.csv = mau log Simscape (khong noi suy) khi tham chieu di truoc delta = 0
% va delta = 1 khung; circle_L1.csv = luoi 1 ms kem kich ban driver tre bac nhat tau_d = 20 ms (goc khop mo phong loc
% qua khau tre roi tinh dong hoc thuan).
% In ra: sai so theo thoi gian lon nhat cua ba truong hop, sai so duong di lon nhat khi driver tre.
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'mil_bam_duong');
c0 = readtable(fullfile(src, 'circle_L0_log.csv'));
c1 = readtable(fullfile(src, 'circle_L1_log.csv'));
cl = readtable(fullfile(src, 'circle_L1.csv'));
mau = lines(7);

f = datn_hinh(15, 8.9);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl);
hold(ax1, 'on');
h(1) = plot(ax1, c0.t, c0.e_t, '--', 'Color', mau(2, :));
h(2) = plot(ax1, c1.t, c1.e_t, '-', 'Color', mau(1, :));
h(3) = plot(ax1, cl.t, cl.e_t_lag, '-.', 'Color', mau(5, :));
ylabel(ax1, '|p(t) − r(t)| (mm)');
ylim(ax1, [0 4.6]); xlim(ax1, [0 6.5]);
xline(ax1, [1 5], ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.8);
text(ax1, 1.05, 4.45, 'bán kính đã đạt 60 mm', 'FontSize', 8, 'VerticalAlignment', 'top');
text(ax1, 4.95, 4.45, 'thu bán kính về tâm', 'FontSize', 8, 'VerticalAlignment', 'top', ...
    'HorizontalAlignment', 'right');
xticklabels(ax1, {});

ax2 = nexttile(tl);
hold(ax2, 'on');
plot(ax2, c0.t, c0.e_p, '--', 'Color', mau(2, :));
plot(ax2, c1.t, c1.e_p, '-', 'Color', mau(1, :));
plot(ax2, cl.t, cl.e_p_lag, '-.', 'Color', mau(5, :));
ylabel(ax2, 'Sai số đường đi (mm)');
xlabel(ax2, 'Thời gian (s)');
ylim(ax2, [0 0.21]); xlim(ax2, [0 6.5]);
xline(ax2, [1 5], ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.8);
linkaxes([ax1 ax2], 'x');

lg = legend(ax1, h, {'\it\delta\rm = 0 (chưa bù trễ phát lệnh)', '\it\delta\rm = 1', ...
    '\it\delta\rm = 1, driver trễ bậc nhất \it\tau\rm_d = 20 ms'}, 'NumColumns', 2, ...
    'Orientation', 'horizontal');
lg.Layout.Tile = 'south';

fprintf('|p-r| delta=0 max %.4f, delta=1 max %.5f, tre max %.3f mm; duong di tre max %.4f mm\n', ...
    max(c0.e_t), max(c1.e_t), max(cl.e_t_lag), max(cl.e_p_lag));
datn_luu(f, 'duong_tron_saiso');
