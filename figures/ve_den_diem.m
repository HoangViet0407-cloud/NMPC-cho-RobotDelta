% Hinh "Mo phong luot den diem (30; 0; -420) mm" cua do an.
% So lieu: so_lieu/mil_den_diem/point.json, bon luot nmpc_move_point ngay 13/11/2026 (mo hinh RobotDelta_NMPC: acados +
% Simscape, cau hinh ban dau). Dung luot cuoi trong tep (point_20261113_231843_171): tu (0; 0; -431,35) den (30; 0; -420) mm,
% thoi gian dat 2 s, nguong 0,5 mm va 0,5 deg/s, giu lien tuc 0,2 s. Ham rd_point_arrival_step ghi moi 10 ms: error_mm =
% khoang cach TCP den dich, speed_deg_s = toc do lon nhat trong ba khop (goc khop mo phong), status 1 MOVING, 2 SETTLING
% (sau thoi gian dat, bo dem giu chay khi ca hai nguong deu dat), 3 ARRIVED.
% In ra: lan dau vao nguong vi tri, luc ca vi tri va toc do cung trong nguong, luc bo dem bat dau va luc bao ARRIVED.
goc = fileparts(mfilename('fullpath'));
points = jsondecode(fileread(fullfile(goc, 'so_lieu', 'mil_den_diem', 'point.json')));
pt = points(end);
t = pt.monitor_t; e = pt.error_mm; v = pt.speed_deg_s;
nguongP = 1e3*pt.PointMove.pos_tol; nguongV = pt.PointMove.speed_tol;
mau = lines(7);

f = datn_hinh(15, 7.1);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl);
hold(ax1, 'on');
plot(ax1, t, e, '-', 'Color', mau(1, :));
yline(ax1, nguongP, '--', '0,5 mm', 'LineWidth', 0.8, 'LabelHorizontalAlignment', 'left', ...
    'LabelVerticalAlignment', 'bottom');
xline(ax1, [2 2.2], ':', 'LineWidth', 0.8);
xlim(ax1, [1.65 2.22]); ylim(ax1, [0 1.8]);
ylabel(ax1, 'Cách đích (mm)');
xticklabels(ax1, {});

ax2 = nexttile(tl);
hold(ax2, 'on');
plot(ax2, t, v, '-', 'Color', mau(2, :));
yline(ax2, nguongV, '--', '0,5°/s', 'LineWidth', 0.8, 'LabelHorizontalAlignment', 'left', ...
    'LabelVerticalAlignment', 'bottom');
xline(ax2, 2, ':', 'Hết quỹ đạo', 'LineWidth', 0.8, 'LabelVerticalAlignment', 'top');
xline(ax2, 2.2, ':', 'Báo ARRIVED', 'LineWidth', 0.8, 'LabelVerticalAlignment', 'top', ...
    'LabelHorizontalAlignment', 'left');
xlim(ax2, [1.65 2.22]); ylim(ax2, [0 3]);
ylabel(ax2, 'Tốc độ lớn nhất (°/s)');
xlabel(ax2, 'Thời gian mô phỏng (s)');
linkaxes([ax1 ax2], 'x');

k1 = find(e < nguongP, 1);                                  % lan dau vao nguong vi tri
k2 = find(~(e < nguongP & v < nguongV), 1, 'last') + 1;     % tu day ca vi tri va toc do deu trong nguong
k3 = find(pt.status == 2, 1);                               % bo dem giu bat dau
k4 = find(pt.status == 3, 1);                               % ARRIVED
fprintf(['vao nguong %.1f mm lan dau %.2f s; ca vi tri va toc do trong nguong tu %.2f s; bo dem bat dau %.2f s; ' ...
    '%s %.2f s = %d khung\n'], nguongP, t(k1), t(k2), t(k3), pt.result, t(k4), round(t(k4)/pt.PointMove.sample_time));
datn_luu(f, 'den_diem');
