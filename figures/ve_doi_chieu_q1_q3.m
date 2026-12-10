% Hinh "Doi chieu TCP Simscape voi TCP tinh tu encoder" cua do an.
% So lieu: so_lieu/robot_doi_chieu, tinh tu nhat ky theo khung cua bon luot q1, q2, q3, q5 chay tren robot ngay
% 07/12/2026 va tu mo phong Simscape RobotDelta_NMPC chay cung lenh tu cung goc dau. q*_sim.csv: mau Simscape (t, x, y, z)
% va tham chieu noi suy tai cung thoi diem (rx, ry, rz); q*_enc.csv: nhu vay cho TCP tinh tu encoder (dong hoc thuan CAD
% cua goc dau theo moc HOME cong so dem encoder); q1_meta.txt, q3_meta.txt: thoi gian lenh T (s) va cao do mat giay z0
% (mm, NaN neu khong ve). Nhat ky cua firmware chi giu 3000 khung dau (30 s).
% Tinh: |p(t) - r(t)| cua TCP Simscape va TCP encoder; ve (a)(b) q1, (c)(d) q3, quy dao chi ve sau doan vao khop 2 s;
% in sai so cua ca bon luot va toc do tham chieu lon nhat.
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'robot_doi_chieu');
tvao = 2;                    % doan vao bang quy dao khop 2 s
s1 = doc_csv(src, 1, 'sim'); e1 = doc_csv(src, 1, 'enc'); [T1, ~] = doc_meta(src, 1);
s3 = doc_csv(src, 3, 'sim'); e3 = doc_csv(src, 3, 'enc'); [T3, z0] = doc_meta(src, 3);
mau = lines(7);
xam = [0.72 0.74 0.77];      % tham chieu (net day)
xamd = [0.4 0.4 0.4];        % duong moc 2 s, doan nhac but

f = datn_hinh(15, 10.35);
tl = tiledlayout(f, 15, 24, 'TileSpacing', 'compact', 'Padding', 'compact');

% (a) q1: duong tron + hai doan xoan tren mat phang xy; encoder ve 1 / 6 mau
ax = nexttile(tl, 1, [8 9]);
hold(ax, 'on');
k = s1.t >= tvao;
[xr, yr] = datn_gon(s1.rx(k), s1.ry(k), 0.002);           % net day: chi ve cac dinh, sai khac <= 2 um
plot(ax, xr, yr, '-', 'Color', xam, 'LineWidth', 3.2);
plot(ax, s1.x(k), s1.y(k), '-', 'Color', mau(1, :), 'LineWidth', 0.9);
ke = find(e1.t >= tvao);
ke = ke(1:6:end);
plot(ax, e1.x(ke), e1.y(ke), 'o', 'MarkerFaceColor', mau(2, :), 'MarkerEdgeColor', 'none', 'MarkerSize', 2.5);
axis(ax, 'equal');
xlim(ax, [-70 70]); ylim(ax, [-70 70]);
xticks(ax, -60:30:60); yticks(ax, -60:30:60);
xlabel(ax, 'x (mm)'); ylabel(ax, 'y (mm)');
title(ax, '(a) q1: quỹ đạo trên mặt phẳng xy');

ve_thoi_gian(nexttile(tl, 10, [8 15]), s1, e1, T1, '(b) q1: lệch so với tham chiếu', 0.8, tvao, mau, xamd);

% (c) q3: chu UET, chi ve net khi but cham giay (tham chieu o cao do mat giay z0); encoder ve 1 / 14 mau
ax = nexttile(tl, 193, [7 12]);
hold(ax, 'on');
k = s3.t >= tvao;
pen = k & abs(s3.rz - z0) < 0.002;
hc = gobjects(1, 5);
hc(4) = plot(ax, an(s3.x, k & ~pen), an(s3.y, k & ~pen), ':', 'Color', xamd, 'LineWidth', 0.7);
[xr, yr] = datn_gon(an(s3.rx, pen), an(s3.ry, pen), 0.002);
hc(1) = plot(ax, xr, yr, '-', 'Color', xam, 'LineWidth', 3.2);
hc(2) = plot(ax, an(s3.x, pen), an(s3.y, pen), '-', 'Color', mau(1, :), 'LineWidth', 0.9);
ke = find(e3.t >= tvao & abs(e3.rz - z0) < 0.002);
ke = ke(1:14:end);
plot(ax, e3.x(ke), e3.y(ke), 'o', 'MarkerFaceColor', mau(2, :), 'MarkerEdgeColor', 'none', 'MarkerSize', 2.5);
% hai muc chu giai chung cho ca bon o: TCP encoder (cham o (a)(c), duong o (b)(d)) va moc 2 s
hc(3) = plot(ax, NaN, NaN, '-o', 'Color', mau(2, :), 'MarkerFaceColor', mau(2, :), 'MarkerEdgeColor', 'none', ...
    'MarkerSize', 3, 'LineWidth', 0.7);
hc(5) = plot(ax, NaN, NaN, '--', 'Color', xamd, 'LineWidth', 0.8);
axis(ax, 'equal');
xlim(ax, [-66 66]); ylim(ax, [-47 15]);
xticks(ax, -60:20:60); yticks(ax, -40:20:0);
xlabel(ax, 'x (mm)'); ylabel(ax, 'y (mm)');
title(ax, '(c) q3: nét chữ trên mặt phẳng xy');

ve_thoi_gian(nexttile(tl, 205, [7 12]), s3, e3, T3, '(d) q3: lệch so với tham chiếu', 0.65, tvao, mau, xamd);

lg = legend(ax, hc, {'Tham chiếu', 'TCP Simscape', 'TCP từ encoder', 'Đoạn nhấc bút', 'Hết đoạn vào khớp 2 s'}, ...
    'NumColumns', 3, 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';

for n = [1 2 3 5]
    s = doc_csv(src, n, 'sim'); e = doc_csv(src, n, 'enc');
    es = loi(s); ee = loi(e);
    dt = diff(e.t);
    v = vecnorm(diff([e.rx, e.ry, e.rz]), 2, 2) ./ dt;
    fprintf(['q%d: Simscape max %.4f mm; encoder RMS %.3f max %.3f mm, %d mau den %.2f s; ' ...
        'toc do tham chieu max %.1f mm/s\n'], n, max(es), rms(ee), max(ee), height(e), e.t(end), max(v(dt > 0)));
end
datn_luu(f, 'doi_chieu_q1_q3');

function d = doc_csv(src, n, loai)
% Bang t, x, y, z (TCP) va rx, ry, rz (tham chieu cung thoi diem), mm.
d = readtable(fullfile(src, sprintf('q%d_%s.csv', n, loai)));
end

function [T, z0] = doc_meta(src, n)
% Thoi gian lenh T (s) va cao do mat giay z0 (mm, NaN neu khong ve).
s = fileread(fullfile(src, sprintf('q%d_meta.txt', n)));
T = str2double(regexp(s, '^T=(\S+)', 'tokens', 'once', 'lineanchors'));
z0 = str2double(regexp(s, '^z0=(\S+)', 'tokens', 'once', 'lineanchors'));
end

function e = loi(d)
% |p - r| (mm).
e = vecnorm([d.x - d.rx, d.y - d.ry, d.z - d.rz], 2, 2);
end

function y = an(x, giu)
% Giu cac mau giu = true, cac mau khac thanh NaN (ngat net khi ve).
y = x;
y(~giu) = NaN;
end

function ve_thoi_gian(ax, s, e, T, tieude, ymax, tvao, mau, xamd)
% Lech so voi tham chieu theo thoi gian; vung xam: het nhat ky encoder truoc khi het lenh.
hold(ax, 'on');
if e.t(end) < T - 0.05
    xregion(ax, e.t(end), T, 'FaceColor', [0.92 0.92 0.92], 'FaceAlpha', 1, 'Layer', 'bottom');
    text(ax, (e.t(end) + T) / 2, ymax / 2, {'không có', 'log encoder'}, 'Rotation', 90, 'FontSize', 8, ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
    plot(ax, [e.t(end) T T e.t(end)], [ymax ymax 0 0], '-', 'Color', ax.XColor, 'LineWidth', ax.LineWidth, ...
        'Clipping', 'off');   % ve lai khung truc: vung xam che mat nua be day net
end
plot(ax, e.t, loi(e), '-', 'Color', mau(2, :), 'LineWidth', 0.7);
plot(ax, s.t, loi(s), '-', 'Color', mau(1, :), 'Clipping', 'off');   % ~0: ve de len truc hoanh
xline(ax, tvao, '--', 'Color', xamd, 'LineWidth', 0.8);
xlim(ax, [0 T]); ylim(ax, [0 ymax]);
xlabel(ax, 'Thời gian (s)'); ylabel(ax, '|p(t) − r(t)| (mm)');
title(ax, tieude);
end
