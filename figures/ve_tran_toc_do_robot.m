% Hinh "Lenh cua q2 khi tran toc do 40 deg/s tich cuc" cua do an.
% So lieu: so_lieu/robot_tran_toc_do, nhat ky theo khung 10 ms (lenh * cua firmware NMPC_CMD v14 + GROUP_HOME v4) cua q2
% chay tren robot voi tran toc do 40 deg/s (/40):
%   G2_q2_tran40_thieu_dau.log        ngay 05/12/2026, hai chu ky: khoi 1 = bo kep toc do (o2), khoi 2 = phat thang tham
%                                     chieu (o1). Dau tep la phan con lai cua khoi bo giai cung ngay, da mat dong
%                                     "LOG begin" khi ghi nen bo qua.
%   G2_q2_tran40_bo_giai_3chu_ky.log  ngay 06/12/2026, bo giai nhung (o0), ba chu ky; chi ve den 7 s = hai chu ky dau
%                                     (tham chieu trung voi hai luot 05/12).
% Tinh: toc do lenh trung binh trong tung khung = doi lenh giua hai khung lien tiep (1/8 STEP, 1 STEP = 0,0225 deg) chia
% 10 ms; (a) truc co buoc doi toc do lon nhat cua bo kep (M3); (b) |doi toc do lenh giua hai khung lien tiep|, lon nhat
% trong ba khop. 2 s dau (di toi tam tu cac tu the dau khac nhau) khong ve.
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'robot_tran_toc_do');
k05 = doc_khoi(fullfile(src, 'G2_q2_tran40_thieu_dau.log'));
k06 = doc_khoi(fullfile(src, 'G2_q2_tran40_bo_giai_3chu_ky.log'));
assert(k05(1).meta.source == "2" && k05(2).meta.source == "1" && k06(1).meta.source == "0");
luot = [k05(2), k05(1), k06(1)];                % thu tu ve: phat thang o1, kep toc do o2, bo giai o0
nhan = {'replay', 'clamp', 'solver'};
ten = {'Phát thẳng tham chiếu (05/12, hai chu kỳ)', 'Bộ kẹp tốc độ (05/12, hai chu kỳ)', ...
    'Bộ giải nhúng (06/12, ba chu kỳ; vẽ hai chu kỳ đầu)'};
mau = lines(7);
mau_l = {mau(5, :), mau(2, :), mau(1, :)};
kieu = {'-', '-', '-'};                         % net lien: net dut lam vo cac dinh rat hep o (b)
rong = [2.4 1.3 0.8];

% truc ve = truc co buoc doi toc do lon nhat cua bo kep (khung dau so voi luc dung yen)
[~, vk] = toc_do(luot(2));
[~, truc] = max(max(abs(diff([0 0 0; vk])), [], 1));

f = datn_hinh(15, 10.3);
tl = tiledlayout(f, 9, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl, 1, [5 1]);
hold(ax1, 'on');
ax2 = nexttile(tl, 6, [4 1]);
hold(ax2, 'on');
yline(ax1, [-40 40], '--', 'Color', 'k', 'LineWidth', 0.8, 'Layer', 'bottom');
fprintf('truc ve M%d; toc do lenh trung binh trong khung, khung k = 200..700 (2..7 s):\n', truc);
buoc = zeros(1, 3);
h = gobjects(1, 3);
for i = 1:3
    [k, v] = toc_do(luot(i));
    t = k * 0.01;
    d = abs(diff([v(1, :); v]));               % doi toc do tung khop so voi khung truoc
    ch = max(d, [], 2);
    giu = k <= 700;                             % bo giai ba chu ky: chi ve hai chu ky dau
    h(i) = plot(ax1, t(giu), v(giu, truc), kieu{i}, 'Color', mau_l{i}, 'LineWidth', rong(i));
    plot(ax2, t(giu), ch(giu), kieu{i}, 'Color', mau_l{i}, 'LineWidth', rong(i));
    o = k >= 200 & k <= 700;
    buoc(i) = max(ch(o));
    fprintf('  %-6s %3d khung, |toc do M%d| max %.2f deg/s, buoc doi max %.1f deg/s\n', nhan{i}, numel(k), truc, ...
        max(abs(v(o, truc))), buoc(i));
    if i == 2                                    % cac lan lenh kep nhap lai tham chieu: dinh > 20 deg/s
        [m, j] = max(d, [], 2);
        dinh = find(m > 20 & o);
        dinh = dinh([true; diff(dinh) > 1]);
        fprintf('    bo kep: %d dinh buoc doi > 20 deg/s (t s / deg/s / truc):%s\n', numel(dinh), ...
            sprintf(' %.2f/%.1f/M%d', [t(dinh) m(dinh) j(dinh)]'));
    end
end
fprintf('buoc doi toc do max (tinh tu nhat ky, 2..7 s): replay %.1f, clamp %.1f, solver %.1f\n', buoc);

text(ax1, 2.05, 42, 'trần 40°/s', 'FontSize', 8, 'VerticalAlignment', 'bottom');
ylabel(ax1, sprintf('Tốc độ lệnh M%d (°/s)', truc));
title(ax1, sprintf('(a) Tốc độ lệnh của M%d, trung bình trong từng khung', truc));
xlim(ax1, [2 7]); ylim(ax1, [-75 75]); yticks(ax1, -60:20:60);
xticklabels(ax1, {});
ylabel(ax2, 'Độ lớn (°/s)');
title(ax2, '(b) Bước đổi tốc độ lệnh giữa hai khung liên tiếp, lớn nhất trong ba khớp');
xlabel(ax2, 'Thời gian từ lúc bắt đầu lượt (s); 2 s đầu đi tới tâm từ tư thế khác nhau nên không vẽ');
xlim(ax2, [2 7]); ylim(ax2, [0 50]);
linkaxes([ax1 ax2], 'x');

lg = legend(ax1, h, ten, 'NumColumns', 2, 'FontSize', 8);   % 9 pt thi hai cot rong hon hinh
lg.Layout.Tile = 'south';
datn_luu(f, 'tran_toc_do_robot');

function kh = doc_khoi(tep)
% Cac khoi "LOG begin ... LOG end" cua nhat ky theo khung (nhu read_blocks trong tools/nmpc_frame_log.py).
% meta: cac cap khoa=gia tri cua dong "LOG meta" (chuoi); so: cac dong 19 so nguyen k, solve_us, update_us, kind, flags,
% cand, evals, step1..3, down1..3, cmd1..3, ref1..3. Dong ngoai khoi (vd. khoi mat dong dau) bi bo qua.
dong = strtrim(readlines(tep, 'Encoding', 'UTF-8'));
kh = struct('meta', {}, 'so', {});
for b = find(startsWith(dong, "LOG begin"))'
    cuoi = b + find(dong(b+1:end) == "LOG end" | startsWith(dong(b+1:end), "LOG aborted"), 1);
    doan = dong(b+1:cuoi-1);
    meta = struct();
    tk = regexp(char(doan(find(startsWith(doan, "LOG meta"), 1))), '(\w+)=(\S+)', 'tokens');
    for j = 1:numel(tk)
        meta.(tk{j}{1}) = string(tk{j}{2});
    end
    so = doan(matches(doan, regexpPattern('\d+(,-?\d+){18}')));
    kh(end + 1) = struct('meta', meta, 'so', reshape(sscanf(char(strjoin(so, ',')), '%f,'), 19, [])'); %#ok<AGROW>
end
end

function [k, v] = toc_do(kh)
% So khung k va toc do lenh trung binh trong tung khung (deg/s, cot M1..M3):
% lenh cmd tinh bang 1/8 STEP tu tu the dau, khung k = 0 so voi tu the dau.
assert(kh.so(1, 1) == 0, 'khoi nhat ky thieu dau');
k = kh.so(:, 1);
v = diff([0 0 0; kh.so(:, 14:16)]) * (0.0225 / 8) / 0.01;
end
