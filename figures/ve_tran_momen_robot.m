% Hinh "Lenh cua q4 khi chi co tran mo-men" cua do an.
% So lieu: so_lieu/robot_tran_momen, nhat ky theo khung 10 ms (lenh * cua firmware NMPC_CMD v14 + GROUP_HOME v4) chay
% tren robot ngay 07/12/2026: q4 A(-50;20;-430) B(50;-20;-430) mm, nang 40 mm, 0,8 s moi A-B-A, ba chu ky, tran toc do
% tat (/0); ba luot xuat phat khi tay dung yen tai A:
%   G2_q4_800_40_phat_thang.log      phat thang tham chieu (o1; ^85 van dat nhung khong tac dung voi phat thang)
%   G2_q4_800_40_bo_giai_tran95.log  bo giai nhung (o0), tran mo-men mo hinh ^95 = 0,95 N*m
%   G2_q4_800_40_bo_giai_tran85.log  bo giai nhung (o0), tran ^85 = 0,85 N*m
% Tinh: toc do lenh trung binh trong tung khung = doi lenh giua hai khung lien tiep (1/8 STEP, 1 STEP = 0,0225 deg) chia
% 10 ms; (a) truc co buoc doi toc do lon nhat o luot ^85 (M2); (b) |doi toc do lenh giua hai khung lien tiep|, lon nhat
% trong ba khop. 2 s dau la doan tay dung yen tai A.
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'robot_tran_momen');
tep = {'G2_q4_800_40_phat_thang.log', 'G2_q4_800_40_bo_giai_tran95.log', 'G2_q4_800_40_bo_giai_tran85.log'};
nguon = ["1" "0" "0"];                          % source trong dong LOG meta: 1 = phat thang, 0 = bo giai
tran = ["85" "95" "85"];                        % torque_cap_cNm (0,01 N*m)
nhan = {'o1', '^95', '^85'};
ten = {'Phát thẳng tham chiếu', 'Bộ giải, trần 0,95 N·m', 'Bộ giải, trần 0,85 N·m'};
mau = lines(7);
mau_l = {mau(5, :), mau(1, :), mau(2, :)};
kieu = {'-', '-', '-'};                         % net lien: net dut lam vo cac dinh hep o (b)
rong = [2.4 1.4 0.9];
k = cell(1, 3); v = cell(1, 3);
for i = 1:3
    kh = doc_khoi(fullfile(src, tep{i}));
    assert(numel(kh) == 1 && kh.meta.source == nguon(i) && kh.meta.torque_cap_cNm == tran(i));
    [k{i}, v{i}] = toc_do(kh);
end
[~, truc] = max(max(abs(diff(v{3})), [], 1));   % truc co buoc doi toc do lon nhat o luot ^85

f = datn_hinh(15, 10);
tl = tiledlayout(f, 9, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl, 1, [5 1]);
hold(ax1, 'on');
ax2 = nexttile(tl, 6, [4 1]);
hold(ax2, 'on');
fprintf('truc ve M%d; toc do lenh trung binh trong khung, tu khung 200 (sau 2 s dung yen tai A):\n', truc);
buoc = zeros(1, 3);
h = gobjects(1, 3);
for i = 1:3
    t = k{i} * 0.01;
    d = abs(diff([v{i}(1, :); v{i}]));         % doi toc do tung khop so voi khung truoc
    ch = max(d, [], 2);
    h(i) = plot(ax1, t, v{i}(:, truc), kieu{i}, 'Color', mau_l{i}, 'LineWidth', rong(i));
    plot(ax2, t, ch, kieu{i}, 'Color', mau_l{i}, 'LineWidth', rong(i));
    buoc(i) = max(ch(201:end));                 % hieu khung k-1 -> k voi k >= 200
    fprintf('  %-4s %3d khung, toc do M%d tu %.2f den %.2f deg/s, buoc doi max %.1f deg/s, so khung > 20 deg/s %d\n', ...
        nhan{i}, numel(t), truc, min(v{i}(:, truc)), max(v{i}(:, truc)), buoc(i), nnz(any(d(201:end, :) > 20, 2)));
end
fprintf('buoc doi toc do max (TB trong khung, tu khung 200): o1 %.1f, ^95 %.1f, ^85 %.1f deg/s\n', buoc);

% gioi han truc y cua (a): le 5% quanh so lieu ca ba luot
y = cellfun(@(x) x(:, truc), v, 'UniformOutput', false);
y = vertcat(y{:});
ylim(ax1, [min(y) max(y)] + [-1 1] * 0.05 * (max(y) - min(y)));
xlim(ax1, [1.8 4.6]);
ylabel(ax1, sprintf('Tốc độ lệnh M%d (°/s)', truc));
title(ax1, sprintf('(a) Tốc độ lệnh của M%d, trung bình trong từng khung', truc));
xticklabels(ax1, {});
ylabel(ax2, 'Độ lớn (°/s)');
title(ax2, '(b) Bước đổi tốc độ lệnh giữa hai khung liên tiếp, lớn nhất trong ba khớp');
xlabel(ax2, 'Thời gian từ lúc bắt đầu lượt (s); 2 s đầu là đoạn tay đứng yên tại A');
xlim(ax2, [1.8 4.6]); ylim(ax2, [0 50]);
linkaxes([ax1 ax2], 'x');

lg = legend(ax1, h, ten, 'NumColumns', 3);
lg.Layout.Tile = 'south';
datn_luu(f, 'tran_momen_robot');

function kh = doc_khoi(tep)
% Cac khoi "LOG begin ... LOG end" cua nhat ky theo khung (nhu read_blocks trong tools/nmpc_frame_log.py).
% meta: cac cap khoa=gia tri cua dong "LOG meta" (chuoi); so: cac dong 19 so nguyen k, solve_us, update_us, kind, flags,
% cand, evals, step1..3, down1..3, cmd1..3, ref1..3. Dong ngoai khoi bi bo qua.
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
