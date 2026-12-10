% Hinh "Duong ha but trong 3 mm cuoi, tinh tu encoder" cua do an.
% So lieu: so_lieu/robot_lap_lai/chay_lai_co_log.log, log PuTTY cua luot CHAY LAI phep thu A-P-A tren robot ngay
% 07/12/2026 17:54:09-17:59:30 (sau mot lan HOME tu ban moi; khong phai luot chup anh), bon buoc lenh q4 =2000,10, moi
% buoc y -> * -> i: (1) A (-50;20;-400) -> P (0;-8;-420) x10; (2) A (50;-20;-400) -> P x10; (3) ha thang dung tai
% (10;-8) x10; (4) ha thang dung tai (-10;-8) x1. Moi khoi LOG meta ... LOG end la nhat ky theo khung 10 ms (19 cot):
% down1..3 = CNT encoder ke tu mau dau, ref1..3 = tham chieu tinh bang 1/8 STEP ke tu luc bat dau; start_cdeg = goc
% encoder luc bat dau; goc mep CTHT lay o dong "upper CTHT angles".
% Tinh (dong hoc thuan / nguoc theo kich thuoc CAD): goc khop tu encoder -> TCP; moi chu ky lay khung dau but thap nhat
% ('day'), duong ha but 0,6 s cuoi so voi day; cho but bat dau cham giay khi ep dz mm = diem dau tien cao hon day dz.
% (a) do cao tren day theo vi tri ngang chieu len duong noi hai diem xuat phat, (b) nhin tu tren (x phai, y len), cham
% tron / vuong = ep 1 / 2 mm. In ra: khoang cach hai phia theo muc ep va do dich ngang cua dau but khi ha thang dung.
goc = fileparts(mfilename('fullpath'));
tep = fullfile(goc, 'so_lieu', 'robot_lap_lai', 'chay_lai_co_log.log');
A = [-50 20 -400; 50 -20 -400; 10 -8 -400; -10 -8 -400];     % diem xuat phat moi buoc (mm)
P = [0 -8 -420; 0 -8 -420; 10 -8 -420; -10 -8 -420];         % diem cham
nck = [10 10 10 1];                                          % so chu ky
ten = {'phia 1', 'phia 2', 'thang dung x10', 'thang dung x1'};
DZ = [0.5 1 1.5 2];                                          % mm: giay cao hon day, but ep them dz
kin = dong_hoc();
[chay, mep] = doc_log(tep);
assert(numel(chay) == 4, 'can 4 khoi LOG, co %d', numel(chay));
res = phan_tich(kin, chay(1), mep, P(1, :), nck(1));
for r = 2:4
    res(r) = phan_tich(kin, chay(r), mep, P(r, :), nck(r));
end

% ---- so lieu ----
for r = 1:4
    v = (mean(res(r).tcp, 1) - P(r, :)) * 1e3;
    fprintf(['%-15s so dem dau %s; khung tham chieu %s + 200n, day %s + 200n (dem tu 0); TCP day - P lenh ' ...
        '(%.1f; %.1f; %.1f) um, ngang %.0f um\n'], ten{r}, mat2str(res(r).n0), ...
        mat2str(unique(res(r).kref - 1 - 200 * (0:nck(r) - 1)')), ...
        mat2str(unique(res(r).kp - 1 - 200 * (0:nck(r) - 1)')), v, hypot(v(1), v(2)));
end
for dz = DZ
    dong = '';
    for r = 1:4
        ce = cell2mat(cellfun(@(d) cham(d, dz), res(r).duong, 'UniformOutput', false));
        he = hypot(ce(:, 1), ce(:, 2));
        dong = [dong, sprintf('%s %.3f (+-%.0f um); ', ten{r}, mean(he, 'omitnan'), ...
            std(he, 1, 'omitnan') * 1e3)]; %#ok<AGROW>
    end
    [s, huong] = hai_phia(res, dz);
    fprintf('dz %.1f: diem cham dau cach day ngang (mm): %shai phia cach nhau %.2f mm, huong %.1f deg\n', dz, ...
        dong, s, huong);
end
luoi = linspace(0.3, 3.0, 271);
s = arrayfun(@(z) hai_phia(res, z), luoi);
assert(issorted(s, 'strictascend'), 'khoang cach hai phia phai tang theo muc ep');
fprintf('muc ep de hai diem cham dau cach 0.97 / 1.46 mm (encoder): %.2f / %.2f mm\n', interp1(s, luoi, [0.97 1.46]));
for r = 3:4
    w = 0;
    for c = 1:numel(res(r).duong)
        d = res(r).duong{c};
        m = d(:, 3) <= 2.0;
        w = max(w, max(hypot(d(m, 1), d(m, 2))));
    end
    fprintf('%s: 2 mm cuoi, dau but (encoder) cach day ngang <= %.0f um\n', ten{r}, w * 1e3);
end

% ---- hinh ----
mau = lines(7);
mauc = {mau(1, :), mau(2, :), [0 0 0], [0.55 0.55 0.55]};
net = {'-', '--', '-', '-'};
nhan = {'Tới từ (−50; 20; −400)', 'Tới từ (50; −20; −400)', 'Hạ thẳng đứng, 10 lần', 'Hạ thẳng đứng, 1 lần'};
u = A(2, 1:2) - A(1, 1:2);
u = u / norm(u);                      % duong noi hai diem xuat phat, chieu ve phia (50; -20)

f = datn_hinh(15, 6.2);
tl = tiledlayout(f, 1, 5, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl, 1, [1 3]);
hold(ax, 'on');
bx = nexttile(tl, 4, [1 2]);
hold(bx, 'on');
hc = gobjects(1, 4);
for r = 1:4
    for c = 1:numel(res(r).duong)
        d = res(r).duong{c};
        m = d(:, 3) <= 3.2;               % phan cuoi, cao duoi 3,2 mm tren day
        hd = plot(ax, d(m, 1:2) * u', d(m, 3), net{r}, 'Color', mauc{r}, 'LineWidth', 0.9);
        if c == 1, hc(r) = hd; end
        plot(bx, d(m, 1), d(m, 2), net{r}, 'Color', mauc{r}, 'LineWidth', 0.9);
        q1 = cham(d, 1.0);
        q2 = cham(d, 2.0);
        plot(bx, q1(1), q1(2), 'o', 'MarkerFaceColor', mauc{r}, 'MarkerEdgeColor', 'none', 'MarkerSize', 4);
        plot(bx, q2(1), q2(2), 's', 'MarkerFaceColor', mauc{r}, 'MarkerEdgeColor', 'none', 'MarkerSize', 4);
    end
end
plot(bx, 0, 0, '+', 'Color', 'k', 'MarkerSize', 7, 'LineWidth', 0.9);

% (a): luoi ngang tai 1 / 2 mm (vach chinh) va 1,5 mm (vach phu) = cac muc ep dung trong do an
xlim(ax, [-1.2 1.2]); ylim(ax, [0 3]);
yticks(ax, 0:3);
ax.YAxis.MinorTickValues = 1.5;
ax.YMinorGrid = 'on';
xlabel(ax, 'Vị trí ngang so với đáy (mm)'); ylabel(ax, 'Độ cao trên đáy (mm)');
title(ax, '(a)');
ax.TitleHorizontalAlignment = 'left';
axis(bx, 'equal');
xlim(bx, [-1 1]); ylim(bx, [-0.6 0.6]);
xticks(bx, -1:0.5:1); yticks(bx, -0.5:0.5:0.5);
xlabel(bx, 'Δx so với đáy (mm)'); ylabel(bx, 'Δy so với đáy (mm)');
title(bx, '(b)');
bx.TitleHorizontalAlignment = 'left';
lg = legend(ax, hc, nhan, 'NumColumns', 4, 'Orientation', 'horizontal', 'FontSize', 8);   % 9 pt thi qua rong
lg.ItemTokenSize = [16 18];
lg.Layout.Tile = 'north';
datn_luu(f, 'ha_but_encoder');

function kin = dong_hoc()
% Kich thuoc CAD (m); hang i = chan CAD i (CAD1..3 = M3 M2 M1).
kin.La = 0.1941648784;
kin.Lr = [0.3742349999; 0.3742349999; 0.3742350001];
kin.F = [-0.02694785222, 0.0178562038, 0; 0.04321549903, 0.02265262593, 0; -0.00199, -0.08135640646, 0];
kin.e1 = [-0.8660254038, 0.5, 0; 0.8660254038, 0.5, 0; 0, -1, 0];
kin.ez = [0, 0, 1; 0, 0, 1; 0, 0, 1];
kin.b = [-0.02598076212, 0.01499999998, 0; 0.0259807621, 0.01500000002, 0; 0, -0.03, 0];
end

function p = fk(kin, th, p0)
% Dong hoc thuan: th (N x 3) do theo thu tu dong co M1 M2 M3 -> TCP (N x 3) mm; Newton 30 buoc tu p0 (mm).
t = deg2rad(th(:, [3 2 1]));
p = zeros(size(th, 1), 3);
for n = 1:size(th, 1)
    C = kin.F + kin.La * (cos(t(n, :))' .* kin.e1 - sin(t(n, :))' .* kin.ez) - kin.b;
    x = p0 / 1e3;
    for it = 1:30
        q = x - C;
        x = x - ((2 * q) \ (sum(q .^ 2, 2) - kin.Lr .^ 2))';
    end
    p(n, :) = x * 1e3;
end
end

function th = ik(kin, p_mm)
% Dong hoc nguoc: TCP (mm) -> goc khop (do) theo thu tu dong co M1 M2 M3; moi chan lay nghiem gan 30 do.
p = p_mm / 1e3;
th = zeros(1, 3);
for i = 1:3
    D = p + kin.b(i, :) - kin.F(i, :);
    a = D * kin.e1(i, :)';
    c = D * kin.ez(i, :)';
    K = (D * D' + kin.La ^ 2 - kin.Lr(i) ^ 2) / (2 * kin.La);
    ung = rad2deg(-atan2(c, a) + [1 -1] * acos(K / hypot(a, c)));
    [~, j] = min(abs(ung - 30));
    th(i) = ung(j);
end
th = th([3 2 1]);
end

function [chay, mep] = doc_log(tep)
% Cac khoi LOG meta ... LOG end: bang khung d (N x 19) va start_cdeg; mep = goc mep CTHT (cdeg) o dong cuoi cung co.
dong = strtrim(splitlines(fileread(tep)));
chay = struct('d', {}, 'start', {});
mep = [];
mo = false;
for i = 1:numel(dong)
    s = dong{i};
    t = regexp(s, 'upper CTHT angles \(0\.01 deg\)=(\d+),(\d+),(\d+)', 'tokens', 'once');
    if ~isempty(t), mep = str2double(t); end
    if startsWith(s, 'LOG meta')
        st = str2double(regexp(s, 'start_cdeg=(-?\d+),(-?\d+),(-?\d+)', 'tokens', 'once'));
        hang = {};
        mo = true;
    elseif startsWith(s, 'LOG end')
        d = reshape(sscanf(strjoin(hang, ','), '%d,'), 19, [])';
        chay(end + 1) = struct('d', d, 'start', st); %#ok<AGROW>
        mo = false;
    elseif mo && ~isempty(regexp(s, '^-?\d+(,-?\d+){18}$', 'once'))
        hang{end + 1} = s; %#ok<AGROW>
    end
end
end

function n0 = so_dem_dau(mep, st)
% So dem tu mep CTHT luc bat dau: so nguyen n voi |mep + 0,9 n - start_cdeg| <= 0,5 (firmware lam tron goc ra cdeg);
% hai nghiem thi lay trung binh (+-0,5 CNT).
n0 = zeros(1, 3);
for i = 1:3
    m = fix((st(i) - mep(i)) / 0.9);
    ung = m - 2:m + 2;
    n0(i) = mean(ung(abs(mep(i) + 0.9 * ung - st(i)) <= 0.5 + 1e-6));
end
end

function r = phan_tich(kin, ch, mep, p, n)
% Goc encoder / tham chieu (do), khung tham chieu toi P va khung day moi chu ky, TCP day, duong ha but so voi day.
d = ch.d;
r.n0 = so_dem_dau(mep, ch.start);
enc = (mep + 0.9 * (r.n0 + d(:, 11:13))) / 100;               % 1 CNT = 0,9 cdeg o khop
ref = (mep + 0.9 * r.n0 + d(:, 17:19) * 2.25 / 8) / 100;      % 1/8 STEP = 0,28125 cdeg
lech = max(abs(ref - ik(kin, p)), [], 2);
r.kref = zeros(n, 1);
for c = 0:n - 1                                                % chu ky 200 khung, toi P sau ~3 s
    lo = 251 + 200 * c;
    [~, j] = min(lech(lo:min(351 + 200 * c, size(d, 1))));
    r.kref(c + 1) = lo + j - 1;
end
js = -3:8;                                                     % cung mot pha moi chu ky: dau but thap nhat (TB)
zj = arrayfun(@(j) mean(fk(kin, enc(r.kref + j, :), p) * [0; 0; 1]), js);
[~, j] = min(zj);
r.kp = r.kref + js(j);
r.tcp = fk(kin, enc(r.kp, :), p);
r.duong = cell(n, 1);
for c = 1:n
    idx = max(r.kp(c) - 60, 1):r.kp(c);
    r.duong{c} = fk(kin, enc(idx, :), p) - r.tcp(c, :);
end
end

function q = cham(d, dz)
% Diem dau tien tren duong ha (so voi day, mm) cao hon day dz: noi suy giua hai mau; NaN neu khong co.
z = d(:, 3);
j = find(z > dz, 1, 'last');
if isempty(j) || j >= numel(z)
    q = NaN(1, 3);
    return
end
q = d(j, :) + (z(j) - dz) / (z(j) - z(j + 1)) * (d(j + 1, :) - d(j, :));
end

function [s, huong] = hai_phia(res, dz)
% Khoang cach ngang (mm) va huong (do) giua diem cham dau TB cua phia 1 va phia 2 khi ep dz.
pt = zeros(2, 3);
for r = 1:2
    ce = cell2mat(cellfun(@(d) cham(d, dz), res(r).duong, 'UniformOutput', false));
    pt(r, :) = mean(ce, 1, 'omitnan') + mean(res(r).tcp, 1);
end
v = pt(1, :) - pt(2, :);
s = hypot(v(1), v(2));
huong = atan2d(v(2), v(1));
end
