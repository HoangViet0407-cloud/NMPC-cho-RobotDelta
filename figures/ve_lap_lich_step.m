% Hinh "Hai cach lap lich xung trong mot khung" cua do an.
% Tinh tu hai cach lap lich cua firmware, khong doc so lieu do; 75 khung de lo cua khung 60 phat du trong 610..620 ms.
% Lenh mot truc (M3) tu goc HOME 14 deg toi 18,423 deg trong 2 s theo da thuc bac 5, 0,0225 deg/STEP tai canh tay
% (1600 STEP/vong dong co, hop so 10:1); khung T = 10 ms, cua so phat lo 9500 us.
% Lo STEP cua khung k phat tu dau khung k+1, nen so STEP da phat N(t) duoc so voi lenh lien tuc tre mot khung u(t - T).
%   Rai deu: P = round(u((k+1)T)) - round(u(kT)) STEP cach deu, tan so ceil(P / 9,5 ms), chu ky lam tron len 1 us,
%            STEP dau cach dau lo nua chu ky.
%   Diem cat nua buoc: STEP thu n cua khung dat tai luc u(t) di qua n0 + n + 1/2 (chia doi 60 lan), cong them T.
% N(t) va u(t - T) lay mau tren 6000 diem tu 0 den 620 ms. In do lech lon nhat |N - u| trong 200..620 ms
% (cach moi luon trong +-0,5 xung, cach rai deu co luc lech gan mot xung).
buoc = 0.0225;                          % deg/STEP tai canh tay
tong = (18.423 - 14.0) / buoc;          % so STEP ca luot
T = 0.010; Tm = 2.0; cua_so_us = 9500;
bac5 = @(r) 10 * r.^3 - 15 * r.^4 + 6 * r.^5;
u = @(t) tong * bac5(min(max(t / Tm, 0), 1));       % lenh lien tuc tinh theo STEP
deu = []; nua = [];
for k = 0:74
    n0 = round(u(k * T)); P = round(u((k + 1) * T)) - n0;
    if P <= 0, continue; end
    bd = (k + 1) * T;                   % lo cua khung k phat tu dau khung k+1
    tan_so = ceil(P * 1e6 / cua_so_us);
    chu_ky = ceil(1e6 / tan_so) * 1e-6;
    deu = [deu, bd + chu_ky / 2 + (0:P - 1) * chu_ky]; %#ok<AGROW>
    muc = n0 + (0:P - 1) + 0.5;         % moc nua buoc can cat
    lo = k * T + zeros(1, P); hi = (k + 1) * T + zeros(1, P);
    for lap = 1:60
        giua = (lo + hi) / 2;
        qua = u(giua) >= muc;
        hi(qua) = giua(qua); lo(~qua) = giua(~qua);
    end
    nua = [nua, bd + (hi - k * T)]; %#ok<AGROW>
end
t = linspace(0, 0.62, 6000);
ul = u(t - T);                          % lenh lien tuc tre mot khung
Ne = sum(deu(:) <= t, 1);               % so STEP da phat, rai deu
Nn = sum(nua(:) <= t, 1);               % so STEP da phat, diem cat nua buoc
c = t >= 0.2 & t <= 0.62;
tm = 1000 * t(c);
mau = lines(7);

f = datn_hinh(15.5, 7.85);
tl = tiledlayout(f, 16, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl, 1, [11 1]);
hold(ax1, 'on');
hl = gobjects(1, 3);
hl(1) = plot(ax1, tm, ul(c), ':', 'Color', 'k', 'LineWidth', 0.8);
hl(2) = stairs(ax1, tm, Ne(c), '-', 'Color', mau(2, :), 'LineWidth', 0.9);
hl(3) = stairs(ax1, tm, Nn(c), '-', 'Color', mau(1, :), 'LineWidth', 1.2);
ylabel(ax1, 'Số xung đã phát');
xlim(ax1, [200 620]); ylim(ax1, [0 35]);
xticklabels(ax1, {});
legend(ax1, hl, {'Lệnh liên tục (trễ một khung)', 'Rải đều trong khung', ...
    'Đặt tại mốc nửa xung (cách mới)'}, 'Location', 'northwest');

ax2 = nexttile(tl, 12, [5 1]);
hold(ax2, 'on');
plot(ax2, tm, Ne(c) - ul(c), '-', 'Color', mau(2, :), 'LineWidth', 0.9);
plot(ax2, tm, Nn(c) - ul(c), '-', 'Color', mau(1, :));
yline(ax2, [-0.5 0.5], ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.8);
ylabel(ax2, 'Lệch (xung)');
xlabel(ax2, 'Thời gian từ lúc bắt đầu lượt (ms)');
xlim(ax2, [200 620]); ylim(ax2, [-1.3 1.3]);
linkaxes([ax1 ax2], 'x');
for ax = [ax1 ax2]                      % luoi phu = moc khung 10 ms
    ax.XAxis.MinorTickValues = 200:10:620;
    ax.XMinorGrid = 'on';
end

fprintf(['lich STEP: %d STEP trong 75 khung; max |N - u| trong 200..620 ms: rai deu %.3f, ' ...
    'diem cat nua buoc %.3f STEP\n'], numel(nua), max(abs(Ne(c) - ul(c))), max(abs(Nn(c) - ul(c))));
datn_luu(f, 'lap_lich_step');
