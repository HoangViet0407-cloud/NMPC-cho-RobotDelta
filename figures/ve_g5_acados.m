% Hinh "Bo giai nhung va acados SQP-RTI trong vong kin (SIL)" cua do an.
% So lieu: so_lieu/sil_acados/g5_vongkin_<ca>.csv, chay tren may tinh ngay 07/12/2026. Vong kin SIL tung khung 10 ms: ma
% firmware bien dich nguyen ven tren may tinh (vong cua tests/nmpc_lag_test) cho tham chieu, trang thai lenh va gia toc
% lenh cua bo giai nhung; acados SQP-RTI cau hinh MIL (rang buoc chi tai nut) thay bo giai nhung trong cung vong kin,
% cung tham chieu va gioi han tung khung, trang thai lenh khung sau = khung truoc tien mot buoc voi gia toc dau. So den
% truoc khi firmware giu lenh o cuoi luot.
% Cot CSV (khong co dong tieu de): k, tham chieu q(3) v(3), nhung q(3) v(3) u(3), acados q(3) v(3) u(3); don vi rad,
% rad/s, rad/s^2.
% Ca: q2 gap - dat 3 chu ky, tran toc do 40 deg/s; q4 chu ky 0,8 s, nang 40 mm, 2 chu ky, tran mo-men 0,85 N*m.
% Lech = max qua ba khop |q - q_thamchieu|; buoc doi toc do moi khung = max qua ba khop |u|*dt (= v_k+1 - v_k), cua tham
% chieu = max qua ba khop |v_k+1 - v_k|. Ket qua SIL / mo phong tren may tinh, khong phai tren robot.
% In ra: lech lon nhat va RMS (ba khop, moi khung), buoc doi lon nhat, so khung; voi q2 them luc tham chieu vuot tran
% va luc lenh bat dau lech tham chieu (> 0,01 deg).
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'sil_acados');
ca = {'q2_tran40', 'q4_m85'};
tieude = {'q2, trần tốc độ 40°/s', 'q4 0,8 s, trần mô-men 0,85 N·m'};
tdau = [2.5 1.8];                     % bo doan dau, khi chua co rang buoc tich cuc
ymax = [4 2; 20 50];                  % hang 1: lech, hang 2: buoc doi; cot: ca
chu = 'abcd';
dt = 0.01; r2d = 180/pi;
mau = lines(7);
xam = [0.5 0.5 0.5];

f = datn_hinh(15, 9.7);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for c = 1:2
    M = readmatrix(fullfile(src, ['g5_vongkin_' ca{c} '.csv']));
    t = M(:, 1)*dt;
    rq = M(:, 2:4); rv = M(:, 5:7);
    qf = M(:, 8:10); uf = M(:, 14:16);
    qa = M(:, 17:19); ua = M(:, 23:25);
    lechF = max(abs(qf - rq), [], 2)*r2d;
    lechA = max(abs(qa - rq), [], 2)*r2d;
    buocF = max(abs(uf), [], 2)*dt*r2d;
    buocA = max(abs(ua), [], 2)*dt*r2d;
    buocR = max(abs(diff([rv; rv(end, :)])), [], 2)*r2d;

    ax = nexttile(tl, c);
    hold(ax, 'on');
    plot(ax, t, lechF, '-', 'Color', mau(1, :));
    plot(ax, t, lechA, '-', 'Color', mau(2, :), 'LineWidth', 0.9);
    title(ax, sprintf('(%s) %s', chu(c), tieude{c}));
    xlim(ax, [tdau(c) t(end)]); ylim(ax, [0 ymax(1, c)]);
    xticklabels(ax, {});
    if c == 1, ylabel(ax, 'Lệch (°)'); end

    ax = nexttile(tl, c + 2);
    hold(ax, 'on');
    hR = plot(ax, t, buocR, '-', 'Color', xam, 'LineWidth', 0.8);
    hF = plot(ax, t, buocF, '-', 'Color', mau(1, :));
    hA = plot(ax, t, buocA, '-', 'Color', mau(2, :), 'LineWidth', 0.9);   % net lien: net dut lam vo cac dinh hep
    title(ax, sprintf('(%s) %s', chu(c + 2), tieude{c}));
    xlim(ax, [tdau(c) t(end)]); ylim(ax, [0 ymax(2, c)]);
    xlabel(ax, 'Thời gian (s)');
    if c == 1
        ylabel(ax, 'Bước đổi tốc độ (°/s)');
        axc = ax; hc = [hF hA hR];
    end

    fprintf(['%s: lech max nhung %.3f acados %.3f deg, RMS %.4f | %.4f deg; buoc doi max nhung %.2f acados %.2f ' ...
        'tham chieu %.2f deg/s; %d khung\n'], ca{c}, max(lechF), max(lechA), sqrt(mean((qf - rq).^2, 'all'))*r2d, ...
        sqrt(mean((qa - rq).^2, 'all'))*r2d, max(buocF), max(buocA), max(buocR), numel(t));
    if c == 1
        fprintf('   tham chieu vuot 40 deg/s lan dau %.2f s; lech > 0,01 deg tu %.2f s (nhung), %.2f s (acados)\n', ...
            t(find(max(abs(rv), [], 2)*r2d > 40, 1)), t(find(lechF > 0.01, 1)), t(find(lechA > 0.01, 1)));
    end
end
lg = legend(axc, hc, {'Bộ giải nhúng (firmware, SIL)', 'acados SQP-RTI (cấu hình MIL)', 'Tham chiếu'}, ...
    'NumColumns', 3);
lg.ItemTokenSize = [20 18];               % mau net ngan hon mac dinh (30) de ba muc vua mot dong
lg.Layout.Tile = 'south';
datn_luu(f, 'g5_acados');
