% Hinh "Tac dong cua tran mo-men trong MIL" cua do an.
% So lieu: so_lieu/mil_tran_momen, mo phong ngay 07/12/2026 voi mo hinh RobotDelta_NMPC (acados SQP-RTI + Simscape, lenh
% tre mot khung, tham chieu di truoc mot khung). Gap - dat giua (-60; 0; -420) va (60; 0; -420) mm, nang 40 mm: tu tam
% toi diem dau trong 1 s roi hai chu ky 0,6 s, tong 2,2 s. Hai luot chi khac tran mo-men cua bo giai: baseline = 8,18 N*m
% (danh dinh), cap80_model = 80% dinh mo-men mo hinh cua luot danh dinh.
% *_frames.csv: moi khung 10 ms, mo-men mo hinh cua lenh NMPC o dau khung (rd_dyn_sym + quan tinh roto quy ve canh tay,
% dung bieu thuc rang buoc), guard (0 NMPC, 1 ham, 2 loi), trang thai bo giai, thoi gian giai; bo khung 2,20 s (lenh tai
% diem cuoi, sau khi quy dao ket thuc). *_tcp.csv: sai so TCP so voi tham chieu cung thoi diem (luoi Simscape).
% *_simscape.csv: mo-men o khop Simscape.
% In ra: dinh mo-men mo hinh va Simscape, tran, so khung sat / vuot tran, so khung NMPC / ham / loi, RMS theo thoi gian
% (tich phan hinh thang) va dinh sai so TCP.
goc = fileparts(mfilename('fullpath'));
src = fullfile(goc, 'so_lieu', 'mil_tran_momen');
luot = {'baseline', 'cap80_model'};
kieu = {'--', '-'};                       % luot tran 80% ve net lien de cac dinh hep o (b) ro
mau = lines(7);

f = datn_hinh(15, 8.95);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl);
hold(ax1, 'on');
ax2 = nexttile(tl);
hold(ax2, 'on');
h = gobjects(1, 2); g = gobjects(1, 2);
for k = 1:2
    fr = readtable(fullfile(src, [luot{k} '_frames.csv']));
    fr = fr(fr.t_s < 2.2 - 1e-8, :);                          % 220 khung chuyen dong 0..2,19 s
    tau = max(abs([fr.model_tau_CAD1_Nm fr.model_tau_CAD2_Nm fr.model_tau_CAD3_Nm]), [], 2);
    tc = readtable(fullfile(src, [luot{k} '_tcp.csv']));
    ss = readtable(fullfile(src, [luot{k} '_simscape.csv']));
    h(k) = plot(ax1, fr.t_s, tau, kieu{k}, 'Color', mau(k, :));
    g(k) = plot(ax2, tc.t_s, tc.tcp_error_mm, kieu{k}, 'Color', mau(k, :));
    if k == 1
        tran = 0.8*max(tau);                                  % tran cua luot cap80_model
    end
    rmsTcp = sqrt(trapz(tc.t_s, tc.tcp_error_mm.^2)/(tc.t_s(end) - tc.t_s(1)));
    fprintf(['%s: dinh mo-men mo hinh %.4f N*m, Simscape %.4f N*m; sai so TCP max %.4f mm, RMS %.4f mm; ' ...
        'log den %.2f s\n'], luot{k}, max(tau), max(abs([ss.tau_CAD1_Nm ss.tau_CAD2_Nm ss.tau_CAD3_Nm]), [], 'all'), ...
        max(tc.tcp_error_mm), rmsTcp, tc.t_s(end));
    fprintf('   %d khung: NMPC %d, ham %d, loi %d, bo giai bao loi %d, giai > 8 ms %d\n', height(fr), ...
        nnz(fr.guard == 0), nnz(fr.guard == 1), nnz(fr.guard == 2), nnz(fr.solver_status ~= 0), nnz(fr.solve_ms > 8));
    if k == 2
        fprintf('   tran %.10f N*m: %d khung trong +-0,001 N*m quanh tran, %d khung vuot tran hon 0,001 N*m\n', ...
            tran, nnz(abs(tau - tran) <= 0.001), nnz(tau > tran + 0.001));
    end
end
uistack(h(1), 'top');                     % net dut danh dinh ve tren: thay ca doan trung nhau va sai so gan 0 o (b)
uistack(g(1), 'top');
yline(ax1, tran, ':', 'trần 1,251 N·m', 'LineWidth', 0.8, 'LabelHorizontalAlignment', 'left');
ylabel(ax1, 'Mô-men (N·m)');
title(ax1, '(a) Mô-men mô hình của lệnh NMPC ở đầu khung, lớn nhất trong ba khớp');
ylim(ax1, [0.2 1.8]);
xticklabels(ax1, {});
ylabel(ax2, 'Sai số (mm)');
xlabel(ax2, 'Thời gian mô phỏng (s)');
title(ax2, '(b) Sai số TCP so với tham chiếu cùng thời điểm');
ylim(ax2, [0 1.6]);
xlim([ax1 ax2], [0 2.2]);
linkaxes([ax1 ax2], 'x');
lg = legend(ax1, h, {'Trần 8,18 N·m (danh định)', 'Trần 1,251 N·m (80% đỉnh mô hình)'}, 'NumColumns', 2);
lg.Layout.Tile = 'south';
datn_luu(f, 'gioi_han_momen_80');
