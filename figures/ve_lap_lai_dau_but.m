% Hinh "Cham but vao cung mot diem tu hai phia" cua do an.
% So lieu: so_lieu/robot_lap_lai, robot cham but bang lenh q4 ngay 07/12/2026.
%   *.png               anh chup vet muc, chup tu tren xuong, dung o phia M1 (x robot sang phai, y robot len tren)
%   vong_tron_khop.csv  ti le anh (px/mm, do theo luoi in tren giay) va cac hinh tron khop vao vet muc. Toa do tinh bang
%                       diem anh, diem tren trai la (0; 0), y xuong. phia 1 / 2 = but toi P (0;-8;-420) tu
%                       A (-50;20;-400) / (50;-20;-400), phia 0 = ha thang dung.
% Moi o la khung 4,8 x 4,8 mm cat tu anh goc quanh vet muc, chong hinh tron da khop; mui ten = huong but di toi P trong
% mat phang ngang. In ra: duong kinh cac hinh tron, khoang cach va huong hai tam.
goc = fileparts(mfilename('fullpath'));
tm = fullfile(goc, 'so_lieu', 'robot_lap_lai');
v = readtable(fullfile(tm, 'vong_tron_khop.csv'), 'TextType', 'string');
o = {'hai_cham_A_P_A_hai_phia.png', {'(a) Lượt 1', 'hai phía'}
     'lan2_1_phia1_x10.png',        {'(b) Lượt 2', 'phía 1'}
     'lan2_2_hai_phia_x10.png',     {'(c) Lượt 2', 'thêm phía 2'}
     'lan2_3_thang_dung_x10.png',   {'(d) Thẳng đứng', '10 lần'}
     'lan2_4_cham_don.png',         {'(e) Thẳng đứng', '1 lần'}};
assert(height(v) == 7 && all(ismember(v.anh, o(:, 1))), 'vong_tron_khop.csv khong du 7 hinh tron cua 5 anh');
nua = 2.4;                              % nua canh khung (mm)
P = [0 -8];
A = [-50 20; 50 -20];
mau = lines(7);
mauv = mau([5 1 2], :);                 % phia 0 / 1 / 2; phia 1, 2 cung mau voi hinh duong ha but

canh = 2.84;                            % canh moi o va khe giua hai o (cm): 5 anh chup rieng nen khong de dinh nhau
khe = 0.18;
f = datn_hinh(15, 3.9);
g = linspace(0, 2 * pi, 181);
for i = 1:size(o, 1)
    c = v(v.anh == o{i, 1}, :);
    px = (c.px_mm_x(1) + c.px_mm_y(1)) / 2;
    anh = imread(fullfile(tm, o{i, 1}));
    cot = round(mean(c.tam_x_px) - nua * px):round(mean(c.tam_x_px) + nua * px) - 1;
    hang = round(mean(c.tam_y_px) - nua * px):round(mean(c.tam_y_px) + nua * px) - 1;

    ax = axes(f, 'Units', 'centimeters', 'Position', [0.04 + (i - 1) * (canh + khe), 0.04, canh, canh]);
    image(ax, (cot([1 end]) - cot(1)) / px, (hang([1 end]) - hang(1)) / px, anh(hang + 1, cot + 1, 1:3), ...
        'Interpolation', 'bilinear');
    axis(ax, 'image');
    hold(ax, 'on');
    for k = 1:height(c)
        m = mauv(c.phia(k) + 1, :);
        tam = [c.tam_x_px(k) - cot(1), c.tam_y_px(k) - hang(1)] / px;
        r = c.ban_kinh_px(k) / px;
        plot(ax, tam(1) + r * cos(g), tam(2) + r * sin(g), 'Color', m, 'LineWidth', 1.3);
        if c.phia(k) > 0
            d = (P - A(c.phia(k), :)) .* [1 -1];        % truc y cua anh huong xuong
            d = d / norm(d);
            mui_ten(ax, tam - d * (r + 0.83), tam - d * (r + 0.08), m);
        end
    end
    set(ax, 'YDir', 'reverse', 'XTick', [], 'YTick', [], 'Layer', 'top');
    td = title(ax, o{i, 2}, 'Units', 'centimeters');
    td.Position(2) = canh + 0.16;
    if i == 1
        plot(ax, [0.3 1.3], [4.45 4.45], 'k', 'LineWidth', 2);
        text(ax, 0.8, 4.3, '1 mm', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'BackgroundColor', 'w', 'Margin', 0.5);
    end

    fprintf('%s: %.2f px/mm, d hinh tron khop%s mm', o{i, 1}, px, sprintf(' %.2f', 2 * c.ban_kinh_px / px));
    if height(c) == 2
        e = [diff(c.tam_x_px) / c.px_mm_x(1), diff(c.tam_y_px) / c.px_mm_y(1)];
        fprintf('; hai tam cach %.2f mm, huong %.1f deg trong anh', norm(e), atan2d(e(2), e(1)));
    end
    fprintf('\n');
end
datn_luu(f, 'lap_lai_dau_but');

function mui_ten(ax, dau, cuoi, m)
% Mui ten dau dac tu dau toi cuoi (mm): dau mui ten dai 0,28 mm, rong 0,26 mm.
d = (cuoi - dau) / norm(cuoi - dau);
n = [-d(2) d(1)];
chan = cuoi - 0.28 * d;
plot(ax, [dau(1) chan(1)], [dau(2) chan(2)], 'Color', m, 'LineWidth', 1.3);
dinh = [cuoi; chan + 0.13 * n; chan - 0.13 * n];
patch(ax, dinh(:, 1), dinh(:, 2), m, 'EdgeColor', 'none');
end
