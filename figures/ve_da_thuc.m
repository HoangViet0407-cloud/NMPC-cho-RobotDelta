% Hinh "Ba bien dang chuyen dong chuan hoa" cua do an.
% Tinh thang tu cong thuc, r = t/T: bac nam 10r^3 - 15r^4 + 6r^5, bac ba 3r^2 - 2r^3, cycloid r - sin(2 pi r)/(2 pi);
% dung yen truoc r = 0 va sau r = 1 nen gia toc bac ba nhay bac o hai dau.
% In ra: cuc dai van toc va do lon gia toc chuan hoa cua tung bien dang.
r = unique([linspace(0, 1, 2001), (3 + [-1 1]*sqrt(3))/6]);      % them hai diem cuc tri gia toc cua bac nam
ten = {'Bậc năm', 'Bậc ba', 'Cycloid'};
s = [10*r.^3 - 15*r.^4 + 6*r.^5; 3*r.^2 - 2*r.^3; r - sin(2*pi*r)/(2*pi)];
v = [30*r.^2 - 60*r.^3 + 30*r.^4; 6*r - 6*r.^2; 1 - cos(2*pi*r)];
a = [60*r - 180*r.^2 + 120*r.^3; 6 - 12*r; 2*pi*sin(2*pi*r)];
% them doan dung yen o hai ben; diem lap tai r = 0 va r = 1 cho net dung cua buoc nhay gia toc
rr = [-0.15 0 r 1 1.15];
o = zeros(3, 2); m = ones(3, 2);
y = {[o s m], [o v o], [o a o]};

mau = lines(7);
mau = mau([1 2 5], :);
kieu = {'-', '--', '-.'};
tieude = {'(a) Vị trí', '(b) Vận tốc', '(c) Gia tốc'};
nhan = {'$s/\Delta$', '$\dot{s}\,T/\Delta$', '$\ddot{s}\,T^2/\Delta$'};
gh = {[-0.05 1.05], [-0.1 2.1], [-7.2 7.2]};
vach = {0:0.5:1, 0:2, -6:3:6};

f = datn_hinh(15, 5.5);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for c = 1:3
    ax = nexttile(tl);
    hold(ax, 'on');
    h = gobjects(1, 3);
    for k = 1:3
        h(k) = plot(ax, rr, y{c}(k, :), kieu{k}, 'Color', mau(k, :), 'LineWidth', 1.4);
    end
    xlim(ax, [-0.15 1.15]); ylim(ax, gh{c});
    xticks(ax, 0:0.5:1); yticks(ax, vach{c});
    xlabel(ax, '$r = t/T$', 'Interpreter', 'latex', 'FontSize', 11);
    ylabel(ax, nhan{c}, 'Interpreter', 'latex', 'FontSize', 11);
    title(ax, tieude{c});
end
plot(ax, [0.015 0.16], [2.2 -3.4], '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.7);
text(ax, 0.17, -4.4, 'nhảy bậc', 'HorizontalAlignment', 'center');
lg = legend(ax, h, ten, 'NumColumns', 3);
lg.Layout.Tile = 'south';

for k = 1:3
    fprintf('bien dang %d: van toc max %.3f, |gia toc| max %.3f, gia toc hai dau %.3f / %.3f\n', k, max(v(k, :)), ...
        max(abs(a(k, :))), a(k, 1), a(k, end));
end
datn_luu(f, 'da_thuc');
