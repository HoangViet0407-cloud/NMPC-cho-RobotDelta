function [x, y] = datn_gon(x, y, saiKhac)
%DATN_GON Rut gon duong gap khuc truoc khi ve net day: giu cac dinh, bo cac diem giua doan thang.
%   [x, y] = datn_gon(x, y, saiKhac): thuat toan Douglas - Peucker, duong rut gon cach duong goc khong qua saiKhac
%   (cung don vi voi x, y). NaN ngat net duoc giu. Doan khep kin duoc ve lan them canh dau de goc xuat phat noi lien.
%   Can vi MATLAB ve net day (tu khoang 3 pt) ghep tu hang van doan rat ngan bi troi ngang va khuyet goc: dai tham
%   chieu cua hinh ve chu UET lech khoi duong TCP gan nua be day net trong khi sai so that duoi 1 um.
x = x(:); y = y(:);
dut = [0; find(isnan(x) | isnan(y)); numel(x) + 1];
xr = []; yr = [];
for i = 1:numel(dut) - 1
    k = dut(i) + 1:dut(i + 1) - 1;
    if isempty(k), continue; end
    [xd, yd] = rut_gon(x(k), y(k), saiKhac);
    if numel(xd) > 3 && hypot(xd(end) - xd(1), yd(end) - yd(1)) <= saiKhac
        xd(end + 1) = xd(2); yd(end + 1) = yd(2); %#ok<AGROW>
    end
    xr = [xr; xd; NaN]; yr = [yr; yd; NaN]; %#ok<AGROW>
end
x = xr; y = yr;
end

function [x, y] = rut_gon(x, y, saiKhac)
giu = false(numel(x), 1);
giu([1 end]) = true;
cho = [1 numel(x)];                              % cac doan [dau cuoi] con phai xet
while ~isempty(cho)
    a = cho(end, 1); b = cho(end, 2); cho(end, :) = [];
    if b - a < 2, continue; end
    k = (a + 1:b - 1)';
    dx = x(b) - x(a); dy = y(b) - y(a);
    s = ((x(k) - x(a))*dx + (y(k) - y(a))*dy)/max(dx^2 + dy^2, realmin);
    s = min(max(s, 0), 1);                       % chan vuong goc gan nhat tren doan [a b]
    [d, j] = max(hypot(x(k) - x(a) - s*dx, y(k) - y(a) - s*dy));
    if d > saiKhac
        giu(k(j)) = true;
        cho = [cho; a k(j); k(j) b]; %#ok<AGROW>
    end
end
x = x(giu); y = y(giu);
end
