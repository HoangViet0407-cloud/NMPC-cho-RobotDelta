function tep = datn_luu(f, ten)
%DATN_LUU Xuat hinh ra <ten>.png (400 dpi, cat sat noi dung) roi dong hinh.
%   Mac dinh ghi vao out/ trong thu muc nay; dat bien moi truong DATN_FIG_OUT de ghi vao thu muc khac.
%   Bo dung chu TeX cua MATLAB gian rong moi dau cach khi xuat anh raster (chu "x - x_0 (mm)" thanh
%   "x  -  x0  (mm)"); truoc khi xuat, doi dau cach trong moi chu dung TeX sang dau cach khong ngat char(160):
%   khoang cach ve dung nhu chu thuong ma van giu chi so duoi, chu nghieng, chu Hy Lap cua TeX.
%   So tren truc do MATLAB tu ghi dung dau cham thap phan; doi sang dau phay nhu loi van cua do an.
nbsp = char(160);
for h = findall(f, '-property', 'Interpreter')'
    if ~strcmp(get(h, 'Interpreter'), 'tex'), continue; end
    if isprop(h, 'String')
        set(h, 'String', strrep(get(h, 'String'), ' ', nbsp));
    elseif isprop(h, 'Label')
        set(h, 'Label', strrep(get(h, 'Label'), ' ', nbsp));
    end
end
for ax = findall(f, '-property', 'TickLabelInterpreter')'
    if ~strcmp(get(ax, 'TickLabelInterpreter'), 'tex'), continue; end
    for p = {'XTickLabel', 'YTickLabel', 'ZTickLabel'}
        if isprop(ax, p{1})
            s = get(ax, p{1});
            if any(contains(cellstr(s), ' '))
                set(ax, p{1}, strrep(cellstr(s), ' ', nbsp));
            end
        end
    end
end
drawnow;
for ax = findall(f, 'Type', 'axes')'
    for p = 'XY'
        s = cellstr(get(ax, [p 'TickLabel']));
        m = regexprep(s, '(\d)\.(\d)', '$1,$2');
        if ~isequal(s, m)
            assert(ax.([p 'Axis']).Exponent == 0, 'truc co he so 10^n: ghi nhan truc bang tay');
            set(ax, [p 'Tick'], get(ax, [p 'Tick']), [p 'TickLabel'], m);
        end
    end
end
ra = getenv('DATN_FIG_OUT');
if isempty(ra)
    ra = fullfile(fileparts(mfilename('fullpath')), 'out');
end
if ~exist(ra, 'dir'), mkdir(ra); end
tep = fullfile(ra, [ten '.png']);
exportgraphics(f, tep, 'Resolution', 400, 'BackgroundColor', 'white');
info = imfinfo(tep);
fprintf('%s: %d x %d px = %.2f x %.2f cm o 400 dpi\n', tep, info.Width, info.Height, ...
    info.Width / 400 * 2.54, info.Height / 400 * 2.54);
close(f);
end
