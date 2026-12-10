function ve_tat_ca(varargin)
%VE_TAT_CA Ve lai 15 do thi cua do an thanh PNG 400 dpi.
%   ve_tat_ca                      ve ca 15 hinh (khoang 1 phut)
%   ve_tat_ca('den_diem', ...)     chi ve cac hinh co ten PNG cho truoc (khong co duoi .png)
%   Moi hinh do tap lenh ve_<ten>.m trong thu muc nay ve, so lieu doc trong so_lieu/ (xem README.md).
%   Hinh ghi vao out/; dat bien moi truong DATN_FIG_OUT de ghi ra thu muc khac.
ds = {'da_thuc', ...                                                                % chuong 2
      'duong_tron_saiso', 've_chu_uet', 'den_diem', 'gioi_han_momen_80', ...      % chuong 3
      'lap_lich_step', 'g5_acados', ...                                            % chuong 4
      'hinh_xuyen', 'mien_lam_viec', 'doi_chieu_q1_q3', 'tran_toc_do_robot', ...   % chuong 5
      'tran_momen_robot', 'luoi_cham_saiso', 'lap_lai_dau_but', 'ha_but_encoder'};
if nargin > 0, ds = varargin; end
for i = 1:numel(ds)
    fprintf('--- %s\n', ds{i});
    chay(fullfile(fileparts(mfilename('fullpath')), ['ve_' ds{i} '.m']));
end
end

function chay(tep)
% moi script chay trong workspace rieng cua lan goi ham nay, khong dung lai bien cua script truoc
run(tep);
end
