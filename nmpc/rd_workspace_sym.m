function [h_tilt2, c_gamma] = rd_workspace_sym(q, s, G)
%RD_WORKSPACE_SYM  Rang buoc vung lam viec Descartes (goc nghieng bi mat trau, goc canh tay -
%                   thanh truyen), viet duoi dang khong co ham nguoc (asin/acos) -> muot, khong
%                   diem gay, hop voi SQP. Dung chung voi RobotDelta_Metrics.m (ban mo phong /
%                   kiem tra), nhung o day la dang rang buoc cho acados.
%   [h_tilt2, c_gamma] = rd_workspace_sym(q, s, G)
%   q       : 3x1 goc tay [rad]
%   s       : 3x3, cot i = s_i (tu rd_dyn_sym: s_i = p + b_i - A_i(q_i), ||s_i|| = Lr_i)
%   h_tilt2 : 3x1, binh phuong hinh chieu cua s_i len truc chot bi d_i = e1_i x ez_i
%             goc nghieng thuc te tilt_i = asin(|d_i . s_i| / Lr_i); o day tranh asin/abs bang
%             cach rang buoc truc tiep h_tilt2_i = (d_i . s_i)^2 <= (Lr_i sin(tilt_max))^2
%   c_gamma : 3x1, cos(goc giua canh tay va thanh truyen) = u_i . s_i / Lr_i (u_i = huong canh
%             tay). gamma_i trong [gamma_min, gamma_max] (gamma giam theo cos)
%             <=> cos(gamma_max) <= c_gamma_i <= cos(gamma_min)

h_tilt2 = [0;0;0]*q(1); c_gamma = [0;0;0]*q(1);   % cung kieu voi q (double hoac SX)
for i = 1:3
    e1 = G.e1(i,:)'; ez = G.ez(i,:)';
    d  = cross(e1, ez);                                    % truc chot bi (vuong goc mat phang canh tay)
    u  = cos(q(i))*e1 - sin(q(i))*ez;                       % huong canh tay (F_i -> khuyu)
    h_tilt2(i) = (d'*s(:,i))^2;
    c_gamma(i) = (u'*s(:,i)) / G.Lr(i);
end
end
