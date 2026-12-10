%% RobotDelta_JointTravel.m -- NGUON DUY NHAT cho gioi han goc canh tay (MATLAB + firmware)
% Firmware Firmware NMPC cho Robot Delta doc cac so nay qua file sinh tu dong
%   firmware/Firmware NMPC cho Robot Delta/App/Libs/ArmTravelLimits.h
% Sau khi sua file nay:
%   python tools/sync_joint_limits.py          % sinh lai header firmware
%   RobotDelta_NMPC_build(true); build_RobotDelta_NMPC   % sinh lai solver mo phong
% Kiem tra dong bo: python tools/sync_joint_limits.py --check
%
% theta = goc duong noi truc quay -> tam cap bi o dau canh tay, so voi phuong ngang,
% CUI XUONG la DUONG (cung quy uoc RobotDelta_IK va firmware). Do tren TRUC RA hop so.
% Cac vector duoi theo THU TU DONG CO VAT LY [M1 M2 M3] nhu firmware.
% GIU DINH DANG: moi truong 1 dong "JointTravel.<ten> = <so hoac [a b c]>;" (script Python doc).

% Ban do dong co -> chan CAD (hang cua G trong RobotDelta_Geometry.m), nhin tu tren:
% M1 (duoi) = CAD 3, M2 (phai) = CAD 2, M3 (trai) = CAD 1.
JointTravel.motor_to_cad = [3 2 1];

% Gioi han TREN co khi: goc DANH DINH tai canh cham cong tac hanh trinh (CTHT). [deg]
% Nguoi dung chon 04/12/2026: [11.65 11.00 13.15] -> quang ban -> CTHT danh dinh 4517/4756/4628 CNT (0.009 deg/CNT).
% Do 01/12/2026: tay nam ban, z, e + h -> 4473/4769/4640 CNT chieu nang; d, giu ban dong ha tu tu ve ban ->
% 4471/4763/4638 CNT chieu ha; trung diem 4472/4766/4639 CNT -> table_contact_deg - quang = [12.05 10.91 13.05].
% Firmware (GROUP_HOME v4, 04/12/2026) tinh lai goc nay moi lan HOME bat dau tu ban: goc ban - quang encoder cua chinh
% luot HOME; so danh dinh chi dung khi khong co so dem luc nam ban hoac quang lech qua 1 deg (05/12/2026; truoc 0,5 deg).
JointTravel.upper_switch_deg = [11.65 11.00 13.15];   % 04/12/2026 (02/12 [13.75 11.11 12.25] voi ban 54 ca ba tay;
                                                   % 30/11/2026 [14 14 14]; 27/11/2026 [14 22 14], truoc khi sua khop noi tay M2)

% Gioi han DUOI co khi: goc canh tay cham mat ban/khung co dinh. [deg]
% Do 04/12/2026 bang dien thoai tren mat tay (dao dong M1 52,2-52,4; M2 53,7-53,9; M3 54,7-54,9), de phang < 0,3 deg
% doc ca ba tay. Truoc do gia dinh 54 ca ba tay (27/11/2026).
JointTravel.table_contact_deg = [52.3 53.8 54.8];

% Khoang chua truoc goc cham ban: goc van hanh lon nhat = table_contact - clearance. [deg]
JointTravel.clearance_deg = 4;

% Hanh trinh toi da tinh tu CTHT (gioi han them, phong khi CTHT dat thap). [deg]
JointTravel.max_span_deg = 40;

% => Lim.theta (thu tu CAD) = [upper_switch, min(upper_switch + max_span, table_contact - clearance)]
%    Hien tai (04/12/2026): M1 [11.65, 48.3], M2 [11.00, 49.8], M3 [13.15, 50.8] deg (danh dinh; moi lan HOME tu ban
%    firmware thay dau CTHT bang goc tinh tu ban). 02/12: [13.75/11.11/12.25, 50]; 30/11: ca ba [14, 50]; truoc do M2 [22, 50].
