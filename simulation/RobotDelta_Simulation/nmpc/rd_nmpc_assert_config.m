function [Nmpc, Lim] = rd_nmpc_assert_config()
%RD_NMPC_ASSERT_CONFIG  Tu choi binary S-function khong khop tham so dang dung.
RobotDelta_Params;
fn = fullfile(rd_root(),'work','nmpc_build_config.mat');
assert(isfile(fn), 'Thieu cau hinh build: chay RobotDelta_NMPC_build(true).');
B = load(fn,'cfg'); C = B.cfg;
assert(isequaln(C.source.Nmpc,Nmpc) && isequaln(C.source.Lim,Lim) && isequaln(C.G,G) && ...
    isequaln(C.Motor,Motor) && isequaln(C.Dyn,Dyn), ...
    'Tham so da thay doi so voi binary: chay RobotDelta_NMPC_build(true); build_RobotDelta_NMPC.');
Nmpc = C.Nmpc; Lim = C.Lim; % ca overrides da dung khi build, guard phai dung cung gioi han
end
