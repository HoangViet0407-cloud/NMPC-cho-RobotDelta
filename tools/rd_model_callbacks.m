function rd_model_callbacks(model, useNmpc)
%RD_MODEL_CALLBACKS  Cai callbacks tu nap path theo vi tri file .slx.
%   Dung khi tao/cap nhat model, khong chay mo phong hoac build bo giai.
%   PostLoadFcn moi doc FileName vi PreLoadFcn chua nap xong model.
%   InitFcn nap lai path moi lan Run/Update, ke ca khi path bi thay doi.
%   Callback duoc luu truc tiep trong model, khong can tim ham nay khi mo .slx.

if nargin < 2, useNmpc = false; end
model = get_param(model,'Name');
modelLiteral = strrep(model,'''','''''');
bootstrap = sprintf(['addpath(fullfile(fileparts(get_param(''%s'',''FileName'')),' ...
    '''..'',''tools'')); rd_addpath(); RobotDelta_Params;'], modelLiteral);
init = bootstrap;
if useNmpc
    init = [init ' [Nmpc, Lim] = rd_nmpc_assert_config();'];
end
set_param(model,'PreLoadFcn','','PostLoadFcn',bootstrap,'InitFcn',init);
end
