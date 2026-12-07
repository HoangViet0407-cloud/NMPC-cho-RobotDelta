function rd_addpath()
%RD_ADDPATH  Them cac thu muc du an RobotDelta vao MATLAB path.
%   Dung chung cho project startup va PostLoadFcn/InitFcn cua ca hai model.
%   Luon nap du path, ke ca khi params da co nhung nmpc/work con thieu.

root = fileparts(fileparts(mfilename('fullpath')));
sub  = {'models','models/import','params','lib','cad/export','cad/solidworks', ...
        'tools','experiments','experiments/tests','experiments/hardware','nmpc','work'};
if ~isfolder(fullfile(root,'work')), mkdir(fullfile(root,'work')); end
addpath(strjoin(fullfile(root, sub), pathsep));
try
    Simulink.fileGenControl('set','CacheFolder',fullfile(root,'work'), ...
        'CodeGenFolder',fullfile(root,'work'),'createDir',true);
catch
end
end
