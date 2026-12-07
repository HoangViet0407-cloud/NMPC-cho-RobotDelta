% START_HERE  Run this script after extracting the simulation-only ZIP.
% Does not connect to hardware. No MATLAB Project or saved global path needed.
rdBundleRoot = fileparts(mfilename('fullpath'));
for rdBundleName = {'RobotDelta_Sim','RobotDelta_NMPC','RobotDelta'}
    if bdIsLoaded(rdBundleName{1})
        rdBundleFile = get_param(rdBundleName{1},'FileName');
        assert(startsWith(strrep(rdBundleFile,'\','/'), ...
            [strrep(rdBundleRoot,'\','/') '/']), ...
            'Another copy of %s is open. Save your edits and close it first.',rdBundleName{1});
    end
end
addpath(rdBundleRoot,fullfile(rdBundleRoot,'tools'));
clear rd_root rd_addpath rd_local rd_acados
rd_addpath;
assert(rd_checkenv(),'Install MATLAB R2025b + Simulink + Simscape + Simscape Multibody.');
rd_local;                       % create a private config from the empty template
RobotDelta_Params;
rd_joint_limits_status;
fprintf('\nReady: %s\n',rdBundleRoot);
fprintf('Basic simulation: open_system(''RobotDelta_Sim''); then Run.\n');
fprintf('NMPC: configure acados/CasADi (README.md), then run BUILD_NMPC.\n');
fprintf('Checks: VERIFY_PACKAGE(false); after building NMPC: VERIFY_PACKAGE(true).\n');
if usejava('desktop'), open_system('RobotDelta_Sim'); end
clear rdBundleRoot rdBundleName rdBundleFile
