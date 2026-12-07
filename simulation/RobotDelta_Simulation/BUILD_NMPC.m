% BUILD_NMPC  Generate a fresh acados solver and S-function on this computer.
% First install external dependencies as described in README.md.
% Use a fresh MATLAB session if a previously loaded solver DLL is locked.
run(fullfile(fileparts(mfilename('fullpath')),'START_HERE.m'));
assert(~isempty(mex.getCompilerConfigurations('C','Selected')), ...
    'Select a supported C compiler first: mex -setup C');
rd_acados;
rdBundleSolver = RobotDelta_NMPC_build(true);
clear rdBundleSolver
build_RobotDelta_NMPC;
fprintf('\nNMPC build finished. Try: R = nmpc_move_point([-18 -40 -380],2);\n');
