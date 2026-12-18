function app=openLab20(procedure)
% Open one of the two Lab20 wiring experiments from the extracted folder.
arguments
    procedure (1,1) double {mustBeMember(procedure,[1 2])}=1
end
addpath(fileparts(mfilename('fullpath')));
app=feval(sprintf('Exp20proc%d_main',procedure));
end
