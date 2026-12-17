function app=openLab19(procedure)
% Open either standalone Lab19 procedure.
arguments
 procedure (1,1) double {mustBeMember(procedure,[1 2])}=1
end
folder=fullfile(fileparts(mfilename('fullpath')),sprintf('proc%d',procedure));
addpath(folder);app=feval(sprintf('Exp19proc%d_main',procedure));
end
