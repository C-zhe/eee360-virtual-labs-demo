function app=openLab18(procedure)
% Open either standalone Lab 18 procedure from this folder.
arguments
    procedure (1,1) double {mustBeMember(procedure,[1 2])}=1
end
folder=fullfile(fileparts(mfilename('fullpath')),sprintf('proc%d',procedure));
addpath(folder);
app=feval(sprintf('Exp18proc%d_main',procedure));
end
