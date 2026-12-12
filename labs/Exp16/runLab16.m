function [result,simulation] = runLab16(wires,armatureVoltage,fieldResistance,options)
% Apply the student's connections to the physical machine and read the sensors.
arguments
    wires (:,2) string
    armatureVoltage (1,1) double {mustBeFinite,mustBeInRange(armatureVoltage,0,120)}
    fieldResistance (1,1) double {mustBeFinite,mustBeInRange(fieldResistance,0,100)}
    options.StopTime (1,1) double {mustBeFinite,mustBePositive}=3
    options.MaxStep (1,1) double {mustBeFinite,mustBePositive}=.00025
    options.RelTol (1,1) double {mustBeFinite,mustBePositive}=1e-5
end
[studentWires, nets, terminalIds,roles] = validateWiring(wires);
model = "Exp16_backend";
modelFile = fullfile(fileparts(mfilename('fullpath')),model+".slx");
if ~isfile(modelFile)
    error('Lab16:MissingModel','Keep Exp16_backend.slx in the same folder as the app.');
end
if bdIsLoaded(model)
    error('Lab16:ModelInUse','Close Exp16_backend in Simulink before clicking Run.');
end

% Keep generated Simulink files out of the App folder and restore the
% caller's cache settings when this run closes.
fileConfig = Simulink.fileGenControl('getConfig');
cache = sessionCache();
restoreCache = onCleanup(@() Simulink.fileGenControl('setConfig','config',fileConfig)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',cache,'createDir',true);

autosave = get_param(0,'AutoSaveOptions');
runOptions = autosave;
runOptions.SaveBackupOnUpdate = false;
runOptions.SaveOnModelUpdate = false;
set_param(0,'AutoSaveOptions',runOptions);
restore = onCleanup(@() set_param(0,'AutoSaveOptions',autosave)); %#ok<NASGU>
load_system(modelFile);
closeModel = onCleanup(@() close_system(model,0)); %#ok<NASGU>
wiring = model+"/WIRING";
applyWiring(wiring,studentWires);
auditWiring(wiring,terminalIds,nets);


ws = get_param(model,'ModelWorkspace');
ws.assignin('ArmatureVoltage',armatureVoltage);
ws.assignin('FieldResistance',fieldResistance);
stop = options.StopTime;
if stop<3,error('Lab16:NotSettled','At least 3 s is required before recording steady readings.');end
input = Simulink.SimulationInput(model);
input = input.setModelParameter('StopTime',num2str(stop),'MaxStep',num2str(options.MaxStep), ...
    'RelTol',num2str(options.RelTol),'ReturnWorkspaceOutputs','on','TimeOut',180);
simulation = sim(input);
for name = ["V1","V2","A1","A2","A3","W1","W2","RPM"]
    isAC = startsWith(name,["V","A"]);
    result.(name) = measure(simulation,name,stop,isAC);
end
physical=woundRotorParameters;
result.RPM=measure(simulation,"RPM",stop,false,.2);
previous=measure(simulation,"RPM",stop-.2,false,.2);
if abs(result.RPM-previous)>.1
    error('Lab16:NotSettled','The shaft has not settled. Increase StopTime before recording a reading.');
end
order=roles.statorOrder;inversions=0;
for a=1:2,for b=a+1:3,inversions=inversions+(order(a)>order(b));end,end
result.synchronousRPM=60*physical.frequency/physical.polePairs*(-1)^inversions;
result.slip=1-result.RPM/result.synchronousRPM;
result.rotorFrequency=physical.frequency*abs(result.slip);
if result.rotorFrequency>=1
    width=floor(result.rotorFrequency)/result.rotorFrequency;
    result.(roles.rotorMeter)=measure(simulation,roles.rotorMeter,stop,true,width);
    result.rotorRMSMethod="complete rotor cycles";
else
    % A short one-phase window is phase-biased near synchronous speed.
    % Balanced three-phase sensor energy gives the line RMS even below 1 Hz.
    t=linspace(stop-.2,stop,2401)';v=zeros(numel(t),3);
    for k=1:3,v(:,k)=sample(simulation,"VR"+k,t);end
    line=v-v(:,[2 3 1]);
    result.(roles.rotorMeter)=sqrt(trapz(t,sum(line.^2,2)/3)/.2);
    result.rotorRMSMethod="balanced three-phase sensor RMS";
end
result.E1=result.(roles.supplyMeter);result.E2=result.(roles.rotorMeter);
result.inputPower=result.W1+result.W2;
result.roles=roles;
end

function folder = sessionCache()
persistent sessionFolder
if isempty(sessionFolder), sessionFolder = tempname; end
folder = sessionFolder;
end

function [wires, nets, names,roles] = validateWiring(wires)
% Compare complete equipotential nodes, independent of jumper order or redundant loops.
names = ["FA_A","FA_B","FA_C","PFD_plus","PFD_minus","PVD_plus","PVD_minus", ...
    "W_Ain","W_Bin","W_Cin","W_Aout","W_Bout","W_Cout", ...
    "A1_plus","A1_minus","A2_plus","A2_minus","A3_plus","A3_minus", ...
    "V1_plus","V1_minus","V2_plus","V2_minus","G"+(1:9),"M"+[1 2 5 6 7 8]];
[known,idx] = ismember(wires,names);
if isempty(wires) || ~all(known,'all') || any(idx(:,1)==idx(:,2))
    error('Lab16:Wiring','Connect the circuit in Figure 16-3 using its numbered terminals.');
end
g = graph(idx(:,1),idx(:,2),[],numel(names));
nets = conncomp(g);
    function n = node(ids)
        [~,ix] = ismember(ids,names); n = nets(ix);
    end
    function group(ids)
        n = node(ids);
        if any(n~=n(1)) || nnz(nets==n(1))~=numel(ids)
            error('Lab16:Wiring','Check the electrical node at %s against Figure 16-3.',strjoin(ids,', '));
        end
    end
    function p = oriented(ids,source)
        if node(ids(2))==node(source), ids=fliplr(ids); end
        p=ids;
    end
% The variable DC leads can be reversed for reverse rotation.
arm=oriented(["M2","M1"],"PVD_plus");
group(["PVD_plus",arm(1)]);group(["PVD_minus",arm(2)]);
group(["PFD_plus","M5"]);group(["M6","M7"]);group(["M8","PFD_minus"]);
group(["G4","G5","G6"]);group("G9");
if any(node(["V1_plus","V1_minus"])==node("FA_A"))
    supplyMeter="V1"; rotorMeter="V2";
else
    supplyMeter="V2"; rotorMeter="V1";
end
rot=oriented(rotorMeter+["_plus","_minus"],"G7");
group(["G7",rot(1)]);group(["G8",rot(2)]);
lineV=oriented(supplyMeter+["_plus","_minus"],"FA_A");
% Trace one series ammeter per line. Either lead orientation and either side of
% the wattmeter are equivalent. The motor phases can be permuted for reversal.
for k=1:3
    phases=["A","B","C"]; ph=phases(k);
    supply="FA_"+ph; win="W_"+ph+"in"; wout="W_"+ph+"out";
    sourceGroup=supply;
    if k<3, sourceGroup=[supply,lineV(k)]; end
    before=node(supply)~=node(win);
    if before, near=supply; else, near=wout; end
    meterIds=["A1_plus","A1_minus","A2_plus","A2_minus","A3_plus","A3_minus"];
    match=find(node(meterIds)==node(near));
    if numel(match)~=1
        error('Lab16:Wiring','Put one AC ammeter in series with phase %s.',ph);
    end
    input=meterIds(match);other=meterIds(match+(-1)^(match+1));
    if before
        group([sourceGroup,input]);group([other,win]);load=wout;
    else
        group([sourceGroup,win]);group([wout,input]);load=other;
    end
    stator=["G1","G2","G3"];motorEnd=stator(node(stator)==node(load));
    if numel(motorEnd)~=1
        error('Lab16:Wiring','Connect the output of phase %s to one stator winding.',ph);
    end
    group([load,motorEnd]);
    statorOrder(k)=str2double(extractAfter(motorEnd,"G")); %#ok<AGROW>
end
roles=struct('supplyMeter',supplyMeter,'rotorMeter',rotorMeter,'statorOrder',statorOrder);
% Feed one spanning tree of the student's own branches to Simscape.
edgeIds=unique(sort(idx,2),'rows');
tree=minspantree(graph(edgeIds(:,1),edgeIds(:,2),[],numel(names)),'Type','forest');
wires=names(tree.Edges.EndNodes);
% G9 is intentionally open and has no wire segment to audit.
active=ismember(names,unique(wires));names=names(active);nets=nets(active);
end

function applyWiring(system,wires)
lines = find_system(system,'SearchDepth',1,'FindAll','on','Type','line');
while ~isempty(lines)
    delete_line(lines(1));
    lines = find_system(system,'SearchDepth',1,'FindAll','on','Type','line');
end
terminals = unique(wires);
handles = zeros(size(terminals));
for k = 1:numel(terminals)
    handles(k) = terminalPort(system+"/"+terminals(k));
end
[~,ports] = ismember(wires,terminals);
% Grow each tree from its root so every branch joins a new port.
network = graph(ports(:,1),ports(:,2),[],numel(terminals));
nets = conncomp(network);
for net = unique(nets)
    root = find(nets == net,1);
    edges = bfsearch(network,root,'edgetonew');
    for k = 1:size(edges,1)
        add_line(system,handles(edges(k,1)),handles(edges(k,2)),'autorouting','on');
    end
end
end

function port = terminalPort(block)
handles = get_param(block,'PortHandles');
port = [handles.LConn,handles.RConn];
if numel(port) ~= 1
    error('Lab16:BackendPort','Expected one conserving port at %s.',block);
end
end

function auditWiring(system,terminals,expected)
% Simscape branches may be siblings: read LineChildren from the
% junction's line rather than relying on a branch's LineParent alone.
lines = find_system(system,'SearchDepth',1,'FindAll','on','Type','line');
connections = zeros(0,2);
for k = 1:numel(lines)
    children = get_param(lines(k),'LineChildren');
    related = [children(:);get_param(lines(k),'LineParent')];
    related = related(related>0 & related~=lines(k));
    [valid,indices] = ismember(related,lines);
    if ~all(valid)
        error('Lab16:WiringAudit','A dynamic wire points outside WIRING.');
    end
    connections = [connections;repmat(k,numel(indices),1),indices(:)]; %#ok<AGROW>
end
segments = conncomp(graph(connections(:,1),connections(:,2),[],numel(lines)));
terminalLines = zeros(size(terminals));
for k = 1:numel(terminals)
    port = terminalPort(system+"/"+terminals(k));
    line = get_param(port,'Line');
    [connected,index] = ismember(line,lines);
    if ~isscalar(connected) || ~connected
        error('Lab16:WiringAudit','No dynamic connection at %s.',terminals(k));
    end
    terminalLines(k) = index;
end
[~,~,actual] = unique(segments(terminalLines),'stable');
[~,~,expected] = unique(expected,'stable');
if ~isequal(actual(:),expected(:))
    error('Lab16:WiringAudit','The model connections differ from the student circuit.');
end
end

function [value,samples] = measure(simulation,name,stop,useRMS,width)
if nargin<5,width=1;end
series = simulation.get(name);
if ~isa(series,'timeseries') || numel(series.Time) ~= numel(series.Data)
    error('Lab16:Signal','Expected one time-stamped signal for %s.',name);
end
[time,rows] = unique(double(series.Time(:)),'last');
data = double(series.Data(:));
data = data(rows);
start = stop - width;
if numel(time) < 2 || any(~isfinite(time)) || any(~isfinite(data)) || ...
        time(1) > start || time(end) < stop-1e-8
    error('Lab16:Signal','Simulation did not log the full measurement window for %s.',name);
end
stop = min(stop,time(end));
inside = time > start & time < stop;
times = [start;time(inside);stop];
samples = [interp1(time,data,start);data(inside);interp1(time,data,stop)];
if useRMS
    value = sqrt(trapz(times,samples.^2)/(stop-start));
else
    value = trapz(times,samples)/(stop-start);
end
end

function x=sample(simulation,name,t)
s=simulation.get(name);[time,index]=unique(s.Time(:),'last');data=s.Data(:);
x=interp1(time,data(index),t);
if any(~isfinite(x)),error('Lab16:Signal','Invalid sensor samples for %s.',name);end
end
