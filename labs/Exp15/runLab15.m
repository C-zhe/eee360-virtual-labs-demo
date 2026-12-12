function [result, simulation, appliedWires, physicalNets] = runLab15(wires, voltage, fieldResistance, torque, fieldOn, previousState)
%RUNLAB15 Apply the student's wiring and read meters from the Lab 15 SLX.
arguments
    wires (:,2) string
    voltage (1,1) double {mustBeFinite, mustBeInRange(voltage,0,208)}
    fieldResistance (1,1) double {mustBeFinite, mustBeInRange(fieldResistance,0,150)}
    torque (1,1) double {mustBeFinite, mustBeInRange(torque,0,100)}
    fieldOn (1,1) logical
    previousState struct = struct()
end

[studentWires, nets, terminalIds, meterForRole] = validateWiring(wires);
model = "Exp15_backend";
modelFile = fullfile(fileparts(mfilename('fullpath')),model+".slx");
if ~isfile(modelFile)
    error('Lab15:MissingModel','Keep Exp15_backend.slx in the same folder as the app.');
end
if bdIsLoaded(model)
    error('Lab15:ModelInUse','Close Exp15_backend in Simulink before clicking Run.');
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
physicalNets = auditWiring(wiring,terminalIds,nets);
appliedWires = studentWires;

% The power supply panel rounds a 120 V phase voltage to 208 V line-to-line.
if voltage == 208
    voltage = sqrt(3)*120;
end
angle = 0;
speed = 0;
if all(isfield(previousState,{'nets','angle','speed'})) && isequal(previousState.nets,nets)
    angle = previousState.angle;
    speed = previousState.speed;
end
workspace = get_param(model,'ModelWorkspace');
workspace.assignin('ACVoltage',voltage);
workspace.assignin('FieldResistance',fieldResistance);
workspace.assignin('LoadTorque',torque);
workspace.assignin('FieldSwitch',double(fieldOn));
workspace.assignin('InitialAngle',angle);
workspace.assignin('InitialSpeed',speed);

stop = 5;
input = Simulink.SimulationInput(model);
input = input.setModelParameter('StartTime','0','StopTime',num2str(stop), ...
    'ReturnWorkspaceOutputs','on','FastRestart','off','TimeOut',180);
simulation = sim(input);

% SLX signal names identify physical sensors. The connected circuit determines
% which sensors require AC RMS and which report a signed DC mean.
sensor = ["IA","VAB","IDC","VDC"];
channel = sensor(meterForRole);
result.I1 = measure(simulation,channel(1),stop,true);
result.V1 = measure(simulation,channel(2),stop,true);
result.I2 = measure(simulation,channel(3),stop,false);
result.V2 = measure(simulation,channel(4),stop,false);
result.meterValues = zeros(1,4);
result.meterValues(meterForRole) = [result.I1,result.V1,result.I2,result.V2];
result.W1 = measure(simulation,"W1",stop,false);
result.W2 = measure(simulation,"W2",stop,false);
[result.RPM, speedSamples] = measure(simulation,"RPM",stop,false);
[~, angleSamples] = measure(simulation,"ANGLE",stop,false);
% Check electrical-angle lock as well as speed; slipping can be within 1% RPM.
result.synchronized = fieldOn && abs(result.I2) > .001 && ...
    all(abs(speedSamples-1800) <= 1) && max(angleSamples)-min(angleSamples) <= .01;
result.state = struct('nets',nets,'angle',mod(angleSamples(end)+pi,2*pi)-pi, ...
    'speed',speedSamples(end)*pi/30);
end

function folder = sessionCache()
persistent sessionFolder
if isempty(sessionFolder)
    sessionFolder = tempname;
end
folder = sessionFolder;
end

function [wires, nets, names, meterForRole] = validateWiring(wires)
if isempty(wires)
    error('Lab15:Wiring','Connect the circuit shown in Figure 15-2.');
end
% Each cell describes the terminals sharing one electrical node.
common = {
    ["VA_B","W_Bin","V1_minus"]
    ["VA_C","W_Cin"]
    ["W_Bout","G2"]
    ["W_Cout","G3"]
    ["G4","G5","G6"]
    ["PFD_plus","A2_plus","V2_plus"]
    ["A2_minus","G7"]
    ["PFD_minus","G8","V2_minus"]
    ["FA_A","M1"]
    ["FA_N","M2"]
    };
beforeWattmeter = {["VA_A","A1_plus","V1_plus"];["A1_minus","W_Ain"];["W_Aout","G1"]};
afterWattmeter = {["VA_A","W_Ain","V1_plus"];["W_Aout","A1_plus"];["A1_minus","G1"]};
names = [common{:},beforeWattmeter{:}];
[known, indices] = ismember(wires,names);
if ~all(known,'all') || any(indices(:,1) == indices(:,2))
    error('Lab15:Wiring','Use two different Lab 15 terminals for each wire.');
end
network = graph(indices(:,1),indices(:,2),[],numel(names));
nets = conncomp(network);

% For validation only, name the meters by their roles in Figure 15-2.
% The actual Simscape wiring and the subsequent audit use the original jack IDs.
roleNames = names;
meterForRole = 1:4;
meterPorts = ["A1_plus","A1_minus","A2_plus","A2_minus"; ...
              "V1_plus","V1_minus","V2_plus","V2_minus"];
dcAnchor = ["G7","PFD_minus"];
for k = 1:2
    [~,ports] = ismember(meterPorts(k,:),names);
    if nets(ports(2)) == nets(names == dcAnchor(k))
        roleNames(ports) = meterPorts(k,[3 4 1 2]);
        meterForRole([k k+2]) = [k+2 k];
    end
end
[commonOK, group] = checkNets(common,roleNames,nets);
if ~commonOK
    [~,ports] = ismember(group,roleNames);
    error('Lab15:Wiring','Check the connections at %s against Figure 15-2.',strjoin(names(ports),', '));
end
if ~checkNets(beforeWattmeter,roleNames,nets) && ~checkNets(afterWattmeter,roleNames,nets)
    error('Lab15:Wiring',['Keep the AC voltmeter across variable AC A and B and put the ' ...
        'AC ammeter in series with phase A. Check the wattmeter input and output terminals.']);
end

% Keep the student's branches. Redundant connections within a node do not
% add an electrical path, so only omit edges that would close a wire loop.
indices = unique(sort(indices,2),'rows');
roots = 1:numel(names);
keep = false(size(indices,1),1);
for k = 1:size(indices,1)
    a = roots(indices(k,1));
    b = roots(indices(k,2));
    if a ~= b
        keep(k) = true;
        roots(roots == b) = a;
    end
end
wires = names(indices(keep,:));
end

function [ok, group] = checkNets(groups,names,nets)
for k = 1:numel(groups)
    group = groups{k};
    [~,members] = ismember(group,names);
    actual = find(nets == nets(members(1)));
    if ~isequal(sort(members),actual)
        ok = false;
        return
    end
end
ok = true;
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
    error('Lab15:BackendPort','Expected one conserving port at %s.',block);
end
end

function physicalNets = auditWiring(system,terminals,expected)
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
        error('Lab15:WiringAudit','A dynamic wire points outside WIRING.');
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
        error('Lab15:WiringAudit','No dynamic connection at %s.',terminals(k));
    end
    terminalLines(k) = index;
end
[~,~,actual] = unique(segments(terminalLines),'stable');
[~,~,expected] = unique(expected,'stable');
if ~isequal(actual(:),expected(:))
    error('Lab15:WiringAudit','The model connections differ from the student circuit.');
end
physicalNets = cell(max(actual),1);
for k = 1:numel(physicalNets)
    physicalNets{k} = sort(terminals(actual==k));
end
end

function [value,samples] = measure(simulation,name,stop,useRMS)
series = simulation.get(name);
if ~isa(series,'timeseries') || numel(series.Time) ~= numel(series.Data)
    error('Lab15:Signal','Expected one time-stamped signal for %s.',name);
end
[time,rows] = unique(double(series.Time(:)),'last');
data = double(series.Data(:));
data = data(rows);
start = stop - 12/60;
if numel(time) < 2 || any(~isfinite(time)) || any(~isfinite(data)) || ...
        time(1) > start || time(end) < stop-1e-8
    error('Lab15:Signal','Simulation did not log the full measurement window for %s.',name);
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
