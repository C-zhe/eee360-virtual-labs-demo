function [result,simulation]=runLab18proc1(wires,phaseVoltage,loadTorque,rotorResistance,options)
% Apply the student's wiring, run Simscape, then measure physical sensor traces.
arguments
    wires (:,2) string
    phaseVoltage (1,1) double {mustBeFinite,mustBeInRange(phaseVoltage,0,120)}
    loadTorque (1,1) double {mustBeFinite,mustBeInRange(loadTorque,0,8)}
    rotorResistance (1,1) double {mustBeFinite,mustBeInRange(rotorResistance,0,16)}
    options.StopTime (1,1) double {mustBeFinite,mustBePositive}=6
    options.MaxStep (1,1) double {mustBeFinite,mustBePositive}=.00025
    options.RelTol (1,1) double {mustBeFinite,mustBePositive}=1e-5
    options.PhaseVoltage (1,1) double {mustBeFinite,mustBeInRange(options.PhaseVoltage,0,120)}=120
    options.ReferenceResistance (1,1) double {mustBeFinite,mustBePositive}=1e3
end
procedure=1;p=lab18Parameters;
[studentWires,nets,terminalIds,roles]=validateLab18Wiring(wires,procedure);
model="Exp18proc1_backend";
modelFile=fullfile(fileparts(mfilename('fullpath')),model+".slx");
if ~isfile(modelFile),error('Lab18:MissingModel','Keep the matching SLX in the same folder as the app.');end
if bdIsLoaded(model),error('Lab18:ModelInUse','Close %s in Simulink before clicking Run.',model);end
fileConfig=Simulink.fileGenControl('getConfig');
restoreCache=onCleanup(@() Simulink.fileGenControl('setConfig','config',fileConfig)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',sessionCache(),'createDir',true);
autosave=get_param(0,'AutoSaveOptions');saveOptions=autosave;
saveOptions.SaveBackupOnUpdate=false;saveOptions.SaveOnModelUpdate=false;
set_param(0,'AutoSaveOptions',saveOptions);
restore=onCleanup(@() set_param(0,'AutoSaveOptions',autosave)); %#ok<NASGU>
load_system(modelFile);closeModel=onCleanup(@() close_system(model,0)); %#ok<NASGU>
applyWiring(model+"/WIRING",studentWires);
auditWiring(model+"/WIRING",terminalIds,nets);
ws=get_param(model,'ModelWorkspace');
ws.assignin('PhaseVoltage',phaseVoltage);ws.assignin('LoadTorque',loadTorque);
ws.assignin('RotorResistance',rotorResistance);
ws.assignin('RotorReference',options.ReferenceResistance);
stop=options.StopTime;
if stop<.4,error('Lab18:MeasurementWindow','At least 0.4 s is required for a complete measurement window.');end
input=Simulink.SimulationInput(model);
input=input.setModelParameter('StopTime',num2str(stop),'MaxStep',num2str(options.MaxStep), ...
    'RelTol',num2str(options.RelTol),'MinStepSizeMsg','error','ReturnWorkspaceOutputs','on','TimeOut',180);
simulation=sim(input);
if isempty(simulation.RPM.Time)||simulation.RPM.Time(end)<stop-1e-8
    error('Lab18:IncompleteSimulation','Simulation stopped early. No partial readings are displayed.');
end
result.RPM=windowValue(simulation,"RPM",stop-.2,stop,false);
previousRPM=windowValue(simulation,"RPM",stop-.4,stop-.2,false);
result.settled=abs(result.RPM-previousRPM)<.5;
if procedure==1&&(~result.settled||stop<3)
    error('Lab18:NotSettled','The shaft has not settled. Increase StopTime before recording steady readings.');
end
order=roles.statorOrder;inversions=0;
for a=1:2,for b=a+1:3,inversions=inversions+(order(a)>order(b));end,end
synchronousRPM=60*p.frequency/p.polePairs*(-1)^inversions;
for name=["V1","A"+(1:4-procedure)]
    result.(name)=windowValue(simulation,name,stop-.2,stop,true);
end
result.TORQUE=windowValue(simulation,"TORQUE",stop-.2,stop,false)/p.NmPerLbfIn;
result.loadTorque=abs(result.TORQUE);
result.rotorResistance=rotorResistance;
result.slip=1-result.RPM/synchronousRPM;
result.rotorFrequency=p.frequency*abs(result.slip);
result.inputPower=0;result.statorCopperLoss=0;result.rotorCopperLoss=0;result.externalRotorLoss=0;
for k=1:3
    result.inputPower=result.inputPower+productMean(simulation,"VS"+k,"IS"+k,stop-.2,stop);
    result.statorCopperLoss=result.statorCopperLoss+p.Rs*windowValue(simulation,"IS"+k,stop-.2,stop,true)^2;
    irSquared=windowValue(simulation,"IR"+k,stop-.2,stop,true)^2;
    result.rotorCopperLoss=result.rotorCopperLoss+p.Rr*irSquared;
    result.externalRotorLoss=result.externalRotorLoss+max(rotorResistance,1e-6)*p.turnsRatio^2*irSquared;
end
result.shaftPower=productMean(simulation,"TORQUE","RPM",stop-.2,stop)*pi/30;
result.mechanicalLoss=p.viscous*(windowValue(simulation,"RPM",stop-.2,stop,true)*pi/30)^2;
result.phaseVoltage=ws.getVariable('PhaseVoltage');
if procedure==1
    result.W1=windowValue(simulation,"W1",stop-.2,stop,false);
    result.W2=windowValue(simulation,"W2",stop-.2,stop,false);
    result.meterInputPower=result.W1+result.W2;
    result.averageLineCurrent=mean([result.A1,result.A2,result.A3]);
    result.apparentPower=sqrt(3)*result.V1*result.averageLineCurrent;
    result.powerFactor=0;result.efficiency=0;
    if result.apparentPower>1e-8,result.powerFactor=result.meterInputPower/result.apparentPower;end
    if result.meterInputPower>1e-8,result.efficiency=result.shaftPower/result.meterInputPower;end
    result.reactivePower=sqrt(max(0,result.apparentPower^2-result.meterInputPower^2));
else
    result.I1=result.("A"+roles.lineMeter);result.I2=result.("A"+roles.rotorMeters);
    result.E1=result.V1;result.Tstart=abs(result.TORQUE);
    result.apparentPower=sqrt(3)*result.E1*result.I1;
end
result.roles=roles;
end

function folder=sessionCache()
persistent cache
if isempty(cache),cache=tempname;end
folder=cache;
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
    error('Lab18:BackendPort','Expected one conserving port at %s.',block);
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
        error('Lab18:WiringAudit','A dynamic wire points outside WIRING.');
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
        error('Lab18:WiringAudit','No dynamic connection at %s.',terminals(k));
    end
    terminalLines(k) = index;
end
[~,~,actual] = unique(segments(terminalLines),'stable');
[~,~,expected] = unique(expected,'stable');
if ~isequal(actual(:),expected(:))
    error('Lab18:WiringAudit','The model connections differ from the student circuit.');
end
end



function [t,x]=trace(simulation,name)
s=simulation.get(name);
if ~isa(s,'timeseries')||numel(s.Time)~=numel(s.Data)
    error('Lab18:Signal','Expected one time-stamped signal for %s.',name);
end
[t,ix]=unique(double(s.Time(:)),'last');x=double(s.Data(:));x=x(ix);
if numel(t)<2||any(~isfinite(t))||any(~isfinite(x))
    error('Lab18:Signal','Incomplete or invalid samples for %s.',name);
end
end

function value=windowValue(simulation,name,start,stop,rms)
[t,x]=trace(simulation,name);
if t(1)>start||t(end)<stop-1e-8,error('Lab18:Signal','Missing measurement window for %s.',name);end
stop=min(stop,t(end));inside=t>start&t<stop;
time=[start;t(inside);stop];data=[interp1(t,x,start);x(inside);interp1(t,x,stop)];
if rms,value=sqrt(trapz(time,data.^2)/(stop-start));else,value=trapz(time,data)/(stop-start);end
end

function value=productMean(simulation,a,b,start,stop)
[ta,xa]=trace(simulation,a);[tb,xb]=trace(simulation,b);
t=unique([start;ta(ta>start&ta<stop);tb(tb>start&tb<stop);stop]);
value=trapz(t,interp1(ta,xa,t).*interp1(tb,xb,t))/(stop-start);
end
