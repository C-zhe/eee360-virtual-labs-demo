function [result,simulation] = runLab17proc1(wires,phaseVoltage,loadTorque,options)
% Connect the student circuit, simulate the physical model, and read its sensors.
arguments
    wires (:,2) string
    phaseVoltage (1,1) double {mustBeFinite,mustBeInRange(phaseVoltage,0,120)}
    loadTorque (1,1) double {mustBeFinite,mustBeInRange(loadTorque,0,100)}
    options.StopTime (1,1) double {mustBeFinite,mustBePositive}=6
    options.MaxStep (1,1) double {mustBeFinite,mustBePositive}=.00025
    options.RelTol (1,1) double {mustBeFinite,mustBePositive}=1e-5
    options.PhaseVoltage (1,1) double {mustBeFinite,mustBeInRange(options.PhaseVoltage,0,120)}=120
    options.RotorRPM (1,1) double {mustBeFinite}=0
    options.ReferenceResistance (1,1) double {mustBeFinite,mustBePositive}=1e3
end
procedure=1;
p=lab17Parameters;
[studentWires,nets,terminalIds,roles]=validateLab17Wiring(wires,procedure);
model="Exp17proc1_backend";
modelFile=fullfile(fileparts(mfilename('fullpath')),model+".slx");
if ~isfile(modelFile),error('Lab17:MissingModel','Keep the matching SLX in the same folder as this app.');end
if bdIsLoaded(model),error('Lab17:ModelInUse','Close %s in Simulink before clicking Run.',model);end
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
ws.assignin('InstrumentReference',options.ReferenceResistance);
if roles.lineMeter>0
    set_param(model+"/A"+roles.lineMeter+"/Reference",'R','1e9');
end
stop=options.StopTime;
if stop<.4,error('Lab17:MeasurementWindow','At least 0.4 s is required for a complete measurement window.');end
input=Simulink.SimulationInput(model);
input=input.setModelParameter('StopTime',num2str(stop),'MaxStep',num2str(options.MaxStep), ...
    'RelTol',num2str(options.RelTol),'ReturnWorkspaceOutputs','on','TimeOut',180);
simulation=sim(input);
if isempty(simulation.RPM.Time)||simulation.RPM.Time(end)<stop-1e-8
    error('Lab17:IncompleteSimulation','The simulation stopped before the requested measurement interval. No partial readings are displayed.');
end
result.RPM=windowValue(simulation,"RPM",stop-.2,stop,false);
previousRPM=windowValue(simulation,"RPM",stop-.4,stop-.2,false);
result.settled=abs(result.RPM-previousRPM)<.5;
if procedure==1&&(~result.settled||stop<3)
    error('Lab17:NotSettled','The operating point has not settled. Increase StopTime before recording steady readings.');
end
order=roles.statorOrder;inversions=0;
for a=1:2,for b=a+1:3,inversions=inversions+(order(a)>order(b));end,end
synchronousRPM=60*p.frequency/p.polePairs*(-1)^inversions;
rotorFrequency=p.frequency*abs(1-result.RPM/synchronousRPM);
rotorWindow=2;
if rotorFrequency>.5,rotorWindow=max(1,floor(2*rotorFrequency))/rotorFrequency;end
if procedure==2,rotorWindow=.2;end
for name=["V1","A"+(1:4-procedure)]
    if procedure==1
        width=rotorWindow;if name=="V1",width=12/60;end
        result.(name)=windowValue(simulation,name,stop-width,stop,true);
    else
        result.(name)=windowValue(simulation,name,stop-.2,stop,true);
    end
end
result.loadTorque=abs(windowValue(simulation,"TORQUE",stop-.2,stop,false))/p.NmPerLbfIn;
if procedure==1
    result.TORQUE=windowValue(simulation,"TORQUE",stop-rotorWindow,stop,false)/0.1129848290276167;
else
    result.TORQUE=windowValue(simulation,"TORQUE",stop-.2,stop,false)/p.NmPerLbfIn;
    result.I1=result.("A"+roles.lineMeter);result.I2=result.("A"+roles.rotorMeters);
    result.E1=result.V1;result.Tstart=abs(result.TORQUE);
    result.apparentPower=sqrt(3)*result.E1*result.I1;
    % Keep switch-on peaks distinct from the locked-rotor steady readings.
    if stop>=.5
        result.switchOnPeakCurrent=startingMaximum(simulation,"A"+roles.lineMeter,true);
        result.switchOnPeakTorque=startingMaximum(simulation,"EM_TORQUE",false)/p.NmPerLbfIn;
    end
end
result.slip=1-result.RPM/synchronousRPM;
result.rotorFrequency=p.frequency*abs(result.slip);
result.inputPower=0;result.statorCopperLoss=0;result.rotorCopperLoss=0;
for k=1:3
    result.inputPower=result.inputPower+productMean(simulation,"VS"+k,"IS"+k,stop-.2,stop);
    result.statorCopperLoss=result.statorCopperLoss+p.Rs*windowValue(simulation,"IS"+k,stop-.2,stop,true)^2;
    result.rotorCopperLoss=result.rotorCopperLoss+p.Rr*windowValue(simulation,"IR"+k,stop-rotorWindow,stop,true)^2;
end
result.shaftPower=productMean(simulation,"TORQUE","RPM",stop-.2,stop)*pi/30;
result.mechanicalLoss=p.viscous*(windowValue(simulation,"RPM",stop-.2,stop,true)*pi/30)^2;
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
    error('Lab17:BackendPort','Expected one conserving port at %s.',block);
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
        error('Lab17:WiringAudit','A dynamic wire points outside WIRING.');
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
        error('Lab17:WiringAudit','No dynamic connection at %s.',terminals(k));
    end
    terminalLines(k) = index;
end
[~,~,actual] = unique(segments(terminalLines),'stable');
[~,~,expected] = unique(expected,'stable');
if ~isequal(actual(:),expected(:))
    error('Lab17:WiringAudit','The model connections differ from the student circuit.');
end
end



function [t,x]=trace(simulation,name)
s=simulation.get(name);
if ~isa(s,'timeseries')||numel(s.Time)~=numel(s.Data)
    error('Lab17:Signal','Expected one time-stamped signal for %s.',name);
end
[t,ix]=unique(double(s.Time(:)),'last');x=double(s.Data(:));x=x(ix);
if numel(t)<2||any(~isfinite(t))||any(~isfinite(x))
    error('Lab17:Signal','Incomplete or invalid samples for %s.',name);
end
end

function value=windowValue(simulation,name,start,stop,rms)
[t,x]=trace(simulation,name);
if t(1)>start||t(end)<stop-1e-8,error('Lab17:Signal','Missing measurement window for %s.',name);end
stop=min(stop,t(end));inside=t>start&t<stop;
time=[start;t(inside);stop];data=[interp1(t,x,start);x(inside);interp1(t,x,stop)];
if rms,value=sqrt(trapz(time,data.^2)/(stop-start));else,value=trapz(time,data)/(stop-start);end
end

function value=startingMaximum(simulation,name,rms)
% Maximum complete 60 Hz cycle in the first 0.5 s. Integrating before
% interpolation keeps the RMS independent of adaptive solver sample density.
[t,x]=trace(simulation,name);
if t(1)>0||t(end)<.5,error('Lab17:Signal','Missing startup samples for %s.',name);end
if rms,x=x.^2;end
integral=cumtrapz(t,x);
endTimes=(1/60:1/6000:.5)';
cycle=(interp1(t,integral,endTimes)-interp1(t,integral,endTimes-1/60))*60;
if rms,value=sqrt(max(max(cycle),0));else,value=max(abs(cycle));end
end

function value=productMean(simulation,a,b,start,stop)
[ta,xa]=trace(simulation,a);[tb,xb]=trace(simulation,b);
t=unique([start;ta(ta>start&ta<stop);tb(tb>start&tb<stop);stop]);
value=trapz(t,interp1(ta,xa,t).*interp1(tb,xb,t))/(stop-start);
end
