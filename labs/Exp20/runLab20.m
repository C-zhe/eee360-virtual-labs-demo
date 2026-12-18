function [result,simulation]=runLab20(wires,acVoltage,options)
% Both procedures run the same SLX. Only the conductor nets change.
arguments
 wires (:,2) string
 acVoltage (1,1) double {mustBeFinite,mustBeInRange(acVoltage,0,120)}=100
 options.StopTime (1,1) double {mustBeFinite,mustBeInRange(options.StopTime,.6,30)}=12
 options.MaxStep (1,1) double {mustBeFinite,mustBePositive}=1e-4
 options.RelTol (1,1) double {mustBeFinite,mustBePositive}=1e-6
 options.ReferenceResistance (1,1) double {mustBeFinite,mustBePositive}=1e9
 options.LogPhysics (1,1) logical=false
end
plan=validateLab20Wiring(wires);p=lab20Parameters;
m='Exp20_backend';file=fullfile(fileparts(mfilename('fullpath')),[m '.slx']);
if ~isfile(file),error('Lab20:MissingModel','Keep the backend SLX beside the app.');end
if bdIsLoaded(m),error('Lab20:ModelInUse','Close the Lab20 backend in Simulink before Run.');end
cfg=Simulink.fileGenControl('getConfig');restoreCfg=onCleanup(@()Simulink.fileGenControl('setConfig','config',cfg)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',sessionCache(),'createDir',true);
autosave=get_param(0,'AutoSaveOptions');safe=autosave;safe.SaveBackupOnUpdate=false;safe.SaveOnModelUpdate=false;
set_param(0,'AutoSaveOptions',safe);restoreSave=onCleanup(@()set_param(0,'AutoSaveOptions',autosave)); %#ok<NASGU>
load_system(file);guard=onCleanup(@()close_system(m,0)); %#ok<NASGU>
applyWiring(m+"/WIRING",plan);
ws=get_param(m,'ModelWorkspace');
ws.assignin('Machine',p);ws.assignin('ACVoltage',acVoltage);
ws.assignin('ReferenceResistance',options.ReferenceResistance);
if options.LogPhysics,set_param(m,'SimscapeLogType','all','SimscapeLogLimitData','off');end
input=Simulink.SimulationInput(m);
input=input.setModelParameter('StopTime',num2str(options.StopTime),'MaxStep',num2str(options.MaxStep), ...
 'RelTol',num2str(options.RelTol),'MinStepSizeMsg','error','ReturnWorkspaceOutputs','on','TimeOut',240);
simulation=sim(input);
stop=options.StopTime;
if simulation.RPM.Time(end)<stop-1e-8,error('Lab20:IncompleteSimulation','Simulation stopped early; no partial readings are shown.');end
result=struct('V1',measure(simulation.V1,stop-.2,stop,true), ...
 'RPM',measure(simulation.RPM,stop-.2,stop,false), ...
 'switchClosed',simulation.SWITCH_CLOSED.Data(end)>.5,'acVoltage',acVoltage);
result.previousRPM=measure(simulation.RPM,stop-.4,stop-.2,false);
result.settled=abs(result.RPM-result.previousRPM)<1;
% Read transitions at solver event times. Never substitute a threshold or
% an end-of-run average for a reclosure that did not occur.
sw=simulation.SWITCH_CLOSED;
change=diff(double(sw.Data(:)>.5));
result.openTimes=sw.Time(find(change<0)+1);
result.closeTimes=sw.Time(find(change>0)+1);
[t,ix]=unique(simulation.RPM.Time(:),'last');
rpm=simulation.RPM.Data(ix);
result.openRPM=interp1(t,rpm,result.openTimes);
result.closeRPM=interp1(t,rpm,result.closeTimes);
result.startTime=NaN;result.recloseRPM=NaN;
if ~isempty(result.openTimes),result.startTime=result.openTimes(1);end
if ~isempty(result.closeTimes),result.recloseRPM=result.closeRPM(1);end
for name=["I_MAIN","I_AUX","I_CAP","V_MAIN","V_AUX","V_CAP","V_SWITCH"]
 result.(name)=measure(simulation.get(name),stop-.2,stop,true);
end
result.sourceTerminals=plan.sourceTerminals;
result.plan=plan;result.parameters=p;
result.traces=struct();
for name=["RPM","V1","I_MAIN","I_AUX","I_CAP","V_MAIN","V_AUX","V_CAP","V_SWITCH","SWITCH_CLOSED"]
 ts=simulation.get(name);result.traces.(name)=struct('time',double(ts.Time(:)),'data',double(ts.Data));
end
end
function folder=sessionCache
persistent cache
if isempty(cache),cache=tempname;end
folder=cache;
end
function applyWiring(system,plan)
lines=find_system(system,'SearchDepth',1,'FindAll','on','Type','line');
while ~isempty(lines),delete_line(lines(1));lines=find_system(system,'SearchDepth',1,'FindAll','on','Type','line');end
ids=plan.terminalIds;ports=zeros(size(ids));
for k=1:numel(ids)
 p=get_param(system+"/"+ids(k),'PortHandles');h=[p.LConn p.RConn];
 if numel(h)~=1,error('Lab20:BackendPort','Expected one conserving port at %s.',ids(k));end
 ports(k)=h;
end
for net=unique(plan.netIds)
 ix=find(plan.netIds==net);
 for k=2:numel(ix),add_line(system,ports(ix(1)),ports(ix(k)),'autorouting','on');end
end
% Re-read line trees to check the applied conductor partition.
lines=find_system(system,'SearchDepth',1,'FindAll','on','Type','line');edges=zeros(0,2);
for k=1:numel(lines)
 children=get_param(lines(k),'LineChildren');
 related=[children(:);get_param(lines(k),'LineParent')];
 related=related(related>0 & related~=lines(k));[valid,ix]=ismember(related,lines);
 if ~all(valid),error('Lab20:WiringAudit','A wire points outside the dynamic wiring scope.');end
 edges=[edges;repmat(k,numel(ix),1),ix(:)]; %#ok<AGROW>
end
groups=conncomp(graph(edges(:,1),edges(:,2),[],numel(lines)));actual=zeros(1,sum(plan.used));expected=plan.netIds(plan.used);at=0;
for k=find(plan.used)
 at=at+1;h=get_param(ports(k),'Line');[found,ix]=ismember(h,lines);
 if ~isscalar(found)||~found,error('Lab20:WiringAudit','Missing connection at %s.',ids(k));end
 actual(at)=groups(ix);
end
if ~isequal(actual(:)==actual(:).',expected(:)==expected(:).'),error('Lab20:WiringAudit','Applied model connections differ from the student wires.');end
end
function value=measure(ts,a,b,rms)
[t,ix]=unique(double(ts.Time(:)),'last');x=double(ts.Data(:));x=x(ix);
if t(1)>a||t(end)<b-1e-8||any(~isfinite(x)),error('Lab20:Measurement','Missing or nonfinite sensor data.');end
b=min(b,t(end));ix=t>a&t<b;tq=[a;t(ix);b];xq=[interp1(t,x,a);x(ix);interp1(t,x,b)];
if rms,value=sqrt(trapz(tq,xq.^2)/(b-a));else,value=trapz(tq,xq)/(b-a);end
end
