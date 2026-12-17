function [result,simulation]=runLab19proc2(wires,dcVoltage,acVoltage,options)
arguments
 wires (:,2) string
 dcVoltage (1,1) double {mustBeFinite,mustBeInRange(dcVoltage,0,120)}=5
 acVoltage (1,1) double {mustBeFinite,mustBeInRange(acVoltage,0,120)}=120
 options.StopTime (1,1) double {mustBeFinite,mustBeInRange(options.StopTime,.6,20)}=3
 options.MaxStep (1,1) double {mustBeFinite,mustBePositive}=1e-4
 options.RelTol (1,1) double {mustBeFinite,mustBePositive}=1e-6
 options.ReferenceResistance (1,1) double {mustBeFinite,mustBePositive}=1e9
 options.LoadTorque (1,1) double {mustBeFinite,mustBeInRange(options.LoadTorque,0,3)}=0
 options.LockedRotor (1,1) logical=false
 options.HeldRPM (1,1) double {mustBeFinite}=0
 options.SpeedProfile (:,2) double {mustBeFinite} = zeros(0,2)
end
plan=validateLab19Wiring(wires);p=lab19Parameters;
m='Exp19proc2_backend';file=fullfile(fileparts(mfilename('fullpath')),[m '.slx']);
if ~isfile(file),error('Lab19:MissingModel','Keep the backend SLX beside the app.');end
if bdIsLoaded(m),error('Lab19:ModelInUse','Close the Lab19 backend in Simulink before Run.');end
cfg=Simulink.fileGenControl('getConfig');restoreCfg=onCleanup(@()Simulink.fileGenControl('setConfig','config',cfg)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',sessionCache(),'createDir',true);
autosave=get_param(0,'AutoSaveOptions');safe=autosave;safe.SaveBackupOnUpdate=false;safe.SaveOnModelUpdate=false;
set_param(0,'AutoSaveOptions',safe);restoreSave=onCleanup(@()set_param(0,'AutoSaveOptions',autosave)); %#ok<NASGU>
load_system(file);guard=onCleanup(@()close_system(m,0)); %#ok<NASGU>
applyWiring(m+"/WIRING",plan);
ws=get_param(m,'ModelWorkspace');ws.assignin('DCVoltage',dcVoltage);ws.assignin('ACVoltage',acVoltage);
ws.assignin('LoadTorque',options.LoadTorque);ws.assignin('ReferenceResistance',options.ReferenceResistance);
if options.LockedRotor
 hold=m+"/Test shaft fixture";add_block(sprintf('fl_lib/Mechanical/Mechanical Sources/Ideal Angular\nVelocity Source'),hold);
 simscape.addConnection(hold,'R',m+"/Capacitor-start motor",'R');simscape.addConnection(hold,'C',m+"/Stationary frame",'W');
 constant=m+"/Test speed";converter=m+"/Test speed signal";
 if isempty(options.SpeedProfile)
  add_block('simulink/Sources/Constant',constant,'Value',num2str(options.HeldRPM));
 else
  profile=options.SpeedProfile;
  if profile(1,1)~=0||profile(end,1)<options.StopTime||any(diff(profile(:,1))<=0)
   error('Lab19:Fixture','Speed profile must start at zero and cover the run with increasing times.');
  end
  ws.assignin('FixtureSpeed',timeseries(profile(:,2),profile(:,1)));
  add_block('simulink/Sources/From Workspace',constant,'VariableName','FixtureSpeed');
 end
 add_block(sprintf('nesl_utility/Simulink-PS\nConverter'),converter,'Unit','rpm');
 if ~isempty(options.SpeedProfile)
  % Smooth only the externally imposed test-fixture speed, never the motor feedback.
  set_param(converter,'FilteringAndDerivatives','filter','InputFilterTimeConstant','1e-4');
 end
 a=get_param(constant,'PortHandles');b=get_param(converter,'PortHandles');add_line(m,a.Outport,b.Inport);
 q=simscape.connectionPortProperties(converter);simscape.addConnection(converter,q(1).Name,hold,'S');
end
input=Simulink.SimulationInput(m);
input=input.setModelParameter('StopTime',num2str(options.StopTime),'MaxStep',num2str(options.MaxStep), ...
 'RelTol',num2str(options.RelTol),'MinStepSizeMsg','error','ReturnWorkspaceOutputs','on','TimeOut',240);
simulation=sim(input);
stop=options.StopTime;
if simulation.RPM.Time(end)<stop-1e-8,error('Lab19:IncompleteSimulation','Simulation stopped early; no partial readings are shown.');end
result=struct('V1',measure(simulation.V1,stop-.2,stop,plan.isAC), ...
 'A1',measure(simulation.A1,stop-.2,stop,plan.isAC),'RPM',measure(simulation.RPM,stop-.2,stop,false), ...
 'switchClosed',simulation.SWITCH_CLOSED.Data(end)>.5,'isAC',plan.isAC,'dcVoltage',dcVoltage,'acVoltage',acVoltage);
result.previousRPM=measure(simulation.RPM,stop-.4,stop-.2,false);
result.settled=abs(result.RPM-result.previousRPM)<1;
result.resistance=NaN;if ~plan.isAC&&abs(result.A1)>1e-9,result.resistance=abs(result.V1/result.A1);end
for name=["I_MAIN","I_AUX","I_CAP","V_MAIN","V_AUX","V_CAP","V_SWITCH"]
 result.(name)=measure(simulation.get(name),stop-.2,stop,plan.isAC);
end
result.motorInputPower=productMean(simulation.V_MAIN,simulation.I_MAIN,stop-.2,stop)+productMean(simulation.V_AUX,simulation.I_AUX,stop-.2,stop);
result.sourceTerminals=plan.sourceTerminals;
result.plan=plan;result.parameters=p;
result.traces=struct();
for name=["RPM","V1","A1","I_MAIN","I_AUX","I_CAP","V_MAIN","V_AUX","V_CAP","V_SWITCH","SWITCH_CLOSED","MACHINE_PU"]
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
 if numel(h)~=1,error('Lab19:BackendPort','Expected one conserving port at %s.',ids(k));end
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
 if ~all(valid),error('Lab19:WiringAudit','A wire points outside the dynamic wiring scope.');end
 edges=[edges;repmat(k,numel(ix),1),ix(:)]; %#ok<AGROW>
end
groups=conncomp(graph(edges(:,1),edges(:,2),[],numel(lines)));actual=zeros(1,sum(plan.used));expected=plan.netIds(plan.used);at=0;
for k=find(plan.used)
 at=at+1;h=get_param(ports(k),'Line');[found,ix]=ismember(h,lines);
 if ~isscalar(found)||~found,error('Lab19:WiringAudit','Missing connection at %s.',ids(k));end
 actual(at)=groups(ix);
end
if ~isequal(actual(:)==actual(:).',expected(:)==expected(:).'),error('Lab19:WiringAudit','Applied model connections differ from the student wires.');end
end
function value=measure(ts,a,b,rms)
[t,ix]=unique(double(ts.Time(:)),'last');x=double(ts.Data(:));x=x(ix);
if t(1)>a||t(end)<b-1e-8||any(~isfinite(x)),error('Lab19:Measurement','Missing or nonfinite sensor data.');end
b=min(b,t(end));ix=t>a&t<b;tq=[a;t(ix);b];xq=[interp1(t,x,a);x(ix);interp1(t,x,b)];
if rms,value=sqrt(trapz(tq,xq.^2)/(b-a));else,value=trapz(tq,xq)/(b-a);end
end
function value=productMean(a,b,t0,t1)
t=unique([t0;a.Time(a.Time>t0&a.Time<t1);b.Time(b.Time>t0&b.Time<t1);t1]);
value=trapz(t,interp1(a.Time,a.Data,t).*interp1(b.Time,b.Data,t))/(t1-t0);
end
