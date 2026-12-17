function plan=validateLab19Wiring(wires)
% Validate conductor nets, while allowing genuine component-level circuit experiments.
arguments
 wires (:,2) string
end
ids=["FA_A","FA_B","FA_C","FA_N","VA_A","VA_B","VA_C","VA_N", ...
 "PFD_plus","PFD_minus","PVD_plus","PVD_minus","V1_plus","V1_minus","A1_plus","A1_minus","M"+(1:7)];
if isempty(wires),fail('Connect a source, the motor module and both meters before Run.');end
if any(ismissing(wires),'all')||any(~ismember(wires,ids),'all'),fail('A wire contains an unknown terminal.');end
if any(wires(:,1)==wires(:,2)),fail('A wire must join two different terminals.');end
wires=unique(sort(wires,2),'rows','stable');
[~,a]=ismember(wires(:,1),ids);[~,b]=ismember(wires(:,2),ids);
nets=conncomp(graph(a,b,[],numel(ids)));
used=ismember(ids,wires);
groups={ids(1:4),ids(5:8),ids(9:10),ids(11:12)};
active=find(cellfun(@(x)any(ismember(x,wires)),groups));
if numel(active)~=1,fail('Use one power source at a time: fixed AC, variable AC, fixed DC or variable DC.');end
source=groups{active};source=source(ismember(source,wires));
if numel(source)~=2,fail('A single-phase circuit needs exactly two terminals from one source.');end
[~,ix]=ismember(source,ids);
if nets(ix(1))==nets(ix(2)),fail('The two power-source terminals are shorted by wires.');end
for meter=["A1","V1"]
 if ~all(ismember(meter+["_plus","_minus"],wires)),fail('Connect both terminals of '+meter+'.');end
end
ap=net('A1_plus');an=net('A1_minus');
if ap==an,fail('The ammeter is bypassed. Insert it in series with the measured branch.');end
if isequal(sort([ap an]),sort(nets(ix))),fail('The ammeter is across the source. Insert it in series with a load.');end
if ~any(used(17:23)),fail('Connect at least one branch of the motor module.');end
branches=["M1","M2";"M3","M4";"M4","M5";"M6","M7";"A1_plus","A1_minus"];
[~,ai]=ismember(branches(:,1),ids);[~,bi]=ismember(branches(:,2),ids);
network=graph(nets(ai),nets(bi),[],max(nets));
if isempty(shortestpath(network,nets(ix(1)),nets(ix(2))))
 fail('The source has no closed path through a winding, capacitor or contact. Check the return wire.');
end
plan=struct('wires',wires,'terminalIds',ids,'netIds',nets,'used',used, ...
 'sourceTerminals',source,'sourceGroup',active,'isAC',active<=2);
 function value=net(name)
  value=nets(ids==name);
 end
end
function fail(message)
error('Lab19:Wiring','%s',message);
end
