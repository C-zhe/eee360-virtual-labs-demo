function plan=validateLab20Wiring(wires)
% Validate the conductor nets, independent of wire order and branch points.
arguments
    wires (:,2) string
end
ids=["FA_A","FA_B","FA_C","FA_N","VA_A","VA_B","VA_C","VA_N", ...
    "PFD_plus","PFD_minus","PVD_plus","PVD_minus","V1_plus","V1_minus","M"+(1:7)];
if isempty(wires),fail('Connect the motor and voltmeter to Variable AC A and N.');end
if any(ismissing(wires),'all') || any(~ismember(wires,ids),'all'),fail('Unknown terminal.');end
if any(wires(:,1)==wires(:,2)),fail('Connect two different terminals.');end
wires=unique(sort(wires,2),'rows','stable');
[~,a]=ismember(wires(:,1),ids);[~,b]=ismember(wires(:,2),ids);
nets=conncomp(graph(a,b,[],numel(ids)));
used=ismember(ids,wires);
source=["VA_A","VA_N"];
if ~isequal(ids(used & (1:numel(ids))<=12),source)
    fail('Use the A and N jacks of Variable AC for this experiment.');
end
s=net(source);
if s(1)==s(2),fail('The power supply is shorted. Check the A and N wires.');end
if ~isequal(sort(net(["V1_plus","V1_minus"])),sort(s))
    fail('Place the voltmeter across Variable AC A and N.');
end
if isequal(sort(net(["M6","M7"])),sort(s))
    fail('The closed centrifugal switch would short the supply. Put it in series with a winding or the parallel pair.');
end
% Accept alternative experiments, including reversing a winding and
% single-winding tests. Only components, never wires, join separate nets.
motor=net("M"+(1:7));
branches=[1 2;3 4;4 5;6 7];
network=graph(motor(branches(:,1)),motor(branches(:,2)),[],max(nets));
if isempty(shortestpath(network,s(1),s(2)))
    fail('There is no return path through the motor. Check both ends of each branch.');
end
plan=struct('wires',wires,'terminalIds',ids,'netIds',nets,'used',used,'sourceTerminals',source);
    function n=net(names)
        [~,ix]=ismember(names,ids);n=nets(ix);
    end
end
function fail(message)
error('Lab20:Wiring','%s',message);
end
