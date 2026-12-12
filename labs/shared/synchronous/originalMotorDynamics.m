function [speedRate,angleRate,eA,eB,eC,idA,idB,idC] = motorDynamics(t,speed,angle,fieldCurrent,dynamoSupply,loadSetting,iA,iB,iC,vA,vB,vC)
% Balanced synchronous-machine back EMF, induction damper and shaft dynamics.
ws = 60*pi;
sourcePhase = 2*ws*t;
field = max(fieldCurrent,0);
emfPeak = sqrt(2)*295.36644*field/(1+0.53705118*field);
angleA = sourcePhase-angle;
angleB = angleA-2*pi/3;
angleC = angleA+2*pi/3;
eA = emfPeak*sin(angleA);
eB = emfPeak*sin(angleB);
eC = emfPeak*sin(angleC);
fieldTorque = (eA*iA + eB*iB + eC*iC)/ws;
eA = eA*speed/ws;
eB = eB*speed/ws;
eC = eC*speed/ws;
slip = (ws-speed)/ws;
s = slip/0.25;
voltageSquared = (vA*vA + vB*vB + vC*vC)/3;
baseDamperTorque = 6*s/(1+s*s) + 6*slip*(field/0.6)*exp(-s*s);
damperTorque = voltageSquared/14400*baseDamperTorque;
damperConductance = baseDamperTorque*ws/(3*14400);
idA = damperConductance*vA;
idB = damperConductance*vB;
idC = damperConductance*vC;
% Fixed AC feeds the dynamometer. Average torque is proportional to the
% normalized squared supply; the rectified waveform has negligible ripple.
loadTorque = 0.112984829*loadSetting*dynamoSupply*tanh(speed/15);
speedRate = (fieldTorque+damperTorque-0.00124883581572*speed-loadTorque)/0.015;
angleRate = 2*(ws-speed);
end

