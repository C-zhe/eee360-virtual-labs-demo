function p=lab18Parameters
% Lab 18 calibration of the common motor; external ohms remain on the actual rotor.
p=woundRotorParameters;
p.Xm=135;
p.Rr=25;
p.viscous=.00025;
end
