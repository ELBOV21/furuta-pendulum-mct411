function E = observerGains()
%observerGains The state observer of the balance laws (models/supervisor/observerStep.m, FP-108).
%   Written by analysis/observerDesign.m: 0.5 V, 0.02 rad/s and 0.5 deg of noise, 1 step(s) ahead.
%   Do not edit by hand: change the design in the script and run it.
E.enabled = 0;
E.Ad = [1 -2.20088788e-05 0.00475394407 1.19921937e-07;0 1.00170792 0.000260284154 0.00499067022;0 -0.00865200265 0.903219957 3.96799487e-05;0 0.682651753 0.102321395 0.996840608];
E.Bd = [0.000244097004;-0.000258211949;0.0960095459;-0.101506782];
E.C = [1 0 0 0;0 1 0 0];
E.L = [0.137011254 0.377024449;6.02468194e-05 0.881609319;2.07558364 -100.18173;0.095129749 165.290852];   % current observer gain
E.n = 1;   % steps predicted ahead
E.enter = 0.523598776;   % rad, the observer starts inside this tilt
E.exit = 0.698131701;   % rad, and stops outside this one
if gainSet() == "rig" && observerChoice()
    E.enabled = 1;   % rigBuild(Observer=true)
end
end
