function prepareRigBuild(opts)
%prepareRigBuild Get MATLAB ready for a FurutaHardware build, with the current parameters (FP-62).
%   prepareRigBuild() is the first half of rigBuild (which also builds and
%   loads the board); run it alone before a Build, Deploy & Start from the
%   Hardware tab:
%     - the session setup of rigSession: build folder (no spaces), current
%       folder, the build's environment variable, the COM port choice
%     - deletes the compiled controller models in the build folder, so the
%       next build makes them again from the current params/
%     - reloads the gains of the loaded controller models (they keep the
%       values from when they loaded) and prints the gains the build puts
%       on the board
%   prepareRigBuild(StopHelpers=true) also stops the board-discovery
%   helpers that earlier builds left running (Windows only, see below).
%
%   Why the controller models: they compile their parameters (P, R, G) as
%   tunable values, and Simulink rebuilds a referenced model only when its
%   structure changes. On 2026-11-21 a new capture region in
%   controlRequirements never reached the board this way.
%   The MOTOR, ENABLE and SWING-UP switches are no longer in the model: the
%   board starts with them off and takes them from the rig console (FP-80).
%
%   Why the helpers: every board build runs the support package's
%   arduino-cli, which starts pluggable_discovery.py (from the RP2040 core,
%   not the ESP32 one) and leaves it running after the build. Each one polls
%   Windows for drives through a new PowerShell every few seconds; 14 builds
%   on 2026-11-21 left 14 of them loading the CPU. They do not touch the
%   serial port, and the next build starts a fresh one.

arguments
    opts.StopHelpers (1,1) logical = false
end
H = rigHardware();
% Current folder, build folder, environment and COM port choice. rigSession
% explains each; FurutaHardware also does this itself when it loads, and
% checks it at every Monitor & Tune build (FP-68).
rigSession("setup");
stopped = 0;
if opts.StopHelpers
    stopped = stopDiscoveryHelpers();
end
% The board gets the rig's values (params/rigGains.m), not the simulation design: the
% controller workspaces below are reloaded with them. rigBuild sets "design" back afterwards;
% after prepareRigBuild alone, gainSet("design") does.
gainSet("rig");
controllers = ["FurutaController", "LqrController", "PidController", "PolePlacementController", "SwingUpController"];
removed = 0;
for name = controllers
    target = fullfile(H.buildFolder, "slprj", "ert", name);
    if isfolder(target)
        rmdir(target, "s");
        removed = removed + 1;
    end
    cache = fullfile(H.buildFolder, name + ".slxc");
    if isfile(cache)
        delete(cache);
    end
    % A loaded model keeps the values its workspace had when it loaded
    % (G = pidGains(), ...): reload them, or the build uses old gains. Run L
    % (2026-11-21) built the design PID gains this way, not the rig gains.
    if bdIsLoaded(name)
        ws = get_param(name, "ModelWorkspace");
        ws.reload;
        if get_param(name, "Dirty") == "on"
            save_system(name);
        end
    end
end
if bdIsLoaded("FurutaHardware")
    ws = get_param("FurutaHardware", "ModelWorkspace");
    ws.reload;                                   % H = rigHardware(): trip limits, pins
end
fprintf("Ready to build: build folder %s, %d compiled controller models cleared, %d leftover discovery helpers stopped.\n", ...
    H.buildFolder, removed, stopped);
printBuildGains();
end

function printBuildGains()
%printBuildGains The gains the next build puts on the board, from the files.
G = pidGains();
L = lqrGains();
K = polePlacementGains();
fprintf("Gains on the board (the law is chosen in the rig console):\n");
fprintf("  PID: Kp1 %.4g, Kd1 %.4g | Kp0 %.4g, Ki0 %.4g, Kd0 %.4g | uc %.3g V\n", G.Kp1, G.Kd1, G.Kp0, G.Ki0, G.Kd0, G.uc);
fprintf("  LQR: K %s, uc %.3g V\n", mat2str(L.K, 4), L.uc);
fprintf("  Pole placement: K %s, uc %.3g V\n", mat2str(K.K, 4), K.uc);
E = observerGains();
if E.enabled
    fprintf("  Velocities of the balance laws: OBSERVER, %d step(s) ahead\n", E.n);
else
    fprintf("  Velocities of the balance laws: filtered differences\n");
end
S = swingUpGains();
R = controlRequirements();
H = rigHardware();
fprintf("  Swing-up: aPump %g, aKick %g, wc %g, e0 %g, uMax %g V | capture %.0f deg, %.1f rad/s, arm within %.0f deg and %.1f rad/s\n", ...
    S.aPump, S.aKick, S.wc, S.e0, S.uMax, rad2deg(R.captureTheta1), R.captureDtheta1, rad2deg(R.captureTheta0), R.captureDtheta0);
T = armTrimGains();
fprintf("  Recover: when the arm would stop past %.0f deg, back to %.0f deg (w %g, z %g) | arm integral of LQR and pole placement: Ki0 %g\n", ...
    rad2deg(R.recoverTheta0), rad2deg(R.recoverDoneTheta0), S.wRecover, S.zRecover, T.Ki0);
fprintf("  Trips: arm %.0f deg, arm speed %.0f rad/s for %.2f s | re-arm after %g s still, asking at most %g V\n", ...
    rad2deg(H.io.tripArmLimit), H.io.tripArmSpeed, H.io.tripSpeedTime, H.io.rearmTime, H.io.rearmVoltage);
end

function stopped = stopDiscoveryHelpers()
%stopDiscoveryHelpers Stop the pluggable_discovery.py processes earlier builds left behind; returns how many.
stopped = 0;
if ~ispc
    return
end
command = "powershell -NoProfile -NonInteractive -Command ""$k = @(Get-CimInstance Win32_Process -Filter \""Name='python3.exe'\"" " + ...
    "| Where-Object CommandLine -like '*pluggable_discovery*'); $k | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }; $k.Count""";
[status, output] = system(command);
count = str2double(strtrim(output));
if status == 0 && ~isnan(count)
    stopped = count;
else
    warning("prepareRigBuild:discoveryHelpers", "Could not stop the leftover discovery helpers: %s", strtrim(output));
end
end
