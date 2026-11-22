function prepareRigBuild(opts)
%prepareRigBuild Get MATLAB ready for a FurutaHardware build, with the current parameters (FP-62).
%   prepareRigBuild() does what a Monitor & Tune session of
%   models/hil/FurutaHardware.slx needs, once per session and again after
%   any change in params/:
%     - clears NoDefaultCurrentDirectoryInExePath (the build fails on the
%       team's PC without it)
%     - sends the generated code and caches to rigHardware().buildFolder
%       (the path must not contain spaces)
%     - deletes the compiled controller models in that folder, so the next
%       build makes them again from the current params/
%     - reloads the gains of the loaded controller models (they keep the
%       values from when they loaded) and prints the law and gains the
%       build puts on the board
%     - sets MotorEnable and Enable of FurutaHardware to 0, and its COM port
%       back to "Manually Select" (a bare number breaks External mode)
%     - makes the project root the current folder, where External mode
%       finds the symbols file of the build
%   prepareRigBuild(StopHelpers=true) also stops the board-discovery
%   helpers that earlier builds left running (Windows only, see below). Off
%   by default: on 2026-11-22 External mode stopped connecting after it had
%   stopped 1 and then 5 of them (the build cleared the COM3 choice, as if
%   the support package no longer saw the board); a live helper may be
%   among them. Use it only with no Monitor & Tune session planned.
%
%   Why the last step: the controller models compile their parameters (P, R,
%   G) as tunable values, and Simulink rebuilds a referenced model only when
%   its structure changes. On 2026-11-21 a new capture region in
%   controlRequirements never reached the board. Forcing every rebuild
%   instead made External mode refuse to connect, and inlining the values
%   stopped runScenario's per-run overrides working in simulation.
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
% External mode looks for the symbols file of the build from the current
% folder; started elsewhere it fails with "File '3' with symbols ... not
% found" although the build succeeded (2026-11-21).
root = currentProject().RootFolder;
if ~strcmp(pwd, root)
    fprintf("Current folder changed to the project root (was %s).\n", pwd);
    cd(root);
end
stopped = 0;
if opts.StopHelpers
    stopped = stopDiscoveryHelpers();
end
setenv("NoDefaultCurrentDirectoryInExePath", "");
Simulink.fileGenControl("set", CacheFolder=H.buildFolder, CodeGenFolder=H.buildFolder, createDir=true);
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
% A run leaves MotorEnable and Enable at the values set during it, and a
% saved 1 makes the motor live as soon as the program starts: start at 0.
if bdIsLoaded("FurutaHardware")
    ws = get_param("FurutaHardware", "ModelWorkspace");
    ws.reload;                                   % H = rigHardware(): trip limits, pins
    setPortChoice(H.port);
    set_param("FurutaHardware/Actuator/MotorEnable", "Value", "0");
    set_param("FurutaHardware/Commands/Enable", "Value", "false");
    set_param("FurutaHardware/Commands/SwingUp", "Value", "false");   % the swing-up starts only when switched on
    save_system("FurutaHardware");
end
fprintf("Ready for Monitor & Tune: build folder %s, %d compiled controller models cleared, %d leftover discovery helpers stopped. MotorEnable 0, Enable 0, SwingUp 0.\n", ...
    H.buildFolder, removed, stopped);
printBuildGains();
end

function setPortChoice(port)
%setPortChoice The COM port as the dropdown choice "Manually Select", as buildFurutaHardware sets it.
%   The setting can switch to "Manually Specify" with a bare number (a click on the Hardware
%   tab, or the board missing from the port list); External mode then reads the number as the
%   name of the symbols file and fails with "File '3' with symbols ... not found" (FP-71, and
%   again on 2026-11-22). A build keeps the setting it was made with, so it is fixed before the build.
cs = getActiveConfigSet("FurutaHardware");
target = get_param(cs, "CoderTargetData");
before = target.HostBoardConnection;
for connection = ["AppDownload", "ExternalMode", "ConnectedIO"]
    for source = connection + ["_port_source", "_port_source1"]
        if isfield(target.HostBoardConnection, source)
            target.HostBoardConnection.(source) = 'Manually Select';
        end
    end
    target.HostBoardConnection.(connection + "_COMPort_select") = char(port);
end
if ~isequal(before, target.HostBoardConnection)
    set_param(cs, "CoderTargetData", target);
    fprintf("COM port setting restored to Manually Select, %s.\n", port);
end
end

function printBuildGains()
%printBuildGains The law and gains the next build puts on the board, from the files.
law = "?";
if bdIsLoaded("FurutaHardware")
    law = string(get_param("FurutaHardware/Commands/Law", "Value"));
end
G = pidGains();
L = lqrGains();
K = polePlacementGains();
fprintf("Law on the board: %s\n", law);
fprintf("  PID: Kp1 %.4g, Kd1 %.4g | Kp0 %.4g, Ki0 %.4g, Kd0 %.4g | uc %.3g V\n", G.Kp1, G.Kd1, G.Kp0, G.Ki0, G.Kd0, G.uc);
fprintf("  LQR: K %s, uc %.3g V\n", mat2str(L.K, 4), L.uc);
fprintf("  Pole placement: K %s, uc %.3g V\n", mat2str(K.K, 4), K.uc);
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
