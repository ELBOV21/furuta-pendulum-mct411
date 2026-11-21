function prepareRigBuild()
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
%     - makes the project root the current folder, where External mode
%       finds the symbols file of the build
%     - stops the board-discovery helpers that earlier builds left running
%       (Windows only, see below)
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

H = rigHardware();
% External mode looks for the symbols file of the build from the current
% folder; started elsewhere it fails with "File '3' with symbols ... not
% found" although the build succeeded (2026-11-21).
root = currentProject().RootFolder;
if ~strcmp(pwd, root)
    fprintf("Current folder changed to the project root (was %s).\n", pwd);
    cd(root);
end
stopped = stopDiscoveryHelpers();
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
end
fprintf("Ready for Monitor & Tune: build folder %s, %d compiled controller models cleared, %d leftover discovery helpers stopped.\n", ...
    H.buildFolder, removed, stopped);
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
