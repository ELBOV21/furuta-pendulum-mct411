function rigSession(action)
%rigSession Keep MATLAB ready for Monitor & Tune of FurutaHardware, without anyone having to remember.
%   The model calls it itself (FP-68), so the setup no longer depends on
%   running prepareRigBuild in the right session:
%
%   rigSession("setup")  - PostLoadFcn of FurutaHardware, and the start of
%       prepareRigBuild: the project root becomes the current folder, the
%       generated code goes to rigHardware().buildFolder, the build's
%       environment variable is cleared, and the COM port is the dropdown
%       choice "Manually Select". The project sets its own code folder
%       (work/codegen) each time it opens, after a MATLAB restart for
%       example, so the hardware model sets this on every load.
%
%   rigSession("check")  - InitFcn of FurutaHardware, so at every Monitor &
%       Tune build (External mode only; does nothing otherwise):
%         - a wrong current folder is corrected and the build goes on.
%           External mode finds the build's symbols file from there; from
%           another folder the connection fails with "File '3' with
%           symbols ... not found" although the build succeeded
%           (2026-11-21, 2026-11-27)
%         - a wrong code folder or COM port setting is corrected, and the
%           build stops with a message to start Monitor & Tune again: the
%           build had already chosen where to go
%         - the last build reused the model's old generated code and only
%           relinked it: External mode cannot connect to such a build
%           ("File '3' ..." again, 2026-11-27), so the build stops and asks
%           for PREPARE BUILD, which deletes that code
%         - params/ changed since the last prepareRigBuild (the PREPARE
%           BUILD button): the build stops, because the compiled
%           controller models would keep the old values (a new capture
%           region once never reached the board, FP-62)

arguments
    action (1,1) string {mustBeMember(action, ["setup", "check"])}
end

model = "FurutaHardware";
if isempty(matlab.project.rootProject)
    warning("rigSession:noProject", "Open the FurutaPendulum project first: the rig setup needs it.");
    return
end
switch action
    case "setup"
        setup(model);
    case "check"
        if ~bdIsLoaded(model) || get_param(model, "SimulationMode") ~= "external"
            return
        end
        check(model);
end
end

function setup(model)
H = rigHardware();
root = string(currentProject().RootFolder);
if ~strcmp(pwd, root)
    fprintf("rigSession: current folder changed to the project root (was %s).\n", pwd);
    cd(root);
end
setenv("NoDefaultCurrentDirectoryInExePath", "");
if ~sameFolder(Simulink.fileGenControl("get", "CodeGenFolder"), H.buildFolder) || ...
        ~sameFolder(Simulink.fileGenControl("get", "CacheFolder"), H.buildFolder)
    Simulink.fileGenControl("set", CacheFolder=H.buildFolder, CodeGenFolder=H.buildFolder, createDir=true);
    fprintf("rigSession: generated code goes to %s.\n", H.buildFolder);
end
if bdIsLoaded(model)
    setPortChoice(model, H.port);
end
end

function check(model)
H = rigHardware();
root = string(currentProject().RootFolder);
if ~strcmp(pwd, root)
    fprintf("rigSession: current folder changed to the project root (was %s), for External mode.\n", pwd);
    cd(root);
end
problems = strings(0);
if ~sameFolder(Simulink.fileGenControl("get", "CodeGenFolder"), H.buildFolder)
    problems(end + 1) = "the generated code was going to " + Simulink.fileGenControl("get", "CodeGenFolder") + ...
        " instead of " + H.buildFolder + " (the project resets it when it opens)";
end
if setPortChoice(model, H.port)
    problems(end + 1) = "the COM port setting had become a bare number, which External mode reads as a file name";
end
if ~isempty(problems)
    setup(model);
    error("rigSession:corrected", "Monitor & Tune stopped before the build: %s. Fixed now: click Monitor & Tune again.", ...
        strjoin(problems, "; and "));
end
% A build that found the hardware model's code up to date only relinked it:
% its program is newer than its generated code. External mode cannot connect
% to such a build ("File '3' with symbols ... not found", 2026-11-27).
% prepareRigBuild deletes that code, so the next build generates it again.
code = dir(fullfile(H.buildFolder, "FurutaHardware_ert_rtw", "FurutaHardware.c"));
program = dir(fullfile(H.buildFolder, "FurutaHardware.elf"));
if ~isempty(code) && ~isempty(program) && program.datenum - code.datenum > 60/86400
    error("rigSession:reusedCode", ...
        "The last build reused old generated code (program %s, code %s), and External mode cannot connect to such a build. " + ...
        "Click PREPARE BUILD on the control panel (or run prepareRigBuild), then Monitor & Tune again.", ...
        program.date, code.date);
end
[same, changed] = paramsStamp("compare");
if ~same
    error("rigSession:paramsChanged", ...
        "params/ changed since the last PREPARE BUILD (%s): the board would get the old values. " + ...
        "Click PREPARE BUILD on the control panel (or run prepareRigBuild), then Monitor & Tune again.", ...
        strjoin(changed, ", "));
end
end

function changedSetting = setPortChoice(model, port)
%setPortChoice The COM port as the dropdown choice "Manually Select", as buildFurutaHardware sets it.
%   The setting can switch to "Manually Specify" with a bare number (a click on the Hardware
%   tab, or the board missing from the port list); External mode then reads the number as the
%   name of the symbols file and fails with "File '3' with symbols ... not found" (FP-71, and
%   again on 2026-11-22). Returns true if it had to change it.
cs = getActiveConfigSet(model);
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
changedSetting = ~isequal(before, target.HostBoardConnection);
if changedSetting
    set_param(cs, "CoderTargetData", target);
    fprintf("rigSession: COM port setting restored to Manually Select, %s.\n", port);
end
end

function same = sameFolder(a, b)
same = strcmpi(strip(string(a), "right", filesep), strip(string(b), "right", filesep));
end
