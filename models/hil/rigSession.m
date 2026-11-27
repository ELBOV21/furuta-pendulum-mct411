function rigSession(action)
%rigSession Keep MATLAB and FurutaHardware ready for Monitor & Tune, without anyone having to remember (FP-68).
%   The model calls it itself:
%
%   rigSession("setup")  - PostLoadFcn of FurutaHardware, and the start of
%       prepareRigBuild:
%         - the generated code goes to rigHardware().buildFolder (a path
%           without spaces). The project sets its own code folder
%           (work/codegen) each time it opens, after a MATLAB restart for
%           example, so the hardware model sets this on every load
%         - the project root becomes the current folder, the build's
%           environment variable is cleared
%         - the connection settings (connectionSettings below): the COM
%           port as the dropdown choice, and External mode given the
%           symbols file explicitly (rigExtModeArgs)
%
%   rigSession("check")  - InitFcn of FurutaHardware, so at every Monitor &
%       Tune build and connection (External mode only; does nothing
%       otherwise):
%         - a wrong code folder or connection setting is corrected, and the
%           build stops with a message to start Monitor & Tune again (the
%           build had already chosen where to go)
%         - params/ changed since the last prepareRigBuild (the PREPARE
%           BUILD button): the build stops, because the compiled controller
%           models would keep the old values (a new capture region once
%           never reached the board, FP-62)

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
    connectionSettings(model, H.port);
end
end

function check(model)
H = rigHardware();
% Every Monitor & Tune starts with the motor off: the panel's switches keep
% the values of the last run in the model, and connecting sends them to the
% board (2026-11-27: a connection after a run went out with MOTOR, ENABLE
% and SWING-UP still on; 12 V was off).
switches = [model + "/Actuator/MotorEnable", "0"; model + "/Commands/Enable", "false"; model + "/Commands/SwingUp", "false"];
for k = 1:size(switches, 1)
    if ~strcmp(get_param(switches(k, 1), "Value"), switches(k, 2))
        set_param(switches(k, 1), "Value", switches(k, 2));
        fprintf("rigSession: %s set to %s for the start.\n", switches(k, 1), switches(k, 2));
    end
end
problems = strings(0);
if ~sameFolder(Simulink.fileGenControl("get", "CodeGenFolder"), H.buildFolder)
    problems(end + 1) = "the generated code was going to " + Simulink.fileGenControl("get", "CodeGenFolder") + ...
        " instead of " + H.buildFolder + " (the project resets it when it opens)";
end
fixed = connectionSettings(model, H.port);
if fixed ~= ""
    problems(end + 1) = fixed;
end
if ~isempty(problems)
    setup(model);
    error("rigSession:corrected", "Monitor & Tune stopped: %s. Fixed now: click Monitor & Tune again.", ...
        strjoin(problems, "; and "));
end
[same, changed] = paramsStamp("compare");
if ~same
    error("rigSession:paramsChanged", ...
        "params/ changed since the last PREPARE BUILD (%s): the board would get the old values. " + ...
        "Click PREPARE BUILD on the control panel (or run prepareRigBuild), then Monitor & Tune again.", ...
        strjoin(changed, ", "));
end
end

function fixed = connectionSettings(model, port)
%connectionSettings The COM port as a dropdown choice, and the symbols file named for External mode.
%   - COM port: the setting can switch to "Manually Specify" with a bare
%     number (a click on the Hardware tab, or the board missing from the
%     port list); it is set back to "Manually Select" with the port.
%   - External mode arguments: the support package passes only the port
%     ("3") and leaves External mode to find the build's symbols file;
%     when it did not, the port was read as the file name: "File '3' with
%     symbols ... not found". rigExtModeArgs names the file.
%   Returns what had to be fixed ("" if nothing).
cs = getActiveConfigSet(model);
target = get_param(cs, "CoderTargetData");
before = target;
for connection = ["AppDownload", "ExternalMode", "ConnectedIO"]
    for source = connection + ["_port_source", "_port_source1"]
        if isfield(target.HostBoardConnection, source)
            target.HostBoardConnection.(source) = 'Manually Select';
        end
    end
    target.HostBoardConnection.(connection + "_COMPort_select") = char(port);
end
target.ConnectionInfo.XCPonSerial.COMPort = 'rigExtModeArgs()';
fixed = strings(0);
if ~isequal(before.HostBoardConnection, target.HostBoardConnection)
    fixed(end + 1) = "the COM port setting was not the dropdown choice " + port;
end
if ~isequal(before.ConnectionInfo, target.ConnectionInfo)
    fixed(end + 1) = "External mode was not given the symbols file (rigExtModeArgs)";
end
fixed = strjoin(fixed, "; and ");
if fixed ~= ""
    set_param(cs, "CoderTargetData", target);
    fprintf("rigSession: %s: set.\n", fixed);
end
end

function same = sameFolder(a, b)
same = strcmpi(strip(string(a), "right", filesep), strip(string(b), "right", filesep));
end
