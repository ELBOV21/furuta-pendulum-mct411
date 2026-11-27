function rigSession(action)
%rigSession Keep MATLAB ready to build FurutaHardware, without anyone having to remember (FP-68, FP-80).
%   rigSession("setup") - PostLoadFcn of FurutaHardware, and the start of
%   prepareRigBuild:
%     - the generated code goes to rigHardware().buildFolder (a path without
%       spaces). The project sets its own code folder (work/codegen) each
%       time it opens, after a MATLAB restart for example, so the hardware
%       model sets this on every load
%     - the project root becomes the current folder, the build's environment
%       variable is cleared
%     - the COM port of the download is the dropdown choice rigHardware().port
%   The board runs by itself and talks to the rig console over its own
%   serial link (FP-80), so there is no External mode session to check.

arguments
    action (1,1) string {mustBeMember(action, "setup")}
end

model = "FurutaHardware";
if isempty(matlab.project.rootProject)
    warning("rigSession:noProject", "Open the FurutaPendulum project first: the rig setup needs it.");
    return
end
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
    portChoice(model, H.port);
end
end

function portChoice(model, port)
%portChoice The COM port as the dropdown choice "Manually Select" with the port: with "Manually
%   Specify" and a bare number the download and External mode misread it (FP-71).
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
if ~isequal(before, target.HostBoardConnection)
    set_param(cs, "CoderTargetData", target);
    fprintf("rigSession: COM port setting restored to Manually Select, %s.\n", port);
end
end

function same = sameFolder(a, b)
same = strcmpi(strip(string(a), "right", filesep), strip(string(b), "right", filesep));
end
