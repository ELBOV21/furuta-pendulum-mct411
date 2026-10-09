function results = checkEnvironment()
%checkEnvironment Check that this machine matches the team environment.
%   checkEnvironment prints one PASS, WARN or FAIL line for each item the
%   project needs: the MATLAB release, the products, the Arduino support
%   package, the git tools and the open project.
%
%   results = checkEnvironment() also returns the lines as a table with
%   the variables Status, Item and Detail.
%
%   FAIL blocks simulation work. WARN affects only hardware work or
%   optional tools.
%
%   See also ver, matlabshared.supportpkg.getInstalled.

requiredRelease = "R2026a";
requiredProducts = ["MATLAB", "Simulink", "Stateflow", ...
    "Control System Toolbox", "Simscape", "Simscape Multibody", ...
    "Symbolic Math Toolbox", "Simulink Control Design"];
optionalProducts = ["Simulink Design Optimization", ...
    "System Identification Toolbox", "Simulink 3D Animation"];
hardwarePackage = "Simulink Support Package for Arduino Hardware";

results = table(Size=[0 3], VariableTypes=["string", "string", "string"], ...
    VariableNames=["Status", "Item", "Detail"]);

% MATLAB release
thisRelease = matlabRelease.Release;
results = addRow(results, thisRelease == requiredRelease, "FAIL", ...
    "MATLAB release " + requiredRelease, "found " + thisRelease);

% Products
installedProducts = string({ver().Name});
for product = requiredProducts
    results = addRow(results, ismember(product, installedProducts), ...
        "FAIL", product, "required");
end
for product = optionalProducts
    results = addRow(results, ismember(product, installedProducts), ...
        "WARN", product, "optional");
end

% Arduino support package
installedPackages = strings(1, 0);
try
    packages = matlabshared.supportpkg.getInstalled();
    if ~isempty(packages)
        installedPackages = string({packages.Name});
    end
catch
    % Leave the list empty: the row below then reports the package missing.
end
results = addRow(results, ismember(hardwarePackage, installedPackages), ...
    "WARN", hardwarePackage, "needed to run on the board");

% Git tools
[isGitFound, gitVersion] = runCommand("git --version");
results = addRow(results, isGitFound, "FAIL", "git", gitVersion);
[isLfsFound, lfsVersion] = runCommand("git lfs version");
results = addRow(results, isLfsFound, "FAIL", "Git LFS", lfsVersion);
[~, userName] = runCommand("git config user.name");
[~, userEmail] = runCommand("git config user.email");
results = addRow(results, userName ~= "" && userEmail ~= "", "WARN", ...
    "git user.name and user.email", userName + " <" + userEmail + ">");

% Project
project = matlab.project.rootProject;
if isempty(project)
    projectDetail = "open FurutaPendulum.prj first";
else
    projectDetail = project.RootFolder;
end
results = addRow(results, ~isempty(project), "WARN", ...
    "FurutaPendulum project is open", projectDetail);

% Report
for k = 1:height(results)
    fprintf("%-5s %-46s %s\n", results.Status(k), results.Item(k), ...
        results.Detail(k));
end
fprintf("\n%d PASS, %d WARN, %d FAIL\n", sum(results.Status == "PASS"), ...
    sum(results.Status == "WARN"), sum(results.Status == "FAIL"));

if nargout == 0
    clear results
end
end

function results = addRow(results, isOk, statusIfNotOk, item, detail)
%addRow Append one check result to the table.
if isOk
    status = "PASS";
else
    status = statusIfNotOk;
end
results(end + 1, :) = {status, item, detail};
end

function [isOk, output] = runCommand(command)
%runCommand Run a system command and return its first output line.
[exitCode, rawOutput] = system(command);
isOk = exitCode == 0;
output = "";
lines = splitlines(strtrim(string(rawOutput)));
if isOk && ~isempty(lines)
    output = lines(1);
end
end
