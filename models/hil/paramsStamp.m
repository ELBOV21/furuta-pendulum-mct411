function [same, changed] = paramsStamp(action)
%paramsStamp Fingerprint of params/ at the last prepareRigBuild, to catch a build with stale values (FP-68).
%   paramsStamp("write") stores the MD5 of every file in params/ in
%   rigHardware().buildFolder/paramsStamp.mat; prepareRigBuild does this
%   after clearing the compiled controller models.
%   [same, changed] = paramsStamp("compare") checks params/ against it:
%   same is false if a file was changed, added or removed since (changed
%   lists them), or if no stamp was written yet. rigSession("check") stops
%   a Monitor & Tune build in that case.

arguments
    action (1,1) string {mustBeMember(action, ["write", "compare"])}
end

file = fullfile(rigHardware().buildFolder, "paramsStamp.mat");
now = fingerprint();
same = true;
changed = strings(0);
switch action
    case "write"
        stamp = now;
        save(file, "stamp");
    case "compare"
        if ~isfile(file)
            same = false;
            changed = "no PREPARE BUILD yet for this build folder";
            return
        end
        old = load(file).stamp;
        names = union(keys(old), keys(now));
        for name = names'
            if ~isKey(old, name) || ~isKey(now, name) || old(name) ~= now(name)
                changed(end + 1) = name; %#ok<AGROW>
            end
        end
        same = isempty(changed);
end
end

function d = fingerprint()
% name -> MD5 of the file's bytes, for every file in params/
folder = fullfile(currentProject().RootFolder, "params");
files = dir(fullfile(folder, "*.m"));
d = dictionary(string.empty, string.empty);
md5 = java.security.MessageDigest.getInstance("MD5");
for k = 1:numel(files)
    bytes = fileread(fullfile(folder, files(k).name));
    hash = typecast(md5.digest(uint8(unicode2native(bytes, "UTF-8"))), "uint8");
    d(string(files(k).name)) = string(sprintf("%02x", hash));
end
end
