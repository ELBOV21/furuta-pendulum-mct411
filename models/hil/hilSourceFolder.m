function folder = hilSourceFolder()
%hilSourceFolder Folder of the rig's C drivers (models/hil/src), for code generation.
%   The Drivers block of FurutaHardware.slx calls this at code-generation time
%   (coder.const), so the build finds the drivers wherever the repository is.
folder = char(fullfile(fileparts(mfilename("fullpath")), "src"));
end
