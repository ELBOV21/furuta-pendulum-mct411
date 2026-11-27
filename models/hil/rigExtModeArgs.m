function args = rigExtModeArgs()
%rigExtModeArgs External mode arguments of FurutaHardware: the symbols file, then the COM port (FP-68).
%   args = rigExtModeArgs() returns, for example,
%     'D:\furuta-hwtests\work\FurutaHardware.elf' 3
%   The model's XCP on Serial setting calls it in place of the support
%   package's own codertarget.arduinobase.internal.getExternalModeMexArgs,
%   which gives only the port ("3") and leaves External mode to find the
%   symbols file by itself. When it did not, the connection failed with
%   "File '3' with symbols of the application running on target hardware
%   not found": the port was read as the file name (FP-71, 2026-11-21,
%   2026-11-22, three times on 2026-11-27). Reproduced on 2026-11-27 with
%   the board running: the same connection failed with the default
%   arguments, from the project root and from the build folder, and got
%   through with the symbols file named. rigSession keeps the setting.

port = codertarget.arduinobase.internal.getExternalModeMexArgs('Serial');
symbols = fullfile(rigHardware().buildFolder, "FurutaHardware.elf");
args = char(sprintf("'%s' %s", symbols, port));
end
