function F = rigLinkFormat()
%rigLinkFormat Frame format of the serial link between the rig and the PC console (FP-80).
%   Every frame: sync bytes A5 5A, a type byte, the payload, and a CRC-16
%   (rigCrc16) over the type and the payload, little-endian. Numbers are
%   little-endian (the ESP32 and the PC both are).
%
%   Telemetry, board -> PC, every control step (Ts = 5 ms), 60 bytes:
%     seq u16 | step u32 | theta0 theta1 single | xHat(1:4) single |
%     uRequest u uMotor single | mode trip flags law u8 |
%     gapUs failedReads overruns readRetries u16 | cmdSeq u8
%   flags: bit0 link ok, bit1 latched off, bit2 MOTOR, bit3 ENABLE,
%   bit4 SWING-UP (as applied), bit5 saturated, bit6 gate open
%
%   Command, PC -> board, at 10 Hz (it is also the heartbeat), 16 bytes:
%     seq u8 | flags u8 | law u8 | maxVoltage single (V) | theta0RefDeg single
%   flags: bit0 MOTOR, bit1 ENABLE, bit2 SWING-UP
%
%   Used by the board (rigTelemetryPack, rigCommandParse) and the PC
%   (rigTelemetryParse, rigCommandPack, RigLink).

%#codegen
payloadT = 55;                         % bytes
payloadC = 11;
F.sync = uint8([165 90]);              % A5 5A
F.telemetryType = uint8(1);
F.commandType = uint8(2);
F.telemetryPayload = payloadT;
F.commandPayload = payloadC;
F.telemetryBytes = 2 + 1 + payloadT + 2;   % 60
F.commandBytes = 2 + 1 + payloadC + 2;     % 16
F.baud = 921600;
F.commandPeriod = 0.1;                 % s, PC -> board
F.timeout = 0.5;                       % s without a valid command: motor off, latched
F.maxVoltageLimit = 11;                % V, the largest MAX VOLTAGE a command can set
F.theta0RefLimitDeg = 45;              % deg, the largest arm target
end
