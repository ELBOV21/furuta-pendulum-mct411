function H = rigHardware()
%rigHardware Board, pins and build settings of the rig's ESP32 (FP-71).
%   H = rigHardware() returns how the controller board is wired and built.
%   These are wiring facts, not physics: the physical values (counts per
%   turn, signs, driver map) are in furutaParams. Pins follow
%   hardware/wiring.md; the drivers in models/hil/src were proven in the
%   rig tests R1 to R4 (10 minutes, 0 failed reads).
%
%   H.io holds only numbers, so the MATLAB Function blocks of
%   models/hil/FurutaHardware.slx can take it as a parameter.

% Board, connection and build (text)
H.board = "ESP32-WROOM (Arduino Compatible)";   % Simulink hardware board name
H.port = "COM3";                   % CP210x USB serial on the team's PC; change on another PC
H.buildFolder = "D:\furuta-hwtests\work";   % code generation output: a path WITHOUT spaces

% Motor driver (Cytron MD10C)
H.io.pwmPin = 18;                  % MD10C PWM input
H.io.dirPin = 19;                  % MD10C DIR input
H.io.pwmFrequency = 20000;         % Hz, above hearing for the switching itself

% Arm encoder (motor Hall encoder, read by the ESP32 pulse counter)
H.io.encoderPinA = 25;             % C1, yellow
H.io.encoderPinB = 26;             % C2, green
H.io.pcntUnit = 0;                 % PCNT unit 0..7
H.io.encoderGlitchNs = 5000;       % ns, pulses shorter than this are ignored

% Pendulum sensor (MT6701 over I2C)
H.io.sdaPin = 21;
H.io.sclPin = 22;
H.io.i2cHz = 400000;               % Hz
H.io.i2cTimeoutMs = 2;             % ms, longest wait for one read
H.io.glitchCounts = 2000;          % counts in one sample: 44 deg in 5 ms is not physical

% Health displays
H.io.overrunGapUs = 5500;         % us, a step that starts later than this after the previous
                                   % one counts as an overrun (Ts = 5 ms plus 10 %)
H.io.statsTs = 0.1;                % s, update rate of the counters and displays
end
