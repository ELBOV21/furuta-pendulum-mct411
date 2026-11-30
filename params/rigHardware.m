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

% Safety trip in the harness (models/hil/safetyTrip.m), for the first motor runs (FP-74).
% Not the emergency stop: keep a hand on the 12 V switch until FP-58/FP-60 add it.
H.io.maxVoltageStart = 4;          % V, the MaxVoltage clamp the harness starts with; tune it
                                   % up in Monitor & Tune once the balance is proven. In simulation
                                   % the LQR holds starts up to 3 deg and taps up to 1.5 rad/s at 4 V
H.io.tripArmLimit = deg2rad(120);  % rad, arm angle; the swing-up and its catch reach 77 deg on the backlash plant (FP-64),
                                   % 30 deg short of the 150 deg SafeStop and 60 deg short of the cable
H.io.tripArmSpeed = 10;            % rad/s, arm speed; the swing-up pumps the arm to 8 rad/s (FP-64), taps reach 2.7
H.io.tripPinnedTime = 0.5;         % s, voltage at the clamp without a break; taps pin it 0.08 s
                                   % at most. A runaway (wrong sign, arm stuck) pins it for good
H.io.tripSpeedTime = 0.15;         % s, the arm speed must stay above tripArmSpeed this long: the
                                   % gear play rattles the motor-side estimate to 6.1 rad/s for a few
                                   % ms (run M); a real 6 rad/s runaway moves the arm 50 deg meanwhile
H.io.tripReadsInARow = 3;           % missed pendulum reads in a row that trip (15 ms); the pendulum falls by e every 90 ms
H.io.tripReadsPerSecond = 5;         % more missed reads than this in 200 steps (1 s) trip too
H.io.rearmArmLimit = deg2rad(110); % rad, re-arm with the arm back inside this (or asked back to the middle)
H.io.rearmSpeed = 0.5;             % rad/s, ... nearly still
H.io.rearmTime = 1;                % s, ... and the controller asking gently, without a break
H.io.rearmVoltage = 7;             % V, "gently": the swing-up kick asks 5.1 V, the Recover mode 5.2-6.8 V
                                   % from 100-150 deg (FP-66). Past tripArmLimit a request this small
                                   % back to the middle does not trip, so Recover can bring the arm back

% Health displays
H.io.overrunGapUs = 5500;         % us, a step that starts later than this after the previous
                                   % one counts as an overrun (Ts = 5 ms plus 10 %)
H.io.statsTs = 0.1;                % s, update rate of the counters and displays
end
