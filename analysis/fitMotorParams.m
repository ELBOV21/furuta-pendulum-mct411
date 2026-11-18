function P = fitMotorParams(steadyFile, stallFile)
%fitMotorParams Motor constants from the M2 steady-speed sweep and the M4 stall test.
%   P = fitMotorParams() reads data/2026-10-22_none_motorsteady_run1.mat and
%   data/2026-10-22_none_motorstall_run1.mat (motor tests of 2026-10-22; FP-61).
%   Each file holds a struct test: the measurements as a table in test.data,
%   and the test set-up (gear ratio, shunt, supply, and ccwDirPin, the
%   direction-pin level that turned the shaft CCW on the test day: 1, because
%   the motor leads were reversed only on 2026-10-31).
%
%   Steady table: duty, dir, voltage_V, current_A, speed_rad_s. Voltage and
%   current are magnitudes at the motor terminals; the sign comes from dir.
%   Speed is the output shaft.
%   Stall table: duty, dir, position, motor_V, shunt_a_mV, shunt_b_mV, with
%   the shaft held still. The shunt is read twice with the probes swapped:
%   the mean magnitude cancels the meter's offset while the PWM switches.
%   Incomplete rows are skipped. Without stall data, Rm = 7.2 ohm
%   (multimeter) is used and the brush drop is taken as 0.
%
%   Model per direction, with w the output speed and Ng*w the motor speed:
%     V = Rm*i + Vb + Ke*Ng*w           Rm shared, Ke and brush drop Vb per direction
%     Ng*Kt*i = bOut*w + Tc             Kt = Ke, friction at the output shaft
%     V = gain*duty*Vsupply + offset    Cytron duty-to-voltage map

arguments
    steadyFile (1,1) string = fullfile(currentProject().RootFolder, "data", "2026-10-22_none_motorsteady_run1.mat")
    stallFile (1,1) string = fullfile(currentProject().RootFolder, "data", "2026-10-22_none_motorstall_run1.mat")
end

setup = load(steadyFile).test;
Ng = setup.gearRatio;
directions = [setup.ccwDirPin, 1 - setup.ccwDirPin];   % CCW first, as on the test day

steady = setup.data;
steady = steady(all(~isnan(steady{:, ["voltage_V", "current_A", "speed_rad_s"]}), 2), :);
stall = table();
if isfile(stallFile)
    stallTest = load(stallFile).test;
    stall = stallTest.data;
    stall = stall(all(~isnan(stall{:, ["motor_V", "shunt_a_mV", "shunt_b_mV"]}), 2), :);
    stall.current_A = (abs(stall.shunt_a_mV) + abs(stall.shunt_b_mV))/2/1000/stallTest.shuntOhm;
end

% All points as magnitudes, one row each: [dir, V, i, w]
points = [steady.dir, steady.voltage_V, abs(steady.current_A), abs(steady.speed_rad_s)];
if ~isempty(stall)
    points = [points; stall.dir, stall.motor_V, stall.current_A, zeros(height(stall), 1)];
end

% Electrical fit. Unknowns: Rm, then [Vb, Ke] per direction
if isempty(stall)
    Rm = 7.2;
    seRm = NaN;
    electrical = zeros(numel(directions), 2);
    for k = 1:numel(directions)
        rows = points(:, 1) == directions(k);
        electrical(k, :) = [0, (Ng*points(rows, 4)) \ (points(rows, 2) - Rm*points(rows, 3))];
    end
    residual = points(:, 2) - Rm*points(:, 3) - predictBackEmf(points, directions, electrical, Ng);
else
    A = zeros(height(points), 1 + 2*numel(directions));
    A(:, 1) = points(:, 3);
    for k = 1:numel(directions)
        rows = points(:, 1) == directions(k);
        A(rows, 2*k) = 1;
        A(rows, 2*k + 1) = Ng*points(rows, 4);
    end
    x = A \ points(:, 2);
    residual = points(:, 2) - A*x;
    covariance = ((A'*A)\eye(numel(x)))*sum(residual.^2)/(height(A) - numel(x));
    Rm = x(1);
    seRm = sqrt(covariance(1, 1));
    electrical = reshape(x(2:end), 2, [])';
end

% Friction and lumped gains per direction (Kt = Ke)
byDir = table();
for k = 1:numel(directions)
    rows = steady.dir == directions(k);
    w = abs(steady.speed_rad_s(rows));
    i = abs(steady.current_A(rows));
    Ke = electrical(k, 2);
    friction = [w, ones(size(w))] \ (Ng*Ke*i);
    byDir = [byDir; table(directions(k), directions(k) == setup.ccwDirPin, Ke, electrical(k, 1), friction(1), friction(2), ...
        Ng*Ke/Rm, Ng^2*Ke^2/Rm, rms(residual(points(:, 1) == directions(k))), ...
        'VariableNames', ["dir", "ccw", "Ke", "Vb", "bOut", "Tc", "kU", "kB", "fitRms"])]; %#ok<AGROW>
end

% Driver map, per direction
driver = table();
for d = directions
    rows = steady.dir == d;
    if nnz(rows) >= 2
        c = [steady.duty(rows)*setup.supplyVoltage, ones(nnz(rows), 1)] \ abs(steady.voltage_V(rows));
        driver = [driver; table(d, c(1), c(2), 'VariableNames', ["dir", "gain", "offset_V"])]; %#ok<AGROW>
    end
end

% One set for the plant model: mean of the two directions
P = struct();
P.Rm = Rm;                          % ohm
P.RmStdErr = seRm;                  % ohm, from the fit scatter
P.Ke = mean(byDir.Ke);              % V*s/rad, motor side
P.Kt = P.Ke;                        % N*m/A, equal to Ke in SI
P.Vb = mean(byDir.Vb);              % V, brush drop
P.Ng = Ng;
P.bOut = mean(byDir.bOut);          % N*m*s/rad, motor + gearbox viscous friction at the output
P.Tc = mean(byDir.Tc);              % N*m, Coulomb friction at the output
P.kU = Ng*P.Kt/Rm;                  % N*m per V at the output (voltage to torque)
P.kB = Ng^2*P.Kt*P.Ke/Rm;           % N*m*s/rad at the output (back-EMF damping)
P.noLoadSpeed12V = 12/(P.Ke*Ng);    % rad/s at the output, friction and brush drop ignored
P.fitRms = rms(residual);           % V
P.byDir = byDir;
P.driver = driver;

fprintf("\nMotor fit: %d steady points, %d stall points, Ng = %d\n", height(steady), height(stall), Ng);
if isempty(stall)
    fprintf("  Rm = %.2f ohm (multimeter, no stall data), brush drop taken as 0\n", Rm);
else
    fprintf("  Rm = %.2f +- %.2f ohm (fitted, shared by both directions)\n", Rm, seRm);
end
fprintf("  Ke = Kt = %.5f V*s/rad, brush drop %.2f V   (mean of the directions, rms fit %.3f V)\n", ...
    P.Ke, P.Vb, P.fitRms);
fprintf("  bOut = %.2e N*m*s/rad, Tc = %.4f N*m (output side)\n", P.bOut, P.Tc);
fprintf("  kU = Ng*Kt/Rm = %.4f N*m/V,  kB = Ng^2*Kt*Ke/Rm = %.4f N*m*s/rad\n", P.kU, P.kB);
fprintf("  no-load output speed at 12 V: %.1f rad/s (%.0f rpm)\n", P.noLoadSpeed12V, P.noLoadSpeed12V*60/(2*pi));
for k = 1:height(driver)
    fprintf("  driver dir %d: V = %.3f * duty*%g V %+.2f V\n", driver.dir(k), driver.gain(k), ...
        setup.supplyVoltage, driver.offset_V(k));
end
fprintf("\nEach direction:\n");
disp(byDir)

figure(Name="Motor fit");
tiledlayout(2, 2);
nexttile
hold on
for k = 1:height(byDir)
    rows = steady.dir == byDir.dir(k);
    motorSpeed = Ng*abs(steady.speed_rad_s(rows));
    backEmf = abs(steady.voltage_V(rows)) - Rm*abs(steady.current_A(rows)) - byDir.Vb(k);
    plot(motorSpeed, backEmf, "o", DisplayName="dir " + byDir.dir(k));
    plot(motorSpeed, byDir.Ke(k)*motorSpeed, "-", DisplayName="K_e = " + sprintf("%.4f", byDir.Ke(k)));
end
hold off
xlabel("motor speed N_g\omega (rad/s)"); ylabel("V - R_m i - V_b (V)"); title("Back-EMF");
legend(Location="northwest"); grid on
nexttile
hold on
if ~isempty(stall)
    for k = 1:height(byDir)
        rows = stall.dir == byDir.dir(k);
        plot(stall.current_A(rows), stall.motor_V(rows), "o", DisplayName="dir " + byDir.dir(k));
        is = linspace(0, max(stall.current_A)*1.1, 50);
        plot(is, Rm*is + byDir.Vb(k), "-", DisplayName=sprintf("R_m = %.2f, V_b = %.2f", Rm, byDir.Vb(k)));
    end
    legend(Location="northwest");
end
hold off
xlabel("current (A)"); ylabel("motor voltage (V)"); title("Stall: slope = R_m"); grid on
nexttile
hold on
for k = 1:height(byDir)
    rows = steady.dir == byDir.dir(k);
    w = abs(steady.speed_rad_s(rows));
    plot(w, Ng*byDir.Ke(k)*abs(steady.current_A(rows)), "o", DisplayName="dir " + byDir.dir(k));
    plot([0; w], byDir.bOut(k)*[0; w] + byDir.Tc(k), "-", HandleVisibility="off");
end
hold off
xlabel("output speed |\omega| (rad/s)"); ylabel("N_g K_t i (N m)"); title("Friction at the output");
legend(Location="northwest"); grid on
nexttile
plot(steady.duty, abs(steady.voltage_V), "o", [0 1], [0 setup.supplyVoltage], "--");
xlabel("duty"); ylabel("|V| at the motor (V)"); title("Cytron map (dashed: ideal)"); grid on
end

%% ------------------------------------------------------------------------
function backEmf = predictBackEmf(points, directions, electrical, Ng)
% Vb + Ke*Ng*w for each point, with the constants of its direction
backEmf = zeros(height(points), 1);
for k = 1:numel(directions)
    rows = points(:, 1) == directions(k);
    backEmf(rows) = electrical(k, 1) + electrical(k, 2)*Ng*points(rows, 4);
end
end
