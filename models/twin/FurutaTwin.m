classdef FurutaTwin < handle
    %FurutaTwin A 3D view of the rig that follows the two angles (FP-82).
    %   twin = FurutaTwin() draws the rig in a new figure; FurutaTwin(ax)
    %   draws it into the axes ax (an axes or uiaxes). twin.update(theta0,
    %   theta1) moves it to the given angles (rad), as the conventions define
    %   them (docs/conventions.md):
    %     theta0  the arm, positive counter-clockwise seen from above (about z up)
    %     theta1  the pendulum, 0 upright, +-pi hanging, positive when its tip
    %             leans the way the arm tip moves for positive theta0
    %   The sizes are the rig's (params/furutaParams.m): the arm as the box of
    %   the Simscape plant (P.armBox, P.armBoxOffset), the pendulum joint at
    %   P.L0, the pendulum P.Lp long with its end disc. Only two transform
    %   matrices change per update, so it redraws well above 20 frames a second.
    %
    %   FurutaTwin(ax, Ghost=true) draws a second rig as cyan lines (arm,
    %   pendulum, tip) into the same axes, for the model's prediction next to
    %   the measured rig (FP-83, TwinGhost).
    %   twin.tipPosition() gives the pendulum tip in metres (x, y, z), for tests.
    %   FurutaTwin.play(run) replays a saved run (loadHardwareRun or runScenario).

    properties (SetAccess = private)
        Axes
        Theta0 (1,1) double = 0
        Theta1 (1,1) double = pi
    end

    properties (Access = private)
        ArmTransform
        PendulumTransform
        P
    end

    properties (Constant)
        Colours = struct(base=[0.35 0.35 0.38], motor=[0.15 0.15 0.18], arm=[0.85 0.33 0.10], ...
            hub=[0.25 0.25 0.25], rod=[0.00 0.45 0.74], disc=[0.85 0.70 0.20], ghost=[0.10 0.75 0.75])
    end

    methods
        function twin = FurutaTwin(ax, opts)
            arguments
                ax = []
                opts.Ghost (1,1) logical = false
            end
            twin.P = furutaParams();
            if isempty(ax)
                f = figure(Name="Furuta twin", Color="w");
                ax = axes(f);
            end
            twin.Axes = ax;
            P = twin.P;
            alpha = 1;
            if ~opts.Ghost
                setUpAxes(ax, P);
            end
            hold(ax, "on");
            c = FurutaTwin.Colours;

            % fixed: base plate, post and motor (the arm turns on the motor's output shaft at
            % z = 0); the base sits below the hanging pendulum, as the rig stands on its post
            if ~opts.Ghost
                floor_ = baseHeight(P);
                drawBox(ax, [0 0 floor_], [0.09 0.09 0.006], c.base, 1, eye(3));
                drawCylinder(ax, [0 0 floor_], 0.008, -0.072 - floor_, c.base, 1);
                drawCylinder(ax, [0 0 -0.072], 0.018, 0.060, c.motor, 1);
            end
            twin.ArmTransform = hgtransform(ax);
            twin.PendulumTransform = hgtransform(twin.ArmTransform);
            if opts.Ghost
                % the ghost as lines: arm and pendulum centre lines and the tip. Not see-through
                % solids: blending them took 45 % of a core at 10 frames a second (2026-11-28)
                box = P.armBox;
                line(twin.ArmTransform, P.armBoxOffset + box(1)/2*[-1 1], [0 0], [0 0], Color=c.ghost, LineWidth=3);
                line(twin.PendulumTransform, [0 0], [0 0], [0 P.Lp], Color=c.ghost, LineWidth=3);
                line(twin.PendulumTransform, 0, 0, P.Lp, Marker="o", MarkerSize=9, Color=c.ghost, ...
                    MarkerFaceColor=c.ghost);
            else
                % arm: turns about z by theta0; along +x, its box from behind the axis to past it
                drawBox(twin.ArmTransform, [P.armBoxOffset 0 0], P.armBox, c.arm, alpha, eye(3));
                % pendulum: at the joint (x = L0) turns about the arm's axis (x) by theta1
                drawCylinder(twin.PendulumTransform, [-0.008 0 0], 0.009, 0.016, c.hub, alpha, [1 0 0]);   % on the joint axis
                drawBox(twin.PendulumTransform, [0 0 P.Lp/2], [0.006 0.006 P.Lp], c.rod, alpha, eye(3));
                drawCylinder(twin.PendulumTransform, [-0.003 0 P.Lp], 0.014, 0.006, c.disc, alpha, [1 0 0]);   % end disc
            end
            twin.update(0, pi);
        end

        function update(twin, theta0, theta1)
            % move the arm and the pendulum to the angles (rad)
            twin.Theta0 = theta0;
            twin.Theta1 = theta1;
            twin.ArmTransform.Matrix = makehgtform("zrotate", theta0);
            % a positive theta1 leans the tip toward +y of the arm (the way the arm tip moves for
            % positive theta0'): a rotation about +x by -theta1 takes z up to +y for theta1 > 0
            twin.PendulumTransform.Matrix = makehgtform("translate", [twin.P.L0 0 0], "xrotate", -theta1);
        end

        function setVisible(twin, on)
            % show or hide the moving parts (a ghost switched off)
            twin.ArmTransform.Visible = matlab.lang.OnOffSwitchState(on);
        end

        function p = tipPosition(twin)
            % the end of the pendulum, in the axes' frame (m)
            M = twin.ArmTransform.Matrix*twin.PendulumTransform.Matrix;
            p = M*[0; 0; twin.P.Lp; 1];
            p = p(1:3)';
        end
    end

    methods (Static)
        function twin = play(run, opts)
            %play Replay a run in a new twin window, at real time (or Speed times faster).
            arguments
                run (1,1) struct
                opts.Speed (1,1) double {mustBePositive} = 1
            end
            twin = FurutaTwin();
            t = run.tPlant;
            started = tic;
            while isvalid(twin.Axes)
                now_ = toc(started)*opts.Speed;
                if now_ > t(end), break, end
                k = find(t <= now_, 1, "last");
                twin.update(run.x(k, 1), run.x(k, 2));
                title(twin.Axes, sprintf("t = %.1f s", t(k)));
                drawnow limitrate
            end
        end
    end
end

function setUpAxes(ax, P)
reach = hypot(P.L0, P.Lp) + 0.015;      % the farthest the pendulum tip gets from the motor axis
axis(ax, "equal");
ax.XLim = reach*[-1 1];
ax.YLim = reach*[-1 1];
ax.ZLim = [baseHeight(P) - 0.01, P.Lp + 0.02];
ax.XLimMode = "manual"; ax.YLimMode = "manual"; ax.ZLimMode = "manual";   % no rescale per frame
view(ax, 35, 22);
grid(ax, "on");
ax.Box = "off";
% fixed light colours: the same picture in the light and the dark MATLAB theme
ax.Color = [0.97 0.97 0.98];
[ax.XColor, ax.YColor, ax.ZColor] = deal([0.3 0.3 0.3]);
ax.GridColor = [0.6 0.6 0.6];
ax.Title.Color = [0.15 0.15 0.15];
xlabel(ax, "x (m)"); ylabel(ax, "y (m)"); zlabel(ax, "z (m)");
% no light: with lighting, the 3D redraws next to the console's plots held MATLAB up to
% 0.9 s and the heartbeat with it (2026-11-28). Darker edges and end caps give the shape.
end

function z = baseHeight(P)
% the base plate, a little below the tip of the hanging pendulum
z = -P.Lp - 0.02;
end

function drawBox(parent, centre, size, colour, alpha, R)
% a box given by its centre and its size along x, y, z
[X, Y, Z] = ndgrid([-1 1]/2, [-1 1]/2, [-1 1]/2);
V = [X(:)*size(1), Y(:)*size(2), Z(:)*size(3)]*R' + centre;
F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch(Parent=parent, Vertices=V, Faces=F, FaceColor=colour, EdgeColor=0.55*colour, FaceAlpha=alpha, ...
    FaceLighting="none");
end

function drawCylinder(parent, base, radius, height, colour, alpha, axisDirection)
% a closed cylinder from base along axisDirection (default z up)
if nargin < 7
    axisDirection = [0 0 1];
end
[x, y, z] = cylinder(radius, 24);
z = z*height;
switch find(axisDirection)
    case 2      % along y: swap y and z
        [y, z] = deal(z, y);
    case 1      % along x
        [x, z] = deal(z, x);
end
surface(parent, x + base(1), y + base(2), z + base(3), FaceColor=colour, EdgeColor="none", ...
    FaceAlpha=alpha, FaceLighting="none");
th = linspace(0, 2*pi, 33);
ring = [radius*cos(th); radius*sin(th); zeros(1, 33)];
for capAt = [0 height]
    switch find(axisDirection)
        case 2, pts = [ring(1, :); ring(3, :) + capAt; ring(2, :)];
        case 1, pts = [ring(3, :) + capAt; ring(2, :); ring(1, :)];
        otherwise, pts = [ring(1, :); ring(2, :); ring(3, :) + capAt];
    end
    patch(Parent=parent, XData=pts(1, :) + base(1), YData=pts(2, :) + base(2), ZData=pts(3, :) + base(3), ...
        FaceColor=0.7*colour, EdgeColor="none", FaceAlpha=alpha, FaceLighting="none");
end
end
