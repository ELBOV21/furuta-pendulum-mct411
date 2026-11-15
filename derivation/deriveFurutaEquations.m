%[text] # Equations of motion of the Furuta pendulum
%[text] This script derives the equations of motion with the Euler-Lagrange method, checks them, and writes them to two function files that the plant model uses. All algebra is done by the Symbolic Math Toolbox, so nothing is derived or typed by hand. Run it again whenever the assumptions change.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## Assumptions
%[text] - Links are rigid. The arm turns in a horizontal plane, so gravity does no work on it.
%[text] - The pendulum is flat and thin: its inertia about its own long axis is neglected. Ours is a printed hub, rod and end disc lying in the swing plane, so this costs a few percent at most.
%[text] - $ J\_0 $ holds everything that turns with the arm, including the motor rotor seen through the gearbox. $ J\_1 $ is the pendulum inertia about its own centre of mass.
%[text] - Motor and friction are not part of this derivation. They enter as generalised torques through `motorTorque` and `frictionTorques`, which were identified on the bench.
%[text] - Gearbox backlash and shaft flexibility are neglected. \
%%
%[text] ## Coordinates and signs
%[text] The two generalised coordinates are $ q = \[\\theta\_0,\\ \\theta\_1\]^T $, in the order of `docs/conventions.md`.
%[text] - $ \\theta\_0 $: arm angle about the vertical motor axis, positive counter-clockwise seen from above.
%[text] - $ \\theta\_1 $: pendulum angle, 0 upright, $ \\pm\\pi $ hanging, positive when the tip leans the way the arm tip moves for positive $ \\dot\\theta\_0 $. \
%[text] Three unit vectors describe the geometry. $ e\_r $ points along the arm, $ e\_t $ is horizontal and perpendicular to the arm (the direction the arm tip moves for positive $ \\dot\\theta\_0 $), and $ e\_z $ points up.
syms theta0 theta1 dtheta0 dtheta1 ddtheta0 ddtheta1 real
syms J0 m1 L0 l1 J1 g positive
q = [theta0; theta1];
dq = [dtheta0; dtheta1];
ddq = [ddtheta0; ddtheta1];
eR = [cos(theta0); sin(theta0); 0];
eT = [-sin(theta0); cos(theta0); 0];
eZ = [0; 0; 1];
%%
%[text] ## Step 1. Position of the pendulum's centre of mass
%[text] The joint sits at the end of the arm, at $ L\_0 e\_r $. From there the centre of mass is $ l\_1 $ away along the pendulum, which is tilted by $ \\theta\_1 $ from vertical towards $ e\_t $:
%[text]{"align":"center"} $ p = L\_0 e\_r + l\_1 \\sin\\theta\_1 \\, e\_t + l\_1 \\cos\\theta\_1 \\, e\_z $
%[text] With $ \\theta\_1 = 0 $ the centre of mass is straight above the joint, and a positive $ \\theta\_1 $ moves it along $ e\_t $, as the sign convention says.
pCm = L0*eR + l1*sin(theta1)*eT + l1*cos(theta1)*eZ %[output:814748d4]
%%
%[text] ## Step 2. Velocity
%[text] The velocity is the time derivative of the position. With the chain rule it is the Jacobian of $ p $ with respect to $ q $ times $ \\dot q $, so the toolbox does the differentiation and no term can be lost.
vCm = simplify(jacobian(pCm, q)*dq) %[output:38a19612]
%%
%[text] ## Step 3. Energies
%[text] Kinetic energy has three parts:
%[text] 1. the arm and rotor turning about the vertical axis: $ \\tfrac12 J\_0 \\dot\\theta\_0^2 $;
%[text] 2. the pendulum's centre of mass moving: $ \\tfrac12 m\_1 \\lVert v \\rVert^2 $;
%[text] 3. the pendulum turning about its own centre of mass: $ \\tfrac12 J\_1 (\\dot\\theta\_1^2 + \\dot\\theta\_0^2 \\sin^2\\theta\_1) $. \
%[text] The third part is the one most derivations miss. The pendulum turns about its joint with $ \\dot\\theta\_1 $, and it is also carried around the vertical axis with $ \\dot\\theta\_0 $. Only the part of that second turning that is perpendicular to the pendulum's long axis meets the inertia $ J\_1 $, which gives the $ \\sin^2\\theta\_1 $ factor. Upright ($ \\sin\\theta\_1 = 0 $) the pendulum spins about its own long axis, where its inertia is neglected.
%[text] Potential energy comes from the height of the centre of mass above the joint: $ V = m\_1 g\\, l\_1 \\cos\\theta\_1 $. It is largest upright, which is why upright is unstable.
T = J0*dtheta0^2/2 + m1*(vCm.'*vCm)/2 + J1*(dtheta1^2 + dtheta0^2*sin(theta1)^2)/2;
V = m1*g*l1*cos(theta1);
T = simplify(T) %[output:7602aad1]
%%
%[text] ## Step 4. Lagrange's equation
%[text] With $ L = T - V $, each coordinate obeys
%[text]{"align":"center"} $ \\frac{d}{dt}\\frac{\\partial L}{\\partial \\dot q\_i} - \\frac{\\partial L}{\\partial q\_i} = Q\_i $
%[text] where $ Q\_i $ holds every torque that is not in $ V $: the motor and friction. The time derivative is built with the chain rule, so $ q $, $ \\dot q $ and $ \\ddot q $ stay plain symbols.
lagrangian = T - V;
dLddq = jacobian(lagrangian, dq).';
ddtdLddq = jacobian(dLddq, q)*dq + jacobian(dLddq, dq)*ddq;
lagrangeTerms = ddtdLddq - jacobian(lagrangian, q).';
%%
%[text] ## Step 5. Standard form
%[text] The left-hand side is linear in the accelerations, so it splits into a mass matrix times $ \\ddot q $ plus everything else:
%[text]{"align":"center"} $ M(q)\\, \\ddot q + h(q, \\dot q) = Q $
%[text] $ M $ says how hard each joint is to accelerate and how the two joints push on each other. $ h $ holds the centrifugal and Coriolis torques (products of speeds) and gravity.
M = simplify(jacobian(lagrangeTerms, ddq)) %[output:8eb865c8]
h = simplify(lagrangeTerms - M*ddq) %[output:0cc1eb1c]
%%
%[text] ## Reading the result
%[text] Four combinations of the physical values appear everywhere. Writing the result with them makes it readable:
%[text:table]
%[text] | Group | Expression | Meaning |
%[text] | --- | --- | --- |
%[text] | $ \\alpha $ | $ J\_0 + m\_1 L\_0^2 $ | inertia the motor feels with the pendulum upright or hanging |
%[text] | $ \\beta $ | $ J\_1 + m\_1 l\_1^2 $ | pendulum inertia about its joint |
%[text] | $ \\gamma $ | $ m\_1 L\_0 l\_1 $ | coupling: how strongly arm and pendulum push on each other |
%[text] | $ \\delta $ | $ m\_1 g\\, l\_1 $ | largest gravity torque on the pendulum |
%[text:table]
%[text] In these groups the equations are
%[text]{"align":"center"} $ (\\alpha + \\beta\\sin^2\\theta\_1)\\ddot\\theta\_0 + \\gamma\\cos\\theta\_1\\,\\ddot\\theta\_1 + 2\\beta\\sin\\theta\_1\\cos\\theta\_1\\,\\dot\\theta\_0\\dot\\theta\_1 - \\gamma\\sin\\theta\_1\\,\\dot\\theta\_1^2 = Q\_0 $
%[text]{"align":"center"} $ \\gamma\\cos\\theta\_1\\,\\ddot\\theta\_0 + \\beta\\,\\ddot\\theta\_1 - \\beta\\sin\\theta\_1\\cos\\theta\_1\\,\\dot\\theta\_0^2 - \\delta\\sin\\theta\_1 = Q\_1 $
%[text] - **Arm equation.** Tilting the pendulum makes the arm harder to turn ($ \\beta\\sin^2\\theta\_1 $). Accelerating the pendulum pushes the arm back ($ \\gamma\\cos\\theta\_1 \\ddot\\theta\_1 $). There is no gravity term, because the arm turns in a horizontal plane.
%[text] - **Pendulum equation.** Accelerating the arm swings the pendulum ($ \\gamma\\cos\\theta\_1 \\ddot\\theta\_0 $): this is how the motor balances it. A spinning arm flings the pendulum outwards ($ \\beta\\sin\\theta\_1\\cos\\theta\_1 \\dot\\theta\_0^2 $). Gravity pulls it away from upright ($ \\delta\\sin\\theta\_1 $). \
%[text] The check below confirms that the derived $ M $ and $ h $ are exactly this form.
syms alpha beta gamma delta
groups = [alpha == J0 + m1*L0^2, beta == J1 + m1*l1^2, gamma == m1*L0*l1, delta == m1*g*l1];
Mgroups = [alpha + beta*sin(theta1)^2, gamma*cos(theta1); gamma*cos(theta1), beta];
hGroups = [2*beta*sin(theta1)*cos(theta1)*dtheta0*dtheta1 - gamma*sin(theta1)*dtheta1^2; ...
    -beta*sin(theta1)*cos(theta1)*dtheta0^2 - delta*sin(theta1)];
inPhysicalValues = subs([Mgroups, hGroups], lhs(groups), rhs(groups));
differenceToGroupedForm = simplify([M, h] - inPhysicalValues) %[output:157d4c26]
%%
%[text] ## Checks
%[text] These checks do not depend on trusting the algebra.
%[text] **1. Energy is conserved.** With no motor and no friction ($ Q = 0 $) the total energy $ E = T + V $ must stay constant. Its rate of change, with the accelerations from the equations, must simplify to exactly 0.
energy = T + V;
ddqFree = M\(-h);
energyRate = simplify(jacobian(energy, [q; dq])*[dq; ddqFree]) %[output:654a0296]
%[text] **2. The mass matrix is symmetric and positive definite.** Symmetric because kinetic energy is a quadratic form in the speeds. Positive definite because moving costs energy. Both diagonal terms and the determinant must be positive for every angle.
isSymmetric = isAlways(M == M.') %[output:65236bca]
determinant = simplify(det(M)) %[output:4db2199b]
%[text] The determinant is $ \\alpha\\beta + \\beta^2\\sin^2\\theta\_1 - \\gamma^2\\cos^2\\theta\_1 $, and $ \\alpha\\beta \> \\gamma^2 $ always, so it is positive.
%[text] **3. Arm length zero.** With $ L\_0 = 0 $ the pendulum sits on the motor axis and the coupling terms must vanish.
couplingWithoutArm = subs(M(1, 2), L0, 0) %[output:1b02be57]
%[text] **4. Hanging frequency.** Hold the arm ($ \\theta\_0 $ fixed) and let the pendulum swing a little about hanging, $ \\theta\_1 = \\pi + \\varphi $. The pendulum equation becomes $ \\beta\\ddot\\varphi + \\delta\\varphi = 0 $, a swing at $ \\omega = \\sqrt{\\delta/\\beta} $.
syms phi real
pendulumLocked = subs(h(2), [theta1, dtheta0], [pi + phi, 0])/M(2, 2);
hangingFrequencySquared = simplify(subs(diff(pendulumLocked, phi), phi, 0)) %[output:4323e65c]
%%
%[text] ## Step 6. Write the function files
%[text] `matlabFunction` turns the symbolic result into ordinary MATLAB functions, so nobody retypes the equations. The parameters go in as one vector $ \[J\_0, m\_1, L\_0, l\_1, J\_1, g\] $, filled from `furutaParams` by `furutaDynamics`.
plantFolder = fullfile(currentProject().RootFolder, "models", "plant");
parameterVector = [J0; m1; L0; l1; J1; g];
matlabFunction(M, h, File=fullfile(plantFolder, "furutaEquationTerms.m"), ...
    Vars={q, dq, parameterVector}, Outputs=["M", "h"], ...
    Comments=["Mass matrix M(q) and bias vector h(q, dq) of the Furuta pendulum.", ...
    "Generated by derivation/deriveFurutaEquations.m. Do not edit: run that script.", ...
    "Inputs: q = [theta0; theta1], dq = [dtheta0; dtheta1], p = [J0; m1; L0; l1; J1; g]."]);
matlabFunction(energy, File=fullfile(plantFolder, "furutaEnergy.m"), ...
    Vars={q, dq, parameterVector}, Outputs="E", ...
    Comments=["Total mechanical energy of the Furuta pendulum, zero at the joint height.", ...
    "Generated by derivation/deriveFurutaEquations.m. Do not edit: run that script.", ...
    "Inputs: q = [theta0; theta1], dq = [dtheta0; dtheta1], p = [J0; m1; L0; l1; J1; g]."]);
%%
%[text] ## Our rig in numbers
%[text] With the values in `furutaParams`, the four groups and the pendulum's own swing are:
P = furutaParams();
groupValues = table(P.alpha, P.beta, P.gamma, P.delta, ... %[output:group:41755018] %[output:17b0fb9e]
    VariableNames=["alpha (kg*m^2)", "beta (kg*m^2)", "gamma (kg*m^2)", "delta (N*m)"]) %[output:group:41755018] %[output:17b0fb9e]
hangingPeriod = 2*pi*sqrt(P.beta/P.delta) %[output:9655b6e5]
%[text] Upright the same equation has the opposite sign, $ \\beta\\ddot\\varphi - \\delta\\varphi = 0 $, so with the arm held a small lean grows like $ e^{\\lambda t} $ with $ \\lambda = \\sqrt{\\delta/\\beta} $. The time for the lean to double is
uprightDoublingTime = log(2)/sqrt(P.delta/P.beta) %[output:24e82344]
%[text] The controller has to act well within that time. With the arm free the numbers change a little; the linearisation (FP-41) gives them exactly.

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
%[output:814748d4]
%   data: {"dataType":"symbolic","outputData":{"name":"pCm","value":"\\left(\\begin{array}{c}\nL_0 \\,\\cos \\left(\\theta_0 \\right)-l_1 \\,\\sin \\left(\\theta_0 \\right)\\,\\sin \\left(\\theta_1 \\right)\\\\\nL_0 \\,\\sin \\left(\\theta_0 \\right)+l_1 \\,\\cos \\left(\\theta_0 \\right)\\,\\sin \\left(\\theta_1 \\right)\\\\\nl_1 \\,\\cos \\left(\\theta_1 \\right)\n\\end{array}\\right)"}}
%---
%[output:38a19612]
%   data: {"dataType":"symbolic","outputData":{"name":"vCm","value":"\\left(\\begin{array}{c}\n-{\\textrm{dtheta}}_0 \\,{\\left(L_0 \\,\\sin \\left(\\theta_0 \\right)+l_1 \\,\\cos \\left(\\theta_0 \\right)\\,\\sin \\left(\\theta_1 \\right)\\right)}-{\\textrm{dtheta}}_1 \\,l_1 \\,\\cos \\left(\\theta_1 \\right)\\,\\sin \\left(\\theta_0 \\right)\\\\\n{\\textrm{dtheta}}_0 \\,{\\left(L_0 \\,\\cos \\left(\\theta_0 \\right)-l_1 \\,\\sin \\left(\\theta_0 \\right)\\,\\sin \\left(\\theta_1 \\right)\\right)}+{\\textrm{dtheta}}_1 \\,l_1 \\,\\cos \\left(\\theta_0 \\right)\\,\\cos \\left(\\theta_1 \\right)\\\\\n-{\\textrm{dtheta}}_1 \\,l_1 \\,\\sin \\left(\\theta_1 \\right)\n\\end{array}\\right)"}}
%---
%[output:7602aad1]
%   data: {"dataType":"symbolic","outputData":{"name":"T","value":"\\frac{J_0 \\,{{\\textrm{dtheta}}_0 }^2 }{2}+\\frac{J_1 \\,{{\\textrm{dtheta}}_0 }^2 }{2}+\\frac{J_1 \\,{{\\textrm{dtheta}}_1 }^2 }{2}+\\frac{{L_0 }^2 \\,{{\\textrm{dtheta}}_0 }^2 \\,m_1 }{2}+\\frac{{{\\textrm{dtheta}}_0 }^2 \\,{l_1 }^2 \\,m_1 }{2}+\\frac{{{\\textrm{dtheta}}_1 }^2 \\,{l_1 }^2 \\,m_1 }{2}-\\frac{J_1 \\,{{\\textrm{dtheta}}_0 }^2 \\,{\\cos \\left(\\theta_1 \\right)}^2 }{2}-\\frac{{{\\textrm{dtheta}}_0 }^2 \\,{l_1 }^2 \\,m_1 \\,{\\cos \\left(\\theta_1 \\right)}^2 }{2}+L_0 \\,{\\textrm{dtheta}}_0 \\,{\\textrm{dtheta}}_1 \\,l_1 \\,m_1 \\,\\cos \\left(\\theta_1 \\right)"}}
%---
%[output:8eb865c8]
%   data: {"dataType":"symbolic","outputData":{"name":"M","value":"\\left(\\begin{array}{cc}\nm_1 \\,{L_0 }^2 -m_1 \\,{l_1 }^2 \\,{\\cos \\left(\\theta_1 \\right)}^2 +m_1 \\,{l_1 }^2 -J_1 \\,{\\cos \\left(\\theta_1 \\right)}^2 +J_0 +J_1  & L_0 \\,l_1 \\,m_1 \\,\\cos \\left(\\theta_1 \\right)\\\\\nL_0 \\,l_1 \\,m_1 \\,\\cos \\left(\\theta_1 \\right) & m_1 \\,{l_1 }^2 +J_1 \n\\end{array}\\right)"}}
%---
%[output:0cc1eb1c]
%   data: {"dataType":"symbolic","outputData":{"name":"h","value":"\\left(\\begin{array}{c}\n{\\textrm{dtheta}}_1 \\,{\\left({\\textrm{dtheta}}_0 \\,m_1 \\,\\sin \\left(2\\,\\theta_1 \\right)\\,{l_1 }^2 -L_0 \\,{\\textrm{dtheta}}_1 \\,m_1 \\,\\sin \\left(\\theta_1 \\right)\\,l_1 +J_1 \\,{\\textrm{dtheta}}_0 \\,\\sin \\left(2\\,\\theta_1 \\right)\\right)}\\\\\n-\\frac{m_1 \\,\\sin \\left(2\\,\\theta_1 \\right)\\,{{\\textrm{dtheta}}_0 }^2 \\,{l_1 }^2 }{2}-\\frac{J_1 \\,\\sin \\left(2\\,\\theta_1 \\right)\\,{{\\textrm{dtheta}}_0 }^2 }{2}-g\\,m_1 \\,\\sin \\left(\\theta_1 \\right)\\,l_1 \n\\end{array}\\right)"}}
%---
%[output:157d4c26]
%   data: {"dataType":"symbolic","outputData":{"name":"differenceToGroupedForm","value":"\\left(\\begin{array}{ccc}\n0 & 0 & 0\\\\\n0 & 0 & 0\n\\end{array}\\right)"}}
%---
%[output:654a0296]
%   data: {"dataType":"symbolic","outputData":{"name":"energyRate","value":"0"}}
%---
%[output:65236bca]
%   data: {"dataType":"matrix","outputData":{"columns":2,"header":"2×2 logical array","name":"isSymmetric","rows":2,"type":"logical","value":[["1","1"],["1","1"]]}}
%---
%[output:4db2199b]
%   data: {"dataType":"symbolic","outputData":{"name":"determinant","value":"-{J_1 }^2 \\,{\\cos \\left(\\theta_1 \\right)}^2 +{J_1 }^2 +J_1 \\,{L_0 }^2 \\,m_1 -2\\,J_1 \\,{l_1 }^2 \\,m_1 \\,{\\cos \\left(\\theta_1 \\right)}^2 +2\\,J_1 \\,{l_1 }^2 \\,m_1 +J_0 \\,J_1 -{L_0 }^2 \\,{l_1 }^2 \\,{m_1 }^2 \\,{\\cos \\left(\\theta_1 \\right)}^2 +{L_0 }^2 \\,{l_1 }^2 \\,{m_1 }^2 -{l_1 }^4 \\,{m_1 }^2 \\,{\\cos \\left(\\theta_1 \\right)}^2 +{l_1 }^4 \\,{m_1 }^2 +J_0 \\,{l_1 }^2 \\,m_1"}}
%---
%[output:1b02be57]
%   data: {"dataType":"symbolic","outputData":{"name":"couplingWithoutArm","value":"0"}}
%---
%[output:4323e65c]
%   data: {"dataType":"symbolic","outputData":{"name":"hangingFrequencySquared","value":"\\frac{g\\,l_1 \\,m_1 }{m_1 \\,{l_1 }^2 +J_1 }"}}
%---
%[output:17b0fb9e]
%   data: {"dataType":"tabular","outputData":{"columnNames":["alpha (kg*m^2)","beta (kg*m^2)","gamma (kg*m^2)","delta (N*m)"],"columns":4,"dataTypes":["double","double","double","double"],"header":"1×4 table","name":"groupValues","rows":1,"type":"table","value":[["0.0053","6.6582e-05","7.0686e-05","0.0090"]]}}
%---
%[output:9655b6e5]
%   data: {"dataType":"textualVariable","outputData":{"name":"hangingPeriod","value":"0.5403"}}
%---
%[output:24e82344]
%   data: {"dataType":"textualVariable","outputData":{"name":"uprightDoublingTime","value":"0.0596"}}
%---
