function previous = gainSet(choice)
%gainSet Which values the parameter files give: the simulation design or the rig's own (FP-62).
%   gainSet() returns the current choice, "design" or "rig".
%   previous = gainSet("rig") makes lqrGains, pidGains, polePlacementGains
%   and controlRequirements give the rig's values (params/rigGains.m) until
%   gainSet("design"); it returns the choice before.
%   The default, and the value after `clear functions` or a MATLAB restart,
%   is "design": simulations, design scripts and tests use the design.
%   rigBuild sets "rig" for the board's build and back to "design" after it.
%   A model loaded before the change keeps its values until its workspace
%   is reloaded (prepareRigBuild does that for the controller models).

arguments
    choice (1,1) string {mustBeMember(choice, ["design", "rig"])} = "design"
end
persistent current
if isempty(current)
    current = "design";
end
previous = current;
if nargin > 0
    current = choice;
end
end
