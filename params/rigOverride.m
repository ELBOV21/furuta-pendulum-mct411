function G = rigOverride(G, name)
%rigOverride Replace design values by the rig's when gainSet is "rig" (FP-62).
%   G = rigOverride(G, name) returns G unchanged with gainSet "design"
%   (the default); with gainSet "rig" the fields of rigGains().(name)
%   replace those of G. The last line of lqrGains, pidGains,
%   polePlacementGains (written so by their design scripts) and
%   controlRequirements calls it.
if gainSet() == "rig"
    rig = rigGains().(name);
    for field = string(fieldnames(rig))'
        G.(field) = rig.(field);
    end
end
end
