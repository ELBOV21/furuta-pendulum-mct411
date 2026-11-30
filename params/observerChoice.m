function previous = observerChoice(choice)
%observerChoice Whether the rig's build uses the state observer (FP-108).
%   observerChoice() returns the current choice (default false).
%   previous = observerChoice(true) makes observerGains enable the observer
%   while gainSet is "rig", and returns the choice before. Simulations use
%   it only through runScenario's Observer option. rigBuild(Observer=true)
%   sets it for the build and back afterwards.

arguments
    choice (1,1) logical = false
end
persistent current
if isempty(current)
    current = false;
end
previous = current;
if nargin > 0
    current = choice;
end
end
