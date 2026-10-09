function plan = buildfile
%buildfile Build tasks for the Furuta pendulum project.
%   Run "buildtool" from the project root before opening a pull request.
%
%   buildtool check   finds code issues in every .m file
%   buildtool test    runs the unit tests in tests/

import matlab.buildtool.tasks.CodeIssuesTask
import matlab.buildtool.tasks.TestTask

plan = buildplan(localfunctions);
plan("check") = CodeIssuesTask;
plan("test") = TestTask("tests");
plan.DefaultTasks = ["check", "test"];
end
