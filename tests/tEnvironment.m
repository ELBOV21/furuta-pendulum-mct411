classdef tEnvironment < matlab.unittest.TestCase
    %tEnvironment Smoke tests for the team environment.

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    methods (Test)
        function requiredItemsPass(testCase)
            results = checkEnvironment();
            failedItems = results.Item(results.Status == "FAIL");
            testCase.verifyEmpty(failedItems, ...
                "checkEnvironment reports FAIL items. Run it to see them.");
        end

        function sourceFoldersAreOnPath(testCase)
            projectRoot = string(matlab.project.rootProject().RootFolder);
            pathFolders = string(strsplit(path, pathsep));
            for folder = ["setup", "params", "analysis", "models"]
                testCase.verifyTrue( ...
                    ismember(fullfile(projectRoot, folder), pathFolders), ...
                    folder + " is not on the MATLAB path.");
            end
        end
    end
end
