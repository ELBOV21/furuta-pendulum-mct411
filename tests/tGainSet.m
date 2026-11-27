classdef tGainSet < matlab.unittest.TestCase
    %tGainSet The design values by default, the rig's values only when asked (FP-62, params/rigGains.m).

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    methods (TestMethodSetup)
        function designAfterEachTest(testCase)
            previous = gainSet("design");
            testCase.addTeardown(@() gainSet(previous));
        end
    end

    methods (Test)
        function designIsTheDefault(testCase)
            testCase.verifyEqual(gainSet(), "design");
            testCase.verifyEqual(lqrGains().K, [-0.691829 -45.7816 -2.34315 -3.95274]);
            testCase.verifyEqual(controlRequirements().captureTheta1, deg2rad(20));
        end

        function rigGivesEveryRigValue(testCase)
            S = rigGains();
            gainSet("rig");
            given = struct(lqr=lqrGains(), pid=pidGains(), polePlacement=polePlacementGains(), requirements=controlRequirements());
            for name = string(fieldnames(S))'
                for field = string(fieldnames(S.(name)))'
                    testCase.verifyEqual(given.(name).(field), S.(name).(field), name + "." + field);
                end
            end
        end

        function rigKeepsTheOtherFields(testCase)
            design = pidGains();
            gainSet("rig");
            rig = pidGains();
            testCase.verifyEqual(rig.iLimit, design.iLimit);
            testCase.verifyEqual(rig.uSmooth, design.uSmooth);
            testCase.verifyEqual(controlRequirements().fallTheta1, deg2rad(30));
        end

        function everyRigValueHasADesignField(testCase)
            % a misspelt field in rigGains would add a new field instead of replacing one
            S = rigGains();
            design = struct(lqr=lqrGains(), pid=pidGains(), polePlacement=polePlacementGains(), requirements=controlRequirements());
            for name = string(fieldnames(S))'
                testCase.verifyEmpty(setdiff(fieldnames(S.(name)), fieldnames(design.(name))), name);
            end
        end

        function backToDesign(testCase)
            gainSet("rig");
            gainSet("design");
            testCase.verifyEqual(polePlacementGains().K, [-1.10455 -45.8231 -2.07978 -3.33026]);
        end
    end
end
