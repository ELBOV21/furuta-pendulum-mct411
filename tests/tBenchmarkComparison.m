classdef tBenchmarkComparison < matlab.unittest.TestCase
    %tBenchmarkComparison The comparison table builds from the logged rig runs (FP-91).
    %   Without simulations (they take minutes; analysis/benchmarkComparison runs them).

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    methods (Test)
        function rigRunsGiveTheTableForEveryLaw(testCase)
            [summary, runs] = benchmarkComparison(Simulate=false, Write=false, Laws=ControlLaw.empty);
            rig = runs(runs.source == "rig", :);
            for law = [ControlLaw.Pid, ControlLaw.PolePlacement, ControlLaw.Lqr]
                for test = ["hold", "step", "handover", "swingUp"]
                    testCase.verifyNotEmpty(find(rig.law == law & rig.test == test, 1), string(law) + " " + test);
                end
            end
            testCase.verifyFalse(any(contains(rig.file, "none_")), "no run of a controller that stayed Idle");
            m = summary(summary.source == "rig" & summary.test == "step" & summary.metric == "IAE", :);
            testCase.verifyTrue(all(m.min <= m.mean & m.mean <= m.max), "the mean lies in the range");
        end

        function invalidRunsAreLeftOut(testCase)
            [~, runs] = benchmarkComparison(Simulate=false, Write=false, Laws=ControlLaw.empty);
            for f = unique(runs.file(runs.source == "rig"))'
                note = string(load(fullfile(currentProject().RootFolder, "data", f)).run.note);
                testCase.verifyFalse(startsWith(note, "invalid:"), f);
            end
        end
    end
end
