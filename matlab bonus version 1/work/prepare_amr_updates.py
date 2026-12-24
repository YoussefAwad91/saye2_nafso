from pathlib import Path
import zipfile

bundle = Path(__file__).parent / "local_delivery"
target = bundle / "updates"
baseline_zip = zipfile.ZipFile(bundle / "Phase45.zip")


def original(name):
    return baseline_zip.read("MATLAB_AMR/" + name).decode("utf-8").replace("\r\n", "\n")


def change(source, old, new):
    assert source.count(old) == 1, old
    return source.replace(old, new)


for task in (1, 2):
    name = f"animateTask{task}.m"
    source = original(name)
    source = change(source, "[fig, result]", "[fig, result, performance, evidence]")
    source = change(source, "fig = lanePlaybackViewer(result);", f"""performance = [];
evidence = [];
if nargout == 0 || nargout >= 3
    [ok, reasons] = phase5Checks(result, result.playback.config);
    disp(result.metrics);
    if ok
        fprintf('Task {task}: PASS\\n');
    else
        fprintf('Task {task}: FAIL - %s\\n', char(strjoin(reasons, ', ')));
    end
    performance = plotTask{task}(result);
    evidence = plotRunEvidence(result);
end
fig = lanePlaybackViewer(result);""")
    (target / name).write_text(source, encoding="utf-8")

name = "runPhase3Tests.m"
source = change(original(name), "-0.25 * 1.5 * 0.04", "-settings.cruiseSpeed * settings.headingGain * 0.04")
(target / name).write_text(source, encoding="utf-8")
name = "runPhase4Tests.m"
source = change(original(name), "m.minObstacleClearance > 0", "m.minObstacleClearance >= 0.05")
(target / name).write_text(source, encoding="utf-8")
name = "runVisualizationTests.m"
source = original(name)
source = change(source, "result.trace.time(activeHit) + 0.5", "result.trace.time(activeHit)")
source = change(source, "defaultVisibility)); %#ok<NASGU>", "defaultVisibility));")
source = change(source, "folder = fileparts(mfilename('fullpath'));", """folder = fullfile(fileparts(mfilename('fullpath')), 'evidence');
if writePreviews && ~isfolder(folder), mkdir(folder); end""")
for task in (1, 2):
    source = change(source, f"[fig, result] = animateTask{task}()", f"[fig, result, performance, evidence] = animateTask{task}()")
source = change(source, "delete(fig)", "delete([fig, performance, evidence])")
source = change(source, "abs(result.score.finishTime - 39.8875) < 1e-4", "result.score.finishTime == expected.score.finishTime")
source = change(source, "abs(result.score.finishTime - 43.4285) < 1e-4", "result.score.finishTime == expected.score.finishTime")
source = change(source, "    verifyViews(fig, result, selectedTime);", """    verifyEvidence(evidence, result);
    verifyViews(fig, result, selectedTime);""")
source = change(source, "        imwrite(screenshot.cdata", """        exportgraphics(performance, fullfile(folder, sprintf('task%d_performance.png',task)), 'Resolution',145);
        exportgraphics(evidence, fullfile(folder, sprintf('task%d_measurements.png',task)), 'Resolution',145);
        imwrite(screenshot.cdata""")
source += """
function verifyEvidence(fig,result)
t = result.trace;
if result.world.task==2, k=find(t.changeStart,1); else, k=find(t.time>=2,1); end
k=find(~cellfun(@isempty,result.playback.cameraFrames(1:k)),1,'last');
imageObject=findobj(fig,'Type','image');
assert(isscalar(imageObject) && isequal(imageObject.CData,result.playback.cameraFrames{k}));
cfg=result.playback.config;
lanes=detectLanes(imageObject.CData,cameraCalibration(cfg),cfg.perception.lane);
assert(lanes.current.available);
for role={'current','left','right'}
    lane=lanes.(role{1});
    overlay=findobj(fig,'Type','line','Tag',role{1});
    if lane.available
        assert(isscalar(overlay) && isequal([overlay.XData(:),overlay.YData(:)],lane.pixels));
    else
        assert(isempty(overlay));
    end
end
estimated=findobj(fig,'Tag','EstimatedPath');
assert(isscalar(estimated) && isequal([estimated.XData(:),estimated.YData(:)],t.estimate(t.odometryUpdate,1:2)));
end
"""
(target / name).write_text(source, encoding="utf-8")
