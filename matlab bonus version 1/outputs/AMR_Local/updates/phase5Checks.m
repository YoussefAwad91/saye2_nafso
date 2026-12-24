function [ok, failures] = phase5Checks(result, cfg)
%PHASE5CHECKS Score a nominal or relocated two-obstacle run, or a Task 1 run.
m = result.metrics;
t = result.trace;
failures = strings(0,1);
check(result.score.finished && isfinite(m.completionTime) && abs(result.score.finishPose(1)-result.world.finishX)<1e-9, "finish crossing");
check(strcmp(m.stopReason,'finished') && all(t.velocity(end,:)==0), "estimated-state stop");
check(m.estimatedProgress >= cfg.control.finishDistance && ...
    m.estimatedProgress <= cfg.control.finishDistance+cfg.control.cruiseSpeed/cfg.control.hz+1e-9, "finish progress");
check(m.positionRMSE < 0.002 && m.maxYawError < 1e-10, "localization error");
check(m.maxAngularAcceleration <= cfg.control.maxAngularAcceleration+1e-9, "yaw acceleration");
check(all(t.velocity(:,1)>=-1e-12 & t.velocity(:,1)<=max(cfg.control.cruiseSpeed,cfg.avoidance.speed)+1e-12), "forward speed");
if result.world.task == 1
    check(m.collisionCount==0 && m.tapeContactCount==0 && m.outerViolationCount==0, "Task 1 contacts/boundaries");
    check(m.maxAngularSpeed<=cfg.control.maxAngularSpeed+1e-9, "lane-follow yaw rate");
    check(m.lateralRMSE<0.02 && m.headingRMSE<0.06 && m.maxHeadingError<0.15 && abs(t.pose(end,2))<0.005, "Task 1 tracking");
else
    check(m.switches==2 && m.completedChanges==2 && isequal(t.targetLane(t.request)',[1 0]), "right-left-right sequence");
    check(all(t.detected(t.request)) && all(t.range(t.request)<=cfg.perception.obstacleThreshold), "sensor triggers");
    check(m.dividerCrossings==2 && m.dividerTapeContacts==6 && m.dividerContactSamplesOutsideChange==0, "divider authorization");
    check(m.outerTapeContacts==0 && m.outerViolations==0 && m.collisions==0, "Task 2 contacts/boundaries");
    check(isfinite(m.minObstacleClearance) && m.minObstacleClearance>=0.05, "5 cm footprint clearance");
    check(m.finishInRightLane, "right-lane footprint at crossing and rest");
    check(m.laneKeepingRMSE<0.02, "settled lane tracking");
    check(m.maxAngularSpeed<=cfg.avoidance.maxAngularSpeed+1e-9, "avoidance yaw rate");
end
ok = isempty(failures);
    function check(condition, description)
        if ~condition
            failures(end+1,1) = description;
        end
    end
end
