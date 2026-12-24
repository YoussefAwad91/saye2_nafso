function fig = plotRunEvidence(result)
%PLOTRUNEVIDENCE Display measurements from one recorded simulation.
cfg = result.playback.config;
t = result.trace;
if result.world.task==2
    row = find(t.changeStart,1);
else
    row = find(t.time>=2,1);
end
if isempty(row), row=1; end
row = find(~cellfun(@isempty,result.playback.cameraFrames(1:row)),1,'last');
frame = result.playback.cameraFrames{row};
lanes = detectLanes(frame,cameraCalibration(cfg),cfg.perception.lane);
fig=figure('Color','w','Name',sprintf('Task %d | Recorded evidence',result.world.task));
layout=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(layout);
imagesc(ax,frame,[0 255]); colormap(ax,gray(256)); axis(ax,'image'); hold(ax,'on');
roles={'current','left','right'}; colors=lines(3);
for k=1:numel(roles)
    lane=lanes.(roles{k});
    if lane.available
        plot(ax,lane.pixels(:,1),lane.pixels(:,2),'.','Color',colors(k,:), ...
            'DisplayName',sprintf('%s (%.2f)',roles{k},lane.confidence),'Tag',roles{k});
    end
end
if lanes.current.available, legend(ax,'Location','best'); end
title(ax,sprintf('Camera lane centers at %.2f s',t.time(row)));
xlabel(ax,'Column (px)'); ylabel(ax,'Row (px)');
ax=nexttile(layout);
u=t.odometryUpdate;
p=task1TruthInLocalFrame(t.pose);
plot(ax,p(:,1),p(:,2),'k-','DisplayName','True rear axle'); hold(ax,'on');
plot(ax,t.estimate(u,1),t.estimate(u,2),'--','DisplayName','Estimated rear axle','Tag','EstimatedPath');
grid(ax,'on'); legend(ax,'Location','best'); xlabel(ax,'Local x (m)'); ylabel(ax,'Local y (m)');
title(ax,'Paths in the starting frame');
ax=nexttile(layout);
if result.world.task==2
    % Reference heading during the maneuver is tracked in the controller.
    course=t.pose(:,3); course(t.changeActive)=NaN;
    titleText='Lane-keeping heading outside changes';
else
    course=t.pose(:,3); titleText='Lane-keeping heading';
end
plot(ax,t.time,wrapYaw(-course)); grid(ax,'on'); xlabel(ax,'Time (s)'); ylabel(ax,'Heading error (rad)'); title(ax,titleText);
ax=nexttile(layout); axis(ax,'off');
[ok,reasons]=phase5Checks(result,cfg);
if ok, status='PASS'; else, status=['FAIL: ' char(strjoin(reasons,', '))]; end
m=result.metrics;
labels={status,sprintf('Axle crossing %.4f s',m.completionTime),sprintf('Stopped %.3f s',m.elapsedTime)};
if result.world.task==2
    labels=[labels,{sprintf('Minimum footprint gap %.2f cm',100*m.minObstacleClearance), ...
        sprintf('Divider contacts %d',m.dividerTapeContacts), ...
        sprintf('Unauthorized samples %d',m.dividerContactSamplesOutsideChange)}];
else
    labels=[labels,{sprintf('Lateral RMSE %.2f mm',1000*m.lateralRMSE),sprintf('Tape contacts %d',m.tapeContactCount)}];
end
text(ax,0,0.9,labels,'VerticalAlignment','top','Units','normalized','Interpreter','none');
end
