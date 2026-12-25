function m=score(r,c)
% Offline only. Compare the reference envelope score and CAD collision primitives.
t=r.truth(:,1); p=r.truth(:,2:4);
[g,w]=rosamr.legacyGeometry(c,.02);
footprint=evaluateRun(p,w,g);
front=c.robot.envelope.front_extent; rear=c.robot.envelope.rear_extent;
half=c.robot.envelope.width/2;
x=p(:,1); y=p(:,2); a=cos(p(:,3)); b=sin(p(:,3));
xv=x+a*[-rear,front,front,-rear]-b*[-half,-half,half,half];
yv=y+b*[-rear,front,front,-rear]+a*[-half,-half,half,half];
tail=min(xv,[],2);
road=w.y(2)-.01-max(abs(yv),[],2);
box=inf(size(road));
for o=w.obstacles'
    dx=(o(1)+o(2))/2-x; dy=(o(3)+o(4))/2-y;
    ext=(o(2)-o(1))/2*(abs(a)+abs(b));
    l=dx.*a+dy.*b; q=-dx.*b+dy.*a;
    gap=max([o(1)-max(xv,[],2),min(xv,[],2)-o(2), ...
        o(3)-max(yv,[],2),min(yv,[],2)-o(4), ...
        l-ext-front,-rear-l-ext,q-ext-half,-half-q-ext],[],2);
    box=min(box,gap);
end
speed=r.truth(:,5)+hypot(max(front,rear),half)*abs(r.truth(:,6));
interval=max(speed(1:end-1),speed(2:end)).*diff(t)/2;
minRoad=min(road); minBox=min(box);
safeRoad=min([minRoad;min(road(1:end-1),road(2:end))-interval]);
safeBox=min([minBox;min(box(1:end-1),box(2:end))-interval]);
crossing=find(tail>=10,1);
rearTime=NaN;
if ~isempty(crossing), rearTime=t(crossing); end
e=r.estimate;
position=NaN; yaw=NaN; lane=NaN; sigma=NaN;
if ~isempty(e)
    xy=sampleAt(t,p(:,1:2),e(:,1));
    heading=sampleAt(t,unwrap(p(:,3)),e(:,1));
    error=e(:,2:3)-xy; turn=wrapYaw(e(:,4)-heading);
    position=rmsLocal(hypot(error(:,1),error(:,2)));
    yaw=rmsLocal(turn);
    det=e(:,7).*e(:,9)-e(:,8).^2;
    n2=(e(:,9).*error(:,1).^2-2*e(:,8).*prod(error,2)+e(:,7).*error(:,2).^2)./det;
    known=isfinite(n2);
    sigma=100*mean(n2(known)<=4);
    target=stepValues(r.mission(:,1),r.mission(:,2),e(:,1),0);
    active=stepValues(r.maneuvers(:,1),r.maneuvers(:,2),e(:,1),0);
    middle=double(c.task==2)*(.4*target-.2);
    lane=rmsLocal(xy(active==0,2)-middle(active==0));
end
reasons={};
if ~r.finished, reasons{end+1}='incomplete_run'; end
if r.failed, reasons{end+1}='controller_latched_stop'; end
if isempty(crossing) || tail(end)<10, reasons{end+1}='rear_not_finished'; end
if safeRoad<0, reasons{end+1}='outer_tape_overlap_or_uncertain'; end
if safeBox<=0, reasons{end+1}='box_overlap_or_uncertain'; end
collisionEvents=footprint.collisionCount+double(r.plantContact && footprint.collisionCount==0);
if collisionEvents>0, reasons{end+1}='physical_footprint_contact'; end
completed=nnz(r.maneuvers(:,2)==0);
if completed~=2*(c.task==2) || (~isempty(r.maneuvers) && r.maneuvers(end,2))
    reasons{end+1}='wrong_maneuver_count';
end
last=t>=t(end)-.5;
if nnz(last)<2 || any(abs(r.truth(last,5))>.02 | abs(r.truth(last,6))>.05) || any(r.wheelCommandFinal~=0)
    reasons{end+1}='stop_not_settled';
end
m=struct('passed',isempty(reasons),'reason',strjoin(reasons,';'),'positionRMSE_m',position, ...
    'yawRMSE_rad',yaw,'laneRMSE_m',lane,'inside2Sigma_pct',sigma,'minFootprintClearance_m',footprint.minObstacleClearance, ...
    'benchmarkBoxGap_m',minBox,'outerTapeGap_m',minRoad,'collisionEvents',collisionEvents, ...
    'laneChanges',completed,'switches',size(r.requests,1),'stopX_m',p(end,1),'stopY_m',p(end,2), ...
    'rearPastFinish_m',tail(end)-10,'axleFinish_s',footprint.finishTime,'rearFinish_s',rearTime, ...
    'stopTime_s',r.stopTime,'missionFinish_s',r.finishMessageTime, ...
    'maxAbsSpeed_mps',max(abs(r.truth(:,5))),'maxAbsYawRate_radps',max(abs(r.truth(:,6))), ...
    'speedRMS_mps',rmsLocal(r.truth(:,5)),'yawRateRMS_radps',rmsLocal(r.truth(:,6)));
end

function value=rmsLocal(x)
x=x(isfinite(x));
value=sqrt(mean(x.^2));
end

function q=sampleAt(t,v,time)
if numel(t)>1, q=interp1(t,v,time,'linear',NaN); else, q=NaN(numel(time),size(v,2)); end
end

function q=stepValues(t,v,time,initial)
q=repmat(initial,size(time));
for j=1:numel(t), q(time>=t(j))=v(j); end
end
