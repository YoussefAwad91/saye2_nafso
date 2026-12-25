function f=dashboard(task)
% One independent figure, clock and captured simulation per invocation.
titles={'Straight-line navigation','Obstacle avoidance'};
names={'Five-state EKF','Wheel-only'}; algorithms={'filter','wheels'};
noises={'Clean','Normal','New noise','Harsh'};
views={'Third-person rear','Fixed corridor','Robot mounted','Elevated 3D','Course & localization','Inspect robot'};
speeds=[.25 .5 1 2 4]; paper=[1 1 1]; bg=[.94 .95 .96];
ink=[.085 .14 .20]; muted=[.27 .33 .40]; blue=[.035 .329 .655]; amber=[.835 .321 .077];
green=[.018 .384 .290]; red=[.72 .15 .11];
cfg=rosamr.config(task,'Normal',21,'filter','plain');
data=[]; active=[]; busy=true; playing=false; expanded=false; t=0; anchor=[]; zoomFactor=1;
clockTimer=[]; sceneReady=false; mapOnly=false;
screen=get(groot,'ScreenSize');
W=min(1480,max(960,screen(3)-80)); H=min(880,max(575,screen(4)-112));
ttl=sprintf('Saye2 Nafso   |   Task %d   -   %s',task,titles{task});
f=figure('Name',ttl,'NumberTitle','off','MenuBar','none','ToolBar','none', ...
    'Units','pixels','Position',[max(1,(screen(3)-W)/2) max(30,(screen(4)-H)/2) W H], ...
    'Color',bg,'Tag',sprintf('Saye2Task%d',task),'Visible','off');
f.DeleteFcn=@dispose;
head=label('Heading',sprintf('TASK %d    /    %s',task,upper(titles{task})),ink);
head.FontWeight='bold'; head.FontSize=14;
current=label('Current','Preparing the original simulator',muted);
current.HorizontalAlignment='right';
lblA=label('AlgorithmLabel','Localization',muted);
alg=control('popupmenu','Algorithm',names,@changeSettings);
lblN=label('NoiseLabel','Noise',muted);
noise=control('popupmenu','Noise',noises,@changeSettings);noise.Value=2;
lblS=label('SeedLabel','Seed',muted);
seed=control('edit','Seed','21',@changeSettings);
apply=control('pushbutton','Apply','Apply & Restart',@applyRun);
other=control('pushbutton','OtherTask',sprintf('Open Task %d',3-task),@openOther);
status=label('Status','Processing...',blue);status.FontWeight='bold';
original=control('pushbutton','Original','Original plots',@oldViewer);
play=control('pushbutton','Play','Play',@toggle);
restart=control('pushbutton','Restart','Restart',@rewind);
viewChoice=control('popupmenu','Camera',views,@chooseView);
speed=control('popupmenu','Speed',{'0.25x','0.5x','1x','2x','4x'},@changeSpeed);speed.Value=3;
scrub=control('slider','Timeline','',@seek);scrub.Min=0;scrub.Max=1;scrub.Value=0;
stamp=label('Timestamp','0.0 / 0.0 s',ink);stamp.HorizontalAlignment='center';
full=control('pushbutton','Expand','Full screen',@expand);
out=control('pushbutton','ZoomOut','-',@zoomOut);
in=control('pushbutton','ZoomIn','+',@zoomIn);
for h=[apply play]
    h.BackgroundColor=blue; h.ForegroundColor=paper; h.FontWeight='bold';
end
apply.TooltipString='Run the selected settings from the beginning';
original.TooltipString='Open the original full-size MATLAB course, sensor views and CAD inspection';
restart.TooltipString='Return the active recording to time zero';
viewChoice.TooltipString='Camera view or full-size technical map';
speed.TooltipString='Playback speed';
controls=[alg noise seed apply play restart viewChoice speed scrub full original out in other];
scPanel=panel(); scene=axes('Parent',scPanel,'Units','normalized','Position',[0 0 1 1], ...
    'XLim',[-2.5 24],'YLim',[-2 2],'ZLim',[-.2 3.2],'DataAspectRatio',[1 1 1], ...
    'Projection','perspective','Visible','off','ClippingStyle','rectangle', ...
    'CameraUpVector',[0 0 1],'CameraViewAngle',40,'CameraPosition',[-.4 0 .3], ...
    'CameraTarget',[.64 0 0],'NextPlot','add','Tag','Corridor');
scene.Toolbar.Visible='off';disableDefaultInteractivity(scene);
rgbPanel=panel();rgb=plotArea(rgbPanel,'Original RGB camera');
video=image(rgb,'CData',uint8(zeros(480,640,3)),'XData',[1 640],'YData',[1 480]);
set(rgb,'YDir','reverse','DataAspectRatio',[1 1 1],'XLim',[.5 640.5],'YLim',[.5 480.5], ...
    'XTick',[],'YTick',[],'Box','off','XColor','none','YColor','none');
rgb.Title.Color=ink;
mapPanel=panel();map=plotArea(mapPanel,'Course and localization');
mapBtn=control('pushbutton','Map','Expand',@switchMap);mapBtn.Parent=mapPanel;mapBtn.FontSize=10;
sensorPanels=gobjects(1,3);
for k=1:3, sensorPanels(k)=panel();end
tof=plotArea(sensorPanels(1),'VL53L0X   /   red x = invalid');
gyro=plotArea(sensorPanels(2),'Gyroscope');
enc=plotArea(sensorPanels(3),'Encoder rates');
for a=[tof gyro enc], xlabel(a,'Time (s)'); end
ylabel(tof,'ToF (m)');ylabel(gyro,'rad/s');ylabel(enc,'rad/s');
rangeLine=plot(tof,nan,nan,'.','Color',blue,'MarkerSize',4);
missing=plot(tof,nan,nan,'rx','MarkerSize',4);
yline(tof,cfg.obstacle_detector_node.detection_range_m,'--','Color',muted);
gyroLine=plot(gyro,nan,nan,'Color',blue);
plantLine=plot(gyro,nan,nan,'Color',amber);
leftLine=plot(enc,nan,nan,'Color',blue);
rightLine=plot(enc,nan,nan,'Color',amber);
legendOf(gyro,[gyroLine plantLine],{'IMU measurement','Plant yaw rate'});
legendOf(enc,[leftLine rightLine],{'Left','Right'});
marks=[xline(tof,0) xline(gyro,0) xline(enc,0)];
for h=marks,h.Color=[.08 .15 .25];h.LineWidth=1.2;h.HandleVisibility='off';end
for tape=cfg.world.tape'
    patch(map,tape([1 2 2 1]),tape([3 3 4 4]),[.21 .22 .24],'EdgeColor',[.21 .22 .24],'HandleVisibility','off');
end
for b=reshape(cfg.world.obstacles,[],6)'
    patch(map,b([1 2 2 1]),b([3 3 4 4]),[.48 .43 .38],'EdgeColor',[.29 .24 .2],'HandleVisibility','off');
end
xline(map,cfg.world.finish,':','Color',green,'HandleVisibility','off');
gt=plot(map,nan,nan,'-','LineWidth',1.6,'Color',blue);
est=plot(map,nan,nan,'--','LineWidth',1.45,'Color',amber);
pos=plot(map,nan,nan,'o','MarkerFaceColor',blue,'MarkerEdgeColor','w','MarkerSize',7,'HandleVisibility','off');
estPos=plot(map,nan,nan,'o','MarkerEdgeColor',amber,'LineWidth',1.3,'MarkerSize',8,'HandleVisibility','off');
xlabel(map,'x (m)');ylabel(map,'y (m)');
mapLegend=legendOf(map,[gt est],{'Ground truth','EKF estimate'});
f.SizeChangedFcn=@layout; f.WindowKeyPressFcn=@hotkey;
layout();f.Visible='on';set(controls,'Enable','off');drawnow
try
    sayeview.corridor(scene,cfg);
    model=sayeview.robot(scene,cfg);
    sceneReady=true;
    clockTimer=timer('ExecutionMode','fixedSpacing','BusyMode','drop','Period',.033,'TimerFcn',@advance);
    busy=false;
    simulate(false);
catch ex
    if isgraphics(f),delete(f);end
    rethrow(ex)
end

    function h=control(style,tag,txt,cb)
        h=uicontrol(f,'Units','pixels','Style',style,'Tag',tag,'String',txt, ...
            'FontUnits','pixels','FontName','Segoe UI','FontSize',13,'ForegroundColor',ink, ...
            'BackgroundColor',paper,'Callback',cb,'Interruptible','off','BusyAction','cancel');
    end
    function h=label(tag,txt,col)
        h=control('text',tag,txt,[]);
        h.BackgroundColor=bg; h.ForegroundColor=col; h.HorizontalAlignment='left';
    end
    function h=panel()
        h=uipanel(f,'Units','pixels','BackgroundColor',paper,'BorderType','none');
    end
    function a=plotArea(parent,name)
        a=axes('Parent',parent,'NextPlot','add','Units','pixels','Box','on','FontUnits','pixels', ...
            'FontName','Segoe UI','FontSize',11,'XColor',muted,'YColor',muted,'GridColor',[.6 .66 .74], ...
            'GridAlpha',.28,'XGrid','on','YGrid','on','Color',paper,'TickDir','out');
        title(a,name,'Color',ink,'FontSize',12,'FontWeight','bold');
        a.Toolbar.Visible='off'; disableDefaultInteractivity(a);
    end
    function l=legendOf(a,lines,labels)
        l=legend(a,lines,labels,'Location','northeast','FontSize',7.5, ...
            'AutoUpdate','off','Box','off','Color','white','TextColor',ink);
        l.ItemTokenSize=[14 7];
    end
    function layout(~,~)
        if ~isgraphics(f),return;end
        sz=f.Position; ww=sz(3);hh=sz(4);
        if ww<950 || hh<555
            f.Position=[max(1,sz(1)) max(1,sz(2)) max(950,ww) max(555,hh)];
            ww=max(950,ww);hh=max(555,hh);
        end
        gap=8; base=48; row=hh-65; height=28;
        head.Position=[13 hh-31 364 24];
        current.Position=[417 hh-30 ww-432 22];
        other.Position=[318 hh-30 95 24];
        lblA.Position=[13 row-1 79 24];alg.Position=[94 row 137 height];
        lblN.Position=[245 row-1 40 24];noise.Position=[287 row 107 height];
        lblS.Position=[408 row-1 35 24];seed.Position=[447 row 67 height];
        apply.Position=[529 row 135 height];status.Position=[677 row-2 ww-798 25];
        original.Position=[ww-115 row 105 height];
        play.Position=[10 10 76 30];restart.Position=[91 10 76 30];
        viewChoice.Position=[180 10 168 30];out.Position=[352 10 30 30];in.Position=[384 10 30 30];
        speed.Position=[423 10 76 30];scrub.Position=[515 15 ww-756 20];
        stamp.Position=[ww-237 10 123 26];full.Position=[ww-113 10 103 30];
        sw=round((ww-4*gap)/3);sh=min(228,max(150,round((hh-118)*.285)));
        area=[gap base+sh+gap round((ww-3*gap)*.71) hh-base-sh-82];
        allArea=[gap base ww-2*gap hh-base-74];
        small=[area(1)+area(3)+gap area(2) ww-area(3)-3*gap area(4)];
        mp=small;mp(4)=round(.50*(small(4)-gap));
        rp=small;rp(2)=mp(2)+mp(4)+gap;rp(4)=small(4)-mp(4)-gap;
        for ii=1:3
            sensorPanels(ii).Position=[gap+(sw+gap)*(ii-1) base sw sh];
        end
        for a1=[tof gyro enc], a1.Position=[58 42 sw-78 sh-68];end
        rgbPanel.Position=rp;rgb.Position=[3 3 rp(3)-6 rp(4)-27];
        set([sensorPanels rgbPanel],'Visible',onOff(~expanded));
        if expanded,area=allArea;end
        scPanel.Position=area;scPanel.Visible=onOff(~mapOnly);
        scene.Position=[0 0 1 1];
        if mapOnly,mp=area;end
        mapPanel.Visible=onOff(mapOnly||~expanded);
        mapPanel.Position=mp;
        map.Position=[52 40 mp(3)-69 mp(4)-70];
        mapBtn.Position=[mp(3)-54 mp(4)-22 51 20];
        if mp(3)<350,map.Title.String='Course (m)';else,map.Title.String='Course and localization';end
        if mapOnly,mapBtn.String='Back';else,mapBtn.String='Expand';end
        if expanded,full.String='Exit full';else,full.String='Full screen';end
        if sceneReady && ~isempty(data), redraw();end
    end
    function str=onOff(val)
        if val,str='on';else,str='off';end
    end
    function choice=selected()
        choice={noises{noise.Value},str2double(seed.String),algorithms{alg.Value}};
    end
    function yes=valid(choice)
        v=choice{2};yes=isreal(v)&&isscalar(v)&&isfinite(v)&&v>=0&&v==fix(v)&&v<=flintmax;
    end
    function refresh()
        settings=selected();
        if ~valid(settings)
            status.String='Invalid seed';status.ForegroundColor=red;
            seed.TooltipString='Enter a nonnegative whole number';play.String='Play';
        elseif ~isequal(settings,active)
            status.String='Pending changes';status.ForegroundColor=amber;play.String='Run';
        elseif playing
            status.String='Playing';status.ForegroundColor=green;play.String='Pause';
        elseif t>=scrub.Max
            status.String='Ended';status.ForegroundColor=muted;play.String='Replay';
        else
            status.String='Paused';status.ForegroundColor=blue;play.String='Play';
        end
    end
    function changeSettings(~,~)
        if busy,return;end
        halt();refresh();
    end
    function applyRun(~,~)
        simulate(false);
    end
    function simulate(autoplay)
        settings=selected();
        if busy,return;end
        halt();
        if ~valid(settings),refresh();return;end
        busy=true;set(controls,'Enable','off');status.String='Processing...';status.ForegroundColor=blue;
        play.String='Wait';drawnow;
        if ~isgraphics(f),return;end
        try
            result=sayeview.drive(task,settings{:});
            if ~isgraphics(f),return;end
            data=result;active=settings;t=0;
            setappdata(f,'Run',data);
            setappdata(f,'RunCount',getCount()+1);
            bind();
        catch err
            if ~isgraphics(f),return;end
            busy=false;set(controls,'Enable','on');
            status.String='Run failed';status.ForegroundColor=red;play.String='Run';
            if isempty(data),rethrow(err);end
            warning('sayeview:Run','%s',getReport(err,'extended','hyperlinks','off'));
            errordlg(err.message,'Could not load this run','non-modal');return
        end
        busy=false;set(controls,'Enable','on');
        redraw(); refresh();
        if autoplay,beginPlayback();end
    end
    function n=getCount()
        n=getappdata(f,'RunCount');if isempty(n),n=0;end
    end
    function bind()
        scrub.Max=data.truth(end,1);scrub.Value=0;
        scrub.SliderStep=[.05 1]/max(1,scrub.Max);
        if strcmp(data.positionFrom,'filter'),kind='EKF';else,kind='Wheel-only';end
        if data.metrics.passed
            outcome='PASS';current.ForegroundColor=green;
        else
            outcome='INCOMPLETE';current.ForegroundColor=red;
        end
        current.String=sprintf('Active    %s   /   %s   /   seed %.0f      |      %s     %d lane changes    %d contacts', ...
            kind,data.mode,data.seed,outcome,data.metrics.laneChanges,data.metrics.collisionEvents);
        current.TooltipString=data.metrics.reason;
        set(gt,'XData',data.truth(:,2),'YData',data.truth(:,3));
        set(est,'XData',data.estimate(:,2),'YData',data.estimate(:,3));
        mapLegend.String={'Ground truth',[kind ' estimate']};
        xx=[data.truth(:,2);data.estimate(:,2);0;max(cfg.world.tape(:,2))];
        yy=[data.truth(:,3);data.estimate(:,3);-.45;.45];
        xlim(map,[min(xx)-.23 max(xx)+.25]);ylim(map,[min(yy)-.15 max(yy)+.42]);
        rr=data.range;ok=isfinite(rr(:,2));
        set(rangeLine,'XData',rr(ok,1),'YData',rr(ok,2));
        set(missing,'XData',rr(~ok,1),'YData',zeros(nnz(~ok),1));
        set(gyroLine,'XData',data.imu(:,1),'YData',data.imu(:,2));
        set(plantLine,'XData',data.truth(:,1),'YData',data.truth(:,6));
        set(leftLine,'XData',data.wheel(:,1),'YData',data.wheel(:,2));
        set(rightLine,'XData',data.wheel(:,1),'YData',data.wheel(:,3));
        for a2=[tof gyro enc],xlim(a2,[0 scrub.Max]);end
        bounds(tof,[0;rr(ok,2);cfg.obstacle_detector_node.detection_range_m]);
        bounds(gyro,[data.imu(:,2);data.truth(:,6)]);
        bounds(enc,[data.wheel(:,2);data.wheel(:,3)]);
    end
    function bounds(a2,values)
        vals=values(isfinite(values));
        if isempty(vals),vals=[0 1];end
        span=max(.01,max(vals)-min(vals));
        ylim(a2,[min(vals)-.12*span max(vals)+.36*span]);
    end
    function halt()
        playing=false;
        if ~isempty(clockTimer)&&isvalid(clockTimer)&&strcmp(clockTimer.Running,'on'),stop(clockTimer);end
    end
    function beginPlayback()
        if t>=scrub.Max,t=0;redraw();end
        playing=true;anchor=tic;refresh();start(clockTimer);
    end
    function toggle(~,~)
        if busy,return;end
        if playing,halt();refresh();return;end
        if ~isequal(selected(),active),simulate(true);else,beginPlayback();end
    end
    function rewind(~,~)
        if busy,return;end
        halt();t=0;redraw();refresh();
    end
    function advance(~,~)
        if ~playing||busy||~isgraphics(f),return;end
        t=min(scrub.Max,t+toc(anchor)*speeds(speed.Value));anchor=tic;
        redraw();
        if t>=scrub.Max,halt();refresh();end
    end
    function changeSpeed(~,~)
        anchor=tic;
    end
    function seek(~,~)
        if busy,return;end
        t=scrub.Value;anchor=tic;redraw();refresh();
    end
    function chooseView(~,~)
        zoomFactor=1;mapOnly=viewChoice.Value==5;
        set([in out],'Enable',onOff(~mapOnly));layout();
    end
    function switchMap(~,~)
        if busy,return;end
        if mapOnly,viewChoice.Value=1;else,viewChoice.Value=5;end
        chooseView();
    end
    function expand(~,~)
        if busy,return;end
        expanded=~expanded;
        if expanded
            setappdata(f,'BeforeFull',f.WindowState);
            f.WindowState='fullscreen';
        else
            f.WindowState=getappdata(f,'BeforeFull');
        end
        layout();
    end
    function hotkey(~,ev)
        if strcmp(ev.Key,'escape') && expanded,expand();end
    end
    function zoomIn(~,~)
        zoomFactor=max(.5,zoomFactor/1.12);redraw()
    end
    function zoomOut(~,~)
        zoomFactor=min(1.6,zoomFactor*1.12);redraw()
    end
    function oldViewer(~,~)
        if busy,return;end
        halt(); refresh();showRos2Run(data);
    end
    function openOther(~,~)
        if busy,return;end
        halt();refresh();
        target=findall(groot,'Type','figure','Tag',sprintf('Saye2Task%d',3-task),'Visible','on');
        if ~isempty(target),figure(target(1));
        elseif task==1,launchTask2GUI();
        else,launchTask1GUI();
        end
    end
    function redraw()
        if isempty(data)||~sceneReady,return;end
        tr=data.truth; i=find(tr(:,1)<=t,1,'last');
        if isempty(i),i=1;end
        state=tr(i,:);
        if i<size(tr,1) && t>state(1)
            dr=tr(i+1,:)-state;dr(4)=atan2(sin(dr(4)),cos(dr(4)));
            state=state+dr*((t-state(1))/dr(1));
        end
        x=state(2);y=state(3);yaw=state(4);
        model.body.Matrix=makehgtform('translate',[x y 0],'zrotate',yaw);
        for iw=1:2,model.wheels(iw).Matrix=makehgtform('yrotate',state(6+iw));end
        if ~mapOnly
            [eyePt,target,angle]=sayeview.camera(viewChoice.Value,state,cfg);
            set(scene,'CameraPosition',eyePt,'CameraTarget',target,'CameraViewAngle',angle*zoomFactor);
        end
        set(pos,'XData',x,'YData',y);
        j=find(data.estimate(:,1)<=t,1,'last');
        if isempty(j),set(estPos,'XData',nan,'YData',nan);
        else,set(estPos,'XData',data.estimate(j,2),'YData',data.estimate(j,3));end
        kf=find(data.camera(:,1)<=t,1,'last');
        if ~isempty(kf)
            if ~isequal(video.UserData,[getCount() kf])
                video.CData=data.frames{kf};video.UserData=[getCount() kf];
                rgb.Title.String=sprintf('Original RGB camera    %.2f s',data.camera(kf,1));
            end
        else
            video.CData=zeros(480,640,3,'uint8');video.UserData=[];
            rgb.Title.String='Waiting for first RGB frame';
        end
        for mk=marks,mk.Value=t;end
        scrub.Value=t;stamp.String=sprintf('%.1f / %.1f s',t,scrub.Max);
    end
    function dispose(~,~)
        halt();
        if ~isempty(clockTimer)&&isvalid(clockTimer),delete(clockTimer);end
    end
end
