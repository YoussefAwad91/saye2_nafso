function testNoise()
folder=fileparts(mfilename('fullpath')); data=jsondecode(fileread(fullfile(folder,'noise_oracle.json')));
rng=rosamr.PythonRandom(21); actual=arrayfun(@(~)rng.random(),(1:800)');
assert(isequal(actual,data.random));
s=rosamr.harshModel('scenario',21);
assert(max(abs([s.tof_cap_m-data.scenario.tof_cap_m,s.camera_fps-data.scenario.camera_fps, ...
    s.motor_scales-data.scenario.motor_scales']))<1e-14);
for k=0:11
    for side=0:1, assert(rosamr.harshModel('traction',21,k,side)==data.traction(k+1,side+1)); end
end
for k=0:19, assert(rosamr.harshModel('delay',21,k)==data.delays(k+1)); end
c=struct('gyro_noise_std',.001,'gyro_bias_std',.003,'wheel_calibration_error',.005, ...
    'encoder_cpr',453.2,'invalid_probability',.03,'relative_noise_std',.04,'minimum_noise_std_m',.01);
for mode={'Clean','Normal','New noise','Harsh'}
    adapter=rosamr.SensorNoise(c,mode{1},21); error=0;
    cases=data.cases.(strrep(mode{1},' ','_'));
    for k=1:numel(cases)
        e=cases(k);
        i=adapter.imu(e.time,e.rate,e.acceleration);
        m=[]; if ~isempty(i), m=[i.rate,i.accelX,i.variance,i.orientationCovariance0+1]; end
        if ~isempty(m), m=m(1:3); end
        [v,p]=adapter.wheels(e.time,e.position',e.velocity');
        rays=cellfun(@number,e.rays);
        d=adapter.scan(rays,.05,2);
        assert(isequaln(d.distance,number(e.tof)) && d.maxRange==e.high);
        assert(isempty(v)==isempty(e.wheel) && isempty(m)==isempty(e.imu));
        error=max([error,abs([v,p]-e.wheel'),abs(m-e.imu')]);
    end
    assert(error<1e-11);
    fprintf('PASS %s adapter: %d inputs; max finite encoder/IMU error %.3g; ToF exact\n',mode{1},numel(cases),error);
end
[x,y]=meshgrid(0:639,0:479);
img=uint8(cat(3,mod(floor(x/16)*8+floor(y/20)*4,256),mod(x+y,256),mod(floor(y/8)*4+floor(x/64)*12,256)));
cam=rosamr.PictureErrors(21,640,480,1);
matlabCam=rosamr.PictureErrors(21,640,480,1,false);
for t=[1.25,5,8]
    expected=imread(fullfile(folder,sprintf('camera_%g.png',t)));
    frame=cam.apply(img,t);
    assert(isequal(frame,matlabCam.apply(img,t)));
    error=abs(double(frame)-double(expected));
    fprintf('Camera noise t=%.2f: max %g, mean %.5f grey levels\n',t,max(error,[],'all'),mean(error,'all'));
    assert(max(error,[],'all')<=2 && mean(error,'all')<.25);
end
end

function x=number(v)
if isnumeric(v), x=v; elseif strcmp(v,'inf'), x=inf; else, x=NaN; end
end
