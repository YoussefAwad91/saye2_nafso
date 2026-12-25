function [eyePt,target,angle]=camera(mode,s,cfg)
% Presentation cameras only. Positive y is left when looking along +x.
p=[s(2:3) 0]; yaw=s(4);u=[cos(yaw) sin(yaw) 0];
switch mode
    case 1
        centre=.2*(cfg.task==1);
        aim=.60*p(2)+.40*centre;
        eyePt=[p(1)-.615 aim .264];
        target=[p(1)+.65 aim+.12*sin(yaw) .012];
        angle=42;
    case 2
        eyePt=[-.85 .03 .476];target=[1.90 0 .045];angle=40;
    case 3
        cam=cfg.robot.sensors.camera;
        eyePt=p+(cam.x+.01)*u+[0 0 cfg.robot.wheels.radius+cam.z];
        target=eyePt+u-[0 0 tan(.15)];angle=49;
    case 4
        eyePt=[p(1)-1.12 -.84 1.62];target=[p(1)+.58 0 .01];angle=58;
    case 6
        eyePt=p+.37*u+.205*[-sin(yaw) cos(yaw) 0]+[0 0 .187];
        target=p+.091*u+[0 0 .092];angle=38;
    otherwise
        error('sayeview:Camera','Unknown view');
end
end
