function result=runRos2Task(task,mode,seed,positionFrom,floor,capture,maxDuration,plantModel)
%RUNROS2TASK Standalone reproduction of the pinned 4512981 controller stack.
arguments
    task (1,1) double = 1
    mode (1,:) char = 'Normal'
    seed (1,1) double = 21
    positionFrom (1,:) char = 'filter'
    floor (1,:) char = 'plain'
    capture (1,1) logical = false
    maxDuration (1,1) double {mustBePositive} = 120
    plantModel (1,:) char {mustBeMember(plantModel,{'traction','kinematic'})} = 'traction'
end
c=rosamr.config(task,mode,seed,positionFrom,floor);
c.plantModel=plantModel;
result=rosamr.run(c,capture,maxDuration);
if nargout==0, disp(result.metrics); end
end
