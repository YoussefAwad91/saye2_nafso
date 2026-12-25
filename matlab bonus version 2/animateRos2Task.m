function [fig,result]=animateRos2Task(task,mode,seed,positionFrom,floor)
arguments
    task (1,1) double = 2
    mode (1,:) char = 'Normal'
    seed (1,1) double = 21
    positionFrom (1,:) char = 'filter'
    floor (1,:) char = 'plain'
end
result=runRos2Task(task,mode,seed,positionFrom,floor,true);
fig=showRos2Run(result);
end
