function [results,comparison]=collectRos2Results(runFolder,outputFolder)
%COLLECTROS2RESULTS Join local summary rows to the pinned driving benchmark.
arguments
    runFolder (1,:) char = 'improvement/runs'
    outputFolder (1,:) char = 'improvement'
end
root=fileparts(mfilename('fullpath'));
folder=fullfile(root,'validation');
files=dir(fullfile(folder,runFolder,'*.mat'));
folder=fullfile(folder,outputFolder);
if ~isfolder(folder), mkdir(folder); end
assert(~isempty(files),'No completed MATLAB runs found.');
rows=cell(size(files));
for k=1:numel(files)
    item=load(fullfile(files(k).folder,files(k).name),'row');
    rows{k}=item.row;
end
results=sortrows(struct2table(vertcat(rows{:})),{'floor','task','noise','positionFrom','seed'});
writetable(results,fullfile(folder,'matlab_runs.csv'));
p=fullfile(root,'reference','docs','benchmark','driving.csv');
benchmark=readtable(p,'TextType','string');
benchmark=benchmark(isnan(benchmark.camera_blur_px) | benchmark.camera_blur_px==1,:);
columns={'task','noise','position_from','seed','passed','why','counted','back_of_car_past_line_cm', ...
    'gap_to_outer_tape_cm','closest_gap_to_box_cm','lane_centre_error_cm','position_error_cm','truth_inside_2_sigma_percent'};
benchmark=benchmark(:,columns);
benchmark.position_from(replace(benchmark.position_from,' ','_')=="wheels_only")="wheels";
benchmark.Properties.VariableNames{'position_from'}='positionFrom';
benchmark.Properties.VariableNames{'passed'}='rosPassed';
mat=results(strcmp(results.floor,'plain'),:);
mat.noise=string(mat.noise); mat.positionFrom=string(mat.positionFrom);
comparison=innerjoin(mat,benchmark,'Keys',{'task','noise','positionFrom','seed'});
comparison.positionRMSEDelta_cm=100*comparison.positionRMSE_m-comparison.position_error_cm;
comparison.boxGapDelta_cm=100*comparison.benchmarkBoxGap_m-comparison.closest_gap_to_box_cm;
comparison.outerGapDelta_cm=100*comparison.outerTapeGap_m-comparison.gap_to_outer_tape_cm;
comparison.rearStopDelta_cm=100*comparison.rearPastFinish_m-comparison.back_of_car_past_line_cm;
writetable(comparison,fullfile(folder,'ros2_comparison.csv'));
fprintf('%d MATLAB runs, %d key-matched published ROS2 runs.\n',height(results),height(comparison));
end
