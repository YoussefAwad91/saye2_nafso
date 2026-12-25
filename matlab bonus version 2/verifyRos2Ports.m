function verifyRos2Ports()
%VERIFYROS2PORTS Run the numerical oracle fixtures and integrated sensor checks.
folder=fullfile(fileparts(mfilename('fullpath')),'validation');
addpath(folder);
clean=onCleanup(@()rmpath(folder)); %#ok<NASGU>
testLocalization;
testNoise;
testControl;
testTransport;
testPlantSensors;
end
