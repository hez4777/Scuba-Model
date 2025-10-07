% This program generates the video demo using sim3d to show the synthetic
% motion of the diver.
clear
close all
clc


recordFlag = 0;
testName = 'test2';


defineHumanKinematics

% load body data
syntheticDataFile = ['clip1_synthetic_' testName '.mat'];
load(syntheticDataFile)


% load limb data
inputDataFile = ['clip1_xs_nolevel_rel.mat'];
load(inputDataFile)

tfinal = size(rb_hist,1);
tspan = 1:tfinal;


% get cg, proximal, and rpy_actor
cg_hist = zeros(tfinal,23*3);       % for defining actors
prox_hist = zeros(tfinal,23*3);     % for defining joint actors
rpy_hist = zeros(tfinal,23*3);      % for defining actors
fprintf('Retrieving data...\n')
for tt = 1:tfinal
    
    rb_tt = rb_hist(tt,:);
    qb_tt = qb_hist(tt,:);
    qseg_tt = Quat_seg(tt,:);

    bodyUpdateRelMotion(hum,qseg_tt);
    bodyUpdateSynMotion(hum,rb_tt,qb_tt);

    cg_hist(tt,:) = hum.getProperty('wPos_cg');
    prox_hist(tt,:) = hum.getProperty('wPos_prox');
    rpy_hist(tt,:) = hum.getProperty('rpy_actor');
end
fprintf('Generating 3d simulation...\n')

% prepare data for the world
simData.frame = 1;
simData.cg_hist = cg_hist;
simData.prox_hist = prox_hist;
simData.rpy_hist = rpy_hist;
simData.recordFlag = recordFlag;

% include the video object
if recordFlag == 1
    global vidObj
    vidObj = VideoWriter("testVideo","MPEG-4");
    vidObj.FrameRate = 120;
    open(vidObj);
end
%% create the 3d simulation
% world = sim3d.World('Setup',@setupFunc,'Output',@outputFunc);
world = sim3d.World('Setup',@setupFunc,'Output',@outputFunc,...
    'Update',@updateFunc, 'RenderOffScreen',false);
world.UserData = simData;

% view port
% q_G2
viewport = createViewport(world);
viewport.CoordinateSystem = 'MATLAB';
viewport.Translation = [-5 0 0];
viewport.Rotation = [0 0 0];
% viewport.Rotation = [1.5708 -0.6458 1.5708];


% camera
iCam = sim3d.sensors.IdealCamera('ActorName',"iCam",'ImageSize', [768, 1024],'HorizontalFieldOfView', 90);
iCam.CoordinateSystem = 'MATLAB';
iCam.Translation = [-5 0 0];
iCam.Rotation = [0 0 0];
% iCam.Rotation = [1.5708 0.8727 1.5708];
world.add(iCam)

% actors
createSegmentActors

% run
run(world,1/24,inf)

if recordFlag == 1
    close(vidObj);
end
%% Helper functions
%
function setupFunc(world)
% Called at the initiation of the 3D simulation: Set the frame number.
world.UserData.frame = 1;
end

%
function outputFunc(world)
% Called at each step to update the actors.
% Sets the actor outputs (e.g. actor position to follow a path)
tt = world.UserData.frame;
world.UserData.frame = world.UserData.frame + 1;
for ii = 1:23
    segName = char(SegInd(ii));
    jName = ['j_' segName];
    inds = ind3d(SegInd(ii));
    world.Actors.(segName).Translation = world.UserData.cg_hist(tt,inds);
    world.Actors.(segName).Rotation = world.UserData.rpy_hist(tt,inds);
    world.Actors.(jName).Translation = world.UserData.prox_hist(tt,inds);
end
end

%
function updateFunc(world)
% Called at each time step of the 3D simulation: Update the video object.
if world.UserData.recordFlag == 1
    global vidObj
    img = world.Actors.iCam.read();
    writeVideo(vidObj,img);
end
fprintf('Video frame: %d.\n',world.UserData.frame)
end

% % 
% function releaseFunc(world)
% % Called at the end of the 3D simulation: close the video object.
% global vidObj
% close(vidObj);
% fprintf('Video object has been closed.\n')
% end