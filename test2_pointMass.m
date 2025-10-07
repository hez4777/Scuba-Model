clear
close all
clc

% test 2: Only propagate the translational motion to examine the
% hydrodynamic module.
%% 1. Read data
fprintf('=== READING DATA ===\n')
testName = 'test2';
load('clip1_xs_nolevel_rel.mat')


%% 2. Propagate the model
fprintf('=== PROPAGATION ===\n')

defineHumanKinematics

% prepare input data
t0 = 2070;
tfinal = 4000;

% set initial values
rb_tt = [0 0 0];
vb_tt = [0 0 0];
qb_tt = qb_hist_gt(t0,:);
omb_tt = omb_hist_gt(t0,:);

rb_hist = zeros(tfinal,3);
vb_hist = zeros(tfinal,3);
ab_hist = zeros(tfinal,3);
qb_hist = zeros(tfinal,4);
omb_hist = zeros(tfinal,3);
alb_hist = zeros(tfinal,3);

% euler integration
dt = 1/240;
for tt = t0:tfinal
    % init step tt
    rb_hist(tt,:) = rb_tt;
    vb_hist(tt,:) = vb_tt;
    qb_hist(tt,:) = qb_tt;
    omb_hist(tt,:) = omb_tt;

    % update relative body
    rquats_tt = Quat_seg(tt,:); 
    roms_tt_b = world2body(qb_tt,Omega_seg(tt,:));
    rals_tt_b = world2body(qb_tt,Alpha_seg(tt,:));
    bodyUpdateRelMotion(hum,rquats_tt,roms_tt_b,rals_tt_b);

    % update inertial body
    bodyUpdateSynMotion(hum,rb_tt,qb_tt,vb_tt,omb_tt);

    if tt==t0
        figure(1)
        plotPose(hum,'w','green')
    end

    % propagate the motion
    [ab_tt,alb_tt] = bodyNewtonEuler(hum);
    ab_tt = ab_tt';
    alb_tt = alb_tt';
    % alb_tt = alb_hist_gt(tt,:);
    
    rb_tt = rb_tt - dt * vb_tt;
    vb_tt = vb_tt + dt * ab_tt;
    qb_tt = qb_tt + dt * 0.5 * (equat(qb_tt)'*omb_tt')';
    omb_tt = omb_tt + dt * alb_tt;

    % save and display
    ab_hist(tt,:) = ab_tt;
    alb_hist(tt,:) = alb_tt;
    v = norm(vb_tt);
    a = norm(ab_tt);

    dcm_b = quat2dcm(qb_tt);
    vb_b_tt = dcm_b'*vb_tt';
    ab_b_tt = dcm_b'*ab_tt';
    fprintf('Current frame: %d. Velocity: %.4f. Acceleration: %.4f\n',tt,v,a);
    fprintf('Vel in body frame: [%.1f, %.1f, %.1f]\n',vb_b_tt(1),vb_b_tt(2),vb_b_tt(3)');
    fprintf('Acc in body frame: [%.1f, %.1f, %.1f]\n\n',ab_b_tt(1),ab_b_tt(2),ab_b_tt(3)');
    % pause(0.5)
end

saveName = ['clip1_synthetic_' testName];
save(saveName,'rb_hist','vb_hist','ab_hist','qb_hist','omb_hist','alb_hist')

% compare roll pitch yaw
rpy_syn = quat2angle_jg(qb_hist,'zyx')*180/pi;
rpy_gt = quat2angle_jg(qb_hist_gt,'zyx')*180/pi;

figure(2)
subplot(311)
plot(rpy_syn(t0:tfinal,1),'k','LineWidth',1.5)
hold on
plot(rpy_gt(t0:tfinal,1),'r','LineWidth',1.5)
subplot(312)
plot(rpy_syn(t0:tfinal,2),'k','LineWidth',1.5)
hold on
plot(rpy_gt(t0:tfinal,2),'r','LineWidth',1.5)
subplot(313)
plot(rpy_syn(t0:tfinal,3),'k','LineWidth',1.5)
hold on
plot(rpy_gt(t0:tfinal,3),'r','LineWidth',1.5)


figure(1)
hold on
plotPose(hum,'w','red')
plot3(rb_hist(t0:tfinal,1),rb_hist(t0:tfinal,2),rb_hist(t0:tfinal,3),'k','linewidth',2)
grid on
view([-32 30])
axis equal

% save
% saveName = ['clip1_synthetic_' testName];
% save(saveName,'rb_hist','vb_hist','ab_hist','qb_hist','omb_hist','alb_hist')


% %% 3. Generate Animation
% fprintf('=== VISUALIZATION ===\n')
% clearvars -except rb_hist vb_hist ab_hist qb_hist omb_hist alb_hist ...
%     Quat_seg Omega_seg Alpha_seg qb_hist_gt omb_hst_gt alb_hist_gt...
%     tfinal tspan testName
% 
% recordFlag = 0;
% 
% defineHumanKinematics
% 
% % load body data
% % syntheticDataFile = ['clip1_synthetic_' testName '.mat'];
% % load(syntheticDataFile)
% % 
% % 
% % % load limb data
% % inputDataFile = ['clip1_xs_' testName '_rel.mat'];
% % load(inputDataFile)
% 
% tfinal = size(rb_hist,1);
% tspan = 1:tfinal;
% 
% 
% % get cg, proximal, and rpy_actor
% cg_hist = zeros(tfinal,23*3);       % for defining actors
% prox_hist = zeros(tfinal,23*3);     % for defining joint actors
% rpy_hist = zeros(tfinal,23*3);      % for defining actors
% for tt = 1:tfinal
%     rb_tt = rb_hist(tt,:);
%     qb_tt = qb_hist(tt,:);
%     qseg_tt = Quat_seg(tt,:);
% 
%     bodyUpdateRelMotion(hum,qseg_tt);
%     bodyUpdateSynMotion(hum,rb_tt,qb_tt);
% 
%     cg_hist(tt,:) = hum.getProperty('wPos_cg');
%     prox_hist(tt,:) = hum.getProperty('wPos_prox');
%     rpy_hist(tt,:) = hum.getProperty('rpy_actor');
% end
% 
% % prepare data for the world
% simData.frame = 1;
% simData.cg_hist = cg_hist;
% simData.prox_hist = prox_hist;
% simData.rpy_hist = rpy_hist;
% simData.recordFlag = recordFlag;
% 
% % include the video object
% if recordFlag == 1
%     global vidObj
%     vidObj = VideoWriter("testVideo","MPEG-4");
%     vidObj.FrameRate = 120;
%     open(vidObj);
% end
% 
% %--- create the 3d simulation
% % world = sim3d.World('Setup',@setupFunc,'Output',@outputFunc);
% world = sim3d.World('Setup',@setupFunc,'Output',@outputFunc,...
%     'Update',@updateFunc, 'RenderOffScreen',false);
% world.UserData = simData;
% 
% % view port
% % q_G2
% viewport = createViewport(world);
% viewport.CoordinateSystem = 'MATLAB';
% viewport.Translation = [-5 0 0];
% viewport.Rotation = [0 0 0];
% % viewport.Rotation = [1.5708 -0.6458 1.5708];
% 
% 
% % camera
% iCam = sim3d.sensors.IdealCamera('ActorName',"iCam",'ImageSize', [768, 1024],'HorizontalFieldOfView', 90);
% iCam.CoordinateSystem = 'MATLAB';
% iCam.Translation = [-5 0 0];
% iCam.Rotation = [0 0 0];
% % iCam.Rotation = [1.5708 0.8727 1.5708];
% world.add(iCam)
% 
% % actors
% createSegmentActors
% 
% % run
% run(world,1/30,inf)
% 
% if recordFlag == 1
%     close(vidObj);
% end
% %--- Helper functions
% %
% function setupFunc(world)
% % Called at the initiation of the 3D simulation: Set the frame number.
% world.UserData.frame = 1;
% end
% 
% %
% function outputFunc(world)
% % Called at each step to update the actors.
% % Sets the actor outputs (e.g. actor position to follow a path)
% tt = world.UserData.frame;
% world.UserData.frame = world.UserData.frame + 1;
% for ii = 1:23
%     segName = char(SegInd(ii));
%     jName = ['j_' segName];
%     inds = ind3d(SegInd(ii));
%     world.Actors.(segName).Translation = world.UserData.cg_hist(tt,inds);
%     world.Actors.(segName).Rotation = world.UserData.rpy_hist(tt,inds);
%     world.Actors.(jName).Translation = world.UserData.prox_hist(tt,inds);
% end
% end
% 
% %
% function updateFunc(world)
% % Called at each time step of the 3D simulation: Update the video object.
% if world.UserData.recordFlag == 1
%     global vidObj
%     img = world.Actors.iCam.read();
%     writeVideo(vidObj,img);
% end
% fprintf('Video frame: %d.\n',world.UserData.frame)
% end
% 
% % % 
% % function releaseFunc(world)
% % % Called at the end of the 3D simulation: close the video object.
% % global vidObj
% % close(vidObj);
% % fprintf('Video object has been closed.\n')
% % end

%% 4. Conclusion
% There is a typo in BodySegment.m that fails the absolute velocity update.