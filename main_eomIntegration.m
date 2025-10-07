clear
close all
clc

% diver kinematics
defineHumanKinematics

% prepare input data
testName = 'nolevel';
dataName = ['clip1_xs_', testName, '_rel.mat'];
% rotate_flag = 1;
% readXsensData
load(dataName)

tfinal = 4000;

% set initial values
rb_tt = [0 0 0];
vb_tt = [0 0 0];
qb_tt = qb_hist_gt(1,:);
omb_tt = omb_hist_gt(1,:);

rb_hist = zeros(tfinal,3);
vb_hist = zeros(tfinal,3);
ab_hist = zeros(tfinal,3);
qb_hist = zeros(tfinal,4);
omb_hist = zeros(tfinal,3);
alb_hist = zeros(tfinal,3);

% euler integration
dt = 1/240;
for tt = 1:tfinal
    % init step tt
    rb_hist(tt,:) = rb_tt;
    vb_hist(tt,:) = vb_tt;
    qb_hist(tt,:) = qb_tt;
    omb_hist(tt,:) = omb_tt;

    % update relative body
    rquats_tt = Quat_seg(tt,:);
    roms_tt = Omega_seg(tt,:);
    rals_tt = Alpha_seg(tt,:);
    bodyUpdateRelMotion(hum,rquats_tt,roms_tt,rals_tt);

    % update inertial body
    bodyUpdateSynMotion(hum,rb_tt,qb_tt,vb_tt,omb_tt);

    % propagate the motion
    [ab_tt,alb_tt] = bodyNewtonEuler(hum);
    ab_tt = ab_tt';
    alb_tt = alb_tt';
    G_omb_tt = [0 -omb_tt; omb_tt' crossProductMat(omb_tt)];
    rb_tt = rb_tt + dt * vb_tt;
    vb_tt = vb_tt + dt * ab_tt;
    qb_tt = qb_tt + dt * 0.5 * (G_omb_tt*qb_tt')';
    omb_tt = omb_tt + dt * alb_tt;

    % save and display
    ab_hist(tt,:) = ab_tt;
    alb_hist(tt,:) = alb_tt;
    v = norm(vb_tt);
    a = norm(ab_tt);
    fprintf('Current frame: %d. Velocity: %.4f. Acceleration: %.4f\n\n',tt,v,a);
    disp(omb_tt);
    % dcm_b = quat2dcm(qb_tt);
    disp(alb_tt);
    % dcm_b_m = quat2dcm(qb_hist_gt(tt,:));
    % disp((dcm_b_m(:,3))')
    % pause(0.5)
end

% qb_hist_syn can be compared with qb_hist_gt, which is already saved by
% the reading function.

rpy_syn = quat2angle_jg(qb_hist,'zyx')*180/pi;
rpy_gt = quat2angle_jg(qb_hist_gt,'zyx')*180/pi;

figure
subplot(311)
plot(rpy_syn(1:tfinal,1),'k','LineWidth',1.5)
hold on
plot(rpy_gt(1:tfinal,1),'r','LineWidth',1.5)
subplot(312)
plot(rpy_syn(1:tfinal,2),'k','LineWidth',1.5)
hold on
plot(rpy_gt(1:tfinal,2),'r','LineWidth',1.5)
subplot(313)
plot(rpy_syn(1:tfinal,3),'k','LineWidth',1.5)
hold on
plot(rpy_gt(1:tfinal,3),'r','LineWidth',1.5)

saveName = ['clip1_synthetic_' testName];
save(saveName,'rb_hist','vb_hist','ab_hist','qb_hist','omb_hist','alb_hist')
