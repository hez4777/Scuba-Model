clear
close all
clc

rotate_flag = 1;
% --read xsens data
data_dir = [pwd filesep '..' filesep 'data'];
addpath(data_dir)
testName = 'nolevel';
dataName = ['clip1_xs_', testName, '.xlsx'];

tquats = readtable(dataName,Sheet='Segment Orientation - quat');
tomega = readtable(dataName,Sheet='Segment Angular Velocity');
talpha = readtable(dataName,Sheet='Segment Angular Acceleration');
tquats = table2array(tquats);
tomega = table2array(tomega);
talpha = table2array(talpha);

rmpath(data_dir)

% --parse data
tfinal = size(tquats,1);
tspan = 1:tfinal;    % table starts with 0

Quat_seg = tquats(:,2:end);
Omega_seg = tomega(:,2:end);
Alpha_seg = talpha(:,2:end);

% --Pre-process of quaternion: Xsens measures q_n_B rather than q_B_n.
% tested in test_xsMeasurement.m, test3, and test4.
for nn = 1:23
    Quat_seg(:,SegInd(nn).ind4d) = quatconj(Quat_seg(:,SegInd(nn).ind4d));
end
Omega_seg = -Omega_seg;
Alpha_seg = -Alpha_seg;

% --If model accounts for rotational motion, compute the relative rotation.
if rotate_flag == 1
    % -> Rotational motion is included: compute motion relative to pelvis
    savename = ['clip1_xs_', testName, '_rel.mat'];
    qb_hist_gt = Quat_seg(:,1:4);
    omb_hist_gt = Omega_seg(:,1:3); 
    alb_hist_gt = Alpha_seg(:,1:3);
    for nn = 1:23
        q1_conj = quatconj(qb_hist_gt);
        Quat_seg(:,SegInd(nn).ind4d) = quatmultiply(Quat_seg(:,SegInd(nn).ind4d),q1_conj);
    end
    Omega_seg = Omega_seg - repmat(omb_hist_gt,1,23);   % ATTN: This omega is expressed in the world frame!!!
    Alpha_seg = Alpha_seg - repmat(alb_hist_gt,1,23);   % ATTN: This alpha is expressed in the world frame!!!
    save(savename, 'Quat_seg', 'Omega_seg', 'Alpha_seg', ...
        'qb_hist_gt', 'omb_hist_gt', 'alb_hist_gt', 'tfinal', 'tspan');
else
    savename = ['clip1_xs_', testName, '_abs.mat'];
    save(savename,'Quat_seg','Omega_seg','Alpha_seg','tfinal','tspan');
end


