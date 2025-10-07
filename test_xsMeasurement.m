% This script is written to examine what the quaternions recorded by xsens
% represents as there are some inconsistency between the experiment
% observations and xsens manual. The result is crucial in the sense that it
% determines how we should use the xsens measurement data.

% The program first tries to reconstruct the relative body based on processed
% relative orientations, and then the synthetic inertial body by incorporating the
% body position and inertial orientation. This part is included in Sec 1.

% Sec 2 tried to generate the inertial human body directly based on xsens
% measurements of inertial orientations. The result shows that the xsens
% measures q(s->w) rather than q(w->s) as claimed in the manual. 

% Sec 3 uses the post-processed relative data from an updated post
% processing function. It generates results that align with the ground
% truth in section 2, which showed correctness of the new post-processing
% function.

% tips: The plotPose function can be specified to plot inertial pose or
% relative pose by switching the second argument between 'w' and 'r'.

clear
close all
clc

defineHumanKinematics

%% 1. Relative motion
% define by {pn} the quaternions recorded by mvn
load("clip1_xs_nolevel_rel.mat")

pr_tt = Quat_seg(1,:);              % pr_tt = conj(p1) x pn
pr_vec = reshape(pr_tt,4,23)';

p1 = qb_hist_gt(1,:);               % p1, directly from mvn
cp1 = quatconj(p1);                 % conj(p1)
cpr_vec = quatconj(pr_vec);

cpr_tt = reshape(cpr_vec',1,[]);    % conj(pr_tt) = conj(pn) x p1

bodyUpdateRelMotion(hum,cpr_tt);    
% USE conj(pr_tt) TO CONSTRUCT RELATIVE HUMAN BODY. 
% This yields a reasonable relative human body, in which the pelvis fixed 
% frame aligns with the world frame. The body is in the ``standing'' pose.
% cpr_tt = conj( conj(p1)xpn ) = conj(pn) x p1 = qn x conj(q1) = qn / q1.

bodyUpdateSynMotion(hum,[0 0 0],cp1);
% USE conj(pr_tt) x conj(p1) TO CONSTRUCT ABSOLUTE HUMAN BODY.
% This yields a reasonable absolute human body that is identical with the 
% one obtained in the next section, which makes sense by examining the
% equations. 
% cp1 = conj(p1) = q1. In the construction process, it is combined by
% wQn = pr_tt x cp1 = qn / q1 x q1. (check)


figure
plotPose(hum,'w')
xlabel('x')
ylabel('y')
zlabel('z')

%% 2. Absolute motion
load("clip1_xs_nolevel_abs.mat")

pa_tt = Quat_seg(1,:);              % pn
pa_vec = reshape(pa_tt,4,23)';
cpa_vec = quatconj(pa_vec);
cpa_tt = reshape(cpa_vec',1,[]);    % cpn
bodyUpdateAbsMotion(hum,[0 0 0],cpa_tt);
%bodyUpdateAbsMotion(hum,[0 0 0],pa_tt);
figure
plotPose(hum,'w')
xlabel('x')
ylabel('y')
zlabel('z')


%% 3. Relative motion new version (updated based on the conclusion)
load("clip1_xs_nolevel_test.mat")

qr_tt = Quat_seg(1,:);              % qn
qr_vec = reshape(qr_tt,4,23)';

q1 = qb_hist_gt(1,:);               % p1, directly from mvn
cq1 = quatconj(q1);                 % conj(p1)

cqr_vec = quatconj(qr_vec);
cqr_tt = reshape(cqr_vec',1,[]);    % cqn

bodyUpdateRelMotion(hum,qr_tt);
bodyUpdateSynMotion(hum,[0 0 0],q1);

figure
plotPose(hum,'w')
xlabel('x')
ylabel('y')
zlabel('z')

%% Conclusion (8/2/24)
% Right now the HumanKinematics methods do not post process the
% quaternions and take whatever input to the function to reconstruct the 
% human body. 

% 0. Although MVN manual claims that the recorded quaternions represent the
% rotations from world frame to segment fixed frame, this definition does
% not support our observations: Using {pn = q_mvn} directly to construct the
% human body does not yield reasonable result, but rather {conj(pn)}
% does. This observation is further validated in the relative motion
% reconstruction. Based on 

% 1. The quaternion data recorded by MVN represent the rotation from the
% segment fixed frame (s) to the world frame (w). We denote the quaternions
% by {p_n}. Then p_n: s -> w. The conjugate q_n = conj(p_n): w -> s.

% 2. The relative rotation is computed by rQn = wQn x conj(wQ1) = wQn/wQ1

% 3. The inertial rotation is recovered by wQn = rQn x wQ1

% 4. There are still some concerns about the relative rotation since the
% current definition does not align with the one written in the report,
% i.e. rQn = conj(wQ1) x wQn.