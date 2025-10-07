% Compute the body moment of inertia (MoI) about point B in WORLD frame, 
% and the time derivative of body MoI in world frame. 
% These values are only dependent on the relative body motion, but 
% expressed in the world frame.

function [Jb_w,dJb_w] = bodyInertiaTensor(hum)

arguments
    hum (1,1) HumanKinematics
end

Jb_w = zeros(3,3);
dJb_w = zeros(3,3);
dcm_wb = quat2dcm(hum.quat_b);

for nn = 1:hum.num_segs
    m_n = hum.segs{nn}.mass.m;
    Jn_n = hum.segs{nn}.mass.Jn_n;
    pos_bn_w = dcm_wb * hum.segs{nn}.rPos_cg';
    vel_bn_w = dcm_wb * hum.segs{nn}.rVel_cg';
    dcm_wn = hum.segs{nn}.wdcm;
    omn_w = hum.segs{nn}.wOmega';
    omn_w_hat = crossProductMat(omn_w);

    J_term1 = dcm_wn*Jn_n*dcm_wn';
    J_term2 = m_n*(pos_bn_w'*pos_bn_w*eye(3) - pos_bn_w*pos_bn_w');
    dJ_term1 = omn_w_hat*J_term1 + J_term1*omn_w_hat';
    dJ_term2 = m_n * (2*vel_bn_w'*pos_bn_w*eye(3) - vel_bn_w*pos_bn_w' - pos_bn_w*vel_bn_w');
    % sum
    Jb_w = Jb_w + J_term1 + J_term2;
    dJb_w = dJb_w + dJ_term1 + dJ_term2;
end


