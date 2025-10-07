% Compute the body added mass and added moment of inertia (MoI) in body 
% fixed frame. 
% These values are only dependent on the relative body motion.
function [Ma_tot,Ja_tot,Jv_tot] = bodyAddedMass(hum)

arguments
    hum (1,1) HumanKinematics
end

Ma_tot = zeros(3,3);
Ja_tot = zeros(3,3);
Jv_tot = zeros(3,3);
dcm_wb = quat2dcm(hum.quat_b);

for nn = 1:hum.num_segs
    Man_n = hum.segs{nn}.addedMass.Ma;
    Jan_n = hum.segs{nn}.addedMass.Ja;
    pos_bn_w = dcm_wb * hum.segs{nn}.rPos_cg';
    pos_bn_w_hat = crossProductMat(pos_bn_w);
    dcm_n = hum.segs{nn}.wdcm;
 
    Ma_tot = Ma_tot + dcm_n * Man_n * dcm_n';
    Ja_tot = Ja_tot + dcm_n * Jan_n * dcm_n';
    Jv_tot = Jv_tot + pos_bn_w_hat * (dcm_n * Man_n * dcm_n');
end
