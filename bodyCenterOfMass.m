% This function computes the relative position, and acceleration of body
% center of mass G relative to the origin of the world frame W. These
% quantities are expressed in the WORLD FRAME W.
function [m_body,r_bg,v_bg,a_bg] = bodyCenterOfMass(hum)

arguments
    hum (1,1) HumanKinematics
end

m_tot = 0;
mr_tot = [0 0 0];
mv_tot = [0 0 0];
ma_tot = [0 0 0];
dcm_wb = quat2dcm(hum.quat_b);

for nn = 1:hum.num_segs
    m_tot = m_tot + hum.segs{nn}.mass.m;
    mr_tot = mr_tot + hum.segs{nn}.mass.m * (dcm_wb*hum.segs{nn}.rPos_cg')';
    mv_tot = mv_tot + hum.segs{nn}.mass.m * (dcm_wb*hum.segs{nn}.rVel_cg')';
    ma_tot = ma_tot + hum.segs{nn}.mass.m * (dcm_wb*hum.segs{nn}.rAcc_cg')';
end

m_body = m_tot;
r_bg = mr_tot' / m_tot;
v_bg = mv_tot' / m_tot;
a_bg = ma_tot' / m_tot;