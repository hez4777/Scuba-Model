% This function computes the total force and moment needed in the
% Newton-Euler equation. The force is computed in the WORLD frame, and
% the moment is computed in the WORLD frame.
% f_n = f^I,L_n + f^V_n
% m_n = m^I,L_n,c + m^V_n,c + r_Bn x (f^I,L_n + f^V_n)

function [ftot_w,mtot_w] = bodyTotalForceMoment(hum)

arguments
    hum (1,1) HumanKinematics
end

ftot_w = [0;0;0];
mtot_w = [0;0;0];
dcm_wb = quat2dcm(hum.quat_b);

for nn = 1:hum.num_segs
    seg_n = hum.segs{nn};
    r_bn_w = dcm_wb * seg_n.rPos_cg';
    dcm_wn = seg_n.wdcm;
    [fil_n,mil_n] = segInertialForce(seg_n);
    [fv_n,mv_n] = segViscousForce(seg_n);

    fn_w = dcm_wn * (fv_n + fil_n);
    ftot_w = ftot_w + fn_w;
    mtot_w = mtot_w + dcm_wn * (mv_n + mil_n) + cross(r_bn_w,fn_w);

    % dcm_bn = hum.segs{nn}.rdcm;
    % fv_b = dcm_bn * fv_n;
    % fil_b = dcm_bn * fil_n;
    % % fn_b = fv_b + fil_b;
    % fprintf('FI: [%.1f, %.1f, %.1f],\t\t',...
    %     fil_b(1),fil_b(2),fil_b(3));
    % fprintf('FV: [%.1f, %.1f, %.1f],\t\t Seg: %s\n',...
    %     fv_b(1),fv_b(2),fv_b(3),seg_n.name);

    % fprintf('Inertial Moment: [%.1f, %.1f, %.1f]\t\t, Segment: %s\n',...
    %     mil_n(1),mil_n(2),mil_n(3),seg_n.name);
    % fprintf('Viscous Moment: [%.1f, %.1f, %.1f]\t\t, Segment: %s\n',...
    %     mv_n(1),mv_n(2),mv_n(3),seg_n.name);
end

ftot_b = dcm_wb'*ftot_w;
fprintf('Total force in body frame: [%.1f, %.1f, %.1f]\n',ftot_b(1),ftot_b(2),ftot_b(3));
end