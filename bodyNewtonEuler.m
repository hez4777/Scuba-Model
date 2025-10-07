% This function organizes all the terms in the Newton-Euler equation and
% computes the translational and rotational accelerations in the inertial
% frame.

% When called by this function, the object hum should be updated with the
% inertial motion states.

function [wAcc_w,wAl_w] = bodyNewtonEuler(hum)

arguments
    hum (1,1) HumanKinematics
end

% states
q_b = hum.quat_b;
dcm_b = quat2dcm(q_b);

omb_w = hum.omega_b';
omb_w_hat = crossProductMat(omb_w);

% mass, COM, and inertia (in world frame)
[M_tot,r_bg_w,v_bg_w,a_bg_w] = bodyCenterOfMass(hum);   % in world frame, DONE
[Jb_w,dJb_w] = bodyInertiaTensor(hum);                  % in world frame, DONE
[Ma_w,Ja_w,Jv_w] = bodyAddedMass(hum);                  % in world frame, DONE

r_bg_w_hat = crossProductMat(r_bg_w);

% force (in what frame?)
[ftot_w,mtot_w] = bodyTotalForceMoment(hum);

% LHS
A11 = M_tot*eye(3) + Ma_w;
A12 = -M_tot*r_bg_w_hat;

A21 = M_tot*r_bg_w_hat + Jv_w;
A22 = Jb_w + Ja_w;

A = [A11 A12; A21 A22];

% RHS
b1 = ftot_w - M_tot*a_bg_w - 2*M_tot*omb_w_hat*v_bg_w - M_tot*omb_w_hat*omb_w_hat*r_bg_w;
b2 = mtot_w - dJb_w*omb_w;
b = [b1; b2];

% solve
acc = A\b;

wAcc_w = acc(1:3);
wAl_w = acc(4:6);

wAcc_b = dcm_b'*wAcc_w;
fprintf('Acceleration in body frame: [%.1f, %.1f, %.1f]\n',wAcc_b(1),wAcc_b(2),wAcc_b(3))

end