% Compute the inertial hydrodynamic forces and moments of a body segment.
% INPUT
%       1-by-1 instantiated object of the BodySegment class.
% OUTPUT
%       f       vector of total force in the segment fixed frame
%       m       vector of total moment wrt the COM, in the [segment fixed frame]
% NOTE
%       The inertial force is computed based on added mass.
%       1. 
% REFERENCE
%       [1] Morison equation
%       [2] Techet, Design principles of ocean vehicles, MIT open course
%       (2005)
%       [3] Faltinsen, Sea loads on ships and offshore structures (1990)

%
% == Coefficients in this program should be tuned in parameter estimation.
%

function [fil_n,mil_n] = segInertialForce(seg)

arguments
    seg (1,1) BodySegment
end

Man_n = seg.addedMass.Ma;
Jan_n = seg.addedMass.Ja;
wq = seg.wQuat;
rq = seg.rQuat;
dcm_wn = quat2dcm(wq);
dcm_bn = quat2dcm(rq);

% --- inertial force and moments --- %
abn_n = dcm_bn' * seg.rAcc_cg';
% abn_n = [0;0;0];
vn_n = dcm_wn' * seg.wVel_cg';

albn_n = dcm_bn' * seg.rAlpha';
% albn_n = [0;0;0];
omn_n = dcm_wn' * seg.wOmega';

fil_n = -Man_n*abn_n - cross(omn_n,Man_n*vn_n);
mil_n = -Jan_n*albn_n - cross(omn_n,Jan_n*omn_n) - cross(vn_n,Man_n*vn_n);


% fprintf('FI of %s: \t',seg.name)
% fvalue = norm(f);
% fprintf('[%4.1f, %4.1f, %4.1f].\t ',fil_n(1),fil_n(2),fil_n(3))