% Compute the viscosity-related hydrodynamic forces and moments of a body
% segment. 
% INPUT
%       1-by-1 instantiated object of the BodySegment class.
% OUTPUT
%       f       vector of total force in the segment fixed frame
%       m       vector of total moment in the segment fixed frame
% NOTE
%       This model comprises of two models for different shape of the body.
%       1. For bluff bodies, this model decomposes the total hydrodynamic 
%       force into 1) normal drag perpendicular to the body axis and 2) the 
%       axial drag along the body axis. 
%       2. For lifting surfaces, this model decomposes the total
%       hydrodynamic force into 1) drag opposite to the through-water
%       velocity, 2) lift and sideslip that are perpendicular to the
%       through-water velocity. -> This is NOT applied for now.
% REFERENCE
%       [1] Morison equation
%       [2] Techet, Design principles of ocean vehicles, MIT open course
%       (2005)
%       [3] Faltinsen, Sea loads on ships and offshore structures (1990)
%       [4] Beji, Formulation of wave and current forces... Ocean engineering (2020)

%
% == Coefficients in this program should be tuned in parameter estimation.
%
function [fv,mv] = segViscousForce(seg)

arguments 
    seg (1,1) BodySegment
end

% Constants - to be tuned
nu = 1.4*10^(-6);
rho = seg.rho_water;
cd_sph = 0.5;
cd_cyl = 1.2;
cd_box = 1.2;
cf = 0.00001;

% Prepare variables
q_wn = seg.wQuat;
dcm_wn = quat2dcm(q_wn);
veln_n = dcm_wn' * (seg.wVel_cg)';    % transform the inertial velocity to the segment frame

vn = norm(veln_n);
l = seg.refSize.refLength;
Re = vn*l/nu;
A = seg.refSize.refArea;

% Compute forces and moments
switch seg.shape
    case 'sphere'
        fv = -0.5*rho*A*vn*veln_n*cd_sph;
        if Re > 3*10^5
            fv = fv/2;
        end
        mv = [0;0;0];
    case 'cylinder' 
        omn_n = dcm_wn' * (seg.wOmega)';   % transform the 
        Ax_n = seg.link.linkAx';         % axis unit vector in segment frame
        l = seg.link.linkLength;
        vc_ax_n = Ax_n * dot(Ax_n,veln_n);     % axial component of cg vel
        vc_perp_n = veln_n - vc_ax_n;          % perp component of cg vel
        evr_perp_n = cross(omn_n,Ax_n);         % rotational vel at unit length

        % numerical integration
        fn = [0;0;0];
        mv = [0;0;0];
        n_div = 10;
        for kk = 1:n_div
            z_k = l/2 * (kk/n_div);
            vn_k = vc_perp_n + z_k*evr_perp_n;
            vn_k_neg = vc_perp_n - z_k*evr_perp_n;
            df_k = -0.5*rho*cd_cyl*(A/2/n_div)*norm(vn_k)*vn_k;
            df_nk = -0.5*rho*cd_cyl*(A/2/n_div)*norm(vn_k_neg)*vn_k_neg;
            dm_k = cross(z_k*Ax_n,df_k);
            dm_nk = cross(-z_k*Ax_n,df_nk);
            fn = fn + df_k + df_nk;
            mv = mv + dm_k + dm_nk;
        end
        if Re > 3*10^5
            fn = fn/2;
        end
        ft = -0.5*cf*rho*A*pi*norm(vc_ax_n)*vc_ax_n;
        fv = fn + ft;        
    case 'box'
        omn_n = dcm_wn' * (seg.wOmega)';
        Ax_n = seg.link.linkAx';         % axis unit vector in segment frame
        l = seg.refSize.refLength;
        vc_ax_n = Ax_n * dot(Ax_n,veln_n);     % longitudinal component of cg vel
        vc_perp_n = veln_n - vc_ax_n;             % normal component of cg vel
        evr_perp_n = cross(omn_n,Ax_n);          % rotational vel at unit length

        % numerical integration
        fn = [0;0;0];
        mv = [0;0;0];
        n_div = 10;
        for kk = 0:n_div
            n_surf = [0;0;1];       % normal vector of the surface -> need to compute the projected area/vel
            z_k = l/2 * (kk/n_div);
            vperp_k = vc_perp_n + z_k*evr_perp_n;
            vperp_k_neg = vc_perp_n - z_k*evr_perp_n;

            A_proj = A*(vperp_k'*n_surf)/norm(vperp_k);
            A_proj_nk = A*(vperp_k_neg'*n_surf)/norm(vperp_k_neg);

            df_k = -0.5*rho*cd_box*(A_proj/2/n_div)*norm(vperp_k)*vperp_k;
            df_nk = -0.5*rho*cd_box*(A_proj_nk/2/n_div)*norm(vperp_k_neg)*vperp_k_neg;
            dm_k = cross(z_k*Ax_n,df_k);
            dm_nk = cross(-z_k*Ax_n,df_nk);

            fn = fn + df_k + df_nk;
            mv = mv + dm_k + dm_nk;
        end
        ft = -0.5*cf*rho*A*norm(vc_ax_n)*vc_ax_n;
        fv = fn + ft;        
    otherwise
        error('Unsupported shape!\n')
end

% fvalue = norm(f);
% fprintf('FV of %s:\t [%4.1f, %4.1f, %4.1f].\n ',seg.name,fv(1),fv(2),fv(3))




% isStreamlined = logical(strcmp(obj.shape,'box')*...
%          ((obj.velFrame.aoa < 12*pi/180) + (obj.velFrame.aos < 12*pi/180)));
% 
% if isStreamlined
%     dcm_s = obj.dcm;
%     V_vec_w = obj.vel_cg;
%     V_vec_s = dcm_s' * V_vec_w';      % column vector
% 
%     [~,ax_label] = obj.linkAx;
%     e_ax = zeros(3,1);
%     e_ax(ax_label) = 1;
% 
%     Vn_vec = V_vec_s.*e_ax;
%     Vt_vec = V_vec_s - Vn_vec;
% 
%     switch obj.shape
%         case 'sphere'
%             if 
%         case 'cylinder'
%         case 'box'
%     end
% else 
%     v = norm(obj.vel_cg);
%     A = obj.refSize.refArea;
%     l = obj.refSize.refLength;
%     b = A/l;
%     % lift
%     if obj.velFrame.aoa < 12*pi/180
%         cla = cl_aoa*obj.velFrame.aoa;
%         L = 0.5*rho*v^2 * A * cla;
%         ML = 
%     else
%         L = 0;
%         Ml = 0;
%     end
%     % sideslip
%     if obj.velFrame.aos < 12*pi/180
%         clb = cl_aoa*obj.velFrame.aos;
%         S = 0.5*rho*v^2 * A * clb;
%         MS = 
%     else
%         S = 0;
%         MS = 0;
%     end
%     % drag
%     cd = 1.2;
%     A_proj = A * 
%     D = 0.5*rho*v^2 * A_proj * cd;
%     MD = 
%     F = 
%     M = 
% end


