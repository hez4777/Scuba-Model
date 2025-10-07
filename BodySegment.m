% get.mass() - moment of inertia of elliptical cylinders needs update.

classdef BodySegment < handle
    properties
        % --kin chain
        name
        ID
        parentID
        childrenID
        isRoot
        side
        branch
        % --geometry
        linkDirection %-> change to the permutation of (a,b,l)
        shape
        dimensions
        % --input data
        rQuat = []
        rOmega = []
        rAlpha = []
        rdcm = []
        % -- relative states in body fixed frame
        rPos_cg = []
        rPos_prox = []
        rPos_dist = []
        rVel_cg = []
        rVel_prox = []
        rVel_dist = []
        rAcc_cg = []
        rAcc_prox = []
        rAcc_dist = []
        % -- absolute states in world frame
        wPos_cg = []
        wPos_prox = []
        wPos_dist = []
        wVel_cg = []
        wVel_prox = []
        wVel_dist = []
        wQuat = []
        wdcm = []
        wOmega = []
    end

    
    properties (Dependent)
        mass
        refSize
        link
        addedMass
        rpy_actor
    end


    properties (Constant)
        rho_human = 985;
        rho_water = 1003;
        Ca_sph = 0.5;
        Ca_cyl = 1;
        Ca_box = 1;
        Ca_slender_front = 0;
    end

    methods
        % --- constructor --- %
        function obj = BodySegment(name,shape,dim,linkDir,lcr,branch_cgf)
            obj.name = name;
            obj.ID = uint32(SegInd(name));
            obj.side = lcr;
            if nargin==5
                obj.branch = [];
            elseif nargin==6
                obj.branch = branch_cgf;
            end
            %
            obj.isRoot = 0;         % specified after kin chain is defined
            obj.parentID = [];      
            obj.childrenID = [];
            %
            obj.linkDirection = linkDir;
            obj.shape = shape;
            obj.dimensions = dim;
        end



        % DONE --- update input data -> rQuat, rOmega, rAlpha
        function segUpdateRelData(obj,rQ,rOm,rAl)
            if nargin<3
                rOm = [0 0 0];
                rAl = [0 0 0];
            end
                obj.rQuat = rQ;
                obj.rdcm = quat2dcm(rQ);
                obj.rOmega = rOm;
                obj.rAlpha = rAl;
        end



        % DONE --- Update Segment Relative Motion --- %
        function obj = segUpdateRelMotion(obj,rpos_paDi,rvel_paDi,racc_paDi)
            % Given the angular measurements and the proximal/cg linear motion states,
            % compute the inertial motion states of the distal end.
            if nargin<3
                rvel_paDi = [0 0 0];
                racc_paDi = [0 0 0];
            end

            sAx_half = obj.link.linkLength*obj.link.linkAx/2;

            if obj.isRoot==1
                obj.rQuat = [1 0 0 0];
                obj.rdcm = quat2dcm(obj.rQuat);
                obj.rOmega = [0 0 0];
                obj.rAlpha = [0 0 0];
                obj.rPos_cg = [0 0 0];
                obj.rPos_prox = [0 0 0];
                obj.rPos_dist = [sAx_half; obj.branch];
                obj.rVel_cg = [0 0 0];
                obj.rVel_prox = [0 0 0];
                obj.rVel_dist = zeros(size(obj.rPos_dist));
                obj.rAcc_cg = [0 0 0];
                obj.rAcc_prox = [0 0 0];
                obj.rAcc_dist = zeros(size(obj.rPos_dist));
            else
                rOm_hat = crossProductMat(obj.rOmega);
                rAl_hat = crossProductMat(obj.rAlpha);

                % -- vector of half link
                rAx_half = (obj.rdcm * (sAx_half)')';
                dvel_half = (rOm_hat * (rAx_half)')';
                dacc_half = (rAl_hat*(rAx_half)' + rOm_hat*(rOm_hat*(rAx_half)'))';

                obj.rPos_prox = rpos_paDi;
                obj.rVel_prox = rvel_paDi;
                obj.rAcc_prox = racc_paDi;

                obj.rPos_cg = rpos_paDi + rAx_half;
                obj.rVel_cg = rvel_paDi + dvel_half;
                obj.rAcc_cg = racc_paDi + dacc_half;

                obj.rPos_dist = rpos_paDi + 2*rAx_half;
                obj.rVel_dist = rvel_paDi + 2*dvel_half;
                obj.rAcc_dist = racc_paDi + 2*dacc_half;

                % If there are branches
                if ~isempty(obj.branch)
                    for ii = 1:size(obj.branch,1)
                        rBranch_ii = (obj.rdcm*(obj.branch(ii,:))')';
                        pos_distal_ii = obj.rPos_cg + rBranch_ii;
                        obj.rPos_dist = cat(1,obj.rPos_dist,pos_distal_ii);

                        vel_distal_ii = obj.rVel_cg + (rOm_hat*(rBranch_ii)')';
                        obj.rVel_dist = cat(1,obj.rVel_dist,vel_distal_ii);

                        acc_distal_ii = obj.rAcc_cg + (rAl_hat*(rBranch_ii)')' ...
                            + (rOm_hat*(rOm_hat*(rBranch_ii)'))';
                        obj.rAcc_dist = cat(1,obj.rAcc_dist,acc_distal_ii);
                    end
                end
            end
        end



        % === UPDATE ABSOLUTE MOTION === %
        % --- update angular data -> wQuat, wOmega
        function segUpdateAbsData(obj,wQ,wOm)
            if nargin<2
                wOm = [0 0 0];
            end
                obj.wQuat = wQ;
                obj.wdcm = quat2dcm(wQ);
                obj.wOmega = wOm;
        end



        % --- Assemble human body from absolute measurements --- %
        function obj = segUpdateAbsMotion(obj,wpos_paDi,wvel_paDi)
            % Given the angular measurements and the proximal/cg linear motion states,
            % compute the inertial motion states of the distal end.
            if nargin<3
                wvel_paDi = [0 0 0];
            end

            sAx_half = obj.link.linkLength*obj.link.linkAx/2;
            wAx_half = (obj.wdcm*sAx_half')';
            wOm_hat = crossProductMat(obj.wOmega);
            dvel_half = (wOm_hat * (wAx_half)')';

            if obj.isRoot==1
                obj.wPos_cg = wpos_paDi;
                obj.wPos_prox = wpos_paDi;
                obj.wVel_cg = wvel_paDi;
                obj.wVel_prox = wvel_paDi;
            else
                obj.wPos_prox = wpos_paDi;
                obj.wVel_prox = wvel_paDi;
                obj.wPos_cg = wpos_paDi + wAx_half;
                obj.wVel_cg = wvel_paDi + dvel_half;
            end

            obj.wPos_dist = obj.wPos_cg + wAx_half;
            obj.wVel_dist = obj.wVel_cg + (wOm_hat*wAx_half')';

            if ~isempty(obj.branch)
                for ii = 1:size(obj.branch,1)
                    wBr =  (obj.wdcm*obj.branch(ii,:)')';
                    wPos_br = obj.wPos_cg + wBr;
                    wVel_br = obj.wVel_cg + (wOm_hat*wBr')';
                    obj.wPos_dist = cat(1,obj.wPos_dist,wPos_br);
                    obj.wVel_dist = cat(1,obj.wVel_dist,wVel_br);
                end
            end
        end


        % % --- I.4 Reversely update segment poses --- %
        % function obj = invUpdateSegPos(obj,q_w2s,chProx,chSide)
        %     % Given the proximal of the child, update the parent
        %     % chProx = paDistal, prox of child, dist of parent
        %     halfAx_s = obj.link.linkLength*obj.link.linkAx/2;
        %     halfAx_w = (obj.rdcm * (halfAx_s)')';
        %     % -- segment orientation
        %     obj.quat = q_w2s;
        %     % -- segment position           
        %     if isempty(obj.branch)||strcmp(chSide,'c')
        %         obj.pos_dist = chProx;
        %         obj.pos_cg = chProx - halfAx_w;
        %         obj.pos_prox = chProx - 2*halfAx_w;
        %     elseif strcmp(chSide,'l')   % branch(1,:), dist(2,:) is the left branch
        %         l_branch_w = (obj.rdcm*(obj.branch(1,:))')';
        %         r_branch_w = (obj.rdcm*(obj.branch(2,:))')';
        %         obj.pos_cg = chProx - l_branch_w;
        %         obj.pos_prox = obj.pos_cg - halfAx_w;
        %         obj.pos_dist(1,:) = obj.pos_cg + halfAx_w;
        %         obj.pos_dist(2,:) = chProx;
        %         obj.pos_dist(3,:) = obj.pos_cg + r_branch_w;
        %     elseif strcmp(chSide,'r')   % branch(2,:), dist(3,:) is the right branch
        %         l_branch_w = (obj.rdcm*(obj.branch(1,:))')';
        %         r_branch_w = (obj.rdcm*(obj.branch(2,:))')';
        %         obj.pos_cg = chProx - r_branch_w;
        %         obj.pos_prox = obj.pos_cg - halfAx_w;
        %         obj.pos_dist(1,:) = obj.pos_cg + halfAx_w;
        %         obj.pos_dist(2,:) = obj.pos_cg + l_branch_w;
        %         obj.pos_dist(3,:) = chProx;
        %     else
        %         error('Updating %s segment: please specify a legit side for the child.\n',obj.name);
        %     end
        % end


        % === IV. GET FUNCTIONS === %

        function rpy = get.rpy_actor(obj)
            [r,p,y] = quat2angle(obj.wQuat,'XYZ');
            rpy = -[r,p,y];
        end


        % --- get.refSize (length,area,volume) ---
        function refSize_str = get.refSize(obj)
            l = obj.link.linkLength;
            ax_label = obj.link.axLabel;
            ind = [1 2 3];
            ind = ind(ind~=ax_label);
            a = max(obj.dimensions(ind));      % the bigger edge
            b = min(obj.dimensions(ind));      % the smaller edge
            switch obj.shape
                case 'cylinder'
                    ref_l = l;
                    ref_a = l*a;
                    ref_v = pi*l*a*b/4;
                case 'sphere'
                    ref_l = l;
                    ref_a = pi*l*a/4;
                    ref_v = pi*l*a*b/6;
                case 'box'
                    ref_l = l;
                    ref_a = l*a;
                    ref_v = l*a*b;
                otherwise
                    error('Cannot compute reference sizes: Shape not supported.\n')
            end
            refSize_str = struct('refLength', ref_l,...
                                 'refArea', ref_a,...
                                 'refVolume',ref_v);
        end



        % --- get.mass --- %
        function m_str = get.mass(obj)
            m = obj.refSize.refVolume * obj.rho_human;
            switch obj.shape
                case 'sphere'
                    a = obj.refSize.refLength/2;
                    Ix = m*a^2*2/5;
                    I = diag([Ix,Ix,Ix]);
                case 'cylinder'
                    l = obj.refSize.refLength;
                    ind = [1 2 3];
                    ax_label = obj.link.axLabel;
                    ind = ind(ind~=ax_label);
                    x1_label = ind(1);
                    x2_label = ind(2);
                    a = obj.dimensions(x1_label)/2;
                    b = obj.dimensions(x2_label)/2;

                    I = zeros(3,3);
                    I_ax = m*(a^2 + b^2)/4;
                    I_x1 = m*b^2/4 + m*l^2/12;
                    I_x2 = m*a^2/4 + m*l^2/12;

                    I(ax_label,ax_label) = I_ax;
                    I(x1_label,x1_label) = I_x1;
                    I(x2_label,x2_label) = I_x2;
                case 'box'
                    lx = obj.dimensions(1);
                    ly = obj.dimensions(2);
                    lz = obj.dimensions(3);
                    Ix = m * (ly^2 + lz^2)/12;
                    Iy = m * (lz^2 + lx^2)/12;
                    Iz = m * (Ix^2 + Iy^2)/12;
                    I = diag([Ix,Iy,Iz]);
                otherwise
                    error('Unsupported shape.\n')
            end
            m_str = struct('m', m, ...
                           'Jn_n',I);
        end


        % --- get link --- %
        function link_str = get.link(obj)
            % Get the coordinates of link major axis in the CG frame.
            switch obj.linkDirection    % u_axis is a column vector
                case 'x'
                    u_axis = [1 0 0];
                    ax_label = 1;
                case '-x'
                    u_axis = [-1 0 0];
                    ax_label = 1;
                case 'y'
                    u_axis = [0 1 0];
                    ax_label = 2;
                case '-y'
                    u_axis = [0 -1 0];
                    ax_label = 2;
                case 'z'
                    u_axis = [0 0 1];
                    ax_label = 3;
                case '-z'
                    u_axis = [0 0 -1];
                    ax_label = 3;
                otherwise
                    error('Link direction is one of {x, -x, y, -y, z, -z}. \n')
            end
            linkLength = abs(obj.dimensions * u_axis');
            link_str = struct('linkAx',u_axis,...
                              'linkLength',linkLength,...
                              'axLabel',ax_label);
        end



        % --- get added mass --- %
        % The added mass tensor is expressed in the segment fixed frame
        function Ma_str = get.addedMass(obj)
            rho = obj.rho_water;
            M = zeros(6,6);
            switch obj.shape
                case 'sphere'
                    Ca = obj.Ca_sph;
                    V = obj.refSize.refVolume;
                    mw = rho * V;
                    M(1,1) = Ca * mw;
                    M(2,2) = Ca * mw;
                    M(3,3) = Ca * mw;
                case 'cylinder'
                    Ca_front = obj.Ca_slender_front;
                    Ca = obj.Ca_cyl;
                    l = obj.refSize.refLength;
                    ind = [1 2 3];
                    ax_label = obj.link.axLabel;
                    ind = ind(ind~=ax_label);
                    x1_label = ind(1);
                    x2_label = ind(2);
                    a = obj.dimensions(x1_label)/2;
                    b = obj.dimensions(x2_label)/2;
                    % added mass
                    M(ax_label,ax_label) = Ca_front*rho*pi*a*b*1;      % can't get w/ strip theory
                    M(x1_label,x1_label) = Ca * rho * b^2*l;
                    M(x2_label,x2_label) = Ca * rho * a^2*l;
                    M(ax_label+3,ax_label+3) = Ca * rho * pi *l *(a^2-b^2)^2/8;
                    M(x1_label+3,x1_label+3) = Ca * rho * pi *l^3*a^2/12;
                    M(x2_label+3,x2_label+3) = Ca * rho * pi *l^3*b^2/12;
                case 'box'
                    Ca = obj.Ca_box;
                    l = obj.refSize.refLength;
                    ind = [1 2 3];
                    ax_label = obj.link.axLabel;
                    ind = ind(ind~=ax_label);
                    dim = obj.dimensions;
                    if dim(ind(1))>dim(ind(2))
                        x1_label = ind(1);
                        x2_label = ind(2);
                        a = dim(ind(1))/2;
                    else
                        x1_label = ind(2);
                        x2_label = ind(1);
                        a = dim(ind(2))/2;
                    end
                    M(ax_label,ax_label) = 0;
                    M(ax_label+3,ax_label+3) = Ca * rho * pi * a^4*l/8;
                    M(x2_label,x2_label) = Ca * rho * pi * a^2*l;
                    M(x1_label+3,x1_label+3) = Ca * rho * pi * a^2*l^3/12;
                otherwise
                    error('Unsupported shape. \n')
            end
            Ma_str = struct('Ma', M(1:3,1:3),...
                            'Ja', M(4:6,4:6));
        end


        % === SIM3D METHODS === %
        % --- 1 generate sim3d actor for the link --- %
        function actor = createLinkActor(obj,color)
            [roll,pitch,yaw] = quat2angle(obj.wQuat,'XYZ');
            rpy = [-roll,-pitch,-yaw];  % due to some issue with MATLAB 2024a

            ax_label = obj.link.axLabel;
            actor = sim3d.Actor(ActorName=obj.name,...
                Mobility=sim3d.utils.MobilityTypes.Movable);
            if strcmp(obj.shape,'box')
                actor.createShape(obj.shape,obj.dimensions);
            else
                actor.createShape(obj.shape,obj.dimensions,24,ax_label);
            end
            actor.CoordinateSystem = 'MATLAB';
            actor.Color = color;
            % actor.UserData = data;
            actor.Translation = obj.wPos_cg;
            actor.Rotation = rpy;
        end



        % --- 2 generate sim3d actor for the *proximal* joint --- %
        function actor = createJointActor(obj,color)
            xdim = obj.dimensions(1);
            ydim = obj.dimensions(2);
            zdim = obj.dimensions(3);

            wdcm = quat2dcm(obj.wQuat);
            ax_w = (wdcm*(obj.link.linkAx') * obj.link.linkLength)';

            [roll,pitch,yaw] = quat2angle(obj.wQuat,'XYZ');
            rpy = [-roll,-pitch,-yaw];
            switch obj.linkDirection    % u_axis is a column vector
                case 'x'
                    jDim = [min(ydim,zdim) ydim zdim];
                case '-x'
                    jDim = [min(ydim,zdim) ydim zdim];
                case 'y'
                    jDim = [xdim min(xdim,zdim) zdim];
                case '-y'
                    jDim = [xdim min(xdim,zdim) zdim];
                case 'z'
                    jDim = [xdim ydim min(xdim,ydim)];
                case '-z'
                    jDim = [xdim ydim min(xdim,ydim)];
                otherwise
                    error('Link direction is one of {x, -x, y, -y, z, -z}. \n')
            end
            if strcmp(obj.name,'Head')
                jDim = [65 65 65]/1000;
            end
            % jDim = [40 40 40]/100;  % Use this dimensions for stickman simulation.
            jName = ['j_' obj.name];
            actor = sim3d.Actor(ActorName=jName,...
                Mobility=sim3d.utils.MobilityTypes.Movable);
            actor.createShape('sphere',jDim);
            actor.CoordinateSystem = 'MATLAB';    %
            actor.Color = color;
            % actor.UserData = data;
            actor.Translation = obj.wPos_cg - ax_w/2;
            actor.Rotation = rpy;
        end
    end
end





