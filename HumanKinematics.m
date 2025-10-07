% This class should be modified into a handle class.
classdef HumanKinematics < handle
    properties
        num_segs
        segs
        rootName = []
        rootID = []
        % body states
        pos_b = []
        vel_b = []
        quat_b = []
        omega_b = []
    end

    methods
        function obj = HumanKinematics(segCell)
            obj.num_segs = length(segCell);
            obj.segs = segCell;
        end

        
        % === I. CREATE KINEMATIC CHAIN (no data involved) === %
        % --- update the tree based on one chain --- %
        function obj = addChain(obj,segStrCell)
            n_seg = length(segStrCell);
            for ii = 1:(n_seg-1)
                parent_seg = uint32(SegInd(segStrCell{ii}));
                child_seg = uint32(SegInd(segStrCell{ii+1}));
                % set child's parent
                if ~isempty(obj.segs{SegInd(child_seg)}.parentID)
                    error("Link %s has more than one parents.\n",child_seg)
                else
                    obj.segs{SegInd(child_seg)}.parentID = parent_seg;
                end
                % set parent's children
                obj.segs{SegInd(parent_seg)}.childrenID = cat(1,...
                    obj.segs{SegInd(parent_seg)}.childrenID,child_seg);
            end
        end


        % --- find root --- %
        function obj = findRoot(obj)
            for ii = 1:obj.num_segs
                if isempty(obj.segs{ii}.parentID)
                    if obj.rootID ~= obj.segs{ii}.ID
                        error('This system has at least 2 roots: %s, %s.\n',...
                            obj.rootName,obj.segs{ii}.name)
                    else
                        obj.rootName = obj.segs{ii}.name;
                        obj.rootID = uint32(SegInd(obj.rootName));
                        obj.segs{ii}.isRoot = 1;
                        % update relative pose

                    end
                end
            end
        end



        % DONE--- Update relative motion from root --- %
        function obj = bodyUpdateRelMotion(obj,rquats_vec,romegas_vec,ralphas_vec)
            if nargin<3
                romegas_vec = zeros(1,3*obj.num_segs);
                ralphas_vec = zeros(1,3*obj.num_segs);
            end
            % Update root segment
            rtSeg = obj.segs{obj.rootID};
            rtInd3d = ind3d(SegInd(obj.rootID));

            segUpdateRelData(rtSeg,[1 0 0 0],romegas_vec(rtInd3d),ralphas_vec(rtInd3d));
            segUpdateRelMotion(rtSeg,[0 0 0],[0 0 0],[0 0 0]);

            % initiate pool -> inside the pool are nodes id
            waitPool = rtSeg.childrenID;
            while ~isempty(waitPool)
                % get the last node
                id_now = waitPool(end);
                seg_now = obj.segs{id_now};
                % update the waitPool by attaching the children list
                waitPool = cat(1,waitPool,seg_now.childrenID);
                waitPool(waitPool==id_now) = []; % prevent cat on an empty vec

                % 1. update seg: store measurement data
                rQ_now = rquats_vec(ind4d(SegInd(id_now)));
                rOm_now = romegas_vec(ind3d(SegInd(id_now)));
                rAl_now = ralphas_vec(ind3d(SegInd(id_now)));
                segUpdateRelData(seg_now,rQ_now,rOm_now,rAl_now);

                % 2. update seg: get relative translations
                pa_now = obj.segs{seg_now.parentID};
                if strcmp(pa_now.side,seg_now.side)
                    pos_dist_pa = obj.segs{seg_now.parentID}.rPos_dist(1,:);
                    vel_dist_pa = obj.segs{seg_now.parentID}.rVel_dist(1,:);
                    acc_dist_pa = obj.segs{seg_now.parentID}.rAcc_dist(1,:);
                elseif strcmp(seg_now.side,'l')
                    pos_dist_pa = obj.segs{seg_now.parentID}.rPos_dist(2,:);
                    vel_dist_pa = obj.segs{seg_now.parentID}.rVel_dist(2,:);
                    acc_dist_pa = obj.segs{seg_now.parentID}.rAcc_dist(2,:);
                elseif strcmp(seg_now.side,'r')
                    pos_dist_pa = obj.segs{seg_now.parentID}.rPos_dist(3,:);
                    vel_dist_pa = obj.segs{seg_now.parentID}.rVel_dist(3,:);
                    acc_dist_pa = obj.segs{seg_now.parentID}.rAcc_dist(3,:);
                else
                    error('Check the side of %s.\n',seg_now.name);
                end
                segUpdateRelMotion(seg_now,pos_dist_pa,vel_dist_pa,acc_dist_pa);
            end
        end



        % II. --- update absolute body segments directly from measurements
        function obj = bodyUpdateAbsMotion(obj,wposb_w,wquats_vec,wvelb_w,womegas_vec)
            if nargin<4
                womegas_vec = zeros(1,3*obj.num_segs);
                wvelb_w = zeros(1,3);
            end
            % Update root segment
            rtSeg = obj.segs{obj.rootID};
            segUpdateAbsData(rtSeg,wquats_vec(ind4d(SegInd(obj.rootID))),...
                womegas_vec(ind3d(SegInd(obj.rootID))) )
            segUpdateAbsMotion(rtSeg,wposb_w,wvelb_w);

            % initiate pool -> inside the pool are nodes id
            waitPool = rtSeg.childrenID;
            while ~isempty(waitPool)
                % get the last node
                id_now = waitPool(end);
                seg_now = obj.segs{id_now};
                % update the waitPool by attaching the children list
                waitPool = cat(1,waitPool,seg_now.childrenID);
                waitPool(waitPool==id_now) = []; % prevent cat on an empty vec

                % 1. update seg: store measurement data
                wQ_now = wquats_vec(ind4d(SegInd(id_now)));
                wOm_now = womegas_vec(ind3d(SegInd(id_now)));
                segUpdateAbsData(seg_now,wQ_now,wOm_now);

                % 2. update seg: get relative translations
                pa_now = obj.segs{seg_now.parentID};
                if strcmp(pa_now.side,seg_now.side)
                    wpos_dist_pa = obj.segs{seg_now.parentID}.wPos_dist(1,:);
                    wvel_dist_pa = obj.segs{seg_now.parentID}.wVel_dist(1,:);
                elseif strcmp(seg_now.side,'l')
                    wpos_dist_pa = obj.segs{seg_now.parentID}.wPos_dist(2,:);
                    wvel_dist_pa = obj.segs{seg_now.parentID}.wVel_dist(2,:);
                elseif strcmp(seg_now.side,'r')
                    wpos_dist_pa = obj.segs{seg_now.parentID}.wPos_dist(3,:);
                    wvel_dist_pa = obj.segs{seg_now.parentID}.wVel_dist(3,:);
                else
                    error('Check the side of %s.\n',seg_now.name);
                end
                segUpdateAbsMotion(seg_now,wpos_dist_pa,wvel_dist_pa);
            end
        end



        % III. --- update synthetic body segments from computation --- %
        % This method computes the inertial states of all segments. Then it
        % calls the update absolute motion method to update the motion of
        % all segments.
        function obj = bodyUpdateSynMotion(obj,posb_w,qb,velb_w,omb_w)
            if nargin<4
                velb_w = [0 0 0];
                omb_w = [0 0 0];
            end
            % store inertial pose of body
            obj.pos_b = posb_w;
            obj.vel_b = velb_w;
            obj.quat_b = qb;
            obj.omega_b = omb_w;
            dcm_b = quat2dcm(qb);

            % compute the data to be plugged in bodyUpdateAbsMotion
            wquats = zeros(1,4*obj.num_segs);
            womegas = zeros(1,3*obj.num_segs);
            for nn = 1:obj.num_segs
                seg_now = obj.segs{nn};
                wq_nn = quatmultiply(seg_now.rQuat,qb);
                wom_nn = omb_w + (dcm_b*seg_now.rOmega')';
                wquats(ind4d(SegInd(seg_now.ID))) = wq_nn;
                womegas(ind3d(SegInd(seg_now.ID))) = wom_nn;
                % obj.segs{nn}.wQuat = quatmultiply(q_b,obj.segs{nn}.rQuat); %-> does not work
                % obj.segs{nn}.wQuat = quatmultiply(obj.segs{nn}.rQuat,q_b);  % -> this seems to work
            end

            obj = bodyUpdateAbsMotion(obj,posb_w,wquats,velb_w,womegas);
        end



        % --- get property by name --- %
        function prop_vec = getProperty(obj,propName)
            % if ~isfield(obj.segs{1},propName)
            %     error('Please input a legit property of the BodySegment class.\n')
            % end
            prop_root = obj.segs{obj.rootID}.(propName);
            prop_vec = zeros(1,length(prop_root)*(obj.num_segs));
            prop_vec(ind3d(SegInd(obj.rootID))) = prop_root;
            for ii = 2:obj.num_segs
                prop_vec(ind3d(SegInd(ii))) = obj.segs{ii}.(propName);
            end
        end



        % % --- update positions and orientations from root --- %
        % % This method updates all the undetermined properties of the body
        % % segments. A depth-first enumerate is applied to ensure that every
        % % segment has a well-defined parent when being updated.
        % function obj = updateBodyPos(obj,quats_vec,cg_root)
        %     % update the root segment based on measurement
        %     % q_root = quats_vec(ind4d(SegInd(obj.rootID)));
        %     q_root = obj.quat_b;
        %     rootSeg = obj.segs{obj.rootID};
        %     rootSeg.updateSegPos(q_root,cg_root);
        %     % initiate pool -> inside the pool are nodes id
        %     waitPool = rootSeg.childrenID;
        %     while ~isempty(waitPool)
        %         % get the last node
        %         idNow = waitPool(end);
        %         segNow = obj.segs{idNow};
        %         % update the waitPool by attaching the children list
        %         waitPool = cat(1,waitPool,segNow.childrenID);
        %         waitPool(waitPool==idNow) = []; % prevent cat on an empty vec
        %         % update the pool
        %         % 1. get quat
        %         q_re_now = quats_vec(ind4d(SegInd(idNow)));
        %         q_now = quatmultiply(q_root,q_re_now);
        %         % 2. get prox
        %         parentNow = obj.segs{segNow.parentID};
        %         if strcmp(parentNow.side,segNow.side)
        %             prox_now = obj.segs{segNow.parentID}.pos_dist(1,:);
        %         elseif strcmp(segNow.side,'l')
        %             prox_now = obj.segs{segNow.parentID}.pos_dist(2,:);
        %         elseif strcmp(segNow.side,'r')
        %             prox_now = obj.segs{segNow.parentID}.pos_dist(3,:);
        %         else
        %             error('Check the side of %s.\n',segNow.name);
        %         end
        %         segNow.updateSegPos(q_now,prox_now);
        %     end
        % end



        % % --- Reversely update body pose from PROXIMAL end of any segment --- %
        % function obj = invUpdateBodyPos(obj,quats_vec,chProx,chName)
        %     % find the parent
        %     chID = uint32(SegInd(chName));
        %     paID = obj.segs{chID}.parentID;
        %     % update the parent
        %     paQuat = quats_vec(ind4d(SegInd(paID)));
        %     % inverse update until the root
        %     while (paID ~= obj.rootID)
        %         obj.segs{paID}.invUpdateSegPos(paQuat,chProx,obj.segs{chID}.side);
        %         % move to the upper segment
        %         paID = obj.segs{paID}.parentID;
        %     end
        %     % update the root
        %     obj.segs{paID}.invUpdateSegPos(paQuat,chProx,obj.segs{chID}.side);
        %     % Re-update the entire tree
        %     obj = updateBodyPos(obj,quats_vec,obj.segs{paID}.pos_cg);
        % end


        % === ALL GET FUNCTIONS === %
        % --- get the body mass center --- % 
        % pos_com points from OB to CoM, expressed in the inertial frame
        % function m_str = get.bodyMass(obj)
        %     r_b = obj.pos_b;
        %     v_b = obj.vel_b;
        %     %init
        %     m_total = 0;
        %     m_a_total = zeros(3,3);
        %     mr_total = zeros(1,3);
        %     mv_total = zeros(1,3);
        %     ma_total = zeros(1,3);
        %     for nn = 1:obj.num_segs
        %         m_nn = obj.segs{nn}.mass.m;
        %         m_a_nn = obj.segs{nn}.addedMass.Ma;
        %         r_nn_b = obj.segs{nn}.pos_cg - r_b;
        %         v_nn_b = obj.segs{nn}.vel_cg - v_b;
        %         a_nn_b = obj.segs{nn}.acc_1_cg;
        %         % sum
        %         m_total = m_total + m_nn;
        %         m_a_total = m_a_total + m_a_nn;
        %         mr_total = mr_total + obj.segs{nn}.mass.m * r_nn_b;
        %         mv_total = mv_total + obj.segs{nn}.mass.m * v_nn_b;
        %         ma_total = ma_total + obj.segs{nn}.mass.m * a_nn_b;
        %     end
        %     pos_com = mr_total/m_total;
        %     vel_com = mv_total/m_total;
        %     acc_com = ma_total/m_total;
        %     m_str = struct('mass', m_total,...
        %                    'mass_added', m_a_total,...
        %                    'com_local',pos_com,...
        %                    'dcom_local',vel_com,...
        %                    'ddcom_local',acc_com);
        % end


        % % --- get the body moment of inertia --- % 
        % % MoI is expressed in the body fixed LOCAL frame.
        % function moi_str = get.bodyInertia(obj)
        %     r_1 = obj.pos_b;
        %     v_1 = obj.vel_b;
        %     %init
        %     J_total = zeros(3,3);
        %     J_added = zeros(3,3);
        %     dJ_total = zeros(3,3);
        %     for ii = 1:obj.num_segs
        %         M_ii = obj.segs{ii}.mass.m;
        %         Ma_ii = obj.segs{ii}.addedMass.Ma;
        %         J_ii_s = obj.segs{ii}.mass.J_s;
        %         Ja_ii_s = obj.segs{ii}.addedMass.Ja;
        %         r_ii_1 =  (obj.segs{ii}.pos_cg - r_1)';
        %         v_ii_1 =  (obj.segs{ii}.vel_cg - v_1)';
        %         dcm_ii = obj.segs{ii}.dcm;
        %         om_ii = (obj.segs{ii}.omega)';
        %         om_hat = crossProductMat(om_ii);
        % 
        %         J_term1 = dcm_ii*J_ii_s*dcm_ii';
        %         J_term2 = M_ii*((r_ii_1'*r_ii_1)*eye(3) - r_ii_1*r_ii_1');  % r_ii_1 is a col vec
        %         Ja_term1 = dcm_ii*Ja_ii_s*dcm_ii';
        %         Ja_term2 = -crossProductMat(r_ii_1)*Ma_ii*crossProductMat(r_ii_1);  
        %         dJ_term1 = om_hat*J_term1 + J_term1*om_hat';
        %         dJ_term2 = M_ii * (2*(v_ii_1'*r_ii_1)*eye(3) - v_ii_1*r_ii_1' - r_ii_1*v_ii_1');
        %         % sum
        %         J_total = J_total + J_term1 + J_term2;
        %         J_added = J_added + Ja_term1 + Ja_term2;
        %         dJ_total = dJ_total + dJ_term1 + dJ_term2;
        %     end
        %     moi_str = struct('J_body',J_total, ...
        %                      'Ja_body',J_added, ...
        %                      'dJ_body',dJ_total);
        % end
        % 
        % 
        % % --- get total force (inertial frame) and moment (body fixed local frame) --- %
        % function fm_str = get.totalForceMoment(obj)
        %     r_1 = obj.pos_b;
        %     f_tot_w = zeros(3,1);
        %     m_tot_w = zeros(3,1);
        %     for nn = 1:obj.num_segs
        %         [f_s,m_s] = getStaticForce(obj.segs{nn});
        %         [f_i,m_i] = getInertialForce(obj.segs{nn});
        %         [f_v,m_v] = getViscousForce(obj.segs{nn});
        %         f_nn = f_s + f_i + f_v;
        %         f_tot_w = f_tot_w + f_nn;
        %         r_nn_1 = (obj.segs{nn}.pos_cg - r_1)';
        %         m_tot_w = m_tot_w + m_s + m_i + m_v + ...
        %             cross(r_nn_1,f_nn);
        %     end
        %     % m_tot_1 = (quat2dcm(obj.quat_b)') * m_tot_w;
        %     fm_str = struct('force_w',f_tot_w,...
        %                     'moment_w',m_tot_w);
        % end





        % % --- get total force (inertial frame) and moment (body fixed frame) --- %
        % function fm_str = get.totalForceMoment(obj)
        %     r_1 = obj.pos_b;
        %     f_tot_w = zeros(3,1);
        %     m_tot_w = zeros(3,1);
        %     for nn = 1:obj.num_segs
        %         [f_s,m_s] = getStaticForce(obj.segs{nn});
        %         [f_i,m_i] = getInertialForce(obj.segs{nn});
        %         [f_v,m_v] = getViscousForce(obj.segs{nn});
        %         f_nn = f_s + f_i + f_v;
        %         f_tot_w = f_tot_w + f_nn;
        %         r_nn_1 = (obj.segs{nn}.pos_cg - r_1)';
        %         m_tot_w = m_tot_w + m_s + m_i + m_v + ...
        %             cross(r_nn_1,f_nn);
        %     end
        %     m_tot_1 = (quat2dcm(obj.quat_b)') * m_tot_w;
        %     fm_str = struct('force_w',f_tot_w,...
        %                     'moment_1',m_tot_1);
        % end

    end
end