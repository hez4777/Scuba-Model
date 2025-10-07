% For VISUALIZATION --- The input is the MVN measurements in the world
% frame. This program computes the body configuration given the
% measurements, which will be used directly for visualization.

function [cg_vec,prox_vec,rpy_vec] = computeBodyConfig(hum,wquats_vec)

% Update root segment
rtSeg = hum.segs{hum.rootID};
rtSeg.wQuat = wquats_vec(ind4d(SegInd(hum.rootID)));
rtSeg.wPos_cg = [0 0 0];
waitPool = rtSeg.childrenID;

cg_vec = zeros(1,3*hum.num_segs);
prox_vec = zeros(1,3*hum.num_segs);
rpy_vec = zeros(1,3*hum.num_segs);

while ~isempty(waitPool)
    % get the last node
    id_now = waitPool(end);
    seg_now = hum.segs{id_now};
    % update the waitPool by attaching the children list
    waitPool = cat(1,waitPool,seg_now.childrenID);
    waitPool(waitPool==id_now) = []; % prevent cat on an empty vec

    % 1. update seg: store measurement data
    wQ_mvn = wquats_vec(ind4d(SegInd(id_now)));
    wQ_now = quatconj(wQ_mvn);
    seg_now.wQuat = wQ_now;

    % 2. update seg: get relative translations
    pa_now = hum.segs{seg_now.parentID};
    if strcmp(pa_now.side,seg_now.side)
        pos_dist_pa = pa_now.wPos_dist(1,:);
    elseif strcmp(seg_now.side,'l')
        pos_dist_pa = pa_now.wPos_dist(2,:);
    elseif strcmp(seg_now.side,'r')
        pos_dist_pa = pa_now.wPos_dist(3,:);
    else
        error('Check the side of %s.\n',seg_now.name);
    end
    
    % 3. update the abs position
    dcm_now = quat2dcm(wQ_now);
    wAx_now = (dcm_now*(seg_now.link.linkAx'*seg_now.link.linkLength))';
    seg_now.wPos_cg = pos_dist_pa + wAx_now/2;
    cg_vec(ind3d(SegInd(seg_now.ID))) = seg_now.wPos_cg;
    prox_vec(ind3d(SegInd(seg_now.ID))) = pos_dist_pa;
    [r,p,y] = quat2angle(wQ_now,'XYZ');
    rpy_vec(ind3d(SegInd(seg_now.ID))) = -[r,p,y];
end


end