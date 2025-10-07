
% The joint actors are located at the proximal end of body segments.
big_red = [170 20 45]/256;
gt_gold = [179 163 105]/256;
segColor = repmat(gt_gold,[23,1]);

%
Pelvis_actor = createLinkActor(Pelvis,segColor(SegInd.Pelvis,:));
world.add(Pelvis_actor)
jPelvis_actor = createJointActor(Pelvis,segColor(SegInd.Pelvis,:));
world.add(jPelvis_actor)

L5_actor = createLinkActor(L5,segColor(SegInd.L5,:));
world.add(L5_actor)
jL5_actor = createJointActor(L5,segColor(SegInd.L5,:));
world.add(jL5_actor)

L3_actor = createLinkActor(L3,segColor(SegInd.L3,:));
world.add(L3_actor)
jL3_actor = createJointActor(L3,segColor(SegInd.L3,:));
world.add(jL3_actor)

T12_actor = createLinkActor(T12,segColor(SegInd.T12,:));
world.add(T12_actor)
jT12_actor = createJointActor(T12,segColor(SegInd.T12,:));
world.add(jT12_actor)

T8_actor = createLinkActor(T8,segColor(SegInd.T8,:));
world.add(T8_actor)
jT8_actor = createJointActor(T8,segColor(SegInd.T8,:));
world.add(jT8_actor)

Neck_actor = createLinkActor(Neck,segColor(SegInd.Neck,:));
world.add(Neck_actor)
jNeck_actor = createJointActor(Neck,segColor(SegInd.Neck,:));
world.add(jNeck_actor)

Head_actor = createLinkActor(Head,segColor(SegInd.Head,:));
world.add(Head_actor)
jHead_actor = createJointActor(Head,segColor(SegInd.Head,:));
world.add(jHead_actor)

%
RShoulder_actor = createLinkActor(RShoulder,segColor(SegInd.RShoulder,:));
world.add(RShoulder_actor)
jRShoulder_actor = createJointActor(RShoulder,segColor(SegInd.RShoulder,:));
world.add(jRShoulder_actor)

RUpperArm_actor = createLinkActor(RUpperArm,segColor(SegInd.RUpperArm,:));
world.add(RUpperArm_actor)
jRUpperArm_actor = createJointActor(RUpperArm,segColor(SegInd.RUpperArm,:));
world.add(jRUpperArm_actor)

RForeArm_actor = createLinkActor(RForeArm,segColor(SegInd.RForeArm,:));
world.add(RForeArm_actor)
jRForeArm_actor = createJointActor(RForeArm,segColor(SegInd.RForeArm,:));
world.add(jRForeArm_actor)

RHand_actor = createLinkActor(RHand,segColor(SegInd.RHand,:));
world.add(RHand_actor)
jRHand_actor = createJointActor(RHand,segColor(SegInd.RHand,:));
world.add(jRHand_actor)

RUpperLeg_actor = createLinkActor(RUpperLeg,segColor(SegInd.RUpperLeg,:));
world.add(RUpperLeg_actor)
jRUpperLeg_actor = createJointActor(RUpperLeg,segColor(SegInd.RUpperLeg,:));
world.add(jRUpperLeg_actor)

RLowerLeg_actor = createLinkActor(RLowerLeg,segColor(SegInd.RLowerLeg,:));
world.add(RLowerLeg_actor)
jRLowerLeg_actor = createJointActor(RLowerLeg,segColor(SegInd.RLowerLeg,:));
world.add(jRLowerLeg_actor)

RFoot_actor = createLinkActor(RFoot,segColor(SegInd.RFoot,:));
world.add(RFoot_actor)
jRFoot_actor = createJointActor(RFoot,segColor(SegInd.RFoot,:));
world.add(jRFoot_actor)

RToe_actor = createLinkActor(RToe,segColor(SegInd.RToe,:));
world.add(RToe_actor)
jRToe_actor = createJointActor(RToe,segColor(SegInd.RToe,:));
world.add(jRToe_actor)


%
LShoulder_actor = createLinkActor(LShoulder,segColor(SegInd.LShoulder,:));
world.add(LShoulder_actor)
jLShoulder_actor = createJointActor(LShoulder,segColor(SegInd.LShoulder,:));
world.add(jLShoulder_actor)

LUpperArm_actor = createLinkActor(LUpperArm,segColor(SegInd.LUpperArm,:));
world.add(LUpperArm_actor)
jLUpperArm_actor = createJointActor(LUpperArm,segColor(SegInd.LUpperArm,:));
world.add(jLUpperArm_actor)

LForeArm_actor = createLinkActor(LForeArm,segColor(SegInd.LForeArm,:));
world.add(LForeArm_actor)
jLForeArm_actor = createJointActor(LForeArm,segColor(SegInd.LForeArm,:));
world.add(jLForeArm_actor)

LHand_actor = createLinkActor(LHand,segColor(SegInd.LHand,:));
world.add(LHand_actor)
jLHand_actor = createJointActor(LHand,segColor(SegInd.LHand,:));
world.add(jLHand_actor)

LUpperLeg_actor = createLinkActor(LUpperLeg,segColor(SegInd.LUpperLeg,:));
world.add(LUpperLeg_actor)
jLUpperLeg_actor = createJointActor(LUpperLeg,segColor(SegInd.LUpperLeg,:));
world.add(jLUpperLeg_actor)

LLowerLeg_actor = createLinkActor(LLowerLeg,segColor(SegInd.LLowerLeg,:));
world.add(LLowerLeg_actor)
jLLowerLeg_actor = createJointActor(LLowerLeg,segColor(SegInd.LLowerLeg,:));
world.add(jLLowerLeg_actor)

LFoot_actor = createLinkActor(LFoot,segColor(SegInd.LFoot,:));
world.add(LFoot_actor)
jLFoot_actor = createJointActor(LFoot,segColor(SegInd.LFoot,:));
world.add(jLFoot_actor)

LToe_actor = createLinkActor(LToe,segColor(SegInd.LToe,:));
world.add(LToe_actor)
jLToe_actor = createJointActor(LToe,segColor(SegInd.LToe,:));
world.add(jLToe_actor)