classdef SegInd < uint32
    enumeration
        Pelvis (1),
        L5 (2),
        L3 (3),
        T12 (4),
        T8 (5),
        Neck (6),
        Head (7),
        RShoulder (8),
        RUpperArm (9),
        RForeArm (10),
        RHand (11),
        LShoulder (12),
        LUpperArm (13),
        LForeArm (14),
        LHand (15),
        RUpperLeg (16),
        RLowerLeg (17),
        RFoot (18),
        RToe (19),
        LUpperLeg (20),
        LLowerLeg (21),
        LFoot (22),
        LToe (23)
    end

    methods
        % --- get 3d index --- %
        function ind = ind3d(obj)
            ind = (3*uint32(obj)-2):(3*uint32(obj));
        end
        % --- get 4d index --- %
        function ind = ind4d(obj)
            ind = (4*uint32(obj)-3):(4*uint32(obj));
        end
    end
end