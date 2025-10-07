%% Define Body Segments
humanSegs = cell(1,23);
stickD = 10;
unit_scale = 1000;

% === SPINE (CENTRAL) CHAIN, side = 'c' === %
% Pelvis (Root)
name = 'Pelvis';
shape = 'cylinder';
dim = [250 330 106.224]/unit_scale;
linkDir = 'z';
side = 'c';
branch = [0 173.3641/unit_scale/2 -106.224/2/unit_scale;
          0 -173.3641/unit_scale/2 -106.224/2/unit_scale];
% branch = [0 173.3641/unit_scale/2 -106.224/2/unit_scale;
%           0 -173.3641/unit_scale/2 -106.224/2/unit_scale];
Pelvis = BodySegment(name,shape,dim,linkDir,side,branch);
humanSegs{SegInd(name)} = Pelvis;


% L5
name = 'L5';
shape = 'cylinder';
dim = [250 330 117.6109]/unit_scale;
% dim = [50 50 117.6109]/unit_scale;
linkDir = 'z';
side = 'c';
L5 = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = L5;


% L3
name = 'L3';
shape = 'cylinder';
dim = [250 330 107.3745]/unit_scale;
% dim = [60 60 107.3745]/unit_scale;
linkDir = 'z';
side = 'c';
L3 = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = L3;


% T12
name = 'T12';
shape = 'cylinder';
dim = [250 330 107.2546]/unit_scale;
% dim = [70 70 107.2546]/unit_scale;
linkDir = 'z';
side = 'c';
T12 = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = T12;


% T8
name = 'T8';
shape = 'cylinder';
dim = [250 330 150.1202]/unit_scale;
% dim = [65.1893*2 65.1893*2 150.1202]/unit_scale;
linkDir = 'z';
side = 'c';
branch = [0 65.1893/unit_scale 0;
          0 -65.1893/unit_scale 0];
T8 = BodySegment(name,shape,dim,linkDir,side,branch);
humanSegs{SegInd(name)} = T8;


% Neck
name = 'Neck';
shape = 'cylinder';
dim = [65.1893*2 65.1893*2 99.8474]/unit_scale;
% dim = [150 150 99.8474]/unit_scale;
linkDir = 'z';
side = 'c';
Neck = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = Neck;


% Head
name = 'Head';
shape = 'sphere';
dim = [200 200 200]/unit_scale;
linkDir = 'z';
side = 'c';
Head = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = Head;

% === RIGHT CHAINS, side = 'r' === %
% --- Right arm
% Right Shoulder
name = 'RShoulder';
shape = 'cylinder';
% dim = [100 151.6793 100]/unit_scale0;
dim = [200 151.6793 200]/unit_scale;
linkDir = '-y';
side = 'r';
RShoulder = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RShoulder;


% Right Upper Arm
name = 'RUpperArm';
shape = 'cylinder';
% dim = [80 323.9444 80]/unit_scale0;
dim = [120 323.9444 120]/unit_scale;
linkDir = '-y';
side = 'r';
RUpperArm = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RUpperArm;


% Right Forearm
name = 'RForeArm';
shape = 'cylinder';
% dim = [70 264.9404 70]/unit_scale0;
dim = [80 264.9404 80]/unit_scale;
linkDir = '-y';
side = 'r';
RForeArm = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RForeArm;


% Right Hand
name = 'RHand';
shape = 'box';
% dim = [10 200 100]/unit_scale0;
dim = [20 180 100]/unit_scale;
linkDir = '-y';
side = 'r';
RHand = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RHand;

% --- Right leg
% Right Upper Leg
name = 'RUpperLeg';
shape = 'cylinder';
dim = [180, 180, 449.3354]/unit_scale;
linkDir = '-z';
side = 'r';
RUpperLeg = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RUpperLeg;


% Right Lower Leg
name = 'RLowerLeg';
shape = 'cylinder';
dim = [155, 155, 439.2888]/unit_scale;
linkDir = '-z';
side = 'r';
RLowerLeg = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RLowerLeg;


% Right Foot
name = 'RFoot';
shape = 'box';
dim = [300, 238, 50]/unit_scale;
linkDir = 'x';
side = 'r';
RFoot = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RFoot;


% Right Toe
name = 'RToe';
shape = 'box';
dim = [413, 238, 10]/unit_scale;
linkDir = 'x';
side = 'r';
RToe = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = RToe;


% === LEFT CHAINS, side = 'l' === %
% --- Left arm
% Left Shoulder
name = 'LShoulder';
shape = 'cylinder';
% dim = [100 151.6793 100]/unit_scale0;
dim = [200 151.6793 200]/unit_scale;
linkDir = 'y';
side = 'l';
LShoulder = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LShoulder;


% Left Upper Arm
name = 'LUpperArm';
shape = 'cylinder';
% dim = [80 323.9444 80]/unit_scale0;
dim = [120 323.9444 120]/unit_scale;
linkDir = 'y';
side = 'l';
LUpperArm = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LUpperArm;


% Left Forearm
name = 'LForeArm';
shape = 'cylinder';
% dim = [70 264.9404 70]/unit_scale0;
dim = [80 264.9404 80]/unit_scale;
linkDir = 'y';
side = 'l';
LForeArm = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LForeArm;


% Left Hand
name = 'LHand';
shape = 'box';
% dim = [10 200 100]/unit_scale0;
dim = [20 180 100]/unit_scale;
linkDir = 'y';
side = 'l';
LHand = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LHand;


% --- Left leg
% Left Upper Leg
name = 'LUpperLeg';
shape = 'cylinder';
dim = [180, 180, 449.3354]/unit_scale;
linkDir = '-z';
side = 'l';
LUpperLeg = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LUpperLeg;


% Left Lower Leg
name = 'LLowerLeg';
shape = 'cylinder';
dim = [155, 155, 439.2888]/unit_scale;
linkDir = '-z';
side = 'l';
LLowerLeg = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LLowerLeg;


% Left Foot
name = 'LFoot';
shape = 'box';
dim = [300, 238, 50]/unit_scale;
linkDir = 'x';
side = 'l';
LFoot = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LFoot;


% Left Toe
name = 'LToe';
shape = 'box';
dim = [413, 238, 10]/unit_scale;
linkDir = 'x';
side = 'l';
LToe = BodySegment(name,shape,dim,linkDir,side);
humanSegs{SegInd(name)} = LToe;


%% Define Kinematic Chains
spineChain = {'Pelvis', 'L5', 'L3', 'T12', 'T8', 'Neck', 'Head'};
leftArmChain = {'T8','LShoulder','LUpperArm','LForeArm','LHand'};
rightArmChain = {'T8','RShoulder','RUpperArm','RForeArm','RHand'};
leftLegChain = {'Pelvis','LUpperLeg','LLowerLeg','LFoot','LToe'};
rightLegChain = {'Pelvis','RUpperLeg','RLowerLeg','RFoot','RToe'};

%% Create the human kinematics object
% initiate the data structure
hum = HumanKinematics(humanSegs);

% include tree structure
hum = hum.addChain(spineChain);
hum = hum.addChain(leftArmChain);
hum = hum.addChain(rightArmChain);
hum = hum.addChain(leftLegChain);
hum = hum.addChain(rightLegChain);

% find root
hum = hum.findRoot;

