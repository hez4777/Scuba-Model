function G = gquat(q)
q0 = q(1);
qv = q(2:4);
G = [-qv' q0*eye(3)+crossProductMat(qv)];
end