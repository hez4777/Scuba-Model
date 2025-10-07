function E = equat(q)
q0 = q(1);
qv = q(2:4);
E = [-qv' q0*eye(3)-crossProductMat(qv)];
end