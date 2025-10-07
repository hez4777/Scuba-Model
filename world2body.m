function v_b = world2body(qb,v_w)

dcm_b = quat2dcm(qb);
v_w_mat = reshape(v_w,3,[]);
v_b_mat = dcm_b'*v_w_mat;
v_b = reshape(v_b_mat,1,[]);