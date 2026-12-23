function R = evaluate_fold_vuong(vtx, t, P)
% Danh gia ket qua gap theo sai so lon hon cua hai goc vai.
%   vtx : N x 3nv (vi tri dinh theo thoi gian);  t : N x 1;  P : struct tu plan_ao.mat
v2 = reshape(vtx(end,:),3,[]).';
tl_ = P.tgt_l1(:).'; tr_ = P.tgt_r1(:).';
% dich THAT cua ke hoach do may chu camera ghi (live\targets.txt): x_l y_l x_r y_r idx_l idx_r; chi dung khi cung dinh voi dinh dang cham
try
    tf_ = fullfile(fileparts(mfilename('fullpath')),'live','targets.txt');
    if exist(tf_,'file') == 2
        w_ = sscanf(fileread(tf_),'%f').';
        if numel(w_) >= 6 && w_(5) == P.idx_l1 && w_(6) == P.idx_r1, tl_ = w_(1:2); tr_ = w_(3:4); end
    end
catch, end
R.err_l_mm = 1000*norm(v2(P.idx_l1+1,1:2) - tl_);  R.err_r_mm = 1000*norm(v2(P.idx_r1+1,1:2) - tr_);
R.finite = all(isfinite(vtx(:)));
limit_mm = 15;
R.limit_mm = limit_mm;
R.ok = R.finite && max(R.err_l_mm,R.err_r_mm) < limit_mm;
fprintf('Góc trái %.2f mm, góc phải %.2f mm (đạt khi cả hai dưới %g mm)\n',R.err_l_mm,R.err_r_mm,limit_mm);
if R.ok, disp('VAI GAP DOI DUNG TREN SIMULINK (BiFold doc anh camera)'); else, disp('KHONG DAT'); end
end
