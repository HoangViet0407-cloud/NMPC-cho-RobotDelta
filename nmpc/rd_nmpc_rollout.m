function X = rd_nmpc_rollout(x, U, Ts)
%#codegen
%RD_NMPC_ROLLOUT  Nghiem chinh xac cua mo hinh gia toc khong doi tung mau.
X = zeros(6, size(U,2)+1); X(:,1) = x;
for j = 1:size(U,2)
    X(:,j+1) = [X(1:3,j)+Ts*X(4:6,j)+0.5*Ts^2*U(:,j); X(4:6,j)+Ts*U(:,j)];
end
end
