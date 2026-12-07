function [lo, hi] = rd_theta_bounds(theta)
%#codegen
%RD_THETA_BOUNDS  Gioi han goc [deg]: 1x2 chung, hoac 3x2 tung truc.
% Tra ve hai vector 3x1; cot 1 = min SO HOC, cot 2 = max SO HOC.
assert(isreal(theta) && all(isfinite(theta(:))), 'Gioi han goc phai huu han.');
if isequal(size(theta),[1 2])
    lo = repmat(theta(1),3,1); hi = repmat(theta(2),3,1);
else
    assert(isequal(size(theta),[3 2]), 'Lim.theta phai co kich thuoc 1x2 hoac 3x2.');
    lo = theta(:,1); hi = theta(:,2);
end
assert(all(lo < hi), 'Moi truc can theta_min < theta_max.');
end
