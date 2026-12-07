function theta = rd_joint_travel_limits(JT)
%RD_JOINT_TRAVEL_LIMITS  Gioi han goc canh tay theo thu tu CAD tu params/RobotDelta_JointTravel.m.
%   theta = rd_joint_travel_limits(JointTravel)   -> 3x2 [theta_min theta_max] [deg], hang = chan CAD
%   Dau vao theo thu tu dong co [M1 M2 M3]; JT.motor_to_cad doi sang hang CAD.
%   theta_min = upper_switch (CTHT), theta_max = min(upper_switch + max_span, table_contact - clearance).
%   Firmware (ArmTravel.h) dung cung cong thuc, so lieu sinh boi tools/sync_joint_limits.py.
vec = {'real','finite','vector','numel',3};
validateattributes(JT.motor_to_cad,{'numeric'},[vec {'integer','>=',1,'<=',3}]);
assert(isequal(sort(JT.motor_to_cad(:))',[1 2 3]), 'RobotDelta:JointTravelMap', ...
    'motor_to_cad phai la hoan vi cua 1, 2, 3.');
validateattributes(JT.upper_switch_deg,{'numeric'},vec);
validateattributes(JT.table_contact_deg,{'numeric'},vec);
validateattributes(JT.clearance_deg,{'numeric'},{'real','finite','scalar','nonnegative'});
validateattributes(JT.max_span_deg,{'numeric'},{'real','finite','scalar','positive','<=',180});
lo = double(JT.upper_switch_deg(:));
hi = min(lo + JT.max_span_deg, double(JT.table_contact_deg(:)) - JT.clearance_deg);
if any(hi <= lo)
    error('RobotDelta:JointTravelEmpty', ...
        'Truc khong con hanh trinh: CTHT %s deg, gioi han duoi %s deg.', mat2str(lo'), mat2str(hi'));
end
if any(lo < -180 | hi >= 180)
    error('RobotDelta:JointTravelBranch','Khoang goc khong duoc vuot nhanh IK [-180,180).');
end
theta = zeros(3,2);
theta(JT.motor_to_cad(:),:) = [lo hi];   % hang dong co i -> hang CAD motor_to_cad(i)
end
