function DH = dh_parameters()

% Format: [theta_offset, di, ai, alpha]
DH = [
     0       0.290   0      -pi/2;
    -pi/2    0       0.270  0;       
     0       0       0.070  -pi/2;
     0       0.302   0       pi/2;
     0       0       0      -pi/2;
     0       0.072   0      0
];
end
