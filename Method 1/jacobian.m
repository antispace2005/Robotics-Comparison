function J = jacobian(q)

DH = dh_parameters();

T = eye(4);

O = zeros(3,7); % origins
Z = zeros(3,7); % z axes

O(:,1) = [0;0;0];
Z(:,1) = [0;0;1];

for i = 1:6
    
    theta = q(i) + DH(i,1);
    d     = DH(i,2);
    a     = DH(i,3);
    alpha = DH(i,4);

    Ti = dh_transform(theta,d,a,alpha);
    T = T * Ti;

    O(:,i+1) = T(1:3,4);
    Z(:,i+1) = T(1:3,3);
end

On = O(:,7);

Jv = zeros(3,6);
Jw = zeros(3,6);

for i = 1:6
    Jv(:,i) = cross(Z(:,i), (On - O(:,i)));
    Jw(:,i) = Z(:,i);
end

J = [Jv; Jw];

end
