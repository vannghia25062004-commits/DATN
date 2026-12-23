function tau = newton_euler_ur5e(q, dq, ddq, body, armature, gravity)
%#codegen
% Push accelerations down both arm trees and joint wrenches back up.
nb = size(body,1);
rotation = zeros(3,3,nb);
position = zeros(3,nb);
center = zeros(3,nb);
axisW = zeros(3,nb);
omega = zeros(3,nb);
alpha = zeros(3,nb);
acceleration = zeros(3,nb);
force = zeros(3,nb);
moment = zeros(3,nb);
tau = zeros(12,1);
for k=1:nb
    parent=body(k,1);
    joint=body(k,2);
    P=zeros(3,1); R=eye(3); W=zeros(3,1); A=zeros(3,1); V=zeros(3,1);
    if parent>0
        P=position(:,parent); R=rotation(:,:,parent); W=omega(:,parent);
        A=alpha(:,parent); V=acceleration(:,parent);
    end
    B=P+R*body(k,3:5).';
    RB=R*reshape(body(k,6:14),3,3);
    omega(:,k)=W; alpha(:,k)=A;
    rotation(:,:,k)=RB; position(:,k)=B; center(:,k)=B;
    acceleration(:,k)=V+cross(A,B-P)+cross(W,cross(W,B-P));
    if joint>0
        a=body(k,31:33).';
        p=body(k,28:30).';
        K=[0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
        angle=q(joint);
        Q=eye(3)+sin(angle)*K+(1-cos(angle))*(K*K);
        axisW(:,k)=RB*a;
        center(:,k)=B+RB*p;
        rotation(:,:,k)=RB*Q;
        position(:,k)=center(:,k)-rotation(:,:,k)*p;
        wJoint=axisW(:,k)*dq(joint);
        omega(:,k)=W+wJoint;
        alpha(:,k)=A+axisW(:,k)*ddq(joint)+cross(W,wJoint);
        dJoint=center(:,k)-P;
        dBody=position(:,k)-center(:,k);
        acceleration(:,k)=V+cross(A,dJoint)+cross(W,cross(W,dJoint)) ...
            +cross(alpha(:,k),dBody)+cross(omega(:,k),cross(omega(:,k),dBody));
    end
    Rk=rotation(:,:,k);
    r=Rk*body(k,15:17).';
    I=Rk*reshape(body(k,18:26),3,3)*Rk.';
    w=omega(:,k); a=alpha(:,k);
    force(:,k)=body(k,27)*(acceleration(:,k)+cross(a,r)+cross(w,cross(w,r))-gravity);
    moment(:,k)=I*a+cross(w,I*w)+cross(r,force(:,k));
end
for k=nb:-1:1
    parent=body(k,1);
    joint=body(k,2);
    if joint>0
        tau(joint)=axisW(:,k).'*(moment(:,k)+cross(position(:,k)-center(:,k),force(:,k))) ...
            +armature(joint)*ddq(joint);
    end
    if parent>0
        force(:,parent)=force(:,parent)+force(:,k);
        moment(:,parent)=moment(:,parent)+moment(:,k)+cross(position(:,k)-position(:,parent),force(:,k));
    end
end
end
