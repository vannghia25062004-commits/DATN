function [tau, limited] = newton_servo(qRefDeg, q, body, armature, gravity)
%#codegen
% 2 ms sampled computed-torque controller with a 5 ms drive lag.
dt=0.002;
qRef=qRefDeg(:)*(pi/180);
q=q(:);
kp=repmat([130;180;105;18;12;3],2,1);
damping=repmat([18;24;15;3;2;0.65],2,1);
maxTau=repmat([90;100;70;22;18;15],2,1);
persistent oldRef vRef aRef applied
if isempty(oldRef)
    oldRef=qRef;
    vRef=zeros(12,1); aRef=zeros(12,1);
    applied=newton_euler_ur5e(q,zeros(12,1),zeros(12,1),body,armature,gravity);
end
previousVRef=vRef;
alpha=dt/(dt+0.010);
vRef=vRef+alpha*((qRef-oldRef)/dt-vRef);
aRef=aRef+alpha*((vRef-previousVRef)/dt-aRef);
oldRef=qRef;
positionError=atan2(sin(qRef-q),cos(qRef-q));
requested=newton_euler_ur5e(q,vRef,aRef,body,armature,gravity)+kp.*positionError+damping.*vRef;
command=min(max(requested,-maxTau),maxTau);
limited=double(abs(requested)>maxTau);
applied=applied+(1-exp(-dt/0.005))*(command-applied);
tau=applied;
end


