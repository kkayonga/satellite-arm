%% FREE-FLOATING SPACE ROBOT: a planar engineering investigation
% Requires MATLAB R2019b+ (base MATLAB; no special toolboxes).
% Assumptions: rigid planar bodies, prescribed joint angles, initially
% stationary, no external forces/torques, no collisions, uniform rods.
% This is a momentum-consistent kinematic model, not a motor/torque model.
clear; clc; close all;

%% 1. Model parameters (SI units)
p.m0 = 20;              % satellite mass [kg]
p.side = 0.30;          % square satellite side [m]
p.b = p.side/2;         % centre to shoulder [m]
p.I0 = p.m0*p.side^2/6; % uniform thin square, normal axis [kg m^2]
p.m1 = 1.5; p.m2 = 1.5;
p.L1 = 0.40; p.L2 = 0.40;
p.I1 = p.m1*p.L1^2/12;  p.I2 = p.m2*p.L2^2/12;
T = 10;                % total maneuver duration [s]
n = 251;               % samples per path segment; increase to check convergence
goal = [90 60];         % final RELATIVE shoulder/elbow angles [deg]

%% 2. Baseline: both joints move together
% Each row is a waypoint [shoulder elbow], in degrees.
both = [0 0; goal];
a = simulate(p,both,T,n);
fprintf('\nBASELINE\n');
fprintf('Final satellite rotation: %.3f deg\n',a.theta(end)*180/pi);
fprintf('Final gripper discrepancy: %.2f cm\n',100*a.error(end));
fprintf('Satellite centre displacement: %.2f cm\n',100*a.recoil(end));
fprintf('Peak centre-of-mass residual: %.2e m\n',a.comResidual);
fprintf('Finite-difference angular momentum residual (relative): %.2e\n',a.hResidual);
fprintf('Finite-difference validation (finer grid): %.2e\n',simulateResidual(p,both,T,2*n-1));

figure('Name','1. Baseline','Color','w');
subplot(1,2,1)
plot(a.t,a.q*180/pi,'LineWidth',1.5); hold on
plot(a.t,a.theta*180/pi,'k','LineWidth',2); grid on
xlabel('Time (s)'); ylabel('Angle (deg)');
legend('Shoulder','Elbow','Satellite','Location','best');
title('Joint motion and satellite recoil');
subplot(1,2,2)
hold on; axis equal; grid on;
drawSystem(a.theta(1),a.q(1,:),p,[.65 .65 .65]);
drawSystem(a.theta(end),a.q(end,:),p,[.15 .35 .75]);
h1=plot(a.tip(:,1),a.tip(:,2),'b','LineWidth',1.6);
h2=plot(a.fixed(:,1),a.fixed(:,2),'r--','LineWidth',1.6);
h3=plot(a.fixed(end,1),a.fixed(end,2),'rx','MarkerSize',10,'LineWidth',2);
plot([a.tip(end,1) a.fixed(end,1)],[a.tip(end,2) a.fixed(end,2)],'k:');
xlabel('x (m)'); ylabel('y (m)'); title('Inertial gripper path');
legend([h1 h2 h3],'Floating tip','Fixed-base tip','Reference target','Location','best');

%% 3. Experiment A: satellite mass/inertia sweep
% Change mass while keeping the geometry and arm identical.
masses = [5 10 20 40 80 160];
turn = zeros(size(masses)); miss = turn;
for k=1:numel(masses)
    test=p; test.m0=masses(k); test.I0=test.m0*test.side^2/6;
    r=simulate(test,both,T,n);
    turn(k)=abs(r.theta(end))*180/pi;
    miss(k)=100*r.error(end);
end
ratio=masses/(p.m1+p.m2);
disp('MASS SWEEP');
disp(table(masses',ratio',turn',miss','VariableNames', ...
    {'SatelliteMass_kg','MassRatio','FinalTurn_deg','TipError_cm'}));
figure('Name','2. Mass sensitivity','Color','w');
subplot(1,2,1)
semilogx(ratio,turn,'o-','LineWidth',1.6); grid on
xlabel('Satellite mass / arm mass'); ylabel('|Final rotation| (deg)');
subplot(1,2,2)
semilogx(ratio,miss,'o-','LineWidth',1.6); grid on
xlabel('Satellite mass / arm mass'); ylabel('Final tip discrepancy (cm)');

%% 4. Experiment B: closed loop in joint space
% The arm returns to the ORIGINAL joint angles in each case.
% A retraced path should cancel; a rectangular loop need not.
forwardLoop=[0 0; goal(1) 0; goal; 0 goal(2); 0 0];
reverseLoop=flipud(forwardLoop);
retrace=[0 0; goal; 0 0];
loopPaths={forwardLoop,reverseLoop,retrace};
loopNames={'Rectangle','Reverse rectangle','Retraced line'};
fprintf('\nCLOSED-LOOP TEST\n');
figure('Name','3. Closed-loop motion','Color','w');
for k=1:3
    r=simulate(p,loopPaths{k},T,n);
    fprintf('%-20s final rotation %+8.3f deg\n',loopNames{k},r.theta(end)*180/pi);
    subplot(1,2,1); hold on; grid on
    plot(r.q(:,1)*180/pi,r.q(:,2)*180/pi,'LineWidth',1.8);
    subplot(1,2,2); hold on; grid on
    plot(r.t,r.theta*180/pi,'LineWidth',1.8);
end
subplot(1,2,1); xlabel('Shoulder (deg)'); ylabel('Elbow (deg)');
title('Joint-space loops'); legend(loopNames,'Location','best');
subplot(1,2,2); xlabel('Time (s)'); ylabel('Satellite rotation (deg)');
title('Residual orientation'); legend(loopNames,'Location','best');

%% 5. Experiment C: same final joint angles, different paths
% Compare identical initial and final arm configurations and duration.
% The reference is the tip position predicted by a fixed-base model.
paths={both,[0 0; goal(1) 0; goal],[0 0; 0 goal(2); goal]};
names={'Simultaneous';'Shoulder first';'Elbow first'};
finalTurn=zeros(3,1); peakTurn=finalTurn; tipError=finalTurn;
figure('Name','4. Trajectory comparison','Color','w');
subplot(1,2,1); hold on; grid on
for k=1:3
    r=simulate(p,paths{k},T,n);
    finalTurn(k)=r.theta(end)*180/pi;
    peakTurn(k)=max(abs(r.theta))*180/pi;
    tipError(k)=100*r.error(end);
    plot(r.t,r.theta*180/pi,'LineWidth',1.8);
end
xlabel('Time (s)'); ylabel('Satellite rotation (deg)');
legend(names,'Location','best');
subplot(1,2,2)
bar(tipError); set(gca,'XTick',1:3,'XTickLabel',names);
ylabel('Final tip discrepancy (cm)'); grid on
title('Same fixed-base reference target');
disp('TRAJECTORY COMPARISON');
disp(table(names,finalTurn,peakTurn,tipError,'VariableNames', ...
    {'Path','FinalRotation_deg','PeakRotation_deg','FinalTipError_cm'}));

%% 6. Validation: does slowing down the SAME joint path fix the miss?
% Ideal zero-momentum model predicts the same final pose at every duration.
disp('DURATION TEST');
for duration=[5 10 20]
    r=simulate(p,both,duration,n);
    fprintf('%g s: final turn %.4f deg; tip discrepancy %.4f cm\n', ...
        duration,r.theta(end)*180/pi,100*r.error(end));
end

%% 7. Experiment D: compensate for recoil to reach a second target
% The [90,60] reference is not guaranteed reachable. Use a second
% reference [0,75] for a bounded, position-only compensation demonstration.
nom=[0 75]; nominal=simulate(p,[0 0;nom],T,n);
target=nominal.fixed(end,:); limit=[90 120];
% tanh maps unconstrained variables to the specified symmetric bounds.
z0=atanh(nom./limit);
obj=@(z) targetObjective(z,limit,target,p,T);
options=optimset('TolX',1e-8,'TolFun',1e-14,'MaxIter',800,'MaxFunEvals',2000,'Display','off');
[z,~,exitflag]=fminsearch(obj,z0,options);
command=limit.*tanh(z);
compensated=simulate(p,[0 0;command],T,n);
before=norm(nominal.tip(end,:)-target);
after=norm(compensated.tip(end,:)-target);
fprintf('\nTARGET COMPENSATION (second reference target)\n');
fprintf('Target: [%.6f, %.6f] m\n',target);
fprintf('Command [shoulder, elbow]: [%.4f, %.4f] deg\n',command);
fprintf('Position error: %.6f cm -> %.6f cm\n',100*before,100*after);
fprintf('Satellite rotation: %.4f -> %.4f deg\n',nominal.theta(end)*180/pi,compensated.theta(end)*180/pi);
fprintf('Optimization exit flag: %d\n',exitflag);
figure('Name','5. Target compensation','Color','w');
subplot(1,2,1); hold on; axis equal; grid on
h1=plot(nominal.tip(:,1),nominal.tip(:,2),'Color',[.8 .4 .15],'LineWidth',1.5);
h2=plot(compensated.tip(:,1),compensated.tip(:,2),'Color',[.1 .5 .4],'LineWidth',1.5);
h3=plot(target(1),target(2),'kx','LineWidth',2,'MarkerSize',9);
drawSystem(nominal.theta(end),nominal.q(end,:),p,[.8 .4 .15]);
drawSystem(compensated.theta(end),compensated.q(end,:),p,[.1 .5 .4]);
xlabel('x (m)'); ylabel('y (m)'); legend([h1 h2 h3],'Nominal','Compensated','Target','Location','best');
subplot(1,2,2); hold on; grid on
plot(nominal.t,nominal.theta*180/pi,'LineWidth',1.5);
plot(compensated.t,compensated.theta*180/pi,'LineWidth',1.5);
xlabel('Time (s)'); ylabel('Satellite orientation (deg)'); legend('Nominal','Compensated','Location','best');

%% 8. Optional animation (set to true to watch it move)
animateBaseline=false;
if animateBaseline
    figure('Name','Free-floating arm animation','Color','w');
    for k=1:4:numel(a.t)
        clf; hold on; axis equal; grid on
        drawSystem(a.theta(k),a.q(k,:),p,[.15 .35 .75]);
        plot(a.fixed(end,1),a.fixed(end,2),'rx','MarkerSize',10,'LineWidth',2);
        plot(a.tip(1:k,1),a.tip(1:k,2),'b-');
        plot(a.fixed(1:k,1),a.fixed(1:k,2),'r--');
        xlim([-0.6 0.9]); ylim([-0.4 0.9]); xlabel('x (m)'); ylabel('y (m)');
        title(sprintf('t = %.2f s; satellite = %.1f deg',a.t(k),a.theta(k)*180/pi));
        drawnow; pause(.025);
    end
end

%% Local functions
function out=simulate(p,W,T,n)
    % Solve d(theta)/dt from angular momentum conservation.
    % Integrate each segment separately so short moves cannot be skipped.
    W=W*pi/180; segments=size(W,1)-1; dt=T/segments;
    A=leverMatrix(p); m=[p.m0 p.m1 p.m2]; I=[p.I0 p.I1 p.I2];
    K=A'*diag(m)*A;
    opts=odeset('RelTol',1e-9,'AbsTol',1e-11);
    out.t=[]; out.theta=[]; out.q=[];
    theta0=0;
    for j=1:segments
        u=W(j,:); v=W(j+1,:);
        local=linspace(0,dt,n)';
        [ts,th]=ode45(@(t,y) baseRate(t,u,v,dt,K,I),local,theta0,opts);
        f=10*(ts/dt).^3-15*(ts/dt).^4+6*(ts/dt).^5;
        q=u+f*(v-u);
        theta0=th(end);
        take=1:n; if j>1, take=2:n; end
        out.t=[out.t; ts(take)+(j-1)*dt];
        out.theta=[out.theta; th(take)];
        out.q=[out.q; q(take,:)];
    end
    N=numel(out.t);
    out.tip=zeros(N,2); out.fixed=zeros(N,2);
    C=zeros(N,2,3);
    [cStart,~]=positions(0,W(1,:),p,A);
    for k=1:N
        [c,tip]=positions(out.theta(k),out.q(k,:),p,A);
        C(k,:,:)=reshape(c,1,2,3);
        out.tip(k,:)=tip;
        [cf,tf]=positions(0,out.q(k,:),p,A);
        out.fixed(k,:)=tf-cf(:,1)'+cStart(:,1)';
    end
    out.error=sqrt(sum((out.tip-out.fixed).^2,2));
    out.recoil=sqrt(sum((C(:,:,1)-cStart(:,1)').^2,2));
    com=zeros(N,2);
    for i=1:3, com=com+m(i)*C(:,:,i)/sum(m); end
    out.comResidual=max(sqrt(sum(com.^2,2)));
    % Independently check H using finite differences of position and angle.
    h=dt/(n-1);
    phi=[out.theta,out.theta+out.q(:,1),out.theta+sum(out.q,2)];
    Hbody=zeros(N,3);
    for i=1:3
        x=C(:,1,i); y=C(:,2,i);
        vx=gradient(x,h); vy=gradient(y,h); w=gradient(phi(:,i),h);
        Hbody(:,i)=I(i)*w+m(i)*(x.*vy-y.*vx);
    end
    out.hResidual=max(abs(sum(Hbody,2)))/max(max(abs(Hbody(:))),eps);
end
function e=simulateResidual(p,W,T,n)
    r=simulate(p,W,T,n); e=r.hResidual;
end
function A=leverMatrix(p)
    % Each row describes one body centre before removing combined COM.
    R=[0 0 0; p.b p.L1/2 0; p.b p.L1 p.L2/2];
    m=[p.m0 p.m1 p.m2];
    A=R-ones(3,1)*(m*R)/sum(m);
end
function rate=baseRate(t,u,v,T,K,I)
    s=t/T;
    q=u+(v-u)*(10*s^3-15*s^4+6*s^5);
    qd=(v-u)*(30*s^2-60*s^3+30*s^4)/T;
    ang=[0 q(1) sum(q)];
    D=diag(I)+K.*cos(ang'-ang);
    c=sum(D,1);
    rate=-(c(2)*qd(1)+c(3)*sum(qd))/sum(c);
end
function [c,tip]=positions(theta,q,p,A)
    phi=[theta theta+q(1) theta+sum(q)];
    E=[cos(phi);sin(phi)];
    c=E*A';
    tip=(c(:,1)+E*[p.b;p.L1;p.L2])';
end
function drawSystem(theta,q,p,col)
    [c,~]=positions(theta,q,p,leverMatrix(p));
    R=[cos(theta) -sin(theta);sin(theta) cos(theta)];
    box=R*(p.side/2)*[-1 1 1 -1 -1;-1 -1 1 1 -1]+c(:,1);
    plot(box(1,:),box(2,:),'Color',col,'LineWidth',1.5);
    phi=[theta theta+q(1) theta+sum(q)]; E=[cos(phi);sin(phi)];
    shoulder=c(:,1)+p.b*E(:,1);
    elbow=shoulder+p.L1*E(:,2); tip=elbow+p.L2*E(:,3);
    j=[shoulder elbow tip];
    plot(j(1,:),j(2,:),'-o','Color',col,'LineWidth',2);
end

function f=targetObjective(z,limit,target,p,T)
    command=limit.*tanh(z);
    trial=simulate(p,[0 0;command],T,51);
    f=sum((trial.tip(end,:)-target).^2);
end
