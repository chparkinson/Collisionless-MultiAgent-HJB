clear; close all;

%%%%%% fixed seed for results from paper
%%%%%% - note: this works on the first author's 
%%%%%%   desktop computer. The RNG on your 
%%%%%%   machine could be different meaning 
%%%%%%   you won't see exactly identical results
SEED = 250003;
rng(SEED);

%% declare starting and ending point
xs = [0; -1.2; 3*pi/4; 0; 1.2; 7*pi/4];
xf = [0; 1.2; pi/2; 0; -1.2; 3*pi/2];


numCars = length(xs)/3;

%% declare max angular velocity for each car
W = 2*ones(1,length(xs)/3);

%% declare collision radius
d = 0.15;

%% declare time limit and step size
T = 5;
dt = 0.1;
t = 0:dt:T;

%% declare obstacles
xC = [1/2  0 1 -1/2 -1 0 0.25 0.75 -0.25 -0.75; 
     -1/2 -1/2 -1/2  1/2 1/2 1/2 -0.24 -0.24 0.24 0.24];% centers
r = [0.25 0.25 0.25 0.25 0.25 0.25 0.125 0.125 .125 .125]; % radii


%% declare parameters for PDHG
sigma = 1;
tau = 0.24;
kappa = 1;
max_iter = 30000;
gd_rate = 0.1;
tol = 0.005;

%% Solve HJB equation
TIMER = tic;
[u,x,p,howManyIter] = HJBSolveCollabPlanning(xs,xf,W,d,t,xC,r,sigma,tau,kappa,max_iter,gd_rate,tol);
TIMER = toc(TIMER);
fprintf("Converged to within %.4e in %i iterations and %.2f sec \n",tol,howManyIter,TIMER);
 x=fliplr(x);
%% plot results
close all;
figure(111); clf;
S = sin(0:2*pi/100:2*pi);
C = cos(0:2*pi/100:2*pi);
if numCars <= 8
    COLORS = [0.8 0.2 0.8 ;
              0.2 0.8 0.8 ;
              0.2 0.8 0.2 ;
              0.8 0.8 0.2 ;
              0.8 0.2 0.2 ;
              0.2 0.2 0.2 ;
              0.2 0.2 0.8 ;
              0.8 0.8 0.8];
else
    COLORS = 0.5+0.5*rand(length(xs)/3,3);
    for i = 1:length(xs)/3
        l = randi(3);
        COLORS(i,l) = COLORS(i,l)-0.5;
    end
end


count = 1;

%% FOR ANIMATION UNCOMMENT THIS
for j = 1:2:length(t)
    clf; hold on;
    for m = 1:length(r)
        fill(xC(1,m)+r(m)*C,xC(2,m)+r(m)*S,'k','edgecolor','none');
    end
    for i = 1:round(length(xf)/3)
        plot(xs(3*i-2),xs(3*i-1),'Marker','.','Color',COLORS(i,:),'MarkerSize',25);
        plot(xf(3*i-2),xf(3*i-1),'Marker','*','Color',COLORS(i,:),'MarkerSize',10);
        plot(x(3*i-2,1:j),x(3*i-1,1:j),'color',COLORS(i,:),'linewidth',2);
        plot(x(3*i-2,j)+d*C/2,x(3*i-1,j)+d*S/2,'-','linewidth',2,'color',[0.6 0.6 0.6]);
        plot(x(3*i-2,j)+d*C/2,x(3*i-1,j)+d*S/2,'-','linewidth',2,'color',[0.6 0.6 0.6]);
    end
    for i = 1:round(length(xs)/3)
        drawCar(x(3*i-2,j),x(3*i-1,j),0.07,0.04,x(3*i,j),COLORS(i,:),1);
    end
    TIT=title(sprintf("$t = %.2f$",t(j)));
    TIT.Interpreter = 'latex'; TIT.FontSize = 15;
    axis([-1.4 1.4 -1.4 1.4]);

    %%% IF YOU WANT TO PRINT PICTURES UNCOMMENT THESE TWO LINES
    % NAME = sprintf('ex4-%i',count);
    % print(NAME,'-dpng');

    count = count+1;
    pause(0.1);
end
   
%% FOR PLOT FROM PAPER UNCOMMENT THIS
%%% NOTE: you may not see the exact same picture depending on how your 
%%%       computer / matlab version handle random number generation
%     clf; hold on;
%     for m = 1:length(r)
%         fill(xC(1,m)+r(m)*C,xC(2,m)+r(m)*S,'k','edgecolor','none');
%     end
%     for i = 1:round(length(xf)/3)
%         plot(x(3*i-2,:),x(3*i-1,:),'color',COLORS(i,:),'linewidth',2);
%     end
% 
% for j = [6 20 30 38]
%     for i = 1:round(length(xs)/3)
%         if j==20
%         plot(x(3*i-2,j)+d*C/2,x(3*i-1,j)+d*S/2,'-','linewidth',2,'color',[0.6 0.6 0.6]);
%         plot(x(3*i-2,j)+d*C/2,x(3*i-1,j)+d*S/2,'-','linewidth',2,'color',[0.6 0.6 0.6]);
%         end
%         drawCar(x(3*i-2,j),x(3*i-1,j),0.07,0.04,x(3*i,j),COLORS(i,:),1);
%     end
% end
% 
% TT = text(-0.2,1.2,'$4$','FontSize',20,'Interpreter','latex','Color',[0.8 0.2 0.8]);
% TT = text(0.4,0.5,'$3$','FontSize',20,'Interpreter','latex','Color',[0.8 0.2 0.8]);
% TT = text(-0.35,0,'$2$','FontSize',20,'Interpreter','latex','Color',[0.8 0.2 0.8]);
% TT = text(-0.4,-0.9,'$1$','FontSize',20,'Interpreter','latex','Color',[0.8 0.2 0.8]);
% TT = text(0.1,-1.2,'$4$','FontSize',20,'Interpreter','latex','Color',[0.2 0.8 0.8]);
% TT = text(-0.52,-0.55,'$3$','FontSize',20,'Interpreter','latex','Color',[0.2 0.8 0.8]);
% TT = text(0.15,-.05,'$2$','FontSize',20,'Interpreter','latex','Color',[0.2 0.8 0.8]);
% TT = text(0.35,0.9,'$1$','FontSize',20,'Interpreter','latex','Color',[0.2 0.8 0.8]);
% 
% axis off; 
% % print('ex0','-dpng');
% 
