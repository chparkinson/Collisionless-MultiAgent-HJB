clear; clc; close all;
%%%%%% fixed seed for results from paper
%%%%%% - note: this works on the first author's 
%%%%%%   desktop computer. The RNG on your 
%%%%%%   machine could be different meaning 
%%%%%%   you won't see exactly identical results
SEED = 13131;
rng(SEED);

% spatial point you are solving at
X0{1} = [    1;  -1;   0;     0;0;0;0;0;0;0;0;0];
Xf{1} = [ -1/3;   1;   1;     0;pi/8;pi;0;0;0;0;0;0];
X0{2} = [  1/3;  -1;   0;     0;0;0;0;0;0;0;0;0];
Xf{2} = [   -1;   1;   1;     pi/4;0;pi/4;0;0;0;0;0;0];
X0{3} = [   -1;  -1;   0;     0;0;0;0;0;0;0;0;0];
Xf{3} = [  1/3;   1;   1;     0;pi;pi/2;0;0;0;0;0;0];
X0{4} = [ -1/3;  -1;   0;     0;0;0;0;0;0;0;0;0];
Xf{4} = [    1;   1;   1;     0;0;0;0;0;0;0;0;0];

x0 = [];
xf = [];
for i = 1:length(Xf)
    x0 = [x0;X0{i}];
    xf = [xf;Xf{i}];
end

% obstacles (as coded these are cylinders in 3d, infinite in z-direction)
r= [0.2 0.2 0.2];
xC=[-2/3 0 2/3 ;   % use format xC = [xCoords
    0 0 0];        %                  yCoords];



% time you are solving at, and how many steps
T = 6; dt = 0.1;
t = 0:dt:T;

% set parameters
sig = 1; tau = 0.24/sig; theta = 1; max_iter = 30000; tol = 5e-3;
gd_steps = 1; gd_rate = 0.2;

% solve equation
timer = tic;
[u,x,p,howManyIter] = SolveHJB(x0,xf,t,xC,r,sig,tau,theta,max_iter,tol,gd_steps,gd_rate);
TIME = toc(timer);
fprintf('Finished in %.2f seconds.\n',TIME);

%% plot results

figure(100);clf;hold on;
COLOR = 'brgm';
axis([-0.5 1.5 -0.5 1.5 -0.5 1.5]); view([50,50]);
l=1;
for j = round(linspace(length(t),1,31))
%for j = 1
% for j = fliplr([7 20 33 47 61])
    clf; hold on;
    camlight; lighting phong;
    for m = 1:length(r)
        [X,Y,Z] = cylinder(r(m),40);
        surf(X+xC(1,m),Y+xC(2,m),20*Z-10,'EdgeColor','none','LineWidth',0.5,'FaceColor',[1 1 0]);
    end
    for i = 1:length(Xf)
        I = 12*(i-1);
        if COLOR(i)=='g'
            plot3(x(I+1,j:end),x(I+2,j:end),x(I+3,j:end),'color',[0 0.7 0],'LineWidth',1.5);
            plotDrone(x(I+(1:12),j),0.4,COLOR(i));
        else
            plot3(x(I+1,j:end),x(I+2,j:end),x(I+3,j:end),'color',COLOR(i),'LineWidth',1.5);
            plotDrone(x(I+(1:12),j),0.4,COLOR(i));
        end
    end
    T=title(sprintf('$t=%.1f$',t(end-j+1))); T.Interpreter = 'latex'; T.FontSize = 15;
    xlabel('x'); ylabel('y');
    axis([-1.25 1.25 -1.25 1.25 -0.4 2.2]); view([50,50]);
    axis off;
    pause(0.1);
    % print(sprintf('ex2%i',l),'-dpng'); l = l+1;
end
