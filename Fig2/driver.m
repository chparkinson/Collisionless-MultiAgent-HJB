clear; close all;

%%%%%% fixed seed for results from paper
%%%%%% - note: this works on the first author's 
%%%%%%   desktop computer. The RNG on your 
%%%%%%   machine could be different meaning 
%%%%%%   you won't see exactly identical results
SEED = 999;
rng(SEED);

%% declare starting and ending points
load theta.mat; % load random angles from file
numCars = 6;
xs = zeros(3*numCars,1); xf = zeros(3*numCars,1);
for i = 1:numCars
    xs(3*i-2) = cos(2*pi*(i-1)/numCars);
    xs(3*i-1) = sin(2*pi*(i-1)/numCars);
    xs(3*i) = thetas(i);
    xf(3*i-2) = cos(2*pi*(i-1)/numCars + pi);
    xf(3*i-1) = sin(2*pi*(i-1)/numCars + pi);
    xf(3*i) = thetaf(i);
end
numCars = length(xs)/3;

%% declare max angular velocity for each car
W = 2*ones(1,length(xs)/3);

%% declare collision radius
d = 0.1;

%% declare time limit and step size
T = 4;
dt = 0.1;
t = 0:dt:T;

%% declare obstacles
[xC, r] = generateDisjointCircles(-0.5, 0.5, -0.5, 0.5, 0.15, 0.25, 0.15, 3);
xCO = xC; rO = r;
xCD = []; rD = [];

%% declare parameters for PDHG
sigma = 1;
tau = 0.24;
kappa = 1;
max_iter = 30000;
gd_rate = 0.1;
tol = 0.005;

%% Solve HJB equation
xPath = xs;
dTimes = [];
dInds = [];
m = 2;
end_of_path_tol = 1e-2;
obs_tol = 0.15;
x = cell(1,1);
l = 1;
TIMER = tic;
compTimes = [];
while (norm(xPath(:,end)-xf,2) > end_of_path_tol)
    % solve equation with knowledge of current obstacles
    timer = tic;
    [u(l),x{l},p,howManyIter] = HJBSolveCollabPlanning(xs,xf,W,d,t,xCD,rD,sigma,tau,kappa,max_iter,gd_rate,tol);
    compTimes(l)=toc(timer);
    fprintf('Resolved path %i in %.2f seconds.\n',l,compTimes(l));

    % follow the path for a bit, stop and recompute when you find new obstacles
    for j = size(x{l},2)-1:-1:1
        xPath(:,m) = x{l}(:,j);
        if ~isempty(rO)
            D = 100; e = 100; whichCar = 100;
            for i=1:numCars
                [D_temp,e_temp] = min(sqrt((x{l}(3*i-2,j)-xC(1,:)).^2 + (x{l}(3*i-1,j)-xC(2,:)).^2)-r);
                if D_temp < D
                    D = D_temp; e = e_temp; whichCar = i;
                end
            end
            if D < obs_tol
                for g = 1:size(xCO,2)
                    if isequal(xCO(:,g),xC(:,e))
                        break;
                    end
                end
                dInds(end+1) = g;
                dTimes(end+1) = (m-1)*dt;
                xCD(:,end+1) = xC(:,e);
                rD(:,end+1) = r(e);
                xC(:,e)=[]; r(e) = [];
                xs = x{l}(:,j);
                l = l+1;
                fprintf('Car %i discovered an obstacle (%i / %i) at time %.2f. Re-computing path.\n',whichCar,length(dInds),length(rO),dTimes(end));
                m=m+1;
                break;
            end
        end
        m=m+1;
        if norm(xPath(:,end)-xf,2)<= end_of_path_tol
            break;
        end
    end

end
TIMER = toc(TIMER);
fprintf("Total computation time: %.2f sec \n",TIMER);
%% plot results
close all;
% figure(111); clf;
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

%%% all the heavly lifting for hte plotting is done in this function
plotPath(u,x,xPath,dt,xCO,rO,dInds,dTimes,d,xs,xf,numCars,COLORS);
