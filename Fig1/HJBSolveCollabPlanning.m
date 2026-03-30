function [u,x,p,howManyIter] = HJBSolveCollabPlanning(xs,xf,W,d,t,xC,r,sigma,tau,kappa,max_iter,gd_rate,tol)
%HJBSOLVECOLLABPLANNING Summary of this function goes here
%   Detailed explanation goes here

%%% Large parameters for indicator function of final point, obstacle
%%% function and collision function
A = 10;
B = 100;
C = 100;
chi = @(x) 1-exp(-A*norm(x-xf)^2);
chix= @(x) 2*A*exp(-A*norm(x-xf)^2)*(x-xf);

%initialize 
dt = t(2)-t(1);
dim = length(xs);
N = length(t)-1;
numVehicles = round(dim/3);
x = zeros(dim,N+1);
for i = 1:numVehicles
    l = (3*(i-1)+1):3*i;
    x(l,1:round(N/2)) = xf(l) + 0.1*(2*rand(3,round(N/2))-1);
    x(l,round(N/2)+1:N+1) = xs(l) + 0.1*(2*rand(3,N-round(N/2)+1)-1);
end
x(:,1) = xf;
x(:,N+1) = xs;
z=x;
p = 0.0*(2*rand(dim,N+1)-1);

%%% O = obstacle function
%%% V = collision function
O = ones(numVehicles,N+1);
gO = zeros(2,numVehicles,N+1);
V = ones(1,N+1);
gV = zeros(3*numVehicles,N+1);

%%% spatial indices for vehicles
xyINDS = setdiff(1:dim,3*(1:numVehicles));

k =1;
while k <=max_iter
    
    % store old values
    xold = x; pold = p;

    % declare hamiltonians
    H = zeros(numVehicles,N+1);


    % loop which resolvs p(:,j)
    for j = 2:N+1
    
        % compute collision function and its gradient
        % this was derived using logarithmic differentiation
        V(j) = 1; gV(:,j) = zeros(3*numVehicles,1); 
        for i = 1:numVehicles
            for l = i+1:numVehicles
                gVil = zeros(3*numVehicles,1);
                gVil((3*i-2):(3*i-1)) = C*sech(C*(norm(x((3*i-2):(3*i-1),j)-x((3*l-2):(3*l-1),j))^2-d^2))^2*(x((3*i-2):(3*i-1),j)-x((3*l-2):(3*l-1),j));
                gVil((3*l-2):(3*l-1)) = C*sech(C*(norm(x((3*i-2):(3*i-1),j)-x((3*l-2):(3*l-1),j))^2-d^2))^2*(x((3*l-2):(3*l-1),j)-x((3*i-2):(3*i-1),j));
                gV(:,j) = gV(:,j) + gVil/(1/2 + (1/2)*tanh(C*(norm(x((3*i-2):(3*i-1),j)-x((3*l-2):(3*l-1),j))^2-d^2)));

                V(j) = V(j)*(1/2 + (1/2)*tanh(C*(norm(x((3*i-2):(3*i-1),j)-x((3*l-2):(3*l-1),j))^2-d^2)));
            end
        end
        gV(:,j) = V(j)*gV(:,j);

        b = p(:,j) + sigma*(z(:,j)-z(:,j-1));
    
        for i = 1:numVehicles
            %compute obstacle functions and their gradients
            if isempty(r)
                O(i,j) = 1;
                gO(:,i,j) = [0;0];
            else
                [D,m] = min((x(3*i-2,j)-xC(1,:)).^2 + (x(3*i-1,j)-xC(2,:)).^2-r.^2);
                O(i,j) = 1/2 + (1/2)*tanh(B*D);
                gO(:,i,j) = B*sech(B*D)^2*(x((3*i-2):(3*i-1),j)-xC(:,m));
            end


            % update p
            inds = xyINDS((2*(i-1)+1):2*i);
            g = [cos(x(3*i,j));sin(x(3*i,j))];
            p(inds,j) = (max(0,1-dt*sigma*O(i,j)*chi(x(:,j))*V(j)/abs(g'*b(inds)))-1)*(g'*b(inds))*g + b(inds);
            p(3*i,j) = max(0,1-dt*sigma*W(i)*O(i,j)*chi(x(:,j))*V(j)/abs(b(3*i)))*b(3*i);

            % compute ith hamiltonian at time step j
            H(i,j) = abs(g'*p(inds,j))+W(i)*abs(p(3*i,j));
        end
    end

    % compute x(:,j) via gradient descent. All agents are stacked into one
    % vector for this step
    for j = 2:N
        w = x(:,j) - tau*(p(:,j) - p(:,j+1));
        S = sum(O(:,j).*H(:,j));
        gradS = [];
        for i = 1:numVehicles
            g = [cos(x(3*i,j));sin(x(3*i,j))];
            dg = [-sin(x(3*i,j));cos(x(3*i,j))];
            gradS = [gradS;H(i,j)*gO(:,i,j);O(i,j)*sign(g'*p((3*i-2):(3*i-1),j))*(dg'*p((3*i-2):(3*i-1),j))];
        end

        x(:,j) = x(:,j) - gd_rate*(-dt*(chix(x(:,j))*(V(j)*S-1) + chi(x(:,j))*(V(j)*gradS+S*gV(:,j))) + (1/tau)*(x(:,j)-w));

    end
    
    %compute z
    z = x + kappa*(x-xold);

    % compute change from previous iteration
    change = max(max(max(abs(x-xold))),max(max(abs(p-pold))));

    % print progress every 1000 steps. Also decrease grad descent rate and 
    % increase the paramater A 
    if mod(k,1000)==0
        fprintf("Iteration %i complete. Change = %.4e\n",k,change);
        if k >=1000
            gd_rate = 0.5*gd_rate;
            A = min(1000,A+50);
            chi = @(x) 1-exp(-A*norm(x-xf)^2);
            chix= @(x) 2*A*exp(-A*norm(x-xf)^2)*(x-xf);
        end
    end


    % check for convergence
    k=k+1;
    if change < tol && k>=4000
        break;
    end



end
howManyIter = k-1;
u=0;


end

