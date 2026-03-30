function [u,x,p,howManyIter] = SolveHJB(x0,xf,t,xC,r,sig,tau,theta,max_iter,tol,gd_steps,gd_rate)

if nargin < 4
    xC = []; r = [];
    sig = 1;
    tau = 0.2;
    theta = 1;
    max_iter = 10000;
    tol = 1e-3;
    gd_steps = 1;
    gd_rate = 0.2;
end

% initialize
howManyIter = max_iter;
dt = t(2)-t(1);
dim = length(x0);
N = length(t)-1;
numVehicles = round(dim/12);
x = zeros(dim,N+1);
for i = 1:numVehicles
    l = (12*(i-1)+1):12*i;
    x(l,1:round(N/2)) = xf(l) + 0.1*(2*rand(12,round(N/2))-1);
    x(l,round(N/2)+1:N+1) = x0(l) + 0.1*(2*rand(12,N-round(N/2)+1)-1);
end
x(:,1) = xf;
x(:,N+1) = x0;
z=x;
p = 0.1*randn(dim,N+1);

%obstacle parameters
aO = 50;

%approx indicator function of final point
a = 10;
chi = @(X) 1 - exp(-a*norm(X-xf,2)^2);
chix = @(X) 2*a*(X-xf)*exp(-a*norm(X-xf,2)^2);

%collision parameters
E = 10; d = 0.03;

%gravity
g = 0.1;

%begin iteration
for k = 1:max_iter
    % store previous iterates
    x_old = x; p_old = p;


    % hamiltonians and obstacle / collision functions
    O = ones(numVehicles,N+1);
    gO = zeros(dim,N+1);
    H = zeros(numVehicles,N+1);
    gH = zeros(dim,N+1);
    V = ones(1,N+1);
    gV = zeros(dim,N+1);

    % minimization over p vectors and resolution of obstacles
    for j = 2:N+1

        %resolve collision function
        V(j) = 1; gV(:,j) = zeros(dim,1); 
        for i = 1:numVehicles
            for l = i+1:numVehicles
                gVil = zeros(dim,1);
                indI = 12*(i-1)+(1:3); indL = 12*(l-1)+(1:3);
                VEC = x(indI,j)-x(indL,j);
                gVil(indI) =  E*sech(E*(norm(VEC)^2-d^2))^2*VEC;
                gVil(indL) = -E*sech(E*(norm(VEC)^2-d^2))^2*VEC;
                gV(:,j) = gV(:,j) + 2*gVil/(1+tanh(E*(norm(VEC)^2-d^2)));
                V(j) = 0.5*V(j)*(1+tanh(E*(norm(VEC)^2-d^2)));
            end
        end
        gV(:,j) = V(j)*gV(:,j);

        for i = 1:numVehicles
            % resolve obstacles
            if isempty(r)
                O(i,j) = 1;
                gO((12*(i-1)+1):12*i,j) = zeros(12,1);
            else
                ind1 = 12*(i-1)+1; ind2 = 12*(i-1)+2;
                [D,m] = min((x(ind1,j)-xC(1,:)).^2 + (x(ind2,j)-xC(2,:)).^2-r.^2);
                O(i,j) = 1/2 + (1/2)*tanh(aO*D);
                gO(ind1:ind2,j) = aO*sech(aO*D)^2*(x(ind1:ind2,j)-xC(1:2,m));
            end

            %%%%%%%%%%%%% p_i at time j %%%%%%%%%%%%%%%%
            lam = dt*sig*chi(x(:,j))*O(i,j)*V(j);
            I=12*(i-1); % access the Ith drone
            b = p(I+(1:12),j) + sig*(z(I+(1:12),j)-z(I+(1:12),j-1));
            b(9) = b(9) - g*lam;
            xi = [cos(x(I+4,j))*sin(x(I+5,j))*cos(x(I+6,j)) + sin(x(I+4,j))*sin(x(I+6,j));
                sin(x(I+4,j))*sin(x(I+5,j))*cos(x(I+6,j)) - cos(x(I+4,j))*sin(x(I+6,j));
                cos(x(I+5,j))*cos(x(I+6,j))];
            p(I+(1:6),j) = b(1:6) + lam*x(I+(7:12),j);
            p(I+(7:9),j) = b(7:9) - min(1,lam/abs(xi'*b(7:9)))*(xi'*b(7:9))*xi;
            p(I+10,j)  = max(1-lam/abs(b(10)),0)*b(10);
            p(I+11,j)  = max(1-lam/abs(b(11)),0)*b(11);
            p(I+12,j)  = max(1-lam/abs(b(12)),0)*b(12);


            % build ith hamiltonian and x_i gradient of hamiltonian
            %%%%%%%%%% H_i at time j %%%%%%%%%%%%%%
            H(i,j) = -x(I+(7:12),j)'*p(I+(1:6),j) + abs(xi'*p(I+(7:9),j)) + g*p(I+9,j) + sum(abs(p(I+(10:12),j)));
            gH(I+(1:12),j) = zeros(12,1);
            xi_phi = [-cos(x(I+4,j))*sin(x(I+5,j))*sin(x(I+6,j)) + sin(x(I+4,j))*cos(x(I+6,j));
                -sin(x(I+4,j))*sin(x(I+5,j))*sin(x(I+6,j)) - cos(x(I+4,j))*cos(x(I+6,j));
                -cos(x(I+5,j))*sin(x(I+6,j))];
            gxidotp = [-xi(2)*p(I+7,j)+xi(1)*p(I+8,j); (cos(x(I+4,j))*p(I+7,j)+sin(x(I+4,j))*p(I+8,j))*xi(3)-sin(x(I+5,j))*cos(x(I+6,j))*p(I+9,j);...
                xi_phi'*p(I+(7:9),j)];
            gH(I+(4:6),j) = sign(xi'*p(I+(7:9),j))*gxidotp;
            gH(I+(7:12),j) = -p(I+(1:6),j);
        end



    end

    % minimization over x vectors
    x(:,1) = xf;
    for j = 2:N
        w = x(:,j) - tau*(p(:,j) - p(:,j+1));
        S = sum(O(:,j).*H(:,j));
        gS = zeros(dim,1);
        for i = 1:numVehicles
            gS((12*(i-1)+1):12*i) = O(i,j)*gH((12*(i-1)+1):12*i,j)+H(i,j)*gO((12*(i-1)+1):12*i,j);
        end
        
        for l = 1:gd_steps
            x(:,j) = x(:,j) - gd_rate*(-dt*(chix(x(:,j))*(V(j)*S-1) + chi(x(:,j))*(V(j)*gS+S*gV(:,j))) + (1/tau)*(x(:,j)-w));
        end
    end
    x(:,N+1) = x0;

    %relaxation
    z = x + theta*(x-x_old);

    % convergence check
    change = max(max(max(abs(x-x_old))),max(max(abs(p-p_old))));
    if change < tol
        howManyIter = k;
        break;
    end

    % print progress, modify paramters every 1000 iters
    if mod(k,1000) == 0
        fprintf('Completed iteration %i. Change = %.4e\n',k,change);
        if k >= 2000
            gd_rate = (1/2)*gd_rate;
            a = min(1000,a+50);
            E = min(1000,E+50);
            chi = @(X) 1 - exp(-a*norm(X-xf,2)^2);
            chix = @(X) 2*a*(X-xf)*exp(-a*norm(X-xf,2)^2);
        end
    end

end

u = 0;
for j = 2:N+1
    u = u + (x(:,j)-x(:,j-1))'*p(:,j)-dt*chi(x(:,j))*(V(j)*sum(O(:,j).*H(:,j))-1);
end

if howManyIter < max_iter
    fprintf('Converged to tolerance %.2e after iteration %i\n',tol,howManyIter);
else
    fprintf('Failed to converge in %i iterations\n',max_iter);
end


end

