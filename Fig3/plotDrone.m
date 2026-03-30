function [AAA] = plotDrone(X,scale,COLOR)
%PLOTDRONE Summary of this function goes here
%   Detailed explanation goes here
if nargin < 2
    scale = 1;
    COLOR = 'b';
elseif nargin < 3
    COLOR = 'b';
end

while length(COLOR)<4
    COLOR = [COLOR,COLOR];
end

x = X(1);
y = X(2); 
z = X(3);
roll = X(4);
pitch = X(5); 
yaw = X(6);
%% Define design parameters
D2R = pi/180;
R2D = 180/pi;
b   = 0.5*scale;   % the length of total square cover by whole body of quadcopter in meter
a   = scale*b/3;   % the legth of small square base of quadcopter(b/4)
H   = scale*0.06;  % hight of drone in Z direction (4cm)
H_m = scale*(H+H/2); % hight of motor in z direction (5 cm)
r_p = scale*b/2;   % radius of propeller
%% Conversions
ro = 45*D2R;                   % angle by which rotate the base of quadcopter
Ri = [cos(ro) -sin(ro) 0;
      sin(ro) cos(ro)  0;
       0       0       1];     % rotation matrix to rotate the coordinates of base 
base_co = [-a/2  a/2 a/2 -a/2; % Coordinates of Base 
                   -a/2 -a/2 a/2 a/2;
                    0    0   0   0];
base = Ri*base_co;             % rotate base Coordinates by 45 degree 

to = linspace(0, 2*pi);
xp = r_p*cos(to);
yp = r_p*sin(to);
zp = zeros(1,length(to));

%% Design Different parts
% design the base square
 drone(1) = patch([base(1,:)],[base(2,:)],[base(3,:)],'k');
 drone(2) = patch([base(1,:)],[base(2,:)],[base(3,:)+H],'k');
 alpha(drone(1:2),0.7);
% design 2 parpendiculer legs of quadcopter 
 [xcylinder, ycylinder, zcylinder] = cylinder([H/2 H/2]);
 drone(3) =  surface(b*zcylinder-b/2,ycylinder,xcylinder+H/2,'facecolor','k',EdgeColor='none');
 drone(4) =  surface(ycylinder,b*zcylinder-b/2,xcylinder+H/2,'facecolor','k',EdgeColor='none') ; 
 alpha(drone(3:4),0.6);
% design 4 cylindrical motors 
 drone(5) = surface(xcylinder+b/2,ycylinder,H_m*zcylinder+H/2,'facecolor','k',EdgeColor='none');
 drone(6) = surface(xcylinder-b/2,ycylinder,H_m*zcylinder+H/2,'facecolor','k',EdgeColor='none');
 drone(7) = surface(xcylinder,ycylinder+b/2,H_m*zcylinder+H/2,'facecolor','k',EdgeColor='none');
 drone(8) = surface(xcylinder,ycylinder-b/2,H_m*zcylinder+H/2,'facecolor','k',EdgeColor='none');
 alpha(drone(5:8),0.7);
% design 4 propellers
 drone(9)  = patch(xp+b/2,yp,zp+(H_m+H/2),COLOR(1),'LineWidth',0.5);
 drone(10) = patch(xp-b/2,yp,zp+(H_m+H/2),COLOR(2),'LineWidth',0.5);
 drone(11) = patch(xp,yp+b/2,zp+(H_m+H/2),COLOR(3),'LineWidth',0.5);
 drone(12) = patch(xp,yp-b/2,zp+(H_m+H/2),COLOR(4),'LineWidth',0.5);
 alpha(drone(9:12),0.6);
 
 h = hgtransform; 
 for i = 1:12
       set(drone(i),'Parent',h);
 end
  % plot3(x,y,z, 'b:','LineWidth',1.5);
   
     translation = makehgtform('translate',...
                               [x y z]);
     %set(combinedobject, 'matrix',translation);
     rotation1 = makehgtform('xrotate',roll);
     rotation2 = makehgtform('yrotate',pitch);
     rotation3 = makehgtform('zrotate',yaw);
     %scaling = makehgtform('scale',1-i/20);
     set(h,'matrix',...
          translation*rotation3*rotation2*rotation1);
      
      %movieVector(i) =  getframe(fig1);
        %delete(b);
     % drawnow;

AAA=0;
end

