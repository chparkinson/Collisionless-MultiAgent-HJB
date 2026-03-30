function [RecompInds] = plotPath(u,x,xPath,dt,xCO,rO,dInds,dTimes,d,x0,xf,numCars,COLORS,PRINT,PRINTNAME)

%%% Helper function that plots the results from the driver

if nargin <= 13
    PRINT = 0;
    PRINTNAME = [];
end


RecompInds = [];

figure(223);
circX = cos(0:2*pi/100:2*pi);
circY = sin(0:2*pi/100:2*pi);
endTime = max(dTimes)+u(end);
l=1;
pnum=1;
for n = 1:1:size(xPath,2)
    clf;hold on;
    axis([-1.25 1.25 -1.25 1.25]);
    for m = 1:size(xCO,2)
        COLOR = [0.7 0.7 0.7];
        DISC = find(dInds == m);
        if ~isempty(DISC)
            if (n-1)*dt>=dTimes(DISC)
                COLOR = [0 0 0];
            end
        end
        fill(xCO(1,m)+rO(m)*circX,xCO(2,m)+rO(m)*circY,COLOR,'edgecolor','none');
    end
    for i = 1:numCars
        COL = COLORS(i,:);
        plot(xPath(3*i-2,n)+d*circX,xPath(3*i-1,n)+d*circY,'color',[0.5 0.5 0.5],'linewidth',1.5);
        plot(x{l}(3*i-2,:),x{l}(3*i-1,:),'--','linewidth',2,'color',COL);
        plot(xPath(3*i-2,1:n),xPath(3*i-1,1:n),'color',COL,'linewidth',2);
        plot(xf(3*i-2),xf(3*i-1),'*','color',COL,'markersize',20);
        plot(xPath(3*i-2,1),xPath(3*i-1,1),'.','color',COL,'markersize',20);
    end
    for i = 1:numCars
        COL = COLORS(i,:);
        drawCar(xPath(3*i-2,n),xPath(3*i-1,n),0.07,0.04,xPath(3*i,n),COL,1);
    end
    axis off;
    if any(abs(dTimes-(n-1)*dt)<dt/3)
        %         T = title(sprintf('$t=%.2f$\n Discovered Obstacle - Recomputing Path',(n-1)*dt)); T.FontSize = 16; T.Interpreter = 'latex';
        RecompInds(end+1) = n-1;
        pause(2);
        l=l+1;
        %         T = title(sprintf('$t=%.2f$\n New Path Computed',(n-1)*dt)); T.FontSize = 16; T.Interpreter = 'latex';
        %         set(P,'Visible','off');
        %         plot(x{l}(1,:),x{l}(2,:),'--','linewidth',2,'color','m');
        %         pause(1);
    end
    if (n-1)*dt>=endTime
        %         T = title(sprintf('$t=%.2f$\n Arrived at time $t^* \\approx %.2f$',(n-1)*dt,endTime)); T.FontSize = 16; T.Interpreter = 'latex';
    end
    
    %%%% FOR INTERMEDIATE PICS FROM PAPER
    % if n-1== 3 || n-1 == 15 || n-1 == 8
    %     print(sprintf('ex1%i',pnum),'-dpng');
    %     pnum = pnum +1;
    % end

    if PRINT
        % print images
        NAME = sprintf('%s%i',PRINTNAME,n-1);
        print(NAME,'-dpng');
    else
        pause(0.2);
    end
end

end

