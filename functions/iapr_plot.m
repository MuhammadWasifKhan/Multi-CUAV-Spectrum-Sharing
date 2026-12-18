function iapr_plot(tag,x,rate,ylab,xlab,resultDir,scene,Q,aux)
% Common journal formatting: Times New Roman 16, legend 14, 620x470,
% axes [0.13 0.13 0.84 0.72], line 2, markers 7, 600dpi PNG/EPS.
fig=figure('Color','w','Position',[100 100 620 470]);
ax=axes('Parent',fig,'Units','normalized','Position',[0.13 0.13 0.84 0.72]);
if strcmp(tag,'08_Trajectories')
    hold(ax,'on');
    colors=lines(size(Q,1));
    for u=1:size(Q,1)
        xy=squeeze(Q(u,:,:));
        plot(ax,xy(:,1),xy(:,2),'-o','Color',colors(u,:),...
            'LineWidth',2,'MarkerSize',3,'DisplayName',sprintf('C-UAV %d',u));
        plot(ax,xy(1,1),xy(1,2),'p','MarkerSize',9,'Color',colors(u,:),...
            'MarkerFaceColor',colors(u,:),'HandleVisibility','off');
    end
    plot(ax,scene.WS(:,1),scene.WS(:,2),'ks','MarkerSize',6,...
        'DisplayName','SUs');
    plot(ax,scene.WP(:,1),scene.WP(:,2),'cd','MarkerSize',7,...
        'DisplayName','PUs');
    plot(ax,scene.WW(:,1),scene.WW(:,2),'g^','MarkerSize',7,...
        'DisplayName','WUs');
    xlabel(ax,'x (m)','FontName','Times New Roman','FontSize',16);
    ylabel(ax,'y (m)','FontName','Times New Roman','FontSize',16);
    xlim(ax,[0 1000]);ylim(ax,[0 1000]);axis(ax,'equal');
    title(ax,'Optimized C-UAV trajectories','FontName','Times New Roman','FontSize',16);
else
    plot(ax,x,rate,'-o','LineWidth',2,'MarkerSize',7,'MarkerFaceColor','w',...
        'Color',[0 0.4470 0.7410]);
    set(ax,'XTick',x);
    if numel(x)>1,xlim(ax,[min(x) max(x)]);end
    xlabel(ax,xlab,'FontName','Times New Roman','FontSize',16);
    ylabel(ax,ylab,'FontName','Times New Roman','FontSize',16);
end
set(ax,'FontName','Times New Roman','FontSize',16,'FontWeight','normal',...
    'LineWidth',1,'GridLineStyle',':','GridAlpha',0.22);
grid(ax,'on');box(ax,'on');
if strcmp(tag,'08_Trajectories')
    lg=legend(ax,'Location','best','Box','on');
else
    lg=legend(ax,{'Proposed (IAPR)'},'Location','best','Box','on');
end
set(lg,'FontName','Times New Roman','FontSize',14);
figDir=fullfile(resultDir,'figures');
if ~exist(figDir,'dir'),mkdir(figDir);end
out=fullfile(figDir,tag);
if exist('exportgraphics','file')==2
    exportgraphics(fig,[out '.png'],'Resolution',600);
else
    print(fig,[out '.png'],'-dpng','-r600');
end
print(fig,[out '.eps'],'-depsc','-r600');
if nargin>8 && isfield(aux,'saveFigure') && ~aux.saveFigure
    close(fig);
end
end
