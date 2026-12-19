function plot_legs(p,dest)
fig=figure('Visible','off','Position',[20 20 1210 530]);
clean=onCleanup(@() close(fig));
theme(fig,'light');
layout=tiledlayout(fig,1,3,'Padding','compact','TileSpacing','compact');
title(layout,'五连杆侧视  |  车头向左 · 轮轴位于髋轴中点正下方','FontSize',16);
subtitle(layout,'单位 mm    /    肘部向外    /    圆周表示轮胎的侧面投影，未计横向错层','FontSize',11);
e=p.raw.links(5)/2;
r=p.R*1000;
for d=p.raw.leg
    [~,v]=leg_model(p,d/1000);
    nexttile; hold on;
    axis equal; xlim([-170 170]); ylim([-10 362]);
    ang=linspace(0,2*pi,181);
    fill(r*cos(ang),r+r*sin(ang),[.92 .95 .97],'EdgeColor',[.42 .56 .66],'LineWidth',2);
    x=[-e v(3) 0 -v(3) e]; y=r+[d d-v(4) 0 d-v(4) d];
    plot([-e e],r+[d d],'-','Color',[.25 .38 .51],'LineWidth',5);
    plot([0 0],[r r+d],'--','Color',[.9 .34 .07],'LineWidth',1.7);
    plot(x,y,'-o','Color',[.02 .46 .42],'LineWidth',3,'MarkerFaceColor','white','MarkerSize',8);
    text(x+[-7 -15 0 15 7],y+[17 13 -20 13 17],{'A','B','C','D','E'},'HorizontalAlignment','center','FontWeight','bold');
    text(0,r+d+16,'O','HorizontalAlignment','center');
    yline(0,'k-'); grid on; title(sprintf('OC = %d mm',d));
    xlabel(sprintf('肘轴中心距 %.1f mm',-2*v(3)));
end
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(dest,'geometry.png'),'Resolution',120);
end
