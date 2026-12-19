function plot_balance(out,metrics,dest)
fig=figure('Visible','off','Color','w','Position',[30 30 1100 670]);
clean=onCleanup(@() close(fig));
theme(fig,'light');
t=out.t;
layout=tiledlayout(fig,2,2,'Padding','compact','TileSpacing','loose');
title(layout,'轮腿平衡仿真    |    120 mm 站姿 · 机身初始倾角 5°','FontSize',17);
subtitle(layout,'固定腿长平面模型    /    2 ms 采样    /    左右对称    /    理想无滑动','FontSize',11);
nexttile; plot(t,rad2deg(out.X(:,[5 1])),'LineWidth',1.9); xlim([0 1.5]); ylim([-1.5 5.5]);
ylabel('角度 (°)'); xlabel('时间 (s)'); title('机身与虚拟腿的倾角'); legend('机身','虚拟腿'); grid on;
nexttile; plot(t,1000*out.X(:,3),'Color',[.02 .48 .42],'LineWidth',2); ylim([-7 2]);
ylabel('位移 (mm)'); xlabel('时间 (s)'); title('轮轴水平位移'); grid on;
nexttile; plot(t,out.U,'LineWidth',1.7); xlim([0 .6]); ylim([min(out.U,[],'all')-.05 max(out.U,[],'all')+.05]);
ylabel('力矩 (N·m)'); xlabel('时间 (s)'); title('单侧控制输出'); legend('车轮','虚拟髋'); grid on;
nexttile; plot(metrics(1:3:end,1),reshape(metrics(:,5),3,[])','LineWidth',1.7);
ylabel('稳定时间 (s)'); xlabel('固定腿长 (mm)'); title('两倾角均进入 ±0.5° 并保持至 6 s');
legend('机身 5°','腿 5°','机身 5°、腿 −3°','Location','east'); grid on; xlim([92 214]); ylim([0 1]);
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(dest,'balance.png'),'Resolution',128);
end
