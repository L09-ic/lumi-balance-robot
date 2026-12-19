function cad_view(exportOnly,scenario)
% cad_view(false,'mixed') replays the six-motor contact simulation.
if nargin<1, exportOnly=false; end
root=fileparts(mfilename('fullpath'));
contact=nargin>=2;
isHop=contact && startsWith(scenario,'hop_');
speedFactor=1;
if contact
    dest=fullfile(root,'contact','results');
    pose=readmatrix(fullfile(dest,[char(scenario) '_pose.csv']));
    sim.ref=readmatrix(fullfile(root,'cad_axes.csv'));
    sim.t=pose(:,1); sim.p.dt=sim.t(2);
    if isHop
        loads=readmatrix(fullfile(dest,[char(scenario) '_load.csv']));
        gap=max(0,interp1(loads(:,1),loads(:,2),sim.t,'linear',0));
        speedFactor=.2;
    end
else
    sim=cad_run();
end
data=load(fullfile(root,'cad_mesh.mat'),'mesh');
fig=figure('Visible','off','Position',[75 75 1080 680],'Name','五连杆 · CAD 姿态回放','NumberTitle','off');
theme(fig,'light'); fig.Color='w';
col=[.25 .34 .44;.94 .62 .17;.43 .50 .59;.98 .48 .13;.03 .57 .55;.48 .59 .71;.30 .45 .53;.12 .16 .21];
col=[col;.72 .36 .14;.43 .73 .84];
if exportOnly
    cleanup=onCleanup(@()close(fig));
    frames=[1 numel(sim.t)]; output=fullfile(root,'results','cad_pose.png');
    if contact
        annotation(fig,'textbox',[.04 .90 .92 .08],'String','六电机接触仿真   |   CAD 轨迹回放',...
            'HorizontalAlignment','center','LineStyle','none','FontSize',17,'FontName','Microsoft YaHei');
        frames=min(numel(sim.t),[161 376]);
        if isHop
            [~,frames(1)]=min(abs(sim.t-loads(1,1)-.08));
            [~,frames(2)]=max(gap);
        end
        output=fullfile(dest,[char(scenario) '_cad.png']);
    else
        layout=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
        title(layout,'实车结构回放   |   固定腿长 178.22 mm','FontSize',17,'FontName','Microsoft YaHei');
        subtitle(layout,'由总装保存姿态开始，轮轴沿地面移动，机身与腿回到直立','FontName','Microsoft YaHei');
    end
    for fidx=1:2
        if contact
            ax=axes(fig,'Position',[.02+.5*(fidx-1) .06 .46 .76]);
        else
            ax=nexttile;
        end
        setup(ax); update(frames(fidx));
    end
    exportgraphics(fig,output,'Resolution',125);
else
    ax=axes(fig,'Position',[.05 .18 .90 .72]); setup(ax);
    slide=uicontrol(fig,'Style','slider','Units','normalized','Position',[.19 .075 .74 .043],...
         'Min',0,'Max',sim.t(end),'Value',0,'Callback',@scrub);
    btn=uicontrol(fig,'Style','togglebutton','Units','normalized','Position',[.055 .065 .115 .065],...
         'String','播放','FontName','Microsoft YaHei','FontSize',12,'Callback',@play);
    update(1); fig.Visible='on'; rotate3d(ax,'on');
end

    function setup(target)
        hold(target,'on'); axis(target,'equal'); axis(target,'vis3d');
        axis(target,[-214 214 -182 182 -10 340]); axis(target,'off');
        view(target,[48 19]);
        gridGroup=hgtransform('Parent',target);
        setappdata(target,'floorGrid',gridGroup);
        extent=200+200*contact;
        for m=-extent:50:extent
            line('Parent',gridGroup,'XData',[m m],'YData',[-extent extent],'ZData',[0 0],'Color',[.86 .89 .92]);
            line('Parent',gridGroup,'XData',[-extent extent],'YData',[m m],'ZData',[0 0],'Color',[.86 .89 .92]);
        end
        g=gobjects(1,6+6*contact);
        for j=1:numel(g), g(j)=hgtransform('Parent',target); end
        for z=1:numel(data.mesh)
            chunk=data.mesh{z};
            for j=1:size(chunk.inst,1)
                row=chunk.inst(j,:);
                vertices=double(chunk.v)*reshape(row(3:11),3,3)'+row(12:14);
                idx=row(1)+6*(contact && row(1)>1 && row(15));
                patch('Parent',g(idx),'Vertices',vertices,'Faces',double(chunk.f),...
                    'FaceColor',col(row(2),:),'EdgeColor','none','FaceLighting','flat',...
                    'AmbientStrength',.48,'DiffuseStrength',.58,'SpecularStrength',.14);
            end
        end
        camlight(target,'headlight'); camlight(target,70,35);
        target.UserData=g;
    end

    function update(k)
        g=ax.UserData;
        if contact
            trace=pose(k,:); center=trace(2:4)*1000;
            gridGroup=getappdata(ax,'floorGrid');
            gridGroup.Matrix=makehgtform('translate',[round(center(1:2)/50)*50 0]);
            q=trace(5:8); q=q/norm(q);
            a=q(2); b=q(3); c=q(4);
            skew=[0 -c b;c 0 -a;-b a 0];
            rot=eye(3)+2*(q(1)*skew+skew*skew);
            base=[rot center';0 0 0 1]*makehgtform('xrotate',pi/2);
            g(1).Matrix=base;
            for s=0:1
                jnt=trace((9:13)+5*s);
                seg=-[jnt(1) sum(jnt(1:2)) sum(jnt(3:4)) jnt(3)];
                pivot=[-47.5 0;47.5 0];
                elbows=pivot+90*[cos(seg([1 4]))' sin(seg([1 4]))'];
                C=elbows(1,:)+160*[cos(seg(2)) sin(seg(2))];
                angles=[seg seg(2+s)-jnt(5)];
                anchor=[pivot(1,:);elbows;pivot(2,:);C];
                R=sim.ref;
                link=R([2 3 3 4],:)-R([1 2 4 5],:);
                offsets=[atan2(link(:,2),link(:,1))' 0];
                for n=1:5
                    p0=R([1 2 4 5 3],:);
                    shift=0;
                    if n==5, shift=.5*(1-2*s); end % measured 265 mm vs CAD 266 mm
                    g(1+n+6*s).Matrix=base*makehgtform('translate',[anchor(n,:) shift],...
                        'zrotate',angles(n)-offsets(n),'translate',[-p0(n,:) 0]);
                end
            end
            xlim(ax,center(1)+[-245 245]); ylim(ax,center(2)+[-235 235]); zlim(ax,[-10 350]);
            label=sprintf('%.2f s   |   髋轴高度 %.0f mm   |   航向 %.1f°',sim.t(k),center(3),atan2d(rot(2,1),rot(1,1)));
            if isHop
                label=sprintf('%.2f s   |   髋轴高度 %.0f mm   |   双轮净空 %.1f mm',sim.t(k),center(3),gap(k));
            end
            if exportOnly
                annotation(fig,'textbox',[ax.Position(1) .80 .46 .08],'String',label,'HorizontalAlignment','center',...
                    'LineStyle','none','FontName','Microsoft YaHei','FontSize',12);
            else
                title(ax,label,'FontName','Microsoft YaHei','FontSize',12);
            end
            return
        end
        Q=squeeze(sim.J(k,:,:)); R=sim.ref;
        pairs=[1 5;1 2;2 3;3 4;4 5;3 3];
        viewBasis=[1 0 0 0;0 0 -1 0;0 1 0 0;0 0 0 1];
        for j=1:6
            a=pairs(j,1); b=pairs(j,2);
            dr=R(b,:)-R(a,:); dq=Q(b,:)-Q(a,:);
            angle=atan2(dq(2),dq(1))-atan2(dr(2),dr(1));
            if j==6, angle=-sim.X(k,3)/sim.p.R; end
            T=makehgtform('translate',[Q(a,:) 0],'zrotate',angle,'translate',[-R(a,:) 0]);
            g(j).Matrix=viewBasis*T;
        end
        title(ax,sprintf('%.2f s    |    腿倾角 %+.2f°    |    轮轴位移 %+.1f mm',sim.t(k),rad2deg(sim.X(k,1)),1000*sim.X(k,3)),...
            'FontName','Microsoft YaHei','FontSize',12);
    end
    function scrub(~,~)
        btn.Value=0; update(1+round(slide.Value/sim.p.dt));
    end
    function play(~,~)
        if ~btn.Value, return; end
        start=slide.Value;
        if start>=sim.t(end)-sim.p.dt, start=0; end
        clock0=tic; btn.String='暂停';
        while isgraphics(fig) && btn.Value
            current=min(sim.t(end),start+toc(clock0)*speedFactor);
            slide.Value=current; update(1+round(current/sim.p.dt)); drawnow;
            if current>=sim.t(end), break; end
            pause(.01);
        end
        if isgraphics(fig), btn.Value=0; btn.String='播放'; end
    end
end
