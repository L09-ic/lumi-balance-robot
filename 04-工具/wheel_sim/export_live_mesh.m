function export_live_mesh()
% Render-only CAD, localized to the same MuJoCo bodies as cad_view.m.
root=fileparts(mfilename('fullpath'));
data=load(fullfile(root,'cad_mesh.mat'),'mesh');
R=readmatrix(fullfile(root,'cad_axes.csv'));
origin=[1 2 4 5 3];
link=R([2 3 3 4],:)-R(origin(1:4),:);
offsets=[atan2(link(:,2),link(:,1))' 0];
raw=tempname;
fid=fopen(raw,'wb','ieee-le');
assert(fid>0)
cleanup=onCleanup(@()fclose(fid));
for z=1:numel(data.mesh)
    chunk=data.mesh{z};
    for j=1:size(chunk.inst,1)
        row=chunk.inst(j,:);
        v=double(chunk.v)*reshape(row(3:11),3,3)'+row(12:14);
        n=row(1)-1;
        idx=n;
        if n>0
            right=row(15);
            idx=n+5*right;
            angle=offsets(n);
            v(:,1:2)=(v(:,1:2)-R(origin(n),:))*[cos(angle) -sin(angle);sin(angle) cos(angle)];
            v(:,3)=v(:,3)+(1-2*right)*(101+32*(n==5));
        end
        v=[v(:,1) -v(:,3) v(:,2)]/1000;
        % Keep a second set of layers for inspecting the wheel drives alone.
        if contains(chunk.names{j},{'/DM-S3519','减速箱'})
            idx=idx+11;
        elseif contains(chunk.names{j},{'限位挡板','限位挡块'})
            % LA, LE, RA, RE, followed by the four extension stops.
            idx=22+(mean(v(:,1))>0)+2*(mean(v(:,2))<0)+4*contains(chunk.names{j},'限位挡块');
        end
        fwrite(fid,[idx row(2)-1 size(v,1) size(chunk.f,1)],'uint32');
        fwrite(fid,v','single');
        fwrite(fid,double(chunk.f')-1,'uint32');
    end
end
clear cleanup
packed=gzip(raw);
copyfile(packed{1},fullfile(root,'contact','live.mesh'));
delete(raw);
delete(packed{1});
end
