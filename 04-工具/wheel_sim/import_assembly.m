function import_assembly()
% Convert the verified, indexed SolidWorks snapshot to the two display formats.
root=fileparts(mfilename('fullpath'));
fid=fopen(fullfile(root,'assembly.cache'),'rb','ieee-le');
assert(fid>0,'Run extract_assembly.py first.');
guard=onCleanup(@()fclose(fid));
mesh=cell(1,fread(fid,1,'uint32'));
for i=1:numel(mesh)
    sizes=fread(fid,3,'uint32');
    chunk.v=fread(fid,[3 sizes(1)],'single=>single')';
    chunk.f=fread(fid,[3 sizes(2)],'uint32=>uint32')';
    chunk.inst=zeros(sizes(3),15);
    chunk.names=cell(1,sizes(3));
    for j=1:sizes(3)
        chunk.inst(j,:)=fread(fid,15,'double')';
        count=fread(fid,1,'uint32');
        chunk.names{j}=native2unicode(fread(fid,count,'*uint8')','UTF-8');
    end
    assert(all(chunk.f(:)>=1 & chunk.f(:)<=size(chunk.v,1)));
    mesh{i}=chunk;
end
assert(isempty(fread(fid,1,'uint8')));
save(fullfile(root,'cad_mesh.mat'),'mesh','-v7');
export_live_mesh();
end
