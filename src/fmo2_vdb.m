function folder=fmo2_vdb(root)
% Stage II working copies, extracted only from the local licensed R2024b.
% Copy SLX, SLDD, images and callback scripts, omitting project startup files.
base=fullfile(matlabroot,'toolbox','vdynblks','vdynsolution');
folder=fullfile(root,'work','vehicle_R2024b');
if ~isfolder(folder),mkdir(folder);end
for name=["VehicleConfig","Common","Driveline","PassVeh14DOF","PassVeh7DOF","SI","DblLaneChange"]
    pack=fullfile(base,char(name+".zip"));
    assert(isfile(pack),'Missing VDB archive: %s',pack);
    z=java.util.zip.ZipFile(pack);
    done=onCleanup(@()z.close());
    entries=z.entries();
    while entries.hasMoreElements()
        item=entries.nextElement();
        key=char(item.getName());
        if isempty(regexp(key,'^(Controller|Config|Plant|Scripts|System|images)/[A-Za-z0-9_. -]+\.(slx|sldd|m|png)$','once')), continue;end
        [~,fn,ext]=fileparts(key);
        dest=fullfile(folder,[fn ext]);
        if ~isfile(dest)
            stream=z.getInputStream(item);
            doneFile=onCleanup(@()stream.close());
            target=java.io.File(dest);
            java.nio.file.Files.copy(stream,target.toPath(),javaArray('java.nio.file.CopyOption',0));
            clear doneFile
        end
    end
    clear done
end
addpath(folder,'-begin');
for name=["DLCReferenceApplication","PassVeh14DOF","Driveline","SiMappedEngineV","SiEngineMappedCntrlV"]
    file=char(name+".slx");
    assert(strcmpi(which(file),fullfile(folder,file)),'VDB file shadowed: %s',file);
    if bdIsLoaded(char(name))
        assert(strcmpi(get_param(char(name),'FileName'),fullfile(folder,file)), ...
            'Use a new MATLAB session. A different copy of %s is open.',name);
    end
end
end
