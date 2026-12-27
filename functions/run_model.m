function o = run_model(name)
%RUN_MODEL  Run one of the two models as it is now, with your own edits. Explains itself if that fails.
% Simulink's helper files go to the temporary folder during this run, so they do not clutter yours.
old = Simulink.fileGenControl('getConfig');  back = onCleanup(@() Simulink.fileGenControl('setConfig','config',old));
cache = fullfile(tempdir,'castle_simulink');  Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache,'createDir',true);
if ~bdIsLoaded(name), load_system(name);  shut = onCleanup(@() close_quietly(name)); end      % leaves a model that you have open alone
try
    o = sim(name);
catch e
    while ~isempty(e.cause) && ~startsWith(e.identifier,'CASTLE'), e = e.cause{1}; end
    if contains(e.message,'castle_settings'), error('CASTLE:setting','%s',e.message); end
    error('CASTLE:model','%s.slx did not run. Simulink says:\n  %s\nIf you rewired it and want the original back, close the model and run: git checkout -- %s.slx',name,e.message,name);
end
needed = struct('compare_designs','results','leg_3d','results3d');  saved = needed.(name);
if ~any(strcmp(who(o),saved))
    error('CASTLE:model','%s.slx ran, but nothing was saved. Put back the block "Save for run_everything" (a To Workspace block with variable name %s).',name,saved);
end
end

function close_quietly(name)
% Close it again if nobody changed it, so that Windows lets you replace the file.
if bdIsLoaded(name) && strcmp(get_param(name,'Dirty'),'off'), close_system(name,0); end
end
