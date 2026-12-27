function o = try_settings(q)
%TRY_SETTINGS  Run compare_designs.slx once with the settings in q instead of castle_settings.m. The file is not changed.
setappdata(0,'castle_try',q);  back = onCleanup(@() setappdata(0,'castle_try',[]));      % also resets if the run fails or you stop it
o = run_model('compare_designs');
end
