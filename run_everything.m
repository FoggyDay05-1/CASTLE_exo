%RUN_EVERYTHING  Compare the three devices, save the numbers and draw a graph. Takes about a minute.
%   Change castle_settings.m first if you like. This script never rebuilds or overwrites your models.
home = fileparts(mfilename('fullpath'));  addpath(home,fullfile(home,'functions'));
for f = {'results'}, if ~isfolder(fullfile(home,f{1})), mkdir(fullfile(home,f{1})); end, end
s = castle_settings();  c = prepare_run(s);            % reads and checks your settings

% ---- 1. Simulink: large motor, design A and design B on the same step ----
o = run_model('compare_designs');
r = array2table(o.results,'VariableNames',{'stance','large','A_total','A_motor','A_passive','B_total','B_motor','B_passive','wanted'});
r = r(r.stance >= 0 & r.stance <= 100,:);
T = compare_table(r,c);  disp(T);
writetable(T,fullfile(home,'results','my_run.csv'));

% ---- 2. Graphs: a quick look here, and the numbers behind it ----
plot_run(r,c,fullfile(home,'results','my_run.png'));
write_torque_split(r,c,fullfile(home,'results','torque_split.csv'));

% ---- 3. The 3D legs (only for person 0, whose hip and ankle were measured too) ----
if s.person == 0
    o3 = run_model('leg_3d');
    k = o3.results3d;  t = o3.tout;  w = t >= c.t0 & t <= c.t0 + 1.235;   % one whole stride
    fprintf('3D leg, largest torque the wearer''s own knee must supply: large motor %.1f, design A %.1f, design B %.1f N*m\n',max(abs(k(w,4:6))));
else
    disp('The 3D legs need person 0 (hip and ankle motion was only measured there), so they were skipped.');
end
