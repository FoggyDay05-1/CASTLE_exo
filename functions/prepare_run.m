function c = prepare_run(s)
%PREPARE_RUN  Turns castle_settings into the numbers and time tables that the two models read (all inside c).
%   Both models call this by themselves each time you press Run.
if nargin < 1, s = castle_settings(); end
if ~isempty(getappdata(0,'castle_try')), s = getappdata(0,'castle_try'); end     % set by try_settings.m, only while run_sweep.m tries other motor sizes
check_settings(s);
home = fileparts(fileparts(mfilename('fullpath')));

% ---- 1. The walker: knee bend and knee torque over time ----
if s.person == 0
    L = load(fullfile(home,'data','study_walker.mat'));
    t = L.t(:);  bend = -L.knee(:,2);  speed = -L.knee(:,3);  knee = interp1(L.id_knee(:,1),L.id_knee(:,2),t,'linear','extrap');
    t0 = L.T0;  t1 = L.toe_off;  peak = [];
    c.leg = leg_tables(L);                                  % hip, ankle and ground force for the 3D model
else
    W = load(fullfile(home,'data','people.mat'));  W.bend = double(W.bend);  W.torque_per_kg = double(W.torque_per_kg);   % Simulink wants double precision
    mine = find(W.person(:) == s.person & W.scoring(:) == 1);
    if s.step > numel(mine), error('Person %d has %d steps. Set s.step to %d or lower in castle_settings.m.',s.person,numel(mine),numel(mine)); end
    i = mine(s.step);  t0 = 0;  t1 = W.stance_s(i);  t = (-0.06:0.001:t1)';  x = linspace(0,t1,101);
    pp = spline(x,W.bend(i,:));  v = (ppval(pp,1e-4)-ppval(pp,0))/1e-4;
    bend = ppval(pp,max(t,0)) + min(t,0)*v;  speed = gradient(bend,0.001);
    knee = interp1(x,W.torque_per_kg(i,:)*W.body_kg(i),max(t,0));
    peak = s.support*W.peak_knee_torque(s.person);          % from this person's other steps
end
stance = (t - t0)/(t1 - t0)*100;                            % 0 % = heel strike, 100 % = toe-off
wanted = s.support*knee;
if isempty(peak), peak = max(abs(wanted(stance >= 0 & stance <= 100))); end
wanted = max(-peak,min(peak,wanted));                       % the large motor cannot give more than its peak
wanted = wanted.*ramp(t,t0-0.06,t0).*(1-ramp(t,t1,t1+0.02));  % the device only helps while the foot is on the ground
c.knee_bend = [t bend];  c.knee_speed = [t speed];  c.wanted = [t wanted];  c.stance = [t stance];
c.peak = peak;  c.band = s.band;  c.start = t(1);  c.stop = t(end);  c.t0 = t0;  c.t1 = t1;
c.strap = s.strap_stiffness;  c.motor_delay = max(s.motor_delay_ms,0.2)/1000;  c.cable_delay = max(s.cable_delay_ms,0.2)/1000;

% ---- 2. The three designs ----
none = struct('stiffness',0,'rest_deg',0,'acts','both','close',0,'open',100);
off = struct('spring1',none,'spring2',none,'damper',struct('strength',0,'close',0,'open',100));
A = s.A;  B = s.B;
if s.person > 0 && strcmp(s.parts_from,'table'), [A,B] = tuned_parts(home,s.person,off); end
c.Large = design(off,peak,1,s,c);
c.A = design(A,s.small_motor*peak,1,s,c);
c.B = design(B,s.small_motor*peak,s.cable_efficiency,s,c);
c.s = s;
end

function d = design(p,limit,efficiency,s,c)
% Numbers for one design. The clutch grip goes from 0 (open) to 1 (closed).
d.motor_limit = limit;  d.efficiency = efficiency;
T = c.t1 - c.t0;  late = s.clutch_late_ms/1000;  fade = max(s.clutch_fade_ms,1)/1000;  t = (c.start:0.0005:c.stop)';
grip = @(close,open) ramp(t,c.t0+close/100*T+late,c.t0+close/100*T+late+fade).*(1-ramp(t,c.t0+open/100*T+late-fade/2,c.t0+open/100*T+late+fade/2));
d.grip1 = [t, ramp(t,c.t0-0.06,c.t0-0.03).*(1-ramp(t,c.t1,c.t1+0.02))];     % spring 1: held from just before heel strike to toe-off
d.grip2 = [t, grip(p.spring2.close,p.spring2.open)];
d.grip3 = [t, grip(p.damper.close,p.damper.open)];
d.stiffness1 = p.spring1.stiffness;  d.rest1 = deg2rad(p.spring1.rest_deg);  [d.low1,d.high1] = one_way(p.spring1.acts);
d.stiffness2 = p.spring2.stiffness;  [d.low2,d.high2] = one_way(p.spring2.acts);
d.damping = p.damper.strength;
if isfield(p.spring2,'rest_deg') && isfield(p.spring2,'fixed') && p.spring2.fixed, d.fixed2 = 1; d.rest2 = deg2rad(p.spring2.rest_deg); d.grip2 = d.grip1; else, d.fixed2 = 0; d.rest2 = 0; end
end

function [low,high] = one_way(acts)
% A one-way spring can only be stretched on one side of its rest angle.
low = -Inf;  high = Inf;
if strcmp(acts,'straightening'), low = 0; elseif strcmp(acts,'bending'), high = 0; end
end

function y = ramp(t,a,b), y = min(max((t-a)/(b-a),0),1); end

function g = leg_tables(L)
% Position, speed and acceleration of each joint, one table each, plus the ground force.
for n = {'pelvis_x','pelvis_y','tilt','hip','knee','ankle'}
    X = L.(n{1});  for k = 0:2, g.(sprintf('%s_%d',n{1},k)) = X(:,[1 2+k]); end
end
g.pelvis_start = [g.pelvis_x_0(1,2) g.pelvis_y_0(1,2) 0];         % the pelvis motion is counted from where it starts
g.pelvis_x_0(:,2) = g.pelvis_x_0(:,2) - g.pelvis_start(1);  g.pelvis_y_0(:,2) = g.pelvis_y_0(:,2) - g.pelvis_start(2);
g.force_x = L.foot_force(:,[1 2]);  g.force_y = L.foot_force(:,[1 3]);  g.moment = L.foot_force(:,[1 4]);
g.hip_at = [L.hip_in_pelvis(:)' 0];  g.knee_at = [L.knee_in_thigh(:)' 0];  g.ankle_at = [L.ankle_in_shank(:)' 0];
g.thigh = L.seg_thigh(:)';  g.shank = L.seg_shank(:)';  g.foot = L.seg_foot(:)';   % mass, centre x, centre y, inertia
g.muscle_only = L.id_knee;                                  % knee torque without any device
end

function [A,B] = tuned_parts(home,person,off)
% Read this person's parts. One row per part: person, design, stiffness, close, open, acts, rest_deg, fixed.
file = fullfile(home,'data','tuned_parts.csv');
if ~isfile(file), error('CASTLE:setting','The file data/tuned_parts.csv is not there. Set s.parts_from = ''settings'' in castle_settings.m.'); end
T = readtable(file,'TextType','char');  out = {off,off};  names = {'A','B'};
for k = 1:2
    r = find(T.person == person & strcmp(T.design,names{k}));  slot = 2;
    for i = r(:)'
        q = struct('stiffness',T.stiffness(i),'rest_deg',T.rest_deg(i),'acts',T.acts{i},'close',T.close(i),'open',T.open(i),'fixed',T.fixed(i));
        if q.fixed && out{k}.spring1.stiffness == 0, out{k}.spring1 = q;
        elseif slot == 2, out{k}.spring2 = q;  slot = 3;
        else, error('Person %d has more parts than the model has places for.',person);
        end
    end
end
A = out{1};  B = out{2};
end
