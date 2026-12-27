function check_settings(s)
%CHECK_SETTINGS  Stops with a plain message if a number in castle_settings.m cannot work.
number(s.person,'s.person',0,207);  number(s.step,'s.step',1,1000);
number(s.support,'s.support',0.01,2);  number(s.band,'s.band',0.001,1);  number(s.small_motor,'s.small_motor',0,2);
number(s.cable_efficiency,'s.cable_efficiency',0.05,1);
for n = {'clutch_late_ms','motor_delay_ms','cable_delay_ms','clutch_fade_ms'}, number(s.(n{1}),['s.' n{1}],0,300); end
number(s.strap_stiffness,'s.strap_stiffness',20,1e5);
if s.person ~= round(s.person) || s.step ~= round(s.step), stop('s.person and s.step must be whole numbers.'); end
if ~any(strcmp(s.parts_from,{'settings','table'})), stop('s.parts_from must be ''settings'' or ''table''.'); end
if s.person == 0 && strcmp(s.parts_from,'table'), stop('The table has no parts for person 0. Set s.parts_from to ''settings'', or pick a person from 1 to 207.'); end
for k = 'AB'
    d = s.(k);  p = ['s.' k];
    number(d.spring1.stiffness,[p '.spring1.stiffness'],0,2000);  number(d.spring1.rest_deg,[p '.spring1.rest_deg'],-60,150);
    number(d.spring2.stiffness,[p '.spring2.stiffness'],0,2000);  number(d.damper.strength,[p '.damper.strength'],0,200);
    window(d.spring2,[p '.spring2']);  window(d.damper,[p '.damper']);
    for q = {'spring1','spring2'}
        if ~any(strcmp(d.(q{1}).acts,{'both','straightening','bending'})), stop('%s.%s.acts must be ''both'', ''straightening'' or ''bending''.',p,q{1}); end
    end
end
end
function number(x,name,low,high)
if ~isnumeric(x) || ~isscalar(x) || ~isfinite(x), stop('%s must be one number.',name); end
if x < low || x > high, stop('%s is %g. It must be between %g and %g.',name,x,low,high); end
end
function window(d,name)
number(d.close,[name '.close'],0,100);  number(d.open,[name '.open'],0,100);
if d.open <= d.close, stop('%s opens at %g %% but closes at %g %%. It must close first and open later.',name,d.open,d.close); end
end
function stop(varargin), error('CASTLE:setting',['Please fix castle_settings.m: ' varargin{1}],varargin{2:end}); end
