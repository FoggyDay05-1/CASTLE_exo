function write_torque_split(r,c,file)
%WRITE_TORQUE_SPLIT  Saves design A of this run, one row per 1 % of stance
[x,i] = unique(r.stance);  p = (0:100)';  p(1) = max(0,x(1));  p(end) = min(100,x(end));  g = @(y) interp1(x,y(i),p);
G = table((0:100)',g(r.large),g(r.A_total),g(r.A_motor),g(r.A_passive),repmat(c.peak,101,1), ...
    'VariableNames',{'stance_percent','large_motor_Nm','total_Nm','small_motor_Nm','passive_parts_Nm','large_motor_peak_Nm'});
writetable(G,file);
end
