function T = compare_table(r,c)
%COMPARE_TABLE  One row per device: does it match the large motor, how big, how heavy, what price.
s = c.s;  names = {'Large motor on the knee';'A: small motor on the knee';'B: small motor through a cable'};
gapA = max(abs(r.A_total-r.large))/c.peak;  gapB = max(abs(r.B_total-r.large))/c.peak;
sp = @(d) (d.stiffness1 > 0) + (d.stiffness2 > 0);        % springs fitted
part = @(k,col) s.(k)(col);
sum_up = @(col) [part('large_motor_part',col); part('small_motor_part',col) + sp(c.A)*part('clutched_spring_part',col) + part('knee_pulley_part',col); ...
                 part('small_motor_part',col) + sp(c.B)*part('clutched_spring_part',col) + part('knee_pulley_part',col) + part('cable_part',col)] + part('frame_part',col);
motor_peak = [max(abs(r.large)); max(abs(r.A_motor)); max(abs(r.B_motor))];
T = table(names, [0;gapA;gapB]*100, [true;gapA<=c.band;gapB<=c.band], motor_peak, [c.Large.motor_limit;c.A.motor_limit;c.B.motor_limit], ...
    [part('large_motor_part',2); part('small_motor_part',2)+part('knee_pulley_part',2); part('knee_pulley_part',2)]*100, sum_up(3), sum_up(4), ...
    'VariableNames',{'device','largest_gap_percent','stays_in_band','torque_from_motor_Nm','motor_limit_Nm','sticks_out_cm','weight_kg','price_USD'});
end
