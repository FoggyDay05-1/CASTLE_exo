%RUN_SWEEP  Shrink the motor step by step, from the original size down to small, and see where the match breaks.
%   Uses compare_designs.slx and the springs in castle_settings.m, which stay the same at every size. Takes about a minute.
sizes = 100:-5:20;                                       % motor's peak torque, % of the original (large) motor's

home = fileparts(mfilename('fullpath'));  addpath(home,fullfile(home,'functions'));
s = castle_settings();  bare = s;                        % bare = the same motor with no springs or damper
for k = 'AB', bare.(k).spring1.stiffness = 0;  bare.(k).spring2.stiffness = 0;  bare.(k).damper.strength = 0; end
c = prepare_run(s);  G = zeros(numel(sizes),4);          % largest gap to the original motor, % of its peak
for i = 1:numel(sizes)
    for j = 1:2
        if j == 1, q = bare; else, q = s; end
        q.small_motor = sizes(i)/100;                    % this run uses q, your file stays as it is
        o = try_settings(q);  r = o.results;  r = r(r(:,1) >= 0 & r(:,1) <= 100,:);
        G(i,[j j+2]) = 100*max(abs(r(:,[3 6]) - r(:,2)))/c.peak;        % columns: 2 = large motor, 3 = A total, 6 = B total
    end
    fprintf('Motor at %3d %%: gap %5.1f %% alone, %5.1f %% with springs (A)\n',sizes(i),G(i,1),G(i,2));
end

T = array2table([sizes(:) G],'VariableNames',{'motor_size_percent','A_motor_alone','A_with_parts','B_motor_alone','B_with_parts'});
writetable(T,fullfile(home,'results','my_sweep.csv'));
names = {'on the knee, motor alone','on the knee, with springs','through the cable, motor alone','through the cable, with springs'};
for j = 1:4                                              % going down from 100 %, the last size before the first miss
    n = find(G(:,j) > 100*s.band,1) - 1;  if isempty(n), n = numel(sizes); end
    if n == 0, fprintf('Smallest motor that matches, %s: none of these sizes\n',names{j});
    else, fprintf('Smallest motor that matches, %s: %d %% of the original\n',names{j},sizes(n)); end
end

f = figure('Color','w','Name','Motor size sweep');  theme(f,'light');  hold on;  grid on;
plot(sizes,G(:,1),'k:o',sizes,G(:,2),'b-o',sizes,G(:,3),'k:s',sizes,G(:,4),'r--s','LineWidth',1.5);
yline(100*s.band,'k-',sprintf('allowed: %g %%',100*s.band),'LabelHorizontalAlignment','center','HandleVisibility','off');
set(gca,'XDir','reverse');  xlabel('Motor''s peak torque (% of the original motor''s)');  ylabel('Largest gap (% of the original''s peak)');
legend(names,'Location','northwest');  exportgraphics(f,fullfile(home,'results','my_sweep.png'),'Resolution',200);
