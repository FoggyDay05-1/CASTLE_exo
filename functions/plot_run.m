function plot_run(r,c,file)
%PLOT_RUN  Who supplies the torque, and does the total stay inside the band? One column per design.
f = figure('Color','w','Position',[80 80 1000 620],'Name','Your run');  theme(f,'light');       % also readable if your MATLAB is dark
tiledlayout(f,2,2,'TileSpacing','compact');  b = c.band*c.peak;  grey = [.88 .88 .88];
for i = 1:2
    k = char('A'+i-1);  total = r.([k '_total']);
    nexttile(i);  hold on;  grid on;
    h = fill([r.stance;flipud(r.stance)],[r.large-b;flipud(r.large+b)],grey,'EdgeColor','none');
    p = plot(r.stance,r.large,'k',r.stance,total,'b--',r.stance,r.([k '_motor']),'b:',r.stance,r.([k '_passive']),'r-.','LineWidth',1.8);
    title(['Design ' k]);  ylabel('Knee torque (N m)');
    nexttile(i+2);  hold on;  grid on;
    fill([0 100 100 0],100*c.band*[-1 -1 1 1],grey,'EdgeColor','none');
    plot(r.stance,100*(total-r.large)/c.peak,'b','LineWidth',1.8);  xlabel('Stance (%)');  ylabel('Gap (% of large motor''s peak)');
    ylim([-1.3 1.3]*max([100*c.band; 100*abs(total-r.large)/c.peak]));
end
g = legend([h;p],'allowed band','large motor alone','small motor + parts','small motor','springs and damper','Orientation','horizontal');  g.Layout.Tile = 'south';
exportgraphics(f,file,'Resolution',200);
end
