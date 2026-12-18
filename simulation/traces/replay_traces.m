function replay_traces(out)
% Plot archived simulations and verify the published S3 and A2 results.
base = fileparts(mfilename('fullpath'));
if nargin == 0, out = fullfile(base,'plots'); end
if ~isfolder(out), mkdir(out); end
ids = {'S3_proposed','S3_lqr','S3_mpc','S3_adaptive','A2_proposed','A2_quadratic'};
ref = [1.003 7 .0902 .997 9.351; 1.164 7 .0891 .946 8.421; ...
       1.211 7 .0932 .931 8.334; 2.276 7 .1032 1.314 17.166];
refA = [4.917 14.121 104.13; 4.986 13.775 105.54];
rootmean = @(x) sqrt(mean(x.^2));
D = cell(1,6);
fprintf('Table B.3  S3      pitch RMS   peak   position RMS   command RMS   effort\n')
for k = 1:6
    T = readtable(fullfile(base,[ids{k} '.csv']));
    N = 1001 - 400*(k>4);
    assert(height(T)==N && max(abs(T.t_s-(0:N-1)'/100)) < 1e-12)
    assert(all(T.command_Nm==min(30,max(-30,T.request_Nm))))
    assert(all(T.hard_clip==(T.request_Nm~=T.command_Nm)))
    p = rootmean(T.pitch_deg); peak = max(abs(T.pitch_deg));
    E = trapz(T.t_s,T.command_Nm.^2);
    if k<=4
        row = [p peak rootmean(T.position_m) rootmean(T.command_Nm) E];
        assert(all(abs(row-ref(k,:)) < [.0005 .0005 .00005 .0005 .0005]))
        fprintf('%-16s %10.3f %7.3f %14.4f %13.3f %9.3f\n',ids{k},row)
    else
        if k==5, fprintf('Table B.4  A2      pitch RMS   peak   effort\n'); end
        assert(all(abs([p peak E]-refA(k-4,:)) < [.0005 .0005 .005]))
        fprintf('%-16s %10.3f %7.3f %8.2f\n',ids{k},p,peak,E)
    end
    D{k}=T;
end
P=D{5}; Q=D{6};
checks = [max(abs(Q.request_Nm)) sum(Q.hard_clip) ...
    max(abs(Q.request_Nm-Q.command_Nm)) max(abs(P.command_Nm))];
assert(all(round(checks,3)==[68.265 6 38.265 26.454]))
fprintf('A2: request %.3f N m, %d/601 clipped, gap %.3f N m, proposed %.3f N m\n',checks)

blue = [0 .31 .78];
colors = [blue; .12 .56 .18; .65 0 .72; .90 .40 0];
styles = {'-','--','-.',':'};
names = {'Proposed','Scheduled LQR','Constrained MPC','Adaptive optimal'};
vars = {'pitch_deg','position_m','command_Nm','height_m'};
labs = {'Pitch (deg)','Position (m)','Total command (N m)','Height (m)'};
limits = [-6 10; -.05 .33; -35 35; .18 .36];
fig=figure('Visible','off','Color','w','Position',[100 100 740 850]);
tiledlayout(4,1,'TileSpacing','compact','Padding','compact')
for j=1:4
    ax=nexttile; hold on
    for k=[1 3 2 4]
        T=D{k};
        plot(T.t_s,T.(vars{j}),styles{k},'Color',colors(k,:), ...
            'LineWidth',1.6,'DisplayName',names{k})
    end
    grid on; box on; xlim([0 10]); ylim(limits(j,:)); ylabel(labs{j})
    if j==1, legend('Location','northoutside','NumColumns',2,'Box','off'); end
    if j==3, yline([-30 30],'--k'); yticks([-30 0 30]); end
    if j==4, xlabel('Time (s)'); else, ax.XTickLabel=[]; end
end
exportgraphics(fig,fullfile(out,'figure3.png'),'Resolution',180); close(fig)

fig=figure('Visible','off','Color','w','Position',[100 100 980 415]);
tiledlayout(1,2,'TileSpacing','compact','Padding','compact')
for j=1:2
    nexttile; hold on
    plot(Q.t_s,Q.request_Nm,':k','LineWidth',1.8)
    plot(Q.t_s,Q.command_Nm,'--','Color',[.82 .18 .14],'LineWidth',1.8)
    plot(P.t_s,P.command_Nm,'-','Color',blue,'LineWidth',1.6)
    yline(30,':','Color',[.35 .35 .35])
    if j==1
        xlim([0 6]); ylim([-15 73]); title('A2  |  Full window')
        ylabel('Wheel-pair command (N m)')
        legend('Quadratic pre-clip request','Quadratic final command', ...
            'Proposed final command','30 N m limit','Location','northeast','Box','off')
    else
        xlim([0 .15]); ylim([0 73]); title('A2  |  Startup')
    end
    xlabel('Time (s)'); grid on; box on
end
exportgraphics(fig,fullfile(out,'a2.png'),'Resolution',180); close(fig)
end
