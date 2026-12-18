function replay_hardware(out)
% REPLAY_HARDWARE  Plot the archived hardware records using base MATLAB.
% Run replay_hardware or replay_hardware(outputFolder) in this folder.
% Reads numeric CSVs only. No device connection or control execution.
% N m labels denote nominal drive-interface commands. Neither host commands
% nor returned device targets measure shaft torque. Camera clocks are separate.

if nargin == 0, out = fullfile(tempdir,'cep_hardware_plots'); end
if ~isfolder(out), mkdir(out); end
base = fileparts(mfilename('fullpath'));
fprintf('Trial                           N   Pitch RMS (deg)   Peak (deg)\n')
on = readTrial(base,'H-G3','on_no_pulse',2922,.176,.573,3);
off = readTrial(base,'H-G3','off_no_pulse',2919,.279,.876,3);
pulses = readTrial(base,'H-G3','on_pulses',2910,.235,.596,3);
g4on = readTrial(base,'H-G4','on',5741,.2908,1.3799,4);
g4off = readTrial(base,'H-G4','off',5771,.2254,1.4531,4);
slow = readTrial(base,'H-G5','cycle_4s',2889,.218,.923,3);
fast = readTrial(base,'H-G5','cycle_3s',2915,.889,1.400,3);
push = readTrial(base,'H-G6','push_03',4377,.492,1.125,3);
b75 = readTrial(base,'SD-B75','primary',7240,.32968,.78747,5);
fixed = readTrial(base,'Q-H1','fixed',2935,.179,1.262,3);
varying = readTrial(base,'Q-H2','variable',6363,.326,.789,3);

% Every comparison keeps the separate controller time grid of each run.
compare(out,'figure4','H-G3  |  Fixed-height command pulses', ...
    {on,off,pulses},{'On, no pulse','Off, no pulse','On, pulses'}, ...
    {'pitch_error_deg','pair_Nm','pulse_request_Nm','weight_norm_Nm'}, ...
    {'Pitch error (deg)','Host pair (N m)','Pulse request (N m)','Weight norm (N m)'},30,[8 16 24])
pair = {g4on,g4off};
for k = 1:2
    T = pair{k};
    T.budgetRatio = max(abs(T.left_command_Nm),abs(T.right_command_Nm))/1.50;
    T.normRatio = T.weight_norm_Nm/.42;
    pair{k} = T;
end
names = {'Adaptation on','Adaptation off'};
compare(out,'figure5','H-G4  |  Reduced budget of 1.50 N m per wheel',pair,names, ...
    {'pitch_error_deg','left_command_Nm','weight_norm_Nm'}, ...
    {'Pitch error (deg)','Host per wheel (N m)','Weight norm (N m)'},60,[8 20 32])
compare(out,'figureS3','H-G4  |  Command and adaptive reserve use',pair,names, ...
    {'height_command_mm','pitch_error_deg','budgetRatio','normRatio'}, ...
    {'Height command (mm)','Pitch error (deg)','Command / budget','Norm / reserve'},60,[8 20 32])
compare(out,'figure6','H-G5  |  Nominal height cycles',{slow,fast}, ...
    {'4 s transitions','3 s transitions'},{'height_command_mm','pitch_error_deg'}, ...
    {'Height command (mm)','Pitch error (deg)'},30,[])
compare(out,'figure8','H-G6-03  |  Manual pushes at the 165 mm posture command', ...
    {push},{},{'pitch_error_deg','pair_Nm','weight_norm_Nm'}, ...
    {'Pitch error (deg)','Host pair (N m)','Weight norm (N m)'},45,[])
compare(out,'figureS7','SD-B75  |  Independent capture-return demonstration', ...
    {b75},{},{'pitch_error_deg','pitch_rate_corrected_deg_s','left_command_Nm','command_usage_pct'}, ...
    {'Pitch error (deg)','Corrected rate (deg/s)','Left wheel (N m)','Budget use (%)'},75,[8 20 32])

commandLayers(out,fixed,varying)
fixedHeight(out,fixed)
variableHeight(out,varying)
fprintf('Saved nine hardware plots in %s\n',out)
end

function T = readTrial(base,group,file,n,rmsRef,peakRef,digits)
T = readtable(fullfile(base,group,[file '.csv']));
tag = [group '/' file];
assert(height(T)==n && all(diff(T.t_s)>0),'Check sample count or time order in %s',tag)
assert(all(T.left_command_Nm==T.right_command_Nm),'Wheel commands diverge in %s',tag)
T.pair_Nm = T.left_command_Nm + T.right_command_Nm;
v = [sqrt(mean(T.pitch_error_deg.^2)),max(abs(T.pitch_error_deg))];
assert(all(round(v,digits)==[rmsRef,peakRef]),'Pitch metrics differ in %s',tag)
fprintf('%-27s %5d %16.5f %12.5f\n',tag,n,v)
end

function compare(out,id,heading,records,names,keys,units,duration,starts)
n = numel(keys);
[f,tiles] = page(heading,n,1,920,195*n+105);
for j = 1:n
    ax = panel(tiles,j,units{j},duration);
    for k = 1:numel(records)
        T = records{k};
        curve(ax,T.t_s,T.(keys{j}),k)
    end
    if j==1 && ~isempty(names)
        legend(ax,names,'Location','northoutside','Orientation','horizontal','Box','off')
    end
    if strcmp(id,'figureS7') && j==3
        curve(ax,T.t_s,T.left_target_Nm,2)
        legend(ax,{'Final host command','Device target readback'}, ...
            'Location','northoutside','Orientation','horizontal','Box','off')
    end
    for start = starts
        shade(ax,start,start+3)
    end
    ylim(ax,'padded')
    if strcmp(keys{j},'command_usage_pct'), ylim(ax,[0 100]); end
    if strcmp(keys{j},'budgetRatio'), ylim(ax,[-.005 .18]); end
    if strcmp(keys{j},'normRatio'), ylim(ax,[-.02 .50]); end
    if j==n
        xlabel(ax,'Controller time (s)')
    else
        ax.XTickLabel = [];
    end
end
if ~isempty(starts)
    title(tiles,{heading,'Shaded intervals mark the programmed wheel-pair pulses.'})
end
savePlot(f,out,id)
end

function [f,tiles] = page(heading,n,m,w,h)
f = figure('Visible','off','Color','w','Position',[100 100 w h]);
tiles = tiledlayout(f,n,m,'TileSpacing','compact','Padding','compact');
title(tiles,heading,'FontWeight','bold','FontSize',15)
end

function ax = panel(tiles,j,units,duration)
ax = nexttile(tiles,j);
hold(ax,'on'); grid(ax,'on'); box(ax,'on')
ax.FontSize = 10;
ax.GridAlpha = .14;
xlim(ax,[0 duration])
ylabel(ax,units)
end

function curve(ax,t,y,k)
colors = [.02 .32 .62; .79 .26 .04; .02 .51 .36; .52 .27 .64; .32 .34 .40];
styles = {'-','--','-.',':','--'};
plot(ax,t,y,styles{k},'LineWidth',1.2,'Color',colors(k,:))
end

function shade(ax,a,b)
xregion(ax,a,b,'FaceColor',[.76 .57 .13],'FaceAlpha',.12,'HandleVisibility','off')
end

function savePlot(f,out,id)
exportgraphics(f,fullfile(out,[id '.png']),'Resolution',165);
close(f)
end

function commandLayers(out,fixed,varying)
[f,tiles] = page('Q-H1 and Q-H2  |  Per-wheel command layers',2,2,1150,690);
trials = {fixed,varying}; ids = {'Q-H1','Q-H2'};
keys = {'request_per_wheel_Nm','allocation_per_wheel_Nm','left_command_Nm', ...
        'device_left_readback_Nm','device_right_readback_Nm'};
names = {'Request','Allocation','Final host command','Left device target','Right device target'};
for j=1:2
    T=trials{j}; t=T.plot_time_s;
    assert(all(T.request_per_wheel_Nm==T.allocation_per_wheel_Nm))
    assert(all(T.device_left_readback_Nm==T.device_right_readback_Nm))
    for col=1:2
        span = [ceil(t(end)) .5];
        ax = panel(tiles,2*j-2+col,'Command (N m)',span(col));
        for k=1:numel(keys)
            curve(ax,t,T.(keys{k}),k)
        end
        shade(ax,0,.35)
        ylim(ax,'padded')
        if col==1
            title(ax,[ids{j} '   |   Full record'])
        else
            title(ax,[ids{j} '   |   Startup'])
            xline(ax,.35,'--','Ramp end','HandleVisibility','off')
        end
        xlabel(ax,'Controller time (s)')
    end
end
leg=legend(ax,names,'Orientation','horizontal','Box','off');
leg.Layout.Tile='south';
savePlot(f,out,'figureS1')
end

function readbacks(ax,T)
curve(ax,T.plot_time_s,T.device_left_readback_Nm,1)
curve(ax,T.plot_time_s,T.device_right_readback_Nm,2)
legend(ax,{'Left target','Right target'},'Orientation','horizontal','Box','off', ...
    'Location','northoutside')
end

function fixedHeight(out,T)
[f,tiles] = page('Q-H1  |  Fixed posture command of 165 mm',2,2,1080,660);
t=T.plot_time_s;
ax=panel(tiles,1,'Pitch (deg)',30);
curve(ax,t,T.pitch_deg,1)
yline(ax,-4.178,'--','Color',[.79 .26 .04],'LineWidth',1.4)
legend(ax,{'Measured pitch','Fixed reference'},'Orientation','horizontal','Box','off', ...
    'Location','northoutside')
ax=panel(tiles,2,'Device target (N m)',30);
readbacks(ax,T)
yline(ax,[-3 3],':k','HandleVisibility','off')
ylim(ax,[-3.2 3.2])
ax=panel(tiles,3,'Supervisor blend',30);
curve(ax,t,T.supervisor_blend,1)
ylim(ax,[-.03 1.06]); xlabel(ax,'Controller time (s)')
ax=panel(tiles,4,'Weight norm (N m)',30);
curve(ax,t,T.weight_norm_Nm,1)
yline(ax,.9,':k','Projection radius','HandleVisibility','off')
ylim(ax,[-.03 1.06]); xlabel(ax,'Controller time (s)')
savePlot(f,out,'figureS2')
end

function variableHeight(out,T)
[f,tiles] = page('Q-H2  |  Continuous posture commands',2,2,1140,660);
t=T.plot_time_s;
ax=panel(tiles,1,'Height command (mm)',65);
yyaxis(ax,'left'); curve(ax,t,T.height_command_mm,1); ylim(ax,'padded')
ylabel(ax,'Height command (mm)')
yyaxis(ax,'right'); curve(ax,t,T.height_proxy_mm,2); ylim(ax,'padded')
ylabel(ax,'Joint-geometry proxy (mm)')
ax=panel(tiles,2,'Pitch error (deg)',65);
curve(ax,t,T.pitch_error_deg,1)
title(ax,'Pitch relative to -4.178 degrees')
ax=panel(tiles,3,'Device target (N m)',65);
readbacks(ax,T)
xlabel(ax,'Controller time (s)')
ax=panel(tiles,4,'Supervisor blend',65);
yyaxis(ax,'left'); curve(ax,t,T.supervisor_blend,1)
ylabel(ax,'Supervisor blend'); ylim(ax,[-.03 1.06])
yyaxis(ax,'right'); curve(ax,t,T.weight_norm_Nm,2)
ylabel(ax,'Weight norm (N m)'); ylim(ax,[0 .23])
xlabel(ax,'Controller time (s)')
savePlot(f,out,'figureS4')
end
