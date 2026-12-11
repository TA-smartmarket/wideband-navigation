function result = smart_trolley_sim(mode,value,animate)
% SMART_TROLLEY_SIM Navigation, turn (degrees), or straight travel (metres).
% smart_trolley_sim('navigation',11), smart_trolley_sim('turn',360)
if nargin < 1, mode = 'navigation'; end
mode = validatestring(mode,{'navigation','turn','straight'});
if nargin < 2
    defaults = struct('navigation',11,'turn',90,'straight',1);
    value = defaults.(mode);
end
if nargin < 3, animate = true; end
validateattributes(value,{'double'},{'real','finite','scalar'});
validateattributes(animate,{'logical'},{'scalar'});
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
build_trolley_core;
graphText = fileread(fullfile(root,'config','graph.json'));
configText = fileread(fullfile(root,'config','navigation.json'));
[samples,status] = trolley_core_mex(graphText,configText,mode,value);
names = {'time_s','x_m','y_m','heading_rad','left_mps','right_mps','left_m','right_m'};
result = struct('mode',mode,'target',value,'status',status, ...
    'samples',array2table(samples,'VariableNames',names));
fprintf('%s: %s | %.2f s | x=%.3f m, y=%.3f m, heading=%.2f deg\n', ...
    mode,status,samples(end,1:3),rad2deg(samples(end,4)));
if ~ismember(status,{'COMPLETE','ARRIVED'})
    warning('trolley:incomplete','Simulation ended with status %s.',status);
end
if ~animate, return; end
graph = jsondecode(graphText);
config = jsondecode(configText);
fig = figure('Name','Smart Trolley - MATLAB / shared C++ core','Color','w','Theme','light');
layout = tiledlayout(fig,2,2);
ax = nexttile(layout,[2 1]); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)');
title(ax,sprintf('%s | %s | ideal plant',mode,status));
if strcmp(mode,'navigation')
    nodes = graph.nodes;
    for e = graph.edges'
        a = nodes([nodes.id]==e.from); b = nodes([nodes.id]==e.to);
        plot(ax,[a.x_m b.x_m],[a.y_m b.y_m],'-','Color',[.8 .8 .8]);
    end
    scatter(ax,[nodes.x_m],[nodes.y_m],20,'k','filled');
    text(ax,[nodes.x_m]+.05,[nodes.y_m]+.05,string([nodes.id]));
end
plot(ax,samples(:,2),samples(:,3),'--','Color',[.4 .7 .9]);
trail = plot(ax,NaN,NaN,'b-','LineWidth',1.5);
g = config.geometry;
body = [0 g.wheelbase_m g.wheelbase_m 0 0; -g.caster_track_width_m/2 -g.caster_track_width_m/2 g.caster_track_width_m/2 g.caster_track_width_m/2 -g.caster_track_width_m/2];
wheels = [0 0 g.wheelbase_m g.wheelbase_m; -g.drive_track_width_m/2 g.drive_track_width_m/2 -g.caster_track_width_m/2 g.caster_track_width_m/2];
outline = plot(ax,NaN,NaN,'k-','LineWidth',2);
wheelPlot = plot(ax,NaN,NaN,'ks','MarkerFaceColor','k');
heading = quiver(ax,0,0,0,0,0,'r','LineWidth',2);
xlim(ax,[min(samples(:,2))-1 max(samples(:,2))+1]);
ylim(ax,[min(samples(:,3))-1 max(samples(:,3))+1]);
if strcmp(mode,'navigation')
    xlim(ax,[min([nodes.x_m])-1 max([nodes.x_m])+1]);
    ylim(ax,[min([nodes.y_m])-1 max([nodes.y_m])+1]);
end
vax = nexttile(layout); plot(vax,samples(:,1),samples(:,5:6)); grid(vax,'on');
xlabel(vax,'Time (s)'); ylabel(vax,'Wheel velocity (m/s)'); legend(vax,'Left','Right');
hax = nexttile(layout); plot(hax,samples(:,1),rad2deg(samples(:,4))); grid(hax,'on');
xlabel(hax,'Time (s)'); ylabel(hax,'Continuous heading (deg)');
% Playback is accelerated; all integration samples remain in result.samples.
for k = unique([1:10:size(samples,1) size(samples,1)])
    if ~isgraphics(fig), break; end
    theta = samples(k,4); rot = [cos(theta) -sin(theta); sin(theta) cos(theta)];
    p = samples(k,2:3)'; b = rot*body+p; w = rot*wheels+p;
    set(trail,'XData',samples(1:k,2),'YData',samples(1:k,3));
    set(outline,'XData',b(1,:),'YData',b(2,:));
    set(wheelPlot,'XData',w(1,:),'YData',w(2,:));
    set(heading,'XData',p(1),'YData',p(2),'UData',.35*cos(theta),'VData',.35*sin(theta));
    drawnow limitrate;
end
end
