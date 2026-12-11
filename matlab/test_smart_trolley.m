function test_smart_trolley
for angle = [90 -90 360]
    r = smart_trolley_sim('turn',angle,false);
    assert(strcmp(r.status,'COMPLETE'));
    assert(abs(rad2deg(r.samples.heading_rad(end))-angle)<1);
    assert(hypot(r.samples.x_m(end),r.samples.y_m(end))<.001);
end
for distance = [1 -1]
    r = smart_trolley_sim('straight',distance,false);
    assert(strcmp(r.status,'COMPLETE'));
    assert(abs(r.samples.x_m(end)-distance)<.005);
    assert(abs(r.samples.y_m(end))<.001);
end
r = smart_trolley_sim('navigation',11,false);
assert(strcmp(r.status,'ARRIVED'));
assert(all(isfinite(r.samples{:,:}),'all'));
root = fileparts(fileparts(mfilename('fullpath')));
g = jsondecode(fileread(fullfile(root,'config','graph.json')));
target = g.nodes([g.nodes.id]==11);
assert(hypot(r.samples.x_m(end)-target.x_m,r.samples.y_m(end)-target.y_m)<.3);
try
    smart_trolley_sim('straight',NaN,false);
    error('test:accepted','NaN accepted');
catch e
    assert(~strcmp(e.identifier,'test:accepted'));
end
try
    smart_trolley_sim('navigation',999,false);
    error('test:accepted','Unknown destination accepted');
catch e
    assert(strcmp(e.identifier,'trolley:destination'));
end
disp('MATLAB simulation checks passed.');
end
