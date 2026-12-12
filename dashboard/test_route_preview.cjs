const fs = require('node:fs');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const { test } = require('node:test');
const source = fs.readFileSync(__dirname + '/static/app.js', 'utf8').replace(/\r\n/g, '\n');

async function preview(response) {
    let callback;
    const elements = {
        'route-start': { value: '1' }, 'route-destination': { value: '6' },
        'pose-heading': { value: '0' }, 'route-result': { textContent: '' },
    };
    const nodes = [{ id: 1, name: 'masuk' }, { id: 6, name: 'tujuan' }];
    const context = {
        state: { graph: { nodes, edges: [] }, mission_active: false },
        visualSimulation: { running: false }, missionStarting: false,
        autoRouteTimer: null, autoRouteSignature: '', autoRouteRevision: 0,
        route: null, webgl: null, $: id => elements[id], numeric: () => 0,
        nodeList: () => nodes, obstacleList: () => [],
        clearTimeout() {}, setTimeout(fn) { callback = fn; },
        rebuildRoute3d() {}, drawEditor() {}, setHardwareAvailability() {},
        request: async () => response,
    };
    vm.createContext(context);
    vm.runInContext(source.slice(source.indexOf('function scheduleAutoRoute() {'),
        source.indexOf('\nasync function load()', source.indexOf('function scheduleAutoRoute() {'))), context);
    context.scheduleAutoRoute();
    await callback();
    return { route: context.route, message: elements['route-result'].textContent };
}

test('old running backend gets restart guidance instead of a toFixed exception', async () => {
    const result = await preview({ nodes: [1, 6], distance_m: 4.2 });
    assert.equal(result.route, null);
    assert.match(result.message, /Restart dashboard/);
    assert.doesNotMatch(result.message, /toFixed|TIDAK ADA JALUR/);
});

test('current route response enables the route and shows both time estimates', async () => {
    const response = { nodes: [1, 6], distance_m: 4.2, segments: [],
        estimated_translation_time_s: 42, estimated_mission_time_s: 46 };
    const result = await preview(response);
    assert.equal(result.route, response);
    assert.match(result.message, /42\.0 s/);
    assert.match(result.message, /46\.0 s/);
});
