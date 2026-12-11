// Exercise the actual UI key handlers without a browser or motor connection.
const fs = require('node:fs');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const { test } = require('node:test');
const source = fs.readFileSync(__dirname + '/static/app.js', 'utf8');

test('E-stop button distinguishes confirmed latch, ready, and unknown status', () => {
    const begin = source.indexOf('if (button.dataset.command === "estop")');
    const end = source.indexOf('if (button.dataset.command === "navigation.start")', begin);
    for (const [connected, estop, age, label, pressed, latched] of [
        [true, true, 100, 'AKTIF', 'true', true],
        [true, false, 100, 'SIAP', 'false', false],
        [true, true, 2000, '?', 'mixed', false],
        [false, false, 100, '?', 'mixed', false],
        [true, false, undefined, '?', 'mixed', false],
    ]) {
        const classes = {}, attributes = {};
        const button = { dataset: { command: 'estop' },
            classList: { toggle: (key, value) => { classes[key] = value; } },
            setAttribute: (key, value) => { attributes[key] = value; } };
        vm.runInNewContext(source.slice(begin, end), {
            button, connected, estop, hardwareMode: true,
            state: { connection: { connected: true }, telemetry_age_ms: { telemetry: age } },
        });
        assert.ok(button.textContent.includes(label));
        assert.equal(attributes['aria-pressed'], pressed);
        assert.equal(classes['estop-latched'], latched);
        assert.equal(button.disabled, false); // Stop remains available even with stale telemetry.
    }
});

test('navigation buttons explain E-stop and require device-confirmed arming', () => {
    const begin = source.indexOf('function setHardwareAvailability()');
    const end = source.indexOf('\nfunction render()', begin);
    for (const [ready, navState, armed, blocked, hint] of [
        [false, 'IDLE', false, true, 'hubungkan ESP32'],
        [true, 'EMERGENCY_STOP', true, true, 'RESET E-STOP'],
        [true, 'IDLE', false, true, 'menunggu ARM'],
        [true, 'IDLE', true, false, 'ARM diterima'],
    ]) {
        const elements = new Map();
        const get = id => {
            if (!elements.has(id)) elements.set(id, { value: '', style: {}, dataset: {}, classList: { toggle() {} } });
            return elements.get(id);
        };
        get('position-source').value = 'encoder_odometry';
        const buttons = ['navigation.arm', 'navigation.start', 'navigation.resume'].map(command => ({ dataset: { command } }));
        const context = { state: { mode: 'hardware', connection: { connected: ready }, telemetry: { source_mode: 0, navigation: { state: navState, armed } } },
            hardwareControlReady: () => ready, $: get, route: {}, missionStarting: false, visualSimulation: { running: false },
            webgl: null, canvas: { style: {} }, document: { activeElement: null, querySelectorAll: selector => selector.startsWith('[data-command]') ? buttons : [] } };
        vm.runInNewContext(source.slice(begin, end) + '\nsetHardwareAvailability();', context);
        assert.equal(buttons[1].disabled, blocked);
        assert.equal(get('release-estop').hidden, navState !== 'EMERGENCY_STOP');
        assert.ok(get('navigation-readiness').textContent.includes(hint));
        if (navState === 'EMERGENCY_STOP') {
            assert.equal(buttons[0].disabled, true);
            assert.equal(buttons[2].disabled, true);
            assert.equal(get('send-destination').disabled, true);
        }
    }
});

test('ARM explanation identifies mock source and missing preparation', () => {
    const begin = source.indexOf('const navigationReason =');
    const end = source.indexOf('const serialTransport', begin);
    for (const [telemetry, expected] of [
        [{source_mode:1}, /Mode mock UWB/],
        [{pose_reset_count:0}, /Pose awal belum/],
        [{position_fresh:false}, /posisi belum valid/],
        [{navigation:{destination_node:-1}}, /Tujuan belum dikirim/],
        [{encoder_healthy:false,encoder_diagnostics:{left_status:103,right_status:103,
            left_read:{ok:true},right_read:{ok:true}}}, /Sensor terbaca.*PREPARE MISSION/],
        [{encoder_healthy:false,encoder_diagnostics:{left_status:103,right_status:48,
            left_read:{ok:true},right_read:{ok:true}}}, /pembacaan encoder belum valid/],
        [{encoder_healthy:false}, /pembacaan encoder belum valid/],
    ]) {
        const output = {};
        vm.runInNewContext(source.slice(begin,end), {hardwareMode:true, connected:true,
            estop:false, state:{telemetry}, $:()=>output});
        assert.match(output.textContent, expected);
    }
});

test('right tracking latch identifies the failed wheel in the start explanation', () => {
    const begin = source.indexOf('const navigationReason =');
    const end = source.indexOf('const serialTransport', begin);
    const output = {};
    vm.runInNewContext(source.slice(begin, end), {
        hardwareMode: true, connected: true, estop: true,
        state: { telemetry: { fault_reason: 'right_tracking' } }, $: () => output,
    });
    assert.match(output.textContent, /right_tracking/);
    assert.match(output.textContent, /roda kanan/);
    assert.match(output.textContent, /RESET E-STOP/);
});

test('automatic fault stop is distinct from the operator E-stop', () => {
    const output = {};
    const begin = source.indexOf('const navigationReason =');
    const end = source.indexOf('const serialTransport', begin);
    vm.runInNewContext(source.slice(begin, end), {
        hardwareMode: true, connected: true, estop: false,
        state: { telemetry: { fault_stop: true, fault_reason: 'right_tracking' } }, $: () => output,
    });
    assert.match(output.textContent, /E-stop tidak aktif/);
    assert.match(output.textContent, /STOP NAVIGATION/);
    const start = source.indexOf('const navState =');
    const finish = source.indexOf('const routeDistance', start);
    assert.equal(vm.runInNewContext(source.slice(start, finish) + '\nnavState;', {
        state: { mode: 'hardware' }, telemetry: { fault_stop: true, navigation: { state: 'IDLE', execution_state: 'IDLE' } },
    }), 'FAULT_STOP');
});
test('encoder status distinguishes disabled, missing, stale, failed and healthy feedback', () => {
    const start = source.indexOf('$("position-verification").textContent =');
    const end = source.indexOf('$("metric-state")', start);
    const cases = [
        [{ encoder_feedback_enabled: false }, {}, {}, 'nonaktif'],
        [{ encoder_feedback_enabled: true }, {}, {}, 'Menunggu telemetri'],
        [{}, { wheel_timestamp_ms: 10 }, { wheel_telemetry: 2000 }, 'terlambat'],
        [{}, { wheel_timestamp_ms: 10, encoder_healthy: false }, { wheel_telemetry: 10 }, 'gagal'],
        [{}, { wheel_timestamp_ms: 10, encoder_healthy: true }, { wheel_telemetry: 10 }, 'kiri/kanan sehat'],
    ];
    for (const [device_config, telemetry, telemetry_age_ms, expected] of cases) {
        const output = {};
        vm.runInNewContext(source.slice(start, end), {
            state: { mode: 'hardware', device_config, telemetry_age_ms }, telemetry,
            $: id => id === 'position-source' ? { value: 'encoder_odometry' } : output,
        });
        assert.ok(output.textContent.includes(expected), output.textContent);
    }
});
test('navigation faults remain visible over an idle executor', () => {
    const start = source.indexOf('const navState =');
    const end = source.indexOf('const routeDistance', start);
    for (const state of ['EMERGENCY_STOP', 'ERROR', 'IDLE']) {
        const context = {
            state: { mode: 'hardware' },
            telemetry: { navigation: { state, execution_state: 'IDLE' } },
        };
        assert.equal(vm.runInNewContext(source.slice(start, end) + '\nnavState;', context), state);
    }
});
function harness() {
    const events = {}, timers = [], sent = [];
    const element = { classList: { toggle() {}, remove() {}, add() {} } };
    const context = {
        held: new Set(), state: { mode: 'hardware', connection: { connected: true } },
        stationReceivedAt: 1000, telemetryReceivedAt: 1000,
        performance: { now: () => 1000 },
        document: { activeElement: { tagName: 'DIV', closest: () => null },
                    querySelector: () => element, querySelectorAll: () => [],
                    addEventListener() {} },
        window: { addEventListener: (name, callback) => { events[name] = callback; } },
        $: () => element, control: (...args) => sent.push(args), resetCamera() {},
        setHardwareAvailability() {}, numeric: id => id === 'linear' ? 0.2 : 0.5,
        setInterval: callback => timers.push(callback),
    };
    vm.createContext(context);
    // CRLF checkouts use the same source boundaries after normalisation.
    const normalized = source.replace(/\r\n/g, '\n');
    const start = normalized.indexOf('function commandFromKeys(');
    const end = normalized.indexOf('\ndocument\n', start);
    vm.runInContext(normalized.slice(start, end), context);
    const listeners = normalized.indexOf('window.addEventListener("keydown"');
    const finish = normalized.indexOf('setInterval(() => {\n    $("clock")', listeners);
    vm.runInContext(normalized.slice(listeners, finish), context);
    const key = (value, extra = {}) => ({ key: value, code: 'Key' + value.toUpperCase(), preventDefault() {}, ...extra });
    return { context, events, timers, sent, key };
}
test('typing in forms and modified shortcuts cannot drive motors', () => {
    const h = harness();
    h.context.document.activeElement.closest = () => ({});
    h.events.keydown(h.key('w'));
    h.timers[0]();
    assert.equal(h.sent.length, 0);
    h.context.document.activeElement.closest = () => null;
    h.events.keydown(h.key('w', { ctrlKey: true }));
    assert.equal(h.context.held.size, 0);
});
test('unrelated keyup cannot stop an autonomous route', () => {
    const h = harness();
    h.events.keyup(h.key('Enter'));
    h.events.keyup(h.key('a'));
    assert.equal(h.sent.length, 0);
});
test('manual key heartbeat stops on release and on stale connection', () => {
    const h = harness();
    h.events.keydown(h.key('w'));
    h.timers[0]();
    assert.equal(h.sent[0][1].linear_mps, 0.2);
    assert.equal(h.sent[0][1].angular_radps, 0);
    h.events.keyup(h.key('w'));
    assert.equal(h.sent.at(-1)[1].linear_mps, 0);
    h.events.keydown(h.key('w'));
    h.context.performance.now = () => 3000;
    h.timers[0]();
    assert.equal(h.context.held.size, 0);
    assert.equal(h.sent.at(-1)[1].linear_mps, 0);
});

test('W and S send opposite straight commands without angular velocity', () => {
    for (const [key, expected] of [['w', .2], ['s', -.2]]) {
        const h = harness();
        h.events.keydown(h.key(key));
        h.timers[0]();
        assert.equal(h.sent.at(-1)[1].linear_mps, expected);
        assert.equal(h.sent.at(-1)[1].angular_radps, 0);
        h.events.keyup(h.key(key));
        assert.equal(h.sent.at(-1)[1].linear_mps, 0);
    }
});

test('A/Q turn left and D/E turn right without translation', () => {
    for (const [key, expected] of [['a', .5], ['q', .5], ['d', -.5], ['e', -.5]]) {
        const h = harness();
        h.events.keydown(h.key(key));
        h.timers[0]();
        assert.equal(h.sent.at(-1)[1].linear_mps, 0);
        assert.equal(h.sent.at(-1)[1].angular_radps, expected);
        h.events.keyup(h.key(key));
        assert.equal(h.sent.at(-1)[1].angular_radps, 0);
    }
});

test('reset start stops before setting selected pose and requires device confirmation', async () => {
    const begin = source.indexOf('$("reset-start-pose").onclick');
    const end = source.indexOf('$("route-destination").onchange', begin);
    for (const healthy of [true, false]) {
        const elements = {}, sent = [], notices = [];
        let now = 0, polls = 0;
        const context = {
            $: id => elements[id] ??= {}, missionStarting: false, state: {},
            hardwareControlReady: () => true, selectedStartNode: () => ({x_m:3.3,y_m:1.2}),
            numeric: () => 1.57, releaseDrive() {}, setHardwareAvailability() {},
            performance: {now:()=>now}, setTimeout: fn => {now+=150;fn();},
            control: async (type, data) => {sent.push({type,data}); return {};},
            request: async () => {
                polls++;
                return {telemetry_age_ms:{wheel_telemetry:10}, telemetry:{encoder_healthy:healthy,
                    left:{target_rpm:polls===1?5:0,actual_rpm:0}, right:{target_rpm:0,actual_rpm:0},
                    pose_reset_count:polls>2?2:1, odometry_pose:{valid:true,x_m:3.3,y_m:1.2,heading_rad:1.57}}};
            }, toast: (...args)=>notices.push(args),
        };
        vm.runInNewContext(source.slice(begin,end),context);
        await elements['reset-start-pose'].onclick();
        assert.equal(sent[0].type,'navigation.stop');
        assert.equal(sent.length,healthy?2:1);
        if (healthy) {
            assert.equal(sent[1].type,'odometry.set_pose');
            assert.deepEqual(JSON.parse(JSON.stringify(sent[1].data)),{x_m:3.3,y_m:1.2,heading_rad:1.57});
            assert.equal(notices.at(-1)[0],'Posisi awal direset');
        } else assert.equal(notices.at(-1)[0],'Reset belum dikonfirmasi');
        assert.equal(context.missionStarting,false);
        assert.ok(!sent.some(c=>['navigation.start','estop.reset','encoder.zero'].includes(c.type)));
    }
});

test('reset recovers rejected encoder samples once before confirming the start pose', async () => {
    const begin = source.indexOf('$("reset-start-pose").onclick');
    const end = source.indexOf('$("route-destination").onchange', begin);
    const elements = {}, sent = [], notices = [];
    let now = 0, polls = 0;
    const context = {
        $: id => elements[id] ??= {}, missionStarting: false, state: {},
        hardwareControlReady: () => true, selectedStartNode: () => ({x_m: .9,y_m:1.2}),
        numeric: () => 0, releaseDrive() {}, setHardwareAvailability() {},
        performance: {now:()=>now}, setTimeout: fn => {now+=150;fn();},
        control: async type => {sent.push(type);return true;},
        request: async () => {
            polls++;
            return {telemetry_age_ms:{wheel_telemetry:10},telemetry:{
                encoder_healthy:polls>=3, pose_reset_count:polls>=4?3:polls>=3?2:1,
                encoder_diagnostics:{left_read:{ok:true},right_read:{ok:true}},
                left:{target_rpm:0,actual_rpm:0},right:{target_rpm:0,actual_rpm:0},
                odometry_pose:{valid:polls>=3,x_m:.9,y_m:1.2,heading_rad:0}}};
        }, toast: (...args)=>notices.push(args),
    };
    vm.runInNewContext(source.slice(begin,end),context);
    await elements['reset-start-pose'].onclick();
    assert.deepEqual(sent,['navigation.stop','encoder.zero','odometry.set_pose']);
    assert.equal(notices.at(-1)[0],'Posisi awal direset');
    assert.equal(context.missionStarting,false);
});
