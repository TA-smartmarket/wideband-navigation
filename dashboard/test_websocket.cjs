const fs = require('node:fs');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const { test } = require('node:test');
const source = fs.readFileSync(__dirname + '/static/app.js', 'utf8').replace(/\r\n/g, '\n');
function harness() {
    let now = 100, releases = 0;
    const sockets = [], timers = new Map(), listeners = {};
    let timerId = 0;
    class WebSocket {
        constructor() { sockets.push(this); }
        close() { this.closed = true; this.onclose?.(); }
    }
    const context = {
        WebSocket, location: { protocol: 'http:', host: 'localhost:8000' },
        performance: { now: () => now }, state: {}, stationReceivedAt: 0,
        releaseDrive: () => releases++, setHardwareAvailability() {},
        recordStationReceipt() {}, hardwareControlReady: () => true, render() {},
        setTimeout: fn => { timers.set(++timerId, fn); return timerId; },
        clearTimeout: id => timers.delete(id), setInterval() {},
        document: { hidden: false, addEventListener: (name, fn) => listeners[name] = fn },
    };
    vm.createContext(context);
    vm.runInContext(source.slice(source.indexOf('let stationSocket ='), source.indexOf('\ninitWebgl();')), context);
    context.connectWebsocket();
    return { context, sockets, timers, listeners, time: n => now = n, releases: () => releases };
}
test('silent socket recovers without refresh, even if close handshake hangs', () => {
    const h = harness();
    h.sockets[0].close = function () { this.closed = true; };
    h.time(4200); h.context.recoverStalledWebsocket();
    assert.equal(h.sockets.length, 2);
    assert.equal(h.sockets[0].closed, true);
    assert.equal(h.sockets[0].onmessage, null);
    assert.equal(h.timers.size, 0);
    assert.equal(h.releases(), 2);
});
test('fresh frames keep socket alive; returning to a stale tab reconnects', () => {
    const h = harness();
    h.time(3900); h.sockets[0].onmessage({ data: '{}' });
    h.time(5000); h.context.recoverStalledWebsocket();
    assert.equal(h.sockets.length, 1);
    h.time(9000); h.listeners.visibilitychange();
    assert.equal(h.sockets.length, 2);
});
test('normal disconnect schedules one reconnect; stale callbacks cannot close replacement', () => {
    const h = harness();
    const oldClose = h.sockets[0].onclose;
    h.sockets[0].onclose();
    assert.equal(h.timers.size, 1);
    [...h.timers.values()][0]();
    oldClose();
    assert.equal(h.sockets.length, 2);
    assert.equal(h.timers.size, 0);
});
