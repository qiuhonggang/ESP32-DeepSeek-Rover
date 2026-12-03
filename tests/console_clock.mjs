import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const html = readFileSync(new URL('../main/console.html', import.meta.url), 'utf8');
const source = html.slice(html.indexOf('function updateRemoteClock('), html.indexOf('for (const [i,wheel]'));
const pending = [];
let now = 0;
const context = vm.createContext({
  AbortController, setTimeout, clearTimeout, performance: {now: () => now},
  fetch: () => new Promise(resolve => pending.push(resolve)),
});
vm.runInContext("let remoteClock=null, statusSequence=0, lastStatusSequence=0, key='';" + source, context);
const clock = () => vm.runInContext('remoteClock', context);
function reply(index, epoch, stamp, receivedAt) {
  now = receivedAt;
  pending[index]({
    ok: true, status: 200, headers: {get: () => stamp === null ? null : String(stamp)},
    json: async () => ({nav: {remote_epoch: epoch}}),
  });
}

const initial = context.request('/api/status?view=live');
reply(0, 1, 5000, 5100);
await initial;
assert.equal(clock().offset, -100);

// New uptime already exceeds the best pre-reboot timestamp.
const oldStatus = context.request('/api/status?view=live');
const oldKeep = context.request('/api/control', {cmd:'remote_keep', epoch:1});
const restarted = context.request('/api/status?view=live');
reply(3, 2, 20000, 120100);
await restarted;
assert.equal(clock().epoch, 2);
assert.equal(clock().offset, -100100);
reply(1, 1, 100000, 120110);
assert.equal(await oldStatus, null);
reply(2, 1, 100000, 120120);
await oldKeep;
assert.equal(clock().epoch, 2);
assert.equal(clock().offset, -100100);

const keep = context.request('/api/control', {cmd:'remote_keep', epoch:2});
reply(4, 2, 21050, 121100);
await keep;
assert.equal(clock().offset, -100050);
const missing = context.request('/api/status?view=live');
reply(5, 3, null, 150000);
await missing;
assert.equal(clock(), null);
// At 20 ppm a one-hour session loses 72 milliseconds against the browser.
const drift = context.request('/api/status?view=live');
reply(6, 3, 200000, 200050);
await drift;
for (let step = 1; step <= 3600; step++) {
  context.updateRemoteClock(3, String(200000 + 1000 * step - Math.floor(0.020 * step)), 200050 + 1000 * step);
}
const stampSource = html.slice(html.indexOf('function commandStamp('), html.indexOf('function sendRemote('));
vm.runInContext(stampSource, context);
now = 3800050;
const actualUptime = 3800000 - 72;
const {issued_ms} = context.commandStamp(3);
assert.ok(issued_ms <= actualUptime && issued_ms >= actualUptime - 3);
now += 3000;
assert.throws(() => context.commandStamp(3));
assert.throws(() => context.commandStamp(2));
console.log('PASS reboot, out-of-order status/control, one-hour drift and stale command rejection');
