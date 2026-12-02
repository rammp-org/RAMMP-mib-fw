// Run offline with node --test tools/mib_panel/seat_elevation.test.cjs.
const test = require('node:test');
const assert = require('node:assert/strict');
const { readFileSync } = require('node:fs');
const { join } = require('node:path');
const vm = require('node:vm');

const context = vm.createContext({ performance, TextDecoder, TextEncoder, setTimeout, clearTimeout });
for (const file of ['mib_link.js', 'mib_sim.js']) {
  vm.runInContext(readFileSync(join(__dirname, file), 'utf8'), context, { filename: file });
}
const { MibLink, SimMib } = vm.runInContext('({ MibLink, SimMib })', context);

function fixture(commissioned = true) {
  const sim = new SimMib(bytes => link.onBytes(bytes), commissioned);
  const link = new MibLink({ send: bytes => sim.receive(bytes) });
  link.open = true;
  sim.state = 1;
  sim.estop.latched = false;
  return { sim, link };
}

test('level command uses axis 2 and a little-endian absolute float, then reports encoder motion', async () => {
  const { sim, link } = fixture();
  const capture = sim.handle.bind(sim);
  sim.handle = frame => {
    if (frame.type === 7) assert.deepEqual([...frame.payload], [2, 0, 0, 220, 66]); // 110.0 mm
    capture(frame);
  };
  assert.equal((await link.status()).seat_elevation_ready, true);
  await link.seat(2, 110);
  sim.handle = capture;
  assert.equal((await link.status()).seat[2], 100);
  sim.now = () => 2;
  sim.lastStep = 1.95;
  sim.step();
  assert.equal((await link.status()).seat[2], 101);
  assert.equal((await link.status()).seat_elevation_outcome, 'moving');
  assert.equal((await link.status()).seat_elevation_ready, false);
  for (let i = 0; i < 12; i++) {
    sim.now = () => 2.05 + i * 0.05;
    sim.step();
  }
  assert.equal((await link.status()).seat_elevation_outcome, 'arrived');
  await link.seat(2, 100);
  sim.estop.latched = true;
  sim.step();
  assert.equal((await link.status()).seat_elevation_outcome, 'stopped');
});

test('missing leg feedback makes elevation unavailable', async () => {
  const { link } = fixture(false);
  const status = await link.status();
  assert.equal(status.seat_pose_valid, false);
  assert.equal(status.seat[2], null);
  await assert.rejects(link.seat(2, 110), /unavailable/);
});

test('inhibited and unreachable targets are refused without setting any leg target', async () => {
  for (const inhibit of [
    s => { s.liftLegs[0].leg.commissioned = false; },
    s => { s.liftLegs[0].leg.cal = true; },
    s => { s.liftLegs[0].leg.online = false; },
    s => { s.estop.latched = true; },
    s => { s.state = 3; },
  ]) {
    const { sim, link } = fixture();
    inhibit(sim);
    assert.equal((await link.status()).seat_elevation_ready, false);
    await assert.rejects(link.seat(2, 110), /unavailable/);
    assert.ok(sim.legs.every(l => l.target === null));
  }
  const { sim, link } = fixture();
  await assert.rejects(link.seat(2, 250), /outside simulated leg travel/);
  assert.ok(sim.legs.every(l => l.target === null));
});

test('an unrelated error cannot resolve a pending elevation request', async () => {
  const { sim, link } = fixture();
  let release;
  link.t.send = bytes => { release = () => sim.receive(bytes); };
  const pending = link.seat(2, 110);
  sim.err(5, 'drive refused');
  release();
  await pending;
});
