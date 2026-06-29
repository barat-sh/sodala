// Backend API tests focused on auth, RBAC and tenant isolation.
// Runs the Express app on an ephemeral port against a throwaway database.
import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import { tmpdir } from 'node:os';
import path from 'node:path';
import fs from 'node:fs';

// Point the app at an isolated DB before anything imports db.js.
const TMP_DB = path.join(tmpdir(), `fitdesk-test-${process.pid}.db`);
process.env.DB_PATH = TMP_DB;
process.env.JWT_SECRET = 'test-secret';
process.env.NODE_ENV = 'test';

const { app } = await import('../server/index.js');
await import('../server/seed.js'); // seeds the test DB

let server, base;

before(async () => {
  await new Promise((resolve) => { server = app.listen(0, resolve); });
  base = `http://localhost:${server.address().port}`;
});

after(() => {
  server?.close();
  for (const ext of ['', '-wal', '-shm']) fs.rmSync(TMP_DB + ext, { force: true });
});

async function api(path, { token, gym, method = 'GET', body } = {}) {
  const headers = {};
  if (token) headers.Authorization = 'Bearer ' + token;
  if (gym) headers['X-Gym-Id'] = String(gym);
  if (body) headers['Content-Type'] = 'application/json';
  const res = await fetch(base + path, { method, headers, body: body ? JSON.stringify(body) : undefined });
  const text = await res.text();
  return { status: res.status, body: text ? JSON.parse(text) : null };
}

async function login(email, password) {
  const { body } = await api('/api/auth/login', { method: 'POST', body: { email, password } });
  return body.token;
}

test('login rejects bad credentials', async () => {
  const { status } = await api('/api/auth/login', { method: 'POST', body: { email: 'owner@fitdesk.app', password: 'wrong' } });
  assert.equal(status, 401);
});

test('gym admin sees only their own members', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const { body } = await api('/api/members', { token: iron });
  assert.ok(body.members.length > 0);
  assert.ok(body.members.every((m) => m.gymId === body.members[0].gymId));
});

test('tenant isolation: gym admin cannot read another gym via X-Gym-Id', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const ownGym = (await api('/api/members', { token: iron })).body.members[0].gymId;
  // Attempt to force a different gym context — must be ignored.
  const forced = await api('/api/members', { token: iron, gym: ownGym + 1 });
  assert.ok(forced.body.members.every((m) => m.gymId === ownGym), 'forced gym context must be ignored');
});

test('RBAC: gym admin is forbidden from platform routes', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const { status } = await api('/api/gyms', { token: iron });
  assert.equal(status, 403);
});

test('super admin must supply a gym context for tenant routes', async () => {
  const su = await login('owner@fitdesk.app', 'super123');
  const noCtx = await api('/api/members', { token: su });
  assert.equal(noCtx.status, 400);
  const withCtx = await api('/api/members', { token: su, gym: 1 });
  assert.equal(withCtx.status, 200);
});

test('unauthenticated requests are rejected', async () => {
  const { status } = await api('/api/dashboard');
  assert.equal(status, 401);
});

test('create member computes due and reduces it on payment', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const created = await api('/api/members', {
    token: iron, method: 'POST',
    body: { name: 'Unit Test', phone: '9000000099', packageId: 1, amountPaid: 1000, mode: 'UPI' },
  });
  assert.equal(created.status, 201);
  const id = created.body.member.id;
  assert.equal(created.body.member.due, 500, 'due = fee(1500) - paid(1000)');

  const pay = await api('/api/payments', { token: iron, method: 'POST', body: { memberId: id, amount: 500 } });
  assert.equal(pay.status, 201);
  const after = await api(`/api/members/${id}`, { token: iron });
  assert.equal(after.body.member.due, 0, 'due cleared after payment');
});

test('renew extends the membership term', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const m = (await api('/api/members', { token: iron })).body.members.find((x) => x.name === 'Aisha Khan');
  const before = m.days;
  const renewed = await api(`/api/members/${m.id}/renew`, { token: iron, method: 'POST', body: { packageId: 4, amountPaid: 13000 } });
  assert.equal(renewed.status, 200);
  assert.ok(renewed.body.member.days > before, 'term extended');
});

test('reminder builds a WhatsApp link for the member', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const m = (await api('/api/members', { token: iron })).body.members[0];
  const { status, body } = await api(`/api/reminders/${m.id}`, { token: iron, method: 'POST' });
  assert.equal(status, 200);
  assert.match(body.waUrl, /^https:\/\/wa\.me\/\d+\?text=/);
});

test('CSV report export returns text/csv', async () => {
  const iron = await login('admin@ironfitness.app', 'gym123');
  const res = await fetch(base + '/api/reports/pending?format=csv', { headers: { Authorization: 'Bearer ' + iron } });
  assert.equal(res.status, 200);
  assert.match(res.headers.get('content-type'), /text\/csv/);
});
