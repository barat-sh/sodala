// End-to-end UI smoke test driven by Playwright (Chromium).
// Assumes the server is already running on PORT (default 3000).
import { chromium } from 'playwright';

const BASE = process.env.BASE || 'http://localhost:3000';
const errors = [];
const log = (...a) => console.log('•', ...a);

const browser = await chromium.launch({ executablePath: '/opt/pw-browsers/chromium' });
const page = await browser.newPage();
page.setDefaultTimeout(8000);
page.on('console', (m) => {
  // Ignore failed external resource loads (e.g. Google Fonts blocked by the
  // egress proxy in CI) — these are not application errors.
  const t = m.text();
  if (m.type() === 'error' && !/Failed to load resource/.test(t)) errors.push('console: ' + t);
});
page.on('pageerror', (e) => errors.push('pageerror: ' + e.message));

async function expect(cond, msg) { if (!cond) throw new Error('ASSERT FAILED: ' + msg); log('ok:', msg); }

try {
  // 1. Login as gym admin
  await page.goto(BASE, { waitUntil: 'domcontentloaded', timeout: 15000 });
  await page.waitForSelector('#loginScreen:not([hidden])');
  await page.fill('#li-email', 'admin@ironfitness.app');
  await page.fill('#li-pass', 'gym123');
  await page.click('#loginBtn');
  await page.waitForSelector('#appRoot:not([hidden])', { timeout: 5000 });
  await expect(true, 'gym admin logged in');

  // Super Admin nav hidden for gym admin
  const superHidden = await page.isHidden('.nav-item[data-view="super"]');
  await expect(superHidden, 'super admin nav hidden for gym admin');

  // 2. Dashboard cards populated
  await page.waitForSelector('#dashCards .card');
  const cardCount = await page.$$eval('#dashCards .card', (els) => els.length);
  await expect(cardCount === 8, `dashboard shows 8 cards (got ${cardCount})`);
  const totalMembers = await page.$eval('#dashCards .card .val', (el) => el.textContent.trim());
  await expect(totalMembers === '10', `total members = 10 (got ${totalMembers})`);

  // 3. Members view + filter
  await page.click('.nav-item[data-view="members"]');
  await page.waitForSelector('#membersTable tbody tr');
  const memberRows = await page.$$eval('#membersTable tbody tr', (els) => els.length);
  await expect(memberRows === 10, `members list shows 10 (got ${memberRows})`);
  await page.click('.chip[data-filter="exp"]');
  await page.waitForTimeout(300);
  const expRows = await page.$$eval('#membersTable tbody tr', (els) => els.length);
  await expect(expRows === 2, `expired filter shows 2 (got ${expRows})`);
  await page.click('.chip[data-filter="all"]');
  await page.waitForTimeout(200);

  // 4. Search
  await page.fill('#globalSearch', 'rohit');
  await page.waitForTimeout(400);
  const searchRows = await page.$$eval('#membersTable tbody tr', (els) => els.map((e) => e.textContent));
  await expect(searchRows.length === 1 && /Rohit/.test(searchRows[0]), 'search finds Rohit');
  await page.fill('#globalSearch', '');
  await page.waitForTimeout(300);

  // 5. Add member
  await page.click('.nav-item[data-view="add"]');
  await page.waitForSelector('#view-add.active');
  await page.waitForFunction(() => document.querySelectorAll('#a-plan option').length > 0);
  await page.fill('#a-name', 'QA Tester');
  await page.fill('#a-phone', '9012345678');
  await page.fill('#a-paid', '1500');
  await page.click('#addBtn');
  await page.waitForTimeout(600);
  await page.fill('#globalSearch', 'QA Tester');
  await page.waitForTimeout(400);
  const added = await page.$$eval('#membersTable tbody tr', (els) => els.length);
  await expect(added === 1, 'newly added member is searchable');
  await page.fill('#globalSearch', '');
  await page.waitForTimeout(300);

  // 6. Packages
  await page.click('.nav-item[data-view="packages"]');
  await page.waitForSelector('#pkgGrid .pkg');
  const pkgCount = await page.$$eval('#pkgGrid .pkg:not(.add)', (els) => els.length);
  await expect(pkgCount === 4, `4 packages shown (got ${pkgCount})`);

  // 7. Attendance
  await page.click('.nav-item[data-view="attendance"]');
  await page.waitForSelector('#attTable tbody tr');
  const att = await page.$$eval('#attTable tbody tr', (els) => els.length);
  await expect(att === 5, `5 check-ins today (got ${att})`);

  // 8. Payments
  await page.click('.nav-item[data-view="payments"]');
  await page.waitForSelector('#payTable tbody tr');
  const pay = await page.$$eval('#payTable tbody tr', (els) => els.length);
  await expect(pay > 0, `payments listed (got ${pay})`);

  // 9. Reports modal + (skip download in headless)
  await page.click('.nav-item[data-view="reports"]');
  await page.waitForSelector('#repGrid .rep');
  await page.click('[data-rep="pending"]');
  await page.waitForSelector('#modal.show table');
  await expect(true, 'report modal opens');
  await page.click('#modal [data-close]');
  await page.waitForTimeout(300);

  // 10. Logout (in-page transition back to login)
  await page.click('#logoutBtn');
  await page.waitForSelector('#loginScreen:not([hidden])', { timeout: 8000 });
  await expect(await page.isHidden('#appRoot'), 'logout returns to login (app hidden)');

  // 11. Super admin login + tenant management
  await page.fill('#li-email', 'owner@fitdesk.app');
  await page.fill('#li-pass', 'super123');
  await page.click('#loginBtn');
  await page.waitForSelector('#view-super.active', { timeout: 5000 });
  await page.waitForSelector('#gymTable tbody tr');
  const gymRows = await page.$$eval('#gymTable tbody tr', (els) => els.length);
  await expect(gymRows === 5, `super admin sees 5 gyms (got ${gymRows})`);

  // Enter a gym context
  await page.click('#gymTable [data-manage]');
  await page.waitForSelector('#view-dashboard.active', { timeout: 5000 });
  await page.waitForSelector('#ctxBar:not([hidden])');
  await expect(true, 'super admin can enter a gym context');
  const ctxText = await page.textContent('#ctxBar');
  await expect(/Managing/.test(ctxText), 'context bar shows managed gym');

  console.log('\nALL UI TESTS PASSED');
} catch (err) {
  console.error('\nUI TEST FAILED:', err.message);
  errors.push(err.message);
} finally {
  if (errors.length) console.error('\nErrors captured:\n' + errors.join('\n'));
  await browser.close();
  process.exit(errors.length ? 1 : 0);
}
