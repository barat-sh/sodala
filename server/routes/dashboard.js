import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap } from '../lib/http.js';
import { serializeMember } from '../lib/serialize.js';

const router = Router();
router.use(authenticate, resolveGym);

// GET /api/dashboard -> all metrics the dashboard renders in one call.
router.get('/', wrap((req, res) => {
  const g = req.gymId;
  const c = (sql, ...args) => db.prepare(sql).get(g, ...args);

  const total = c('SELECT COUNT(*) v FROM members WHERE gym_id=? AND archived=0').v;
  const active = c(`SELECT COUNT(*) v FROM members WHERE gym_id=? AND archived=0 AND date(end_date) >= date('now')`).v;
  const expired = c(`SELECT COUNT(*) v FROM members WHERE gym_id=? AND archived=0 AND date(end_date) < date('now')`).v;
  const expToday = c(`SELECT COUNT(*) v FROM members WHERE gym_id=? AND archived=0 AND date(end_date) = date('now')`).v;
  const exp5 = c(`SELECT COUNT(*) v FROM members WHERE gym_id=? AND archived=0
                  AND date(end_date) BETWEEN date('now') AND date('now','+5 day')`).v;
  const newThisMonth = c(`SELECT COUNT(*) v FROM members WHERE gym_id=? AND archived=0
                  AND strftime('%Y-%m', created_at) = strftime('%Y-%m','now')`).v;
  const revenue = c(`SELECT COALESCE(SUM(amount),0) v FROM payments WHERE gym_id=?
                  AND strftime('%Y-%m', created_at) = strftime('%Y-%m','now')`).v;
  const pending = c(`SELECT COALESCE(SUM(amount_due),0) v, COUNT(*) c FROM members
                  WHERE gym_id=? AND archived=0 AND amount_due > 0`);
  const att = c(`SELECT COUNT(*) v FROM attendance WHERE gym_id=? AND date(check_in)=date('now')`).v;

  // Expiry alerts: members expiring within 7 days or already expired (most urgent first).
  const expiryRows = db.prepare(
    `SELECT * FROM members WHERE gym_id=? AND archived=0 AND date(end_date) <= date('now','+7 day')
     ORDER BY end_date ASC LIMIT 25`
  ).all(g);

  const recentPayments = db.prepare(
    `SELECT p.id, p.amount, p.mode, p.created_at, m.name AS member_name
     FROM payments p JOIN members m ON m.id = p.member_id
     WHERE p.gym_id=? ORDER BY p.created_at DESC LIMIT 6`
  ).all(g);

  res.json({
    cards: {
      totalMembers: total,
      activeMembers: active,
      expiringIn5: exp5,
      expiredMembers: expired,
      expiringToday: expToday,
      newThisMonth,
      revenueThisMonth: revenue,
      pendingAmount: pending.v,
      pendingMembers: pending.c,
      attendanceToday: att,
    },
    expiryAlerts: expiryRows.map(serializeMember),
    recentPayments,
    revenueByMonth: monthlySeries(g, 'payments', 'SUM(amount)'),
    growthByMonth: monthlySeries(g, 'members', 'COUNT(*)'),
  });
}));

// Returns the last 6 months of an aggregate, zero-filled, oldest first.
function monthlySeries(gymId, table, agg) {
  const rows = db.prepare(
    `SELECT strftime('%Y-%m', created_at) ym, ${agg} v
     FROM ${table} WHERE gym_id=? AND created_at >= date('now','-5 month','start of month')
     GROUP BY ym`
  ).all(gymId);
  const map = Object.fromEntries(rows.map((r) => [r.ym, r.v || 0]));
  const out = [];
  const now = new Date();
  for (let i = 5; i >= 0; i--) {
    const d = new Date(Date.UTC(now.getUTCFullYear(), now.getUTCMonth() - i, 1));
    const ym = d.toISOString().slice(0, 7);
    out.push({ label: d.toLocaleString('en-US', { month: 'short', timeZone: 'UTC' }), value: map[ym] || 0 });
  }
  return out;
}

export default router;
