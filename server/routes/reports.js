import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap, bad } from '../lib/http.js';
import { today } from '../lib/dates.js';

const router = Router();
router.use(authenticate, resolveGym);

// Each report returns { columns, rows } so the frontend can render a table and
// the CSV exporter can serialize uniformly. ?format=csv streams a download.
const REPORTS = {
  'daily-revenue': (gym, q) => {
    const date = q.date || today();
    const rows = db.prepare(
      `SELECT p.created_at AS Time, m.name AS Member, p.kind AS Type, p.mode AS Mode, p.amount AS Amount
       FROM payments p JOIN members m ON m.id=p.member_id
       WHERE p.gym_id=? AND date(p.created_at)=? ORDER BY p.created_at`
    ).all(gym, date);
    return { title: `Daily Revenue — ${date}`, columns: ['Time', 'Member', 'Type', 'Mode', 'Amount'], rows };
  },
  'monthly-revenue': (gym) => {
    const rows = db.prepare(
      `SELECT strftime('%Y-%m-%d', created_at) AS Date, COUNT(*) AS Transactions, SUM(amount) AS Amount
       FROM payments WHERE gym_id=? AND strftime('%Y-%m',created_at)=strftime('%Y-%m','now')
       GROUP BY Date ORDER BY Date`
    ).all(gym);
    return { title: 'Monthly Revenue', columns: ['Date', 'Transactions', 'Amount'], rows };
  },
  attendance: (gym) => {
    const rows = db.prepare(
      `SELECT strftime('%Y-%m-%d', check_in) AS Date, COUNT(*) AS Visits,
              COUNT(DISTINCT member_id) AS UniqueMembers
       FROM attendance WHERE gym_id=? AND check_in >= date('now','-30 day')
       GROUP BY Date ORDER BY Date DESC`
    ).all(gym);
    return { title: 'Attendance (last 30 days)', columns: ['Date', 'Visits', 'UniqueMembers'], rows };
  },
  expired: (gym) => {
    const rows = db.prepare(
      `SELECT name AS Member, phone AS Phone, plan_name AS Plan, end_date AS Expired,
              amount_due AS Due FROM members
       WHERE gym_id=? AND archived=0 AND date(end_date) < date('now') ORDER BY end_date DESC`
    ).all(gym);
    return { title: 'Expired Memberships', columns: ['Member', 'Phone', 'Plan', 'Expired', 'Due'], rows };
  },
  renewals: (gym) => {
    const rows = db.prepare(
      `SELECT m.name AS Member, p.amount AS Amount, p.mode AS Mode, p.created_at AS RenewedOn
       FROM payments p JOIN members m ON m.id=p.member_id
       WHERE p.gym_id=? AND p.kind='renewal' ORDER BY p.created_at DESC`
    ).all(gym);
    return { title: 'Renewals', columns: ['Member', 'Amount', 'Mode', 'RenewedOn'], rows };
  },
  pending: (gym) => {
    const rows = db.prepare(
      `SELECT name AS Member, phone AS Phone, plan_name AS Plan, amount_due AS Due
       FROM members WHERE gym_id=? AND archived=0 AND amount_due > 0 ORDER BY amount_due DESC`
    ).all(gym);
    return { title: 'Pending Payments', columns: ['Member', 'Phone', 'Plan', 'Due'], rows };
  },
};

// GET /api/reports/:type?format=csv&date=...
router.get('/:type', wrap((req, res) => {
  const builder = REPORTS[req.params.type];
  if (!builder) throw bad(`Unknown report: ${req.params.type}`);
  const report = builder(req.gymId, req.query);

  if (req.query.format === 'csv') {
    const csv = toCsv(report.columns, report.rows);
    res.setHeader('Content-Type', 'text/csv');
    res.setHeader('Content-Disposition', `attachment; filename="${req.params.type}.csv"`);
    return res.send(csv);
  }
  res.json(report);
}));

function toCsv(columns, rows) {
  const esc = (v) => {
    const s = v === null || v === undefined ? '' : String(v);
    return /[",\n]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
  };
  const head = columns.map(esc).join(',');
  const body = rows.map((r) => columns.map((c) => esc(r[c])).join(',')).join('\n');
  return `${head}\n${body}`;
}

export default router;
