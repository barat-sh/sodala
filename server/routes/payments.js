import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap, required, bad } from '../lib/http.js';

const router = Router();
router.use(authenticate, resolveGym);

// GET /api/payments  -> list + month summary
router.get('/', wrap((req, res) => {
  const rows = db.prepare(
    `SELECT p.id, p.amount, p.mode, p.kind, p.note, p.created_at,
            m.id AS member_id, m.name AS member_name
     FROM payments p JOIN members m ON m.id = p.member_id
     WHERE p.gym_id = ? ORDER BY p.created_at DESC LIMIT 200`
  ).all(req.gymId);

  const collectedThisMonth = db.prepare(
    `SELECT COALESCE(SUM(amount),0) s FROM payments
     WHERE gym_id = ? AND strftime('%Y-%m', created_at) = strftime('%Y-%m','now')`
  ).get(req.gymId).s;

  const pending = db.prepare(
    `SELECT COALESCE(SUM(amount_due),0) s, COUNT(*) c FROM members
     WHERE gym_id = ? AND amount_due > 0 AND archived = 0`
  ).get(req.gymId);

  const txnThisMonth = db.prepare(
    `SELECT COUNT(*) c FROM payments
     WHERE gym_id = ? AND strftime('%Y-%m', created_at) = strftime('%Y-%m','now')`
  ).get(req.gymId).c;

  res.json({
    payments: rows,
    summary: {
      collectedThisMonth,
      pendingAmount: pending.s,
      pendingMembers: pending.c,
      transactions: txnThisMonth,
    },
  });
}));

// POST /api/payments  { memberId, amount, mode, kind?, note? }
// Recording a payment reduces the member's outstanding due.
router.post('/', wrap((req, res) => {
  const b = req.body;
  required(b, ['memberId', 'amount']);
  const amount = Math.round(+b.amount);
  if (!(amount > 0)) throw bad('Amount must be greater than zero');

  const member = db.prepare('SELECT * FROM members WHERE id = ? AND gym_id = ?').get(b.memberId, req.gymId);
  if (!member) throw bad('Member not found in this gym');

  const txn = db.transaction(() => {
    const info = db.prepare(
      `INSERT INTO payments (gym_id, member_id, amount, mode, kind, note)
       VALUES (?, ?, ?, ?, ?, ?)`
    ).run(req.gymId, member.id, amount, b.mode || 'Cash', b.kind || 'due', b.note || '');
    db.prepare('UPDATE members SET amount_due = MAX(0, amount_due - ?) WHERE id = ?')
      .run(amount, member.id);
    return info.lastInsertRowid;
  });
  const id = txn();

  const row = db.prepare(
    `SELECT p.id, p.amount, p.mode, p.kind, p.note, p.created_at, m.name AS member_name
     FROM payments p JOIN members m ON m.id = p.member_id WHERE p.id = ?`
  ).get(id);
  res.status(201).json({ payment: row });
}));

export default router;
