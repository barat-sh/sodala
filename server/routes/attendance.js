import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap, required, bad, notFound } from '../lib/http.js';
import { today } from '../lib/dates.js';

const router = Router();
router.use(authenticate, resolveGym);

// GET /api/attendance?date=YYYY-MM-DD  (defaults to today)
router.get('/', wrap((req, res) => {
  const date = req.query.date || today();
  const rows = db.prepare(
    `SELECT a.id, a.check_in, m.id AS member_id, m.name, m.phone
     FROM attendance a JOIN members m ON m.id = a.member_id
     WHERE a.gym_id = ? AND date(a.check_in) = ?
     ORDER BY a.check_in DESC`
  ).all(req.gymId, date);

  const stats = db.prepare(
    `SELECT
       (SELECT COUNT(*) FROM attendance WHERE gym_id=? AND date(check_in)=?) AS today,
       (SELECT COUNT(DISTINCT date(check_in)) FROM attendance WHERE gym_id=?) AS activeDays,
       (SELECT COUNT(*) FROM attendance WHERE gym_id=?) AS total`
  ).get(req.gymId, date, req.gymId, req.gymId);

  const avgDaily = stats.activeDays ? Math.round(stats.total / stats.activeDays) : 0;

  // Peak window: busiest 2-hour block today by check-in hour.
  const peak = db.prepare(
    `SELECT cast(strftime('%H', check_in) AS INTEGER) AS hr, COUNT(*) c
     FROM attendance WHERE gym_id=? AND date(check_in)=? GROUP BY hr ORDER BY c DESC LIMIT 1`
  ).get(req.gymId, date);

  res.json({
    date,
    checkIns: rows,
    stats: {
      today: stats.today,
      avgDaily,
      peak: peak ? `${fmtHour(peak.hr)}–${fmtHour((peak.hr + 2) % 24)}` : '—',
    },
  });
}));

// POST /api/attendance  { memberId }  -> manual check-in
router.post('/', wrap((req, res) => {
  required(req.body, ['memberId']);
  const member = db.prepare('SELECT id FROM members WHERE id = ? AND gym_id = ? AND archived = 0')
    .get(req.body.memberId, req.gymId);
  if (!member) throw bad('Member not found in this gym');
  const info = db.prepare('INSERT INTO attendance (gym_id, member_id) VALUES (?, ?)')
    .run(req.gymId, member.id);
  const row = db.prepare(
    `SELECT a.id, a.check_in, m.id AS member_id, m.name, m.phone
     FROM attendance a JOIN members m ON m.id = a.member_id WHERE a.id = ?`
  ).get(info.lastInsertRowid);
  res.status(201).json({ checkIn: row });
}));

// DELETE /api/attendance/:id  -> undo a check-in
router.delete('/:id', wrap((req, res) => {
  const info = db.prepare('DELETE FROM attendance WHERE id = ? AND gym_id = ?').run(req.params.id, req.gymId);
  if (!info.changes) throw notFound('Check-in not found');
  res.json({ ok: true });
}));

function fmtHour(h) {
  const period = h >= 12 ? 'PM' : 'AM';
  const hr = h % 12 === 0 ? 12 : h % 12;
  return `${hr} ${period}`;
}

export default router;
