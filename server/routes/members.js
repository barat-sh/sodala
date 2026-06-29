import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap, required, bad, notFound } from '../lib/http.js';
import { serializeMember } from '../lib/serialize.js';
import { today, addDays, daysLeft, statusFromDays } from '../lib/dates.js';

const router = Router();
router.use(authenticate, resolveGym);

// Loads a package owned by the current gym, or throws.
function loadPackage(gymId, packageId) {
  const pkg = db.prepare('SELECT * FROM packages WHERE id = ? AND gym_id = ?').get(packageId, gymId);
  if (!pkg) throw bad('Invalid package for this gym');
  return pkg;
}

// GET /api/members?status=active|soon|exp&search=...
router.get('/', wrap((req, res) => {
  const rows = db.prepare(
    'SELECT * FROM members WHERE gym_id = ? AND archived = 0 ORDER BY end_date ASC'
  ).all(req.gymId);

  let members = rows.map(serializeMember);

  const { status, search } = req.query;
  if (status && status !== 'all') {
    members = members.filter((m) => m.status === status);
  }
  if (search) {
    const q = String(search).toLowerCase();
    members = members.filter(
      (m) => m.name.toLowerCase().includes(q) || m.phone.includes(q) || String(m.id) === q
    );
  }
  res.json({ members });
}));

// GET /api/members/:id  (with payment + attendance history)
router.get('/:id', wrap((req, res) => {
  const row = db.prepare('SELECT * FROM members WHERE id = ? AND gym_id = ?').get(req.params.id, req.gymId);
  if (!row) throw notFound('Member not found');
  const payments = db.prepare(
    'SELECT id, amount, mode, kind, note, created_at FROM payments WHERE member_id = ? ORDER BY created_at DESC'
  ).all(row.id);
  const visits = db.prepare(
    'SELECT id, check_in FROM attendance WHERE member_id = ? ORDER BY check_in DESC LIMIT 30'
  ).all(row.id);
  res.json({ member: serializeMember(row), payments, attendance: visits });
}));

// POST /api/members  -> create member + initial payment
router.post('/', wrap((req, res) => {
  const b = req.body;
  required(b, ['name', 'phone', 'packageId']);
  const pkg = loadPackage(req.gymId, b.packageId);

  const start = b.startDate || today();
  const end = addDays(start, pkg.duration_days);
  const fee = pkg.price;
  const paid = Number.isFinite(+b.amountPaid) ? Math.max(0, +b.amountPaid) : fee;
  const due = Math.max(0, fee - paid);

  const info = db.prepare(
    `INSERT INTO members (gym_id, name, phone, email, gender, dob, emergency_contact,
                          package_id, plan_name, fee, start_date, end_date, amount_due)
     VALUES (@gym_id,@name,@phone,@email,@gender,@dob,@emergency,@pkg,@plan,@fee,@start,@end,@due)`
  ).run({
    gym_id: req.gymId,
    name: String(b.name).trim(),
    phone: String(b.phone).trim(),
    email: b.email || '',
    gender: b.gender || '',
    dob: b.dob || null,
    emergency: b.emergencyContact || '',
    pkg: pkg.id,
    plan: pkg.name,
    fee,
    start,
    end,
    due,
  });

  if (paid > 0) {
    db.prepare(
      `INSERT INTO payments (gym_id, member_id, amount, mode, kind)
       VALUES (?, ?, ?, ?, 'membership')`
    ).run(req.gymId, info.lastInsertRowid, paid, b.mode || 'Cash');
  }

  const row = db.prepare('SELECT * FROM members WHERE id = ?').get(info.lastInsertRowid);
  res.status(201).json({ member: serializeMember(row) });
}));

// PUT /api/members/:id -> edit profile fields (not membership term)
router.put('/:id', wrap((req, res) => {
  const row = db.prepare('SELECT * FROM members WHERE id = ? AND gym_id = ?').get(req.params.id, req.gymId);
  if (!row) throw notFound('Member not found');
  const b = req.body;
  db.prepare(
    `UPDATE members SET name=@name, phone=@phone, email=@email, gender=@gender,
       dob=@dob, emergency_contact=@emergency WHERE id=@id AND gym_id=@gym`
  ).run({
    id: row.id,
    gym: req.gymId,
    name: b.name ?? row.name,
    phone: b.phone ?? row.phone,
    email: b.email ?? row.email,
    gender: b.gender ?? row.gender,
    dob: b.dob ?? row.dob,
    emergency: b.emergencyContact ?? row.emergency_contact,
  });
  const updated = db.prepare('SELECT * FROM members WHERE id = ?').get(row.id);
  res.json({ member: serializeMember(updated) });
}));

// POST /api/members/:id/renew -> extend membership with a new term + payment
router.post('/:id/renew', wrap((req, res) => {
  const row = db.prepare('SELECT * FROM members WHERE id = ? AND gym_id = ?').get(req.params.id, req.gymId);
  if (!row) throw notFound('Member not found');
  const b = req.body;
  const pkg = loadPackage(req.gymId, b.packageId || row.package_id);

  // Renew from today if already expired, otherwise stack on the remaining term.
  const base = daysLeft(row.end_date) > 0 ? row.end_date : today();
  const start = b.startDate || today();
  const end = addDays(base, pkg.duration_days);
  const fee = pkg.price;
  const paid = Number.isFinite(+b.amountPaid) ? Math.max(0, +b.amountPaid) : fee;
  const newDue = Math.max(0, row.amount_due + fee - paid);

  db.prepare(
    `UPDATE members SET package_id=?, plan_name=?, fee=?, start_date=?, end_date=?, amount_due=?
     WHERE id=? AND gym_id=?`
  ).run(pkg.id, pkg.name, fee, start, end, newDue, row.id, req.gymId);

  if (paid > 0) {
    db.prepare(
      `INSERT INTO payments (gym_id, member_id, amount, mode, kind)
       VALUES (?, ?, ?, ?, 'renewal')`
    ).run(req.gymId, row.id, paid, b.mode || 'Cash');
  }

  const updated = db.prepare('SELECT * FROM members WHERE id = ?').get(row.id);
  res.json({ member: serializeMember(updated) });
}));

// DELETE /api/members/:id -> soft-delete (archive) to preserve payment history
router.delete('/:id', wrap((req, res) => {
  const info = db.prepare('UPDATE members SET archived = 1 WHERE id = ? AND gym_id = ?')
    .run(req.params.id, req.gymId);
  if (!info.changes) throw notFound('Member not found');
  res.json({ ok: true });
}));

export default router;
