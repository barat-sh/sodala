import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap, required, notFound } from '../lib/http.js';
import { serializePackage } from '../lib/serialize.js';

const router = Router();
router.use(authenticate, resolveGym);

// GET /api/packages
router.get('/', wrap((req, res) => {
  const rows = db.prepare('SELECT * FROM packages WHERE gym_id = ? ORDER BY price ASC').all(req.gymId);
  res.json({ packages: rows.map(serializePackage) });
}));

// POST /api/packages
router.post('/', wrap((req, res) => {
  const b = req.body;
  required(b, ['name', 'price', 'durationDays']);
  const features = Array.isArray(b.features) ? b.features : [];
  const info = db.prepare(
    `INSERT INTO packages (gym_id, name, price, duration_days, features, active)
     VALUES (?, ?, ?, ?, ?, ?)`
  ).run(req.gymId, String(b.name).trim(), Math.round(+b.price), Math.round(+b.durationDays),
        JSON.stringify(features), b.active === false ? 0 : 1);
  const row = db.prepare('SELECT * FROM packages WHERE id = ?').get(info.lastInsertRowid);
  res.status(201).json({ package: serializePackage(row) });
}));

// PUT /api/packages/:id
router.put('/:id', wrap((req, res) => {
  const row = db.prepare('SELECT * FROM packages WHERE id = ? AND gym_id = ?').get(req.params.id, req.gymId);
  if (!row) throw notFound('Package not found');
  const b = req.body;
  db.prepare(
    `UPDATE packages SET name=@name, price=@price, duration_days=@dur, features=@features, active=@active
     WHERE id=@id AND gym_id=@gym`
  ).run({
    id: row.id,
    gym: req.gymId,
    name: b.name ?? row.name,
    price: b.price !== undefined ? Math.round(+b.price) : row.price,
    dur: b.durationDays !== undefined ? Math.round(+b.durationDays) : row.duration_days,
    features: b.features !== undefined ? JSON.stringify(b.features) : row.features,
    active: b.active !== undefined ? (b.active ? 1 : 0) : row.active,
  });
  const updated = db.prepare('SELECT * FROM packages WHERE id = ?').get(row.id);
  res.json({ package: serializePackage(updated) });
}));

// DELETE /api/packages/:id  (blocked if members still reference it)
router.delete('/:id', wrap((req, res) => {
  const inUse = db.prepare(
    'SELECT COUNT(*) c FROM members WHERE package_id = ? AND gym_id = ? AND archived = 0'
  ).get(req.params.id, req.gymId).c;
  if (inUse > 0) {
    // Deactivate instead of deleting so historic members keep their plan name.
    db.prepare('UPDATE packages SET active = 0 WHERE id = ? AND gym_id = ?').run(req.params.id, req.gymId);
    return res.json({ ok: true, deactivated: true, reason: `${inUse} member(s) still on this plan` });
  }
  const info = db.prepare('DELETE FROM packages WHERE id = ? AND gym_id = ?').run(req.params.id, req.gymId);
  if (!info.changes) throw notFound('Package not found');
  res.json({ ok: true });
}));

export default router;
