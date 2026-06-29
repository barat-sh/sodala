import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, authorize, hashPassword as hash } from '../auth.js';
import { wrap, required, notFound, bad } from '../lib/http.js';
import { serializeGym } from '../lib/serialize.js';

const router = Router();
// Platform-level: super admin only.
router.use(authenticate, authorize('super_admin'));

const DEFAULT_PACKAGES = [
  { name: 'Monthly',     price: 1500,  duration_days: 30,  features: ['Full gym access', 'Locker facility'] },
  { name: 'Quarterly',   price: 4000,  duration_days: 90,  features: ['Full gym access', '1 free PT session'] },
  { name: 'Half-Yearly', price: 7500,  duration_days: 180, features: ['Full gym access', '3 free PT sessions'] },
  { name: 'Annual',      price: 13000, duration_days: 365, features: ['Full gym access', 'Diet consultation'] },
];

// GET /api/gyms -> all gyms with live member counts + platform summary
router.get('/', wrap((req, res) => {
  const gyms = db.prepare(
    `SELECT g.*, (SELECT COUNT(*) FROM members m WHERE m.gym_id=g.id AND m.archived=0) AS member_count
     FROM gyms g ORDER BY g.created_at ASC`
  ).all();

  const summary = {
    totalGyms: gyms.length,
    activeSubscriptions: gyms.filter((g) => g.status === 'active').length,
    trialGyms: gyms.filter((g) => g.status === 'trial').length,
    // Platform MRR: sum of plan prices for active subscriptions.
    mrr: gyms.filter((g) => g.status === 'active')
             .reduce((s, g) => s + (PLAN_PRICE[g.plan] || 0), 0),
  };

  res.json({
    gyms: gyms.map((g) => ({ ...serializeGym(g), memberCount: g.member_count })),
    summary,
  });
}));

const PLAN_PRICE = { Trial: 0, Pro: 1500, Enterprise: 4000 };

// POST /api/gyms -> create gym + its first gym_admin + default packages
router.post('/', wrap((req, res) => {
  const b = req.body;
  required(b, ['name', 'adminEmail', 'adminPassword']);
  const email = String(b.adminEmail).trim().toLowerCase();
  if (db.prepare('SELECT 1 FROM users WHERE lower(email)=?').get(email)) {
    throw bad('A user with that email already exists');
  }

  const create = db.transaction(() => {
    const gymId = db.prepare(
      `INSERT INTO gyms (name, city, plan, status) VALUES (?, ?, ?, ?)`
    ).run(String(b.name).trim(), b.city || '', b.plan || 'Trial',
          b.status || (b.plan && b.plan !== 'Trial' ? 'active' : 'trial')).lastInsertRowid;

    const insertPkg = db.prepare(
      `INSERT INTO packages (gym_id, name, price, duration_days, features) VALUES (?, ?, ?, ?, ?)`
    );
    for (const p of DEFAULT_PACKAGES) {
      insertPkg.run(gymId, p.name, p.price, p.duration_days, JSON.stringify(p.features));
    }

    db.prepare(
      `INSERT INTO users (gym_id, name, email, password_hash, role)
       VALUES (?, ?, ?, ?, 'gym_admin')`
    ).run(gymId, b.adminName || `${b.name} Admin`, email, hash(b.adminPassword));
    return gymId;
  });
  const gymId = create();
  const gym = db.prepare('SELECT * FROM gyms WHERE id=?').get(gymId);
  res.status(201).json({ gym: serializeGym(gym) });
}));

// PUT /api/gyms/:id -> update plan/status/details
router.put('/:id', wrap((req, res) => {
  const gym = db.prepare('SELECT * FROM gyms WHERE id=?').get(req.params.id);
  if (!gym) throw notFound('Gym not found');
  const b = req.body;
  db.prepare(
    `UPDATE gyms SET name=@name, city=@city, plan=@plan, status=@status WHERE id=@id`
  ).run({
    id: gym.id,
    name: b.name ?? gym.name,
    city: b.city ?? gym.city,
    plan: b.plan ?? gym.plan,
    status: b.status ?? gym.status,
  });
  res.json({ gym: serializeGym(db.prepare('SELECT * FROM gyms WHERE id=?').get(gym.id)) });
}));

// DELETE /api/gyms/:id -> remove a gym and all its tenant data (cascade)
router.delete('/:id', wrap((req, res) => {
  const info = db.prepare('DELETE FROM gyms WHERE id=?').run(req.params.id);
  if (!info.changes) throw notFound('Gym not found');
  res.json({ ok: true });
}));

export default router;
