import { Router } from 'express';
import { db } from '../db.js';
import { verifyPassword, signToken, authenticate } from '../auth.js';
import { wrap, required, ApiError } from '../lib/http.js';
import { serializeGym } from '../lib/serialize.js';

const router = Router();

// POST /api/auth/login -> { token, user }
router.post('/login', wrap((req, res) => {
  required(req.body, ['email', 'password']);
  const email = String(req.body.email).trim().toLowerCase();
  const user = db.prepare('SELECT * FROM users WHERE lower(email) = ?').get(email);
  if (!user || !verifyPassword(req.body.password, user.password_hash)) {
    throw new ApiError(401, 'Invalid email or password');
  }
  const token = signToken(user);
  res.json({ token, user: publicUser(user) });
}));

// GET /api/auth/me -> current user (+ gym if a gym_admin)
router.get('/me', authenticate, wrap((req, res) => {
  const user = db.prepare('SELECT * FROM users WHERE id = ?').get(req.user.sub);
  if (!user) throw new ApiError(401, 'Session no longer valid');
  const payload = { user: publicUser(user) };
  if (user.gym_id) {
    const gym = db.prepare('SELECT * FROM gyms WHERE id = ?').get(user.gym_id);
    payload.gym = gym ? serializeGym(gym) : null;
  }
  res.json(payload);
}));

function publicUser(u) {
  return { id: u.id, name: u.name, email: u.email, role: u.role, gymId: u.gym_id };
}

export default router;
