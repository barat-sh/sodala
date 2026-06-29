import bcrypt from 'bcryptjs';
import jwt from 'jsonwebtoken';
import { config } from './config.js';

export function hashPassword(plain) {
  return bcrypt.hashSync(plain, 10);
}

export function verifyPassword(plain, hash) {
  return bcrypt.compareSync(plain, hash);
}

export function signToken(user) {
  return jwt.sign(
    { sub: user.id, role: user.role, gym_id: user.gym_id ?? null, name: user.name },
    config.jwtSecret,
    { expiresIn: config.jwtExpiresIn }
  );
}

export function verifyToken(token) {
  return jwt.verify(token, config.jwtSecret);
}

// --- Express middleware -----------------------------------------------------

// Populates req.user from a Bearer token. 401 if missing/invalid.
export function authenticate(req, res, next) {
  const header = req.headers.authorization || '';
  const token = header.startsWith('Bearer ') ? header.slice(7) : req.cookies?.token;
  if (!token) return res.status(401).json({ error: 'Authentication required' });
  try {
    req.user = verifyToken(token);
    next();
  } catch {
    res.status(401).json({ error: 'Invalid or expired session' });
  }
}

// Restricts a route to specific roles.
export function authorize(...roles) {
  return (req, res, next) => {
    if (!req.user || !roles.includes(req.user.role)) {
      return res.status(403).json({ error: 'Insufficient permissions' });
    }
    next();
  };
}

// Resolves the gym context for tenant-scoped routes and writes it to req.gymId.
// - gym_admin: always pinned to their own gym; any ?gym query param is ignored.
// - super_admin: must supply ?gym=<id> (or X-Gym-Id header) to act inside a gym.
// This is the single chokepoint that guarantees a gym_admin can never read or
// write another tenant's data.
export function resolveGym(req, res, next) {
  if (req.user.role === 'gym_admin') {
    if (!req.user.gym_id) return res.status(403).json({ error: 'No gym assigned to this account' });
    req.gymId = req.user.gym_id;
    return next();
  }
  // super_admin
  const raw = req.query.gym ?? req.headers['x-gym-id'];
  const gymId = Number(raw);
  if (!gymId) {
    return res.status(400).json({ error: 'A gym context is required (?gym=<id>)' });
  }
  req.gymId = gymId;
  next();
}
