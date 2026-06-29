import Database from 'better-sqlite3';
import fs from 'node:fs';
import path from 'node:path';
import { config } from './config.js';

fs.mkdirSync(path.dirname(config.dbPath), { recursive: true });

export const db = new Database(config.dbPath);
db.pragma('journal_mode = WAL');
db.pragma('foreign_keys = ON');

// --- Schema -----------------------------------------------------------------
// Multi-tenant model: every tenant-owned row carries a gym_id. The API layer
// enforces that callers can only ever touch rows for their own gym.
db.exec(`
CREATE TABLE IF NOT EXISTS gyms (
  id          INTEGER PRIMARY KEY AUTOINCREMENT,
  name        TEXT    NOT NULL,
  city        TEXT    NOT NULL DEFAULT '',
  plan        TEXT    NOT NULL DEFAULT 'Trial',      -- Trial | Pro | Enterprise
  status      TEXT    NOT NULL DEFAULT 'trial',      -- active | trial | suspended
  currency    TEXT    NOT NULL DEFAULT 'INR',
  created_at  TEXT    NOT NULL DEFAULT (datetime('now')),
  trial_ends  TEXT
);

CREATE TABLE IF NOT EXISTS users (
  id            INTEGER PRIMARY KEY AUTOINCREMENT,
  gym_id        INTEGER REFERENCES gyms(id) ON DELETE CASCADE,  -- NULL for super_admin
  name          TEXT    NOT NULL,
  email         TEXT    NOT NULL UNIQUE,
  password_hash TEXT    NOT NULL,
  role          TEXT    NOT NULL CHECK (role IN ('super_admin','gym_admin')),
  created_at    TEXT    NOT NULL DEFAULT (datetime('now'))
);

CREATE TABLE IF NOT EXISTS packages (
  id            INTEGER PRIMARY KEY AUTOINCREMENT,
  gym_id        INTEGER NOT NULL REFERENCES gyms(id) ON DELETE CASCADE,
  name          TEXT    NOT NULL,
  price         INTEGER NOT NULL,                    -- minor-unit-free: whole currency units
  duration_days INTEGER NOT NULL,
  features      TEXT    NOT NULL DEFAULT '[]',       -- JSON array of strings
  active        INTEGER NOT NULL DEFAULT 1,
  created_at    TEXT    NOT NULL DEFAULT (datetime('now'))
);

CREATE TABLE IF NOT EXISTS members (
  id                INTEGER PRIMARY KEY AUTOINCREMENT,
  gym_id            INTEGER NOT NULL REFERENCES gyms(id) ON DELETE CASCADE,
  name              TEXT    NOT NULL,
  phone             TEXT    NOT NULL,
  email             TEXT    NOT NULL DEFAULT '',
  gender            TEXT    NOT NULL DEFAULT '',
  dob               TEXT,
  emergency_contact TEXT    NOT NULL DEFAULT '',
  package_id        INTEGER REFERENCES packages(id) ON DELETE SET NULL,
  plan_name         TEXT    NOT NULL DEFAULT '',     -- snapshot of package name at signup/renew
  fee               INTEGER NOT NULL DEFAULT 0,      -- snapshot of package price
  start_date        TEXT    NOT NULL,
  end_date          TEXT    NOT NULL,
  amount_due        INTEGER NOT NULL DEFAULT 0,
  archived          INTEGER NOT NULL DEFAULT 0,
  created_at        TEXT    NOT NULL DEFAULT (datetime('now'))
);

CREATE TABLE IF NOT EXISTS payments (
  id          INTEGER PRIMARY KEY AUTOINCREMENT,
  gym_id      INTEGER NOT NULL REFERENCES gyms(id) ON DELETE CASCADE,
  member_id   INTEGER NOT NULL REFERENCES members(id) ON DELETE CASCADE,
  amount      INTEGER NOT NULL,
  mode        TEXT    NOT NULL DEFAULT 'Cash',       -- Cash | UPI | Card | Bank Transfer
  kind        TEXT    NOT NULL DEFAULT 'membership', -- membership | renewal | due
  note        TEXT    NOT NULL DEFAULT '',
  created_at  TEXT    NOT NULL DEFAULT (datetime('now'))
);

CREATE TABLE IF NOT EXISTS attendance (
  id          INTEGER PRIMARY KEY AUTOINCREMENT,
  gym_id      INTEGER NOT NULL REFERENCES gyms(id) ON DELETE CASCADE,
  member_id   INTEGER NOT NULL REFERENCES members(id) ON DELETE CASCADE,
  check_in    TEXT    NOT NULL DEFAULT (datetime('now')),
  created_at  TEXT    NOT NULL DEFAULT (datetime('now'))
);

CREATE INDEX IF NOT EXISTS idx_members_gym      ON members(gym_id);
CREATE INDEX IF NOT EXISTS idx_members_end       ON members(gym_id, end_date);
CREATE INDEX IF NOT EXISTS idx_payments_gym      ON payments(gym_id, created_at);
CREATE INDEX IF NOT EXISTS idx_attendance_gym    ON attendance(gym_id, check_in);
CREATE INDEX IF NOT EXISTS idx_packages_gym      ON packages(gym_id);
CREATE INDEX IF NOT EXISTS idx_users_gym         ON users(gym_id);
`);

export default db;
