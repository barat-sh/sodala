import dotenv from 'dotenv';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

dotenv.config();

const __dirname = path.dirname(fileURLToPath(import.meta.url));
export const ROOT = path.resolve(__dirname, '..');

export const config = {
  port: Number(process.env.PORT) || 3000,
  env: process.env.NODE_ENV || 'development',
  jwtSecret: process.env.JWT_SECRET || 'dev-insecure-secret-change-me',
  jwtExpiresIn: process.env.JWT_EXPIRES_IN || '7d',
  dbPath: path.resolve(ROOT, process.env.DB_PATH || 'data/fitdesk.db'),
  seed: {
    superAdminEmail: process.env.SEED_SUPERADMIN_EMAIL || 'owner@fitdesk.app',
    superAdminPassword: process.env.SEED_SUPERADMIN_PASSWORD || 'super123',
  },
};

if (config.env === 'production' && config.jwtSecret === 'dev-insecure-secret-change-me') {
  // Fail fast rather than ship a known secret.
  throw new Error('JWT_SECRET must be set in production');
}
