import express from 'express';
import cookieParser from 'cookie-parser';
import path from 'node:path';
import { config, ROOT } from './config.js';
import { ApiError } from './lib/http.js';

import authRoutes from './routes/auth.js';
import memberRoutes from './routes/members.js';
import packageRoutes from './routes/packages.js';
import attendanceRoutes from './routes/attendance.js';
import paymentRoutes from './routes/payments.js';
import dashboardRoutes from './routes/dashboard.js';
import reportRoutes from './routes/reports.js';
import reminderRoutes from './routes/reminders.js';
import gymRoutes from './routes/gyms.js';

export const app = express();

app.use(express.json());
app.use(cookieParser());

// Lightweight security headers (no external dependency needed).
app.use((req, res, next) => {
  res.setHeader('X-Content-Type-Options', 'nosniff');
  res.setHeader('X-Frame-Options', 'SAMEORIGIN');
  res.setHeader('Referrer-Policy', 'same-origin');
  next();
});

app.get('/api/health', (req, res) => res.json({ ok: true, env: config.env }));

app.use('/api/auth', authRoutes);
app.use('/api/members', memberRoutes);
app.use('/api/packages', packageRoutes);
app.use('/api/attendance', attendanceRoutes);
app.use('/api/payments', paymentRoutes);
app.use('/api/dashboard', dashboardRoutes);
app.use('/api/reports', reportRoutes);
app.use('/api/reminders', reminderRoutes);
app.use('/api/gyms', gymRoutes);

// Unknown API route -> JSON 404 (avoid falling through to the SPA).
app.use('/api', (req, res) => res.status(404).json({ error: 'Not found' }));

// Static frontend.
const publicDir = path.join(ROOT, 'public');
app.use(express.static(publicDir));
// SPA fallback: anything non-API serves the app shell.
app.get('*', (req, res) => res.sendFile(path.join(publicDir, 'index.html')));

// Central error handler.
app.use((err, req, res, _next) => {
  if (err instanceof ApiError) return res.status(err.status).json({ error: err.message });
  if (err?.type === 'entity.parse.failed') return res.status(400).json({ error: 'Invalid JSON body' });
  console.error(err);
  res.status(500).json({ error: 'Internal server error' });
});

// Start only when run directly (not when imported by tests).
const isMain = process.argv[1] && path.resolve(process.argv[1]) === path.resolve(new URL(import.meta.url).pathname);
if (isMain) {
  app.listen(config.port, () => {
    console.log(`FitDesk Gym ERP running on http://localhost:${config.port}`);
  });
}

export default app;
