# FitDesk — Multi-tenant Gym ERP SaaS

FitDesk is a multi-tenant gym management platform. Each gym manages its members,
membership packages, attendance, payments and renewal reminders from a single
dashboard, while a platform super admin oversees every gym on the platform.

This repository grew the original single-file `fitdeskerp.html` mockup into a
full-stack application. The mockup's visual design is preserved exactly as the
source of truth — the UI is now backed by a real REST API with authentication,
role-based access control and strict tenant isolation.

## Features

- **Dashboard** — live KPIs (members, active/expired, revenue, pending dues,
  today's attendance), expiry-alert and recent-payment feeds, and monthly
  revenue / member-growth charts.
- **Member management** — add, edit, search, archive, and renew. Status
  (active / expiring soon / expired) and days-remaining are derived live.
- **Membership packages** — per-gym CRUD with price, duration and features.
  In-use packages are deactivated rather than deleted to protect history.
- **Attendance** — manual check-in, today's roster, peak-hour and average-visit
  stats.
- **Payments** — record collections, auto-reduce member dues, monthly summary.
- **Renewal reminders** — generates a WhatsApp message + `wa.me` deep link for
  any expiring/expired member.
- **Reports** — daily/monthly revenue, attendance, expired memberships,
  renewals and pending payments, each viewable in-app and exportable as CSV.
- **Roles**
  - **Super Admin** — manages all gyms (create, edit plan/status, delete),
    sees platform stats (gyms, active subscriptions, MRR, trials), and can drop
    into any gym's workspace to manage it.
  - **Gym Admin** — manages only their own gym's data.

## Tenant isolation

Every tenant-owned row carries a `gym_id`. The `resolveGym` middleware
(`server/auth.js`) is the single chokepoint for the gym context:

- a **gym admin** is always pinned to their own `gym_id` from the JWT — any
  `?gym=` / `X-Gym-Id` value is ignored;
- a **super admin** must explicitly pass a gym context to use tenant routes, and
  platform routes (`/api/gyms`) are restricted to super admins via `authorize`.

This is covered by tests in `tests/api.test.js` (a gym admin forcing another
gym's id still receives only their own data).

## Tech stack

- **Backend** — Node.js + Express, SQLite via `better-sqlite3` (file-based, no
  external service), JWT auth (`jsonwebtoken`), password hashing (`bcryptjs`).
- **Frontend** — the original FitDesk HTML/CSS, now a vanilla-JS SPA
  (`public/`) that talks to the API. No build step.

## Getting started

```bash
npm install          # install dependencies
cp .env.example .env # adjust JWT_SECRET etc. (optional for local dev)
npm run seed         # create the database + demo data
npm start            # http://localhost:3000
```

### Demo logins

| Role        | Email                     | Password   |
|-------------|---------------------------|------------|
| Super Admin | `owner@fitdesk.app`       | `super123` |
| Gym Admin   | `admin@ironfitness.app`   | `gym123`   |

Other seeded gyms expose `admin@<gymname>.app` / `gym123`
(e.g. `admin@powerhousegym.app`).

> Change `JWT_SECRET` and the seed credentials before any real deployment. The
> server refuses to start in `NODE_ENV=production` with the default secret.

## Testing

```bash
npm test                 # backend API tests (auth, RBAC, tenant isolation, billing)
node scripts/uitest.mjs  # Playwright UI smoke test (server must be running)
```

## Project layout

```
server/
  config.js          environment + paths
  db.js              SQLite connection + schema + indexes
  auth.js            password hashing, JWT, authenticate / authorize / resolveGym
  seed.js            demo data (mirrors the original mockup)
  lib/               dates, serializers, http helpers
  routes/            auth, members, packages, attendance, payments,
                     dashboard, reports, reminders, gyms
public/
  index.html         app shell (login + SPA views)
  css/styles.css     FitDesk design system (from the original mockup)
  js/api.js          fetch wrapper (token + gym context)
  js/app.js          SPA logic
tests/api.test.js    backend tests
scripts/uitest.mjs   end-to-end UI test
```

## API overview

All routes are under `/api`. Tenant routes require a `Bearer` token; super admins
additionally pass `X-Gym-Id` (or `?gym=`).

| Method | Path                          | Description                          |
|--------|-------------------------------|--------------------------------------|
| POST   | `/auth/login`                 | obtain a JWT                         |
| GET    | `/auth/me`                    | current user (+ gym)                 |
| GET    | `/dashboard`                  | dashboard metrics                    |
| *      | `/members[...]`               | member CRUD, `/members/:id/renew`    |
| *      | `/packages[...]`              | package CRUD                         |
| *      | `/attendance[...]`            | check-ins                            |
| GET/POST | `/payments`                 | list / record payments               |
| GET / POST | `/reminders` , `/reminders/:id` | reminder list / WhatsApp message |
| GET    | `/reports/:type?format=csv`   | reports + CSV export                 |
| *      | `/gyms[...]`                  | platform gym management (super admin)|
