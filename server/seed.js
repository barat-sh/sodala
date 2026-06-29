// Seeds the database with a platform super admin plus several demo gyms.
// Iron Fitness is populated to mirror the original FitDesk mockup so the UI
// looks identical out of the box. Safe to re-run: it resets all tables first.
import { db } from './db.js';
import { hashPassword } from './auth.js';
import { config } from './config.js';
import { today, addDays } from './lib/dates.js';

const DEFAULT_PACKAGES = [
  { name: 'Monthly',     price: 1500,  durationDays: 30,  features: ['Full gym access', 'Locker facility'] },
  { name: 'Quarterly',   price: 4000,  durationDays: 90,  features: ['Full gym access', '1 free PT session'] },
  { name: 'Half-Yearly', price: 7500,  durationDays: 180, features: ['Full gym access', '3 free PT sessions'] },
  { name: 'Annual',      price: 13000, durationDays: 365, features: ['Full gym access', 'Diet consultation'] },
];

function reset() {
  db.exec(`
    DELETE FROM attendance;
    DELETE FROM payments;
    DELETE FROM members;
    DELETE FROM packages;
    DELETE FROM users;
    DELETE FROM gyms;
    DELETE FROM sqlite_sequence;
  `);
}

function createGym({ name, city, plan, status }) {
  return db.prepare(
    `INSERT INTO gyms (name, city, plan, status, trial_ends)
     VALUES (?, ?, ?, ?, ?)`
  ).run(name, city, plan, status, status === 'trial' ? addDays(today(), 14) : null).lastInsertRowid;
}

function createUser({ gymId, name, email, password, role }) {
  return db.prepare(
    `INSERT INTO users (gym_id, name, email, password_hash, role)
     VALUES (?, ?, ?, ?, ?)`
  ).run(gymId, name, email, hashPassword(password), role).lastInsertRowid;
}

function createPackages(gymId) {
  const insert = db.prepare(
    `INSERT INTO packages (gym_id, name, price, duration_days, features)
     VALUES (?, ?, ?, ?, ?)`
  );
  const ids = {};
  for (const p of DEFAULT_PACKAGES) {
    ids[p.name] = insert.run(gymId, p.name, p.price, p.durationDays, JSON.stringify(p.features)).lastInsertRowid;
  }
  return ids;
}

function createMember(gymId, packageIds, m) {
  const pkgId = packageIds[m.plan];
  const pkg = DEFAULT_PACKAGES.find((p) => p.name === m.plan);
  // Derive start so that end_date == today + m.days.
  const endDate = addDays(today(), m.days);
  const startDate = addDays(endDate, -pkg.durationDays);
  const memberId = db.prepare(
    `INSERT INTO members (gym_id, name, phone, email, gender, package_id, plan_name, fee, start_date, end_date, amount_due)
     VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)`
  ).run(gymId, m.n, m.p, m.email || '', m.gender || 'Male', pkgId, m.plan, pkg.price, startDate, endDate, m.due || 0).lastInsertRowid;

  // Initial membership payment (fee minus any outstanding due).
  const paid = pkg.price - (m.due || 0);
  if (paid > 0) {
    db.prepare(
      `INSERT INTO payments (gym_id, member_id, amount, mode, kind, created_at)
       VALUES (?, ?, ?, ?, 'membership', ?)`
    ).run(gymId, memberId, paid, m.mode || 'UPI', startDate + ' 10:00:00');
  }
  return memberId;
}

const IRON_MEMBERS = [
  { n: 'Rohit Kumar',  p: '9876543210', plan: 'Monthly',     days: 0,   due: 1500 },
  { n: 'Sneha Nair',   p: '9845012345', plan: 'Quarterly',   days: 3,   due: 0 },
  { n: 'Arjun Patel',  p: '9844567890', plan: 'Monthly',     days: 5,   due: 0 },
  { n: 'Divya Shah',   p: '9811223344', plan: 'Monthly',     days: 2,   due: 1500 },
  { n: 'Priya Menon',  p: '9812345678', plan: 'Half-Yearly', days: -2,  due: 0 },
  { n: 'Karthik Rao',  p: '9890011223', plan: 'Monthly',     days: -5,  due: 0 },
  { n: 'Aisha Khan',   p: '9900112233', plan: 'Annual',      days: 45,  due: 0 },
  { n: 'Vikram Singh', p: '9988776655', plan: 'Quarterly',   days: 62,  due: 2000 },
  { n: 'Meera Iyer',   p: '9871122334', plan: 'Half-Yearly', days: 120, due: 0 },
  { n: 'Sanjay Gupta', p: '9812000111', plan: 'Monthly',     days: 18,  due: 0 },
];

function seedAttendance(gymId, memberByName) {
  const times = [
    ['Aisha Khan', '06:10:00'], ['Vikram Singh', '07:02:00'], ['Meera Iyer', '07:45:00'],
    ['Sanjay Gupta', '18:30:00'], ['Arjun Patel', '19:15:00'],
  ];
  const insert = db.prepare(
    `INSERT INTO attendance (gym_id, member_id, check_in) VALUES (?, ?, ?)`
  );
  for (const [name, t] of times) {
    const id = memberByName[name];
    if (id) insert.run(gymId, id, `${today()} ${t}`);
  }
}

function seed() {
  reset();

  // Platform owner (no gym).
  createUser({
    gymId: null,
    name: 'Platform Owner',
    email: config.seed.superAdminEmail,
    password: config.seed.superAdminPassword,
    role: 'super_admin',
  });

  const demoGyms = [
    { name: 'Iron Fitness',   city: 'Koramangala, Bangalore', plan: 'Pro',   status: 'active', primary: true },
    { name: 'PowerHouse Gym', city: 'Indiranagar, Bangalore', plan: 'Pro',   status: 'active' },
    { name: 'FlexZone',       city: 'HSR Layout, Bangalore',  plan: 'Pro',   status: 'active' },
    { name: 'Muscle Factory', city: 'Whitefield, Bangalore',  plan: 'Trial', status: 'trial' },
    { name: 'Beast Mode',     city: 'Jayanagar, Bangalore',   plan: 'Pro',   status: 'active' },
  ];

  let ironId;
  demoGyms.forEach((g, idx) => {
    const gymId = createGym(g);
    if (g.primary) ironId = gymId;
    const packageIds = createPackages(gymId);
    const slug = g.name.toLowerCase().replace(/[^a-z]+/g, '');
    createUser({
      gymId,
      name: `${g.name} Admin`,
      email: `admin@${slug}.app`,
      password: 'gym123',
      role: 'gym_admin',
    });

    if (g.primary) {
      const memberByName = {};
      for (const m of IRON_MEMBERS) {
        memberByName[m.n] = createMember(gymId, packageIds, m);
      }
      seedAttendance(gymId, memberByName);
    } else {
      // A handful of members per other gym so the platform stats look real.
      const count = [98, 204, 67, 142][idx - 1] ?? 50;
      const sample = Math.min(count, 12);
      for (let i = 0; i < sample; i++) {
        const plan = DEFAULT_PACKAGES[i % DEFAULT_PACKAGES.length].name;
        createMember(gymId, packageIds, {
          n: `${g.name.split(' ')[0]} Member ${i + 1}`,
          p: `90000${String(10000 + idx * 100 + i).slice(-5)}`,
          plan,
          days: [30, 60, 5, -3, 90, 15][i % 6],
          due: 0,
        });
      }
    }
  });

  const counts = {
    gyms: db.prepare('SELECT COUNT(*) c FROM gyms').get().c,
    users: db.prepare('SELECT COUNT(*) c FROM users').get().c,
    members: db.prepare('SELECT COUNT(*) c FROM members').get().c,
    payments: db.prepare('SELECT COUNT(*) c FROM payments').get().c,
  };

  console.log('Seed complete:', counts);
  console.log('\nLogins:');
  console.log(`  Super Admin : ${config.seed.superAdminEmail} / ${config.seed.superAdminPassword}`);
  console.log('  Gym Admin   : admin@ironfitness.app / gym123  (and admin@<gym>.app / gym123)');
}

seed();
