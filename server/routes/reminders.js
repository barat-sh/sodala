import { Router } from 'express';
import { db } from '../db.js';
import { authenticate, resolveGym } from '../auth.js';
import { wrap, notFound } from '../lib/http.js';
import { serializeMember } from '../lib/serialize.js';
import { daysLeft } from '../lib/dates.js';

const router = Router();
router.use(authenticate, resolveGym);

// GET /api/reminders -> members due for an expiry reminder (<=7 days / expired)
router.get('/', wrap((req, res) => {
  const rows = db.prepare(
    `SELECT * FROM members WHERE gym_id=? AND archived=0 AND date(end_date) <= date('now','+7 day')
     ORDER BY end_date ASC`
  ).all(req.gymId);
  res.json({ reminders: rows.map(serializeMember) });
}));

// POST /api/reminders/:memberId -> build a WhatsApp reminder for a member.
// Returns the message text and a wa.me deep link the UI opens in a new tab.
// (No third-party send is performed server-side; this keeps the platform free
// of external credentials while still being one click from a real send.)
router.post('/:memberId', wrap((req, res) => {
  const member = db.prepare('SELECT * FROM members WHERE id=? AND gym_id=? AND archived=0')
    .get(req.params.memberId, req.gymId);
  if (!member) throw notFound('Member not found');
  const gym = db.prepare('SELECT name FROM gyms WHERE id=?').get(req.gymId);

  const d = daysLeft(member.end_date);
  const when = d < 0 ? 'has expired' : d === 0 ? 'expires today' : d === 1 ? 'expires tomorrow' : `expires in ${d} days`;
  const first = member.name.split(' ')[0];
  const fee = '₹' + Number(member.fee).toLocaleString('en-IN');
  const text =
    `Hi ${first}! 👋\n\n` +
    `Reminder from ${gym.name}: your ${member.plan_name} membership ${when}. ` +
    `Renewal: ${fee}.\n\nRenew now to keep your spot 💪`;

  const phone = member.phone.replace(/\D/g, '');
  const waUrl = `https://wa.me/${phone.length === 10 ? '91' + phone : phone}?text=${encodeURIComponent(text)}`;

  res.json({ member: serializeMember(member), text, waUrl });
}));

export default router;
