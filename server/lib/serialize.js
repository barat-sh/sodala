import { daysLeft, statusFromDays } from './dates.js';

// Shapes a raw member row into the API representation, attaching the derived
// fields (days remaining + live status) the frontend renders.
export function serializeMember(row) {
  if (!row) return null;
  const days = daysLeft(row.end_date);
  return {
    id: row.id,
    gymId: row.gym_id,
    name: row.name,
    phone: row.phone,
    email: row.email,
    gender: row.gender,
    dob: row.dob,
    emergencyContact: row.emergency_contact,
    packageId: row.package_id,
    plan: row.plan_name,
    fee: row.fee,
    startDate: row.start_date,
    endDate: row.end_date,
    due: row.amount_due,
    days,
    status: statusFromDays(days),
    createdAt: row.created_at,
  };
}

export function serializePackage(row) {
  return {
    id: row.id,
    gymId: row.gym_id,
    name: row.name,
    price: row.price,
    durationDays: row.duration_days,
    features: JSON.parse(row.features || '[]'),
    active: !!row.active,
    createdAt: row.created_at,
  };
}

export function serializeGym(row) {
  return {
    id: row.id,
    name: row.name,
    city: row.city,
    plan: row.plan,
    status: row.status,
    currency: row.currency,
    createdAt: row.created_at,
    trialEnds: row.trial_ends,
  };
}
