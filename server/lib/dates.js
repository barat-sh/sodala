// Date helpers shared by the API. All dates are stored as ISO 'YYYY-MM-DD'
// (membership boundaries) or full SQLite datetimes (events). Membership
// arithmetic is done in whole days against the server's current date.

export function today() {
  return new Date().toISOString().slice(0, 10);
}

export function addDays(isoDate, days) {
  const d = new Date(isoDate + 'T00:00:00Z');
  d.setUTCDate(d.getUTCDate() + days);
  return d.toISOString().slice(0, 10);
}

// Whole days from today until endDate. Negative == already expired.
export function daysLeft(endDate) {
  const end = new Date(endDate + 'T00:00:00Z').getTime();
  const now = new Date(today() + 'T00:00:00Z').getTime();
  return Math.round((end - now) / 86400000);
}

// Derived membership status from days remaining.
//   active  : > 7 days left
//   soon    : 0..7 days left (expiring soon)
//   exp     : already expired
export function statusFromDays(days) {
  if (days < 0) return 'exp';
  if (days <= 7) return 'soon';
  return 'active';
}
