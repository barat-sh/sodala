// Small HTTP helpers: async handler wrapper + an error type with a status code.

export class ApiError extends Error {
  constructor(status, message) {
    super(message);
    this.status = status;
  }
}

export function bad(message) {
  return new ApiError(400, message);
}

export function notFound(message = 'Not found') {
  return new ApiError(404, message);
}

// Wraps an async route handler so thrown errors reach the error middleware.
export function wrap(fn) {
  return (req, res, next) => Promise.resolve(fn(req, res, next)).catch(next);
}

export function required(body, fields) {
  const missing = fields.filter((f) => body[f] === undefined || body[f] === null || body[f] === '');
  if (missing.length) throw bad(`Missing required field(s): ${missing.join(', ')}`);
}
