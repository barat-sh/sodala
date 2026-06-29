// Thin fetch wrapper around the FitDesk API.
// - Attaches the JWT from localStorage as a Bearer token.
// - For a super_admin, attaches the selected gym context via X-Gym-Id.
// - Surfaces server error messages and auto-logs-out on 401.
const Api = (() => {
  const TOKEN_KEY = 'fitdesk.token';
  const GYM_KEY = 'fitdesk.gym';

  const getToken = () => localStorage.getItem(TOKEN_KEY);
  const setToken = (t) => localStorage.setItem(TOKEN_KEY, t);
  const clearToken = () => { localStorage.removeItem(TOKEN_KEY); localStorage.removeItem(GYM_KEY); };

  const getGym = () => { const v = localStorage.getItem(GYM_KEY); return v ? Number(v) : null; };
  const setGym = (id) => { if (id) localStorage.setItem(GYM_KEY, String(id)); else localStorage.removeItem(GYM_KEY); };

  let onUnauthorized = () => {};

  async function request(path, { method = 'GET', body, gym, raw = false } = {}) {
    const headers = {};
    const token = getToken();
    if (token) headers['Authorization'] = 'Bearer ' + token;
    const gymCtx = gym ?? getGym();
    if (gymCtx) headers['X-Gym-Id'] = String(gymCtx);
    if (body !== undefined) headers['Content-Type'] = 'application/json';

    const res = await fetch('/api' + path, {
      method,
      headers,
      body: body !== undefined ? JSON.stringify(body) : undefined,
    });

    if (res.status === 401) { clearToken(); onUnauthorized(); throw new Error('Session expired'); }
    if (raw) {
      if (!res.ok) throw new Error('Request failed'); return res;
    }
    let data = null;
    const text = await res.text();
    if (text) { try { data = JSON.parse(text); } catch { data = { error: text }; } }
    if (!res.ok) throw new Error((data && data.error) || `Error ${res.status}`);
    return data;
  }

  return {
    getToken, setToken, clearToken, getGym, setGym,
    set onUnauthorized(fn) { onUnauthorized = fn; },
    get: (p, opts) => request(p, opts),
    post: (p, body, opts) => request(p, { ...opts, method: 'POST', body }),
    put: (p, body, opts) => request(p, { ...opts, method: 'PUT', body }),
    del: (p, opts) => request(p, { ...opts, method: 'DELETE' }),
    download: async (p) => request(p, { raw: true }),
  };
})();
