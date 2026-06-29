// FitDesk SPA. Boots from the session, renders role-aware navigation, and
// drives every view off the REST API. The visual language is unchanged from
// the original FitDesk mockup; only the data is now live and multi-tenant.
(() => {
  const CHECK = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><polyline points="20 6 9 17 4 12"/></svg>';
  const WA = '<svg viewBox="0 0 24 24" fill="currentColor"><path d="M.057 24l1.687-6.163a11.867 11.867 0 0 1-1.587-5.946C.16 5.335 5.495 0 12.05 0a11.817 11.817 0 0 1 8.413 3.488 11.824 11.824 0 0 1 3.48 8.414c-.003 6.557-5.338 11.892-11.893 11.892a11.9 11.9 0 0 1-5.688-1.448L.057 24zm6.597-3.807c1.676.995 3.276 1.591 5.392 1.592 5.448 0 9.886-4.434 9.889-9.885.002-5.462-4.415-9.89-9.881-9.892-5.452 0-9.887 4.434-9.889 9.884a9.86 9.86 0 0 0 1.51 5.26l-.999 3.648 3.978-1.044z"/></svg>';

  const $ = (s, r = document) => r.querySelector(s);
  const $$ = (s, r = document) => [...r.querySelectorAll(s)];
  const ini = (n) => n.split(' ').map((w) => w[0]).slice(0, 2).join('').toUpperCase();
  const inr = (x) => '₹' + Number(x || 0).toLocaleString('en-IN');
  const esc = (s) => String(s == null ? '' : s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

  function dayInfo(d) {
    if (d < 0) return { t: `Expired ${Math.abs(d)}d ago`, c: 'r', pill: 'r', pt: 'Expired' };
    if (d === 0) return { t: 'Expires today', c: 'r', pill: 'r', pt: 'Today' };
    if (d < 3) return { t: `${d} day${d > 1 ? 's' : ''} left`, c: 'r', pill: 'r', pt: `${d}d left` };
    if (d <= 7) return { t: `${d} days left`, c: 'y', pill: 'y', pt: `${d}d left` };
    return { t: `${d} days left`, c: 'g', pill: 'g', pt: 'Active' };
  }

  // --- App state ------------------------------------------------------------
  const state = { session: null, packages: [], filter: 'all', search: '', currentView: 'dashboard' };

  // --- Boot -----------------------------------------------------------------
  Api.onUnauthorized = () => showLogin();

  async function boot() {
    if (!Api.getToken()) return showLogin();
    try {
      state.session = await Api.get('/auth/me');
      startApp();
    } catch {
      showLogin();
    }
  }

  function showLogin() {
    $('#appRoot').hidden = true;
    $('#loginScreen').hidden = false;
    $('#li-email').focus();
  }

  $('#loginForm').addEventListener('submit', async (e) => {
    e.preventDefault();
    const btn = $('#loginBtn');
    btn.disabled = true;
    $('#loginErr').textContent = '';
    try {
      const { token } = await Api.post('/auth/login', { email: $('#li-email').value.trim(), password: $('#li-pass').value });
      Api.setToken(token);
      state.session = await Api.get('/auth/me');
      $('#loginScreen').hidden = true;
      startApp();
    } catch (err) {
      $('#loginErr').textContent = err.message || 'Login failed';
    } finally {
      btn.disabled = false;
    }
  });

  $$('.role-pick').forEach((el) => el.addEventListener('click', () => {
    $('#li-email').value = el.dataset.email;
    $('#li-pass').value = el.dataset.pass;
  }));

  function startApp() {
    const { user, gym } = state.session;
    $('#appRoot').hidden = false;
    $('#userAv').textContent = ini(user.name);
    $('#userName').textContent = user.name;
    $('#userRole').textContent = user.role === 'super_admin' ? 'Super Admin' : 'Gym Owner';

    // Role-based nav visibility.
    const isSuper = user.role === 'super_admin';
    $$('[data-role="super_admin"]').forEach((el) => { el.hidden = !isSuper; });

    if (isSuper) {
      // Super admin manages a selected gym context (persisted). Default to platform view.
      refreshContextBar();
      go(Api.getGym() ? 'dashboard' : 'super');
    } else {
      Api.setGym(null); // gym_admin is pinned server-side
      $('#gymLabel').textContent = gym ? gym.name : 'Your gym';
      $('#ctxBar').hidden = true;
      go('dashboard');
    }
  }

  // --- Navigation -----------------------------------------------------------
  function go(view) {
    if (isGymScoped(view) && !hasGymContext()) {
      toast('Select a gym to manage first', 'blue');
      view = 'super';
    }
    state.currentView = view;
    $$('.nav-item').forEach((n) => n.classList.toggle('active', n.dataset.view === view));
    $$('.view').forEach((v) => v.classList.remove('active'));
    $('#view-' + view).classList.add('active');
    const navEl = $(`.nav-item[data-view="${view}"]`);
    $('#pageTitle').textContent = navEl ? navEl.textContent.trim() : 'Dashboard';
    $('#sidebar').classList.remove('open');
    $('#topAddBtn').style.display = isGymScoped(view) || view === 'dashboard' ? '' : '';
    loadView(view);
  }

  const GYM_VIEWS = ['dashboard', 'members', 'add', 'packages', 'attendance', 'payments', 'reports'];
  const isGymScoped = (v) => GYM_VIEWS.includes(v);
  const isSuper = () => state.session?.user.role === 'super_admin';
  const hasGymContext = () => !isSuper() || !!Api.getGym();

  function loadView(view) {
    ({
      dashboard: loadDashboard,
      members: loadMembers,
      add: loadAddForm,
      packages: loadPackages,
      attendance: loadAttendance,
      payments: loadPayments,
      reports: loadReports,
      super: loadSuper,
    }[view] || (() => {}))();
  }

  $$('.nav-item').forEach((el) => el.addEventListener('click', () => go(el.dataset.view)));
  $$('[data-goto]').forEach((el) => el.addEventListener('click', () => go(el.dataset.goto)));
  $('#hambBtn').addEventListener('click', () => $('#sidebar').classList.toggle('open'));
  $('#topAddBtn').addEventListener('click', () => go('add'));
  $('#logoutBtn').addEventListener('click', () => {
    Api.clearToken();
    state.session = null; state.filter = 'all'; state.search = '';
    $('#globalSearch').value = '';
    $('#appRoot').hidden = true;
    $('#li-email').value = ''; $('#li-pass').value = ''; $('#loginErr').textContent = '';
    showLogin();
  });

  // --- Context bar (super admin) -------------------------------------------
  async function refreshContextBar() {
    const gymId = Api.getGym();
    const bar = $('#ctxBar');
    if (!gymId) { bar.hidden = true; $('#gymLabel').textContent = 'Platform'; return; }
    try {
      const { gyms } = await Api.get('/gyms');
      const gym = gyms.find((g) => g.id === gymId);
      if (!gym) { Api.setGym(null); bar.hidden = true; return; }
      $('#gymLabel').textContent = gym.name;
      bar.hidden = false;
      bar.innerHTML = `<svg viewBox="0 0 24 24" width="15" height="15" fill="none" stroke="currentColor" stroke-width="2"><path d="M12 22s8-4 8-10V5l-8-3-8 3v7c0 6 8 10 8 10z"/></svg>
        Managing <b>${esc(gym.name)}</b> · ${esc(gym.city)}
        <span class="link" id="exitCtx">Exit to platform →</span>`;
      $('#exitCtx').addEventListener('click', () => { Api.setGym(null); refreshContextBar(); go('super'); });
    } catch { /* ignore */ }
  }

  function enterGym(gymId) {
    Api.setGym(gymId);
    refreshContextBar().then(() => go('dashboard'));
  }

  // --- Dashboard ------------------------------------------------------------
  async function loadDashboard() {
    if (!hasGymContext()) return;
    const d = await Api.get('/dashboard');
    const c = d.cards;
    const pct = c.totalMembers ? Math.round((c.activeMembers / c.totalMembers) * 100) : 0;
    const card = (cls, icon, lbl, val, sub, valcls = '') =>
      `<div class="card"><div class="ico ${cls}"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">${icon}</svg></div><div class="lbl">${lbl}</div><div class="val ${valcls}">${val}</div><div class="sub">${sub}</div></div>`;
    $('#dashCards').innerHTML = [
      card('i-blue', '<path d="M17 21v-2a4 4 0 0 0-4-4H5a4 4 0 0 0-4 4v2"/><circle cx="9" cy="7" r="4"/>', 'Total Members', c.totalMembers, `+${c.newThisMonth} this month`),
      card('i-green', '<path d="M22 11.08V12a10 10 0 1 1-5.93-9.14"/><polyline points="22 4 12 14.01 9 11.01"/>', 'Active Members', c.activeMembers, `${pct}% of total`, 'green'),
      card('i-warn', '<circle cx="12" cy="12" r="10"/><polyline points="12 6 12 12 16 14"/>', 'Expiring in 5 Days', c.expiringIn5, 'Needs follow-up', 'warn'),
      card('i-red', '<circle cx="12" cy="12" r="10"/><line x1="15" y1="9" x2="9" y2="15"/><line x1="9" y1="9" x2="15" y2="15"/>', 'Expired Members', c.expiredMembers, 'Win-back opportunity', 'red'),
      card('i-red', '<circle cx="12" cy="12" r="10"/><line x1="12" y1="8" x2="12" y2="12"/><line x1="12" y1="16" x2="12.01" y2="16"/>', 'Expiring Today', c.expiringToday, 'Urgent', 'red'),
      card('i-green', '<line x1="12" y1="1" x2="12" y2="23"/><path d="M17 5H9.5a3.5 3.5 0 0 0 0 7h5a3.5 3.5 0 0 1 0 7H6"/>', 'Revenue This Month', inr(c.revenueThisMonth), 'Collected', 'green'),
      card('i-warn', '<path d="M12 2v20M17 5H9.5a3.5 3.5 0 0 0 0 7h5a3.5 3.5 0 0 1 0 7H6"/>', 'Pending Payments', inr(c.pendingAmount), `From ${c.pendingMembers} members`, 'warn'),
      card('i-green', '<path d="M9 11l3 3L22 4"/><path d="M21 12v7a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2h11"/>', "Today's Attendance", c.attendanceToday, 'Checked in today'),
    ].join('');

    $('#expiryTable').innerHTML = d.expiryAlerts.length ? `<thead><tr><th>Member</th><th>Expiry</th><th>Plan</th><th>Action</th></tr></thead><tbody>${
      d.expiryAlerts.map((m) => {
        const di = dayInfo(m.days);
        return `<tr><td>${memberCell(m)}</td>
          <td><span class="days-dot"><span class="dot ${di.c}"></span>${di.t}</span></td>
          <td style="color:var(--muted)">${esc(m.plan)}</td>
          <td><div class="row-actions"><button class="mini-btn" data-renew="${m.id}">Renew</button><button class="mini-btn wa" data-remind="${m.id}">${WA}Remind</button></div></td></tr>`;
      }).join('')}</tbody>` : emptyRow(4, 'No upcoming expiries 🎉');

    $('#recentPay').innerHTML = d.recentPayments.length ? `<thead><tr><th>Member</th><th>Mode</th><th>Amount</th></tr></thead><tbody>${
      d.recentPayments.map((p) => `<tr><td><div style="font-weight:500">${esc(p.member_name)}</div><div style="font-size:11px;color:var(--faint)">${when(p.created_at)}</div></td><td style="color:var(--muted)">${esc(p.mode)}</td><td style="color:var(--green);font-weight:600">+${inr(p.amount)}</td></tr>`).join('')}</tbody>` : emptyRow(3, 'No payments yet');

    bars('revBars', d.revenueByMonth, true);
    bars('growthBars', d.growthByMonth, false);
    bindRowActions();
  }

  function bars(id, data, money) {
    const max = Math.max(1, ...data.map((d) => d.value));
    $('#' + id).innerHTML = data.map((d) =>
      `<div class="bar-col" title="${money ? inr(d.value) : d.value}"><div class="bar-val">${money ? (d.value ? '₹' + Math.round(d.value / 1000) + 'k' : '0') : d.value}</div><div class="bar" style="height:${(d.value / max * 100)}%"></div><div class="bar-lbl">${d.label}</div></div>`
    ).join('');
  }

  // --- Members --------------------------------------------------------------
  async function loadMembers() {
    if (!hasGymContext()) return;
    const params = new URLSearchParams();
    if (state.filter !== 'all') params.set('status', state.filter);
    if (state.search) params.set('search', state.search);
    const { members } = await Api.get('/members?' + params.toString());
    $('#membersTable').innerHTML = members.length ? `<thead><tr><th>Member</th><th>Plan</th><th>Status</th><th>Payment</th><th>Action</th></tr></thead><tbody>${
      members.map((m) => {
        const di = dayInfo(m.days);
        return `<tr><td>${memberCell(m)}</td>
          <td style="color:var(--muted)">${esc(m.plan)}</td>
          <td><span class="pill ${di.pill}">${di.pt}</span></td>
          <td style="color:${m.due > 0 ? 'var(--warn)' : 'var(--faint)'}">${m.due > 0 ? inr(m.due) + ' due' : 'Paid'}</td>
          <td><div class="row-actions">
            <button class="mini-btn" data-renew="${m.id}">Renew</button>
            ${m.due > 0 ? `<button class="mini-btn" data-pay="${m.id}">Collect</button>` : ''}
            <button class="mini-btn" data-edit="${m.id}">Edit</button>
            ${m.days <= 7 ? `<button class="mini-btn wa" data-remind="${m.id}">${WA}Remind</button>` : ''}
            <button class="mini-btn danger" data-del="${m.id}">Delete</button>
          </div></td></tr>`;
      }).join('')}</tbody>` : emptyRow(5, 'No members match');
    bindRowActions();
  }

  $$('.chip').forEach((c) => c.addEventListener('click', () => {
    $$('.chip').forEach((x) => x.classList.remove('active'));
    c.classList.add('active');
    state.filter = c.dataset.filter;
    loadMembers();
  }));

  let searchTimer;
  $('#globalSearch').addEventListener('input', (e) => {
    state.search = e.target.value.trim();
    clearTimeout(searchTimer);
    searchTimer = setTimeout(() => {
      if (state.currentView !== 'members') go('members'); else loadMembers();
    }, 200);
  });

  function memberCell(m) {
    return `<div class="uname"><div class="av-sm">${ini(m.name)}</div><div><div style="font-weight:500">${esc(m.name)}</div><div style="font-size:11px;color:var(--faint)">${esc(m.phone)}</div></div></div>`;
  }

  // --- Add member -----------------------------------------------------------
  async function loadAddForm() {
    if (!hasGymContext()) return;
    await ensurePackages();
    $('#a-plan').innerHTML = state.packages.filter((p) => p.active).map((p) => `<option value="${p.id}">${esc(p.name)} — ${inr(p.price)}</option>`).join('');
    $('#a-date').valueAsDate = new Date();
  }

  $('#addBtn').addEventListener('click', async () => {
    const name = $('#a-name').value.trim(), phone = $('#a-phone').value.trim();
    if (!name || !phone) return toast('Enter name and mobile', 'blue');
    const btn = $('#addBtn'); btn.disabled = true;
    try {
      await Api.post('/members', {
        name, phone,
        email: $('#a-email').value.trim(),
        gender: $('#a-gender').value,
        dob: $('#a-dob').value || null,
        emergencyContact: $('#a-emergency').value.trim(),
        packageId: Number($('#a-plan').value),
        startDate: $('#a-date').value || undefined,
        amountPaid: $('#a-paid').value === '' ? undefined : Number($('#a-paid').value),
        mode: $('#a-mode').value,
      });
      ['a-name', 'a-phone', 'a-email', 'a-dob', 'a-emergency', 'a-paid'].forEach((id) => { $('#' + id).value = ''; });
      toast(name.split(' ')[0] + ' added');
      go('members');
    } catch (err) { toast(err.message, 'red'); }
    finally { btn.disabled = false; }
  });

  // --- Packages -------------------------------------------------------------
  async function ensurePackages() {
    const { packages } = await Api.get('/packages');
    state.packages = packages;
    return packages;
  }

  async function loadPackages() {
    if (!hasGymContext()) return;
    await ensurePackages();
    const per = { 30: '/mo', 90: '/3mo', 180: '/6mo', 365: '/yr' };
    $('#pkgGrid').innerHTML = state.packages.map((p) => `
      <div class="pkg ${p.active ? '' : 'inactive'}">
        <h4>${esc(p.name)}</h4><div class="dur">${p.durationDays} days</div>
        <div class="price">${inr(p.price)}<span>${per[p.durationDays] || ''}</span></div>
        <ul>${p.features.map((f) => `<li>${CHECK}${esc(f)}</li>`).join('')}</ul>
        <div class="pkg-actions">
          <button class="mini-btn" data-pkg-edit="${p.id}">Edit</button>
          <button class="mini-btn danger" data-pkg-del="${p.id}">${p.active ? 'Delete' : 'Remove'}</button>
        </div>
      </div>`).join('') +
      `<div class="pkg add" id="addPkg"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><line x1="12" y1="5" x2="12" y2="19"/><line x1="5" y1="12" x2="19" y2="12"/></svg>Add package</div>`;
    $('#addPkg').addEventListener('click', () => packageModal());
    $$('[data-pkg-edit]').forEach((b) => b.addEventListener('click', () => packageModal(state.packages.find((p) => p.id == b.dataset.pkgEdit))));
    $$('[data-pkg-del]').forEach((b) => b.addEventListener('click', () => deletePackage(b.dataset.pkgDel)));
  }

  // --- Attendance -----------------------------------------------------------
  async function loadAttendance() {
    if (!hasGymContext()) return;
    const d = await Api.get('/attendance');
    $('#attCards').innerHTML = [
      `<div class="card"><div class="lbl">Checked in today</div><div class="val green">${d.stats.today}</div></div>`,
      `<div class="card"><div class="lbl">Peak hour</div><div class="val">${d.stats.peak}</div></div>`,
      `<div class="card"><div class="lbl">Avg daily visits</div><div class="val">${d.stats.avgDaily}</div></div>`,
    ].join('');
    $('#attTable').innerHTML = d.checkIns.length ? `<thead><tr><th>Member</th><th>Check-in time</th><th>Status</th><th></th></tr></thead><tbody>${
      d.checkIns.map((a) => `<tr><td><div class="uname"><div class="av-sm">${ini(a.name)}</div><div style="font-weight:500">${esc(a.name)}</div></div></td><td style="color:var(--muted)">${timeOnly(a.check_in)}</td><td><span class="pill g">Present</span></td><td><button class="mini-btn danger" data-att-del="${a.id}">Undo</button></td></tr>`).join('')}</tbody>` : emptyRow(4, 'No check-ins yet today');
    $$('[data-att-del]').forEach((b) => b.addEventListener('click', async () => { await Api.del('/attendance/' + b.dataset.attDel); toast('Check-in removed', 'blue'); loadAttendance(); }));
  }

  $('#manualCheckin').addEventListener('click', () => checkInModal());

  // --- Payments -------------------------------------------------------------
  async function loadPayments() {
    if (!hasGymContext()) return;
    const d = await Api.get('/payments');
    $('#payCards').innerHTML = [
      `<div class="card"><div class="lbl">Collected this month</div><div class="val green">${inr(d.summary.collectedThisMonth)}</div></div>`,
      `<div class="card"><div class="lbl">Pending</div><div class="val warn">${inr(d.summary.pendingAmount)}</div></div>`,
      `<div class="card"><div class="lbl">Transactions</div><div class="val">${d.summary.transactions}</div></div>`,
    ].join('');
    $('#payTable').innerHTML = d.payments.length ? `<thead><tr><th>Member</th><th>Date</th><th>Mode</th><th>Type</th><th>Amount</th></tr></thead><tbody>${
      d.payments.map((p) => `<tr><td><div class="uname"><div class="av-sm">${ini(p.member_name)}</div><div style="font-weight:500">${esc(p.member_name)}</div></div></td><td style="color:var(--muted)">${when(p.created_at)}</td><td style="color:var(--muted)">${esc(p.mode)}</td><td style="color:var(--muted)">${esc(p.kind)}</td><td style="color:var(--green);font-weight:600">+${inr(p.amount)}</td></tr>`).join('')}</tbody>` : emptyRow(5, 'No payments recorded');
  }

  $('#recordPayLink').addEventListener('click', () => collectModal());

  // --- Reports --------------------------------------------------------------
  function loadReports() {
    if (!hasGymContext()) return;
    const r = [
      { key: 'daily-revenue', t: 'Daily Revenue', d: 'Collections for today', i: '<line x1="12" y1="1" x2="12" y2="23"/><path d="M17 5H9.5a3.5 3.5 0 0 0 0 7h5a3.5 3.5 0 0 1 0 7H6"/>' },
      { key: 'monthly-revenue', t: 'Monthly Revenue', d: 'Full month breakdown', i: '<rect x="3" y="3" width="18" height="18" rx="2"/><line x1="3" y1="9" x2="21" y2="9"/>' },
      { key: 'attendance', t: 'Attendance Report', d: 'Visit trends + frequency', i: '<path d="M9 11l3 3L22 4"/><path d="M21 12v7a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2h11"/>' },
      { key: 'expired', t: 'Expired Memberships', d: 'Lapsed members to win back', i: '<circle cx="12" cy="12" r="10"/><line x1="15" y1="9" x2="9" y2="15"/>' },
      { key: 'renewals', t: 'Renewal Report', d: 'Who renewed and when', i: '<polyline points="23 4 23 10 17 10"/><path d="M20.49 15a9 9 0 1 1-2.12-9.36L23 10"/>' },
      { key: 'pending', t: 'Pending Payments', d: 'Outstanding dues', i: '<path d="M12 2v20M17 5H9.5a3.5 3.5 0 0 0 0 7h5a3.5 3.5 0 0 1 0 7H6"/>' },
    ];
    $('#repGrid').innerHTML = r.map((x) => `<div class="rep"><div class="ico"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">${x.i}</svg></div><h4>${x.t}</h4><p>${x.d}</p><div class="exp"><button class="mini-btn" data-rep="${x.key}">View</button><button class="mini-btn" data-csv="${x.key}">CSV</button></div></div>`).join('');
    $$('[data-rep]').forEach((b) => b.addEventListener('click', () => reportModal(b.dataset.rep)));
    $$('[data-csv]').forEach((b) => b.addEventListener('click', () => downloadCsv(b.dataset.csv)));
  }

  async function reportModal(key) {
    try {
      const rep = await Api.get('/reports/' + key);
      const head = `<tr>${rep.columns.map((c) => `<th>${esc(c)}</th>`).join('')}</tr>`;
      const body = rep.rows.length ? rep.rows.map((row) => `<tr>${rep.columns.map((c) => `<td>${esc(fmtCell(c, row[c]))}</td>`).join('')}</tr>`).join('') : `<tr><td colspan="${rep.columns.length}" class="empty">No data</td></tr>`;
      openModal(`<h3>${esc(rep.title)}</h3><div class="who">${rep.rows.length} row(s)</div>
        <div class="tbl-scroll" style="max-height:50vh;overflow-y:auto"><table><thead>${head}</thead><tbody>${body}</tbody></table></div>
        <div class="modal-actions"><button class="btn-cancel" data-close>Close</button><button class="btn-primary" data-dl="${key}">Download CSV</button></div>`);
      $('[data-dl]').addEventListener('click', () => downloadCsv(key));
    } catch (err) { toast(err.message, 'red'); }
  }

  function fmtCell(col, val) {
    if (val == null) return '';
    if (/amount|due/i.test(col) && typeof val === 'number') return inr(val);
    return val;
  }

  async function downloadCsv(key) {
    try {
      const res = await Api.download('/reports/' + key + '?format=csv');
      const blob = await res.blob();
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url; a.download = key + '.csv'; a.click();
      URL.revokeObjectURL(url);
      toast('CSV downloaded', 'blue');
    } catch (err) { toast(err.message, 'red'); }
  }

  // --- Super admin ----------------------------------------------------------
  async function loadSuper() {
    if (!isSuper()) return;
    const { gyms, summary } = await Api.get('/gyms');
    $('#superCards').innerHTML = [
      `<div class="card"><div class="lbl">Total gyms</div><div class="val">${summary.totalGyms}</div></div>`,
      `<div class="card"><div class="lbl">Active subscriptions</div><div class="val green">${summary.activeSubscriptions}</div></div>`,
      `<div class="card"><div class="lbl">Platform MRR</div><div class="val green">${inr(summary.mrr)}</div></div>`,
      `<div class="card"><div class="lbl">Trial gyms</div><div class="val warn">${summary.trialGyms}</div></div>`,
    ].join('');
    $('#gymTable').innerHTML = `<thead><tr><th>Gym</th><th>Location</th><th>Members</th><th>Plan</th><th>Status</th><th>Action</th></tr></thead><tbody>${
      gyms.map((g) => `<tr><td style="font-weight:500">${esc(g.name)}</td><td style="color:var(--muted)">${esc(g.city)}</td><td>${g.memberCount}</td><td style="color:var(--muted)">${esc(g.plan)}</td><td><span class="pill ${g.status === 'active' ? 'g' : g.status === 'trial' ? 'y' : 'r'}">${g.status[0].toUpperCase() + g.status.slice(1)}</span></td>
        <td><div class="row-actions"><button class="mini-btn" data-manage="${g.id}">Manage</button><button class="mini-btn" data-gym-edit="${g.id}">Edit</button><button class="mini-btn danger" data-gym-del="${g.id}">Delete</button></div></td></tr>`).join('')}</tbody>`;
    $$('[data-manage]').forEach((b) => b.addEventListener('click', () => enterGym(Number(b.dataset.manage))));
    $$('[data-gym-edit]').forEach((b) => b.addEventListener('click', () => gymModal(gyms.find((g) => g.id == b.dataset.gymEdit))));
    $$('[data-gym-del]').forEach((b) => b.addEventListener('click', () => deleteGym(gyms.find((g) => g.id == b.dataset.gymDel))));
  }

  $('#createGymLink').addEventListener('click', () => gymModal());

  // --- Row action delegation ------------------------------------------------
  function bindRowActions() {
    $$('[data-remind]').forEach((b) => b.addEventListener('click', () => remindModal(b.dataset.remind)));
    $$('[data-renew]').forEach((b) => b.addEventListener('click', () => renewModal(b.dataset.renew)));
    $$('[data-edit]').forEach((b) => b.addEventListener('click', () => editMemberModal(b.dataset.edit)));
    $$('[data-pay]').forEach((b) => b.addEventListener('click', () => collectModal(b.dataset.pay)));
    $$('[data-del]').forEach((b) => b.addEventListener('click', () => deleteMember(b.dataset.del)));
  }

  // --- Modals ---------------------------------------------------------------
  function openModal(html) {
    $('#modalInner').innerHTML = html;
    $('#modal').classList.add('show');
    $$('[data-close]', $('#modalInner')).forEach((el) => el.addEventListener('click', closeModal));
  }
  function closeModal() { $('#modal').classList.remove('show'); }
  $('#modal').addEventListener('click', (e) => { if (e.target.id === 'modal') closeModal(); });

  async function remindModal(id) {
    try {
      const { text, waUrl, member } = await Api.post('/reminders/' + id);
      openModal(`<h3>WhatsApp reminder</h3><div class="who">To ${esc(member.name)} · ${esc(member.phone)}</div>
        <div class="wa-preview"><span class="bubble">${esc(text).replace(/\n/g, '<br>')}</span></div>
        <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-send" id="waSend">Send on WhatsApp</button></div>`);
      $('#waSend').addEventListener('click', () => { window.open(waUrl, '_blank'); closeModal(); toast('Reminder opened for ' + member.name.split(' ')[0]); });
    } catch (err) { toast(err.message, 'red'); }
  }

  async function renewModal(id) {
    await ensurePackages();
    const opts = state.packages.filter((p) => p.active).map((p) => `<option value="${p.id}">${esc(p.name)} — ${inr(p.price)}</option>`).join('');
    openModal(`<h3>Renew membership</h3><div class="who">Extend the member's plan and record payment</div>
      <div class="field"><label>Package</label><select id="r-plan">${opts}</select></div>
      <div class="fg"><div class="field"><label>Amount paid</label><input id="r-paid" inputmode="numeric" placeholder="auto = full fee"></div>
      <div class="field"><label>Mode</label><select id="r-mode"><option>Cash</option><option>UPI</option><option>Card</option><option>Bank Transfer</option></select></div></div>
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-primary" id="rSave">Renew</button></div>`);
    $('#rSave').addEventListener('click', async () => {
      try {
        await Api.post('/members/' + id + '/renew', {
          packageId: Number($('#r-plan').value),
          amountPaid: $('#r-paid').value === '' ? undefined : Number($('#r-paid').value),
          mode: $('#r-mode').value,
        });
        closeModal(); toast('Membership renewed'); loadView(state.currentView);
      } catch (err) { toast(err.message, 'red'); }
    });
  }

  async function editMemberModal(id) {
    const { member: m } = await Api.get('/members/' + id);
    openModal(`<h3>Edit member</h3><div class="who">${esc(m.plan)} · expires ${esc(m.endDate)}</div>
      <div class="field"><label>Full name</label><input id="e-name" value="${esc(m.name)}"></div>
      <div class="fg"><div class="field"><label>Mobile</label><input id="e-phone" value="${esc(m.phone)}"></div>
      <div class="field"><label>Email</label><input id="e-email" value="${esc(m.email)}"></div></div>
      <div class="fg"><div class="field"><label>Gender</label><select id="e-gender">${['Male', 'Female', 'Other'].map((g) => `<option ${g === m.gender ? 'selected' : ''}>${g}</option>`).join('')}</select></div>
      <div class="field"><label>Emergency contact</label><input id="e-emergency" value="${esc(m.emergencyContact)}"></div></div>
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-primary" id="eSave">Save</button></div>`);
    $('#eSave').addEventListener('click', async () => {
      try {
        await Api.put('/members/' + id, {
          name: $('#e-name').value.trim(), phone: $('#e-phone').value.trim(), email: $('#e-email').value.trim(),
          gender: $('#e-gender').value, emergencyContact: $('#e-emergency').value.trim(),
        });
        closeModal(); toast('Member updated', 'blue'); loadView(state.currentView);
      } catch (err) { toast(err.message, 'red'); }
    });
  }

  async function collectModal(memberId) {
    // If no member preselected, fetch members with dues to choose from.
    let options = '';
    if (!memberId) {
      const { members } = await Api.get('/members');
      const due = members.filter((m) => m.due > 0);
      if (!due.length) return toast('No outstanding dues', 'blue');
      options = due.map((m) => `<option value="${m.id}" data-due="${m.due}">${esc(m.name)} — ${inr(m.due)} due</option>`).join('');
    }
    const sel = memberId ? '' : `<div class="field"><label>Member</label><select id="c-member">${options}</select></div>`;
    openModal(`<h3>Collect payment</h3><div class="who">Record a payment and clear dues</div>
      ${sel}
      <div class="fg"><div class="field"><label>Amount</label><input id="c-amt" inputmode="numeric" placeholder="500"></div>
      <div class="field"><label>Mode</label><select id="c-mode"><option>Cash</option><option>UPI</option><option>Card</option><option>Bank Transfer</option></select></div></div>
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-primary" id="cSave">Record</button></div>`);
    if (!memberId) {
      const setDue = () => { const o = $('#c-member').selectedOptions[0]; $('#c-amt').value = o ? o.dataset.due : ''; };
      $('#c-member').addEventListener('change', setDue); setDue();
    }
    $('#cSave').addEventListener('click', async () => {
      const mid = memberId || Number($('#c-member').value);
      const amt = Number($('#c-amt').value);
      if (!(amt > 0)) return toast('Enter an amount', 'blue');
      try {
        await Api.post('/payments', { memberId: mid, amount: amt, mode: $('#c-mode').value, kind: 'due' });
        closeModal(); toast('Payment recorded'); loadView(state.currentView);
      } catch (err) { toast(err.message, 'red'); }
    });
  }

  async function checkInModal() {
    const { members } = await Api.get('/members?status=active');
    const all = (await Api.get('/members')).members;
    const opts = all.map((m) => `<option value="${m.id}">${esc(m.name)} — ${esc(m.phone)}</option>`).join('');
    openModal(`<h3>Manual check-in</h3><div class="who">Record a member's visit</div>
      <div class="field"><label>Member</label><select id="ci-member">${opts}</select></div>
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-primary" id="ciSave">Check in</button></div>`);
    $('#ciSave').addEventListener('click', async () => {
      try {
        await Api.post('/attendance', { memberId: Number($('#ci-member').value) });
        closeModal(); toast('Member checked in'); loadAttendance();
      } catch (err) { toast(err.message, 'red'); }
    });
  }

  function packageModal(pkg) {
    const editing = !!pkg;
    openModal(`<h3>${editing ? 'Edit' : 'New'} package</h3><div class="who">Membership plan offered by this gym</div>
      <div class="field"><label>Name</label><input id="p-name" value="${editing ? esc(pkg.name) : ''}" placeholder="Monthly"></div>
      <div class="fg"><div class="field"><label>Price (₹)</label><input id="p-price" inputmode="numeric" value="${editing ? pkg.price : ''}"></div>
      <div class="field"><label>Duration (days)</label><input id="p-dur" inputmode="numeric" value="${editing ? pkg.durationDays : ''}"></div></div>
      <div class="field"><label>Features (one per line)</label><input id="p-feat" value="${editing ? esc(pkg.features.join(', ')) : ''}" placeholder="Full gym access, Locker"></div>
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-primary" id="pSave">Save</button></div>`);
    $('#pSave').addEventListener('click', async () => {
      const body = {
        name: $('#p-name').value.trim(),
        price: Number($('#p-price').value),
        durationDays: Number($('#p-dur').value),
        features: $('#p-feat').value.split(',').map((s) => s.trim()).filter(Boolean),
      };
      if (!body.name || !(body.price >= 0) || !(body.durationDays > 0)) return toast('Fill name, price and duration', 'blue');
      try {
        if (editing) await Api.put('/packages/' + pkg.id, body); else await Api.post('/packages', body);
        closeModal(); toast('Package saved', 'blue'); loadPackages();
      } catch (err) { toast(err.message, 'red'); }
    });
  }

  async function deletePackage(id) {
    const res = await Api.del('/packages/' + id);
    toast(res.deactivated ? 'Plan deactivated (members still on it)' : 'Package deleted', 'blue');
    loadPackages();
  }

  function gymModal(gym) {
    const editing = !!gym;
    const planOpts = ['Trial', 'Pro', 'Enterprise'].map((p) => `<option ${editing && gym.plan === p ? 'selected' : ''}>${p}</option>`).join('');
    const statusOpts = ['active', 'trial', 'suspended'].map((s) => `<option ${editing && gym.status === s ? 'selected' : ''}>${s}</option>`).join('');
    openModal(`<h3>${editing ? 'Edit' : 'Create'} gym</h3><div class="who">${editing ? 'Update subscription & details' : 'Onboard a new gym and its first admin'}</div>
      <div class="field"><label>Gym name</label><input id="g-name" value="${editing ? esc(gym.name) : ''}" placeholder="Iron Fitness"></div>
      <div class="field"><label>City / location</label><input id="g-city" value="${editing ? esc(gym.city) : ''}" placeholder="Koramangala, Bangalore"></div>
      <div class="fg"><div class="field"><label>Plan</label><select id="g-plan">${planOpts}</select></div>
      <div class="field"><label>Status</label><select id="g-status">${statusOpts}</select></div></div>
      ${editing ? '' : `<div class="form-sec">First gym admin</div>
        <div class="field"><label>Admin name</label><input id="g-aname" placeholder="Gym Owner"></div>
        <div class="fg"><div class="field"><label>Admin email</label><input id="g-aemail" placeholder="admin@gym.app"></div>
        <div class="field"><label>Password</label><input id="g-apass" type="text" placeholder="set a password"></div></div>`}
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="btn-primary" id="gSave">${editing ? 'Save' : 'Create gym'}</button></div>`);
    $('#gSave').addEventListener('click', async () => {
      try {
        if (editing) {
          await Api.put('/gyms/' + gym.id, { name: $('#g-name').value.trim(), city: $('#g-city').value.trim(), plan: $('#g-plan').value, status: $('#g-status').value });
        } else {
          const name = $('#g-name').value.trim(), email = $('#g-aemail').value.trim(), pass = $('#g-apass').value;
          if (!name || !email || !pass) return toast('Name, admin email and password required', 'blue');
          await Api.post('/gyms', { name, city: $('#g-city').value.trim(), plan: $('#g-plan').value, status: $('#g-status').value, adminName: $('#g-aname').value.trim(), adminEmail: email, adminPassword: pass });
        }
        closeModal(); toast('Gym saved', 'blue'); loadSuper();
      } catch (err) { toast(err.message, 'red'); }
    });
  }

  function confirmModal(title, msg, onYes, danger) {
    openModal(`<h3>${esc(title)}</h3><div class="who">${esc(msg)}</div>
      <div class="modal-actions"><button class="btn-cancel" data-close>Cancel</button><button class="${danger ? 'btn-send' : 'btn-primary'}" id="okBtn" style="${danger ? 'background:var(--danger);color:#fff' : ''}">Confirm</button></div>`);
    $('#okBtn').addEventListener('click', async () => { try { await onYes(); closeModal(); } catch (err) { toast(err.message, 'red'); } });
  }

  function deleteMember(id) {
    confirmModal('Delete member?', 'The member is archived; payment history is preserved.', async () => {
      await Api.del('/members/' + id); toast('Member deleted', 'blue'); loadView(state.currentView);
    }, true);
  }

  function deleteGym(gym) {
    confirmModal('Delete gym?', `This permanently removes ${gym.name} and ALL its data. This cannot be undone.`, async () => {
      await Api.del('/gyms/' + gym.id);
      if (Api.getGym() === gym.id) Api.setGym(null);
      toast('Gym deleted', 'blue'); loadSuper();
    }, true);
  }

  // --- Small helpers --------------------------------------------------------
  function emptyRow(cols, msg) { return `<tbody><tr><td colspan="${cols}" class="empty">${esc(msg)}</td></tr></tbody>`; }
  function timeOnly(dt) { const d = new Date(dt.replace(' ', 'T') + 'Z'); return d.toLocaleTimeString('en-US', { hour: 'numeric', minute: '2-digit' }); }
  function when(dt) {
    const d = new Date(dt.replace(' ', 'T') + 'Z'); const now = new Date();
    const days = Math.floor((now.setHours(0, 0, 0, 0) - new Date(d).setHours(0, 0, 0, 0)) / 86400000);
    if (days <= 0) return 'Today'; if (days === 1) return 'Yesterday'; if (days < 7) return days + ' days ago';
    return d.toLocaleDateString('en-IN', { day: 'numeric', month: 'short' });
  }

  let toastTimer;
  function toast(msg, type) {
    const t = $('#toast');
    t.className = 'toast' + (type ? ' ' + type : '');
    t.innerHTML = (type === 'blue' || type === 'red' ? CHECK : WA) + esc(msg);
    t.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => t.classList.remove('show'), 2400);
  }
  window.toast = toast;

  boot();
})();
