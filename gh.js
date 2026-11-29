// Google Health: sends finished workouts to the Google Health API straight from the page.
// Sign-in uses Google Identity Services (token model): a ~1-hour access token, no server.
// Workouts finished while not signed in wait on this phone and go up on the next sign-in.
const GoogleHealth = (() => {
  const SCOPE = 'https://www.googleapis.com/auth/googlehealth.activity_and_fitness.writeonly';
  const API = 'https://health.googleapis.com/v4/users/me/dataTypes/exercise/dataPoints';
  const GIS_SRC = 'https://accounts.google.com/gsi/client';
  // OAuth "Web application" client ID from your Google Cloud project. It's public by design.
  // Leave empty to paste it on the page instead (saved on this phone).
  const DEFAULT_CLIENT_ID = '78088744853-k8f7odoum4qqu321nis04e6742urqhdk.apps.googleusercontent.com';
  const K = { cid: 'gh_client_id', on: 'gh_enabled', tok: 'gh_token', q: 'gh_pending', st: 'gh_status' };

  const load = (k, d, s = localStorage) => { try { const v = s.getItem(k); return v === null ? d : JSON.parse(v); } catch (_) { return d; } };
  const store = (k, v, s = localStorage) => { try { s.setItem(k, JSON.stringify(v)); } catch (_) {} };

  let queue = load(K.q, []);
  const status = load(K.st, {});            // id -> [text, kind]
  let tokenClient = null, flushing = false, lastError = '';
  const uis = [];

  const clientId = () => DEFAULT_CLIENT_ID || load(K.cid, '');
  const enabled = () => load(K.on, false);
  function token() {
    const t = load(K.tok, null, sessionStorage);
    return t && t.exp > Date.now() + 60000 ? t : null;
  }

  function mark(id, text, kind = '') {
    status[id] = [text, kind];
    const keys = Object.keys(status);
    if (keys.length > 200) delete status[keys[0]];
    store(K.st, status);
    document.querySelectorAll(`.ghsync[data-id="${id}"]`).forEach(el => { el.textContent = text; el.className = 'ghsync ' + kind; });
  }
  function badge(id) {
    if (!status[id]) return '';
    const [text, kind] = status[id];
    return ` · <span class="ghsync ${kind}" data-id="${id}">${text}</span>`;
  }
  const refresh = () => uis.forEach(fn => fn());

  function loadGis() {
    if (window.google && google.accounts && google.accounts.oauth2) return Promise.resolve();
    return new Promise((res, rej) => {
      const s = document.createElement('script');
      s.src = GIS_SRC; s.async = true; s.onload = res; s.onerror = () => rej(new Error('Could not load Google sign-in'));
      document.head.appendChild(s);
    });
  }
  // Load the sign-in library ahead of time, so the Connect tap can open the popup immediately
  // (browsers only allow popups straight from a tap).
  function prepare() {
    if (!clientId() || !enabled()) return;
    loadGis().then(() => {
      tokenClient = google.accounts.oauth2.initTokenClient({
        client_id: clientId(), scope: SCOPE,
        callback: r => {
          if (r.error) { lastError = 'Google sign-in: ' + r.error; refresh(); return; }
          store(K.tok, { access_token: r.access_token, exp: Date.now() + (r.expires_in || 3600) * 1000 }, sessionStorage);
          lastError = ''; refresh(); flush();
        },
        error_callback: e => { lastError = 'Google sign-in was closed (' + (e.type || 'error') + ')'; refresh(); }
      });
      refresh();
    }).catch(e => { lastError = e.message; refresh(); });
  }
  function connect() {
    if (!tokenClient) { prepare(); lastError = 'Sign-in is still loading. Tap again in a moment.'; refresh(); return; }
    tokenClient.requestAccessToken({ prompt: '' });
  }

  const offset = d => `${-d.getTimezoneOffset() * 60}s`;
  // A workout: {id, start: Date, end: Date, type: 'RUNNING' | 'WALKING' | 'CORE_TRAINING' | ..., steps?, activeS?, notes?, label}
  function bodyFor(w) {
    const metrics = {};
    if (w.steps) metrics.steps = String(Math.round(w.steps));
    return {
      dataSource: { recordingMethod: 'ACTIVELY_MEASURED', platform: 'GOOGLE_WEB_API' },
      exercise: {
        interval: { startTime: w.start.toISOString(), startUtcOffset: offset(w.start),
                    endTime: w.end.toISOString(), endUtcOffset: offset(w.end) },
        exerciseType: w.type,
        displayName: w.label || 'Foot Pod workout',
        activeDuration: `${Math.max(1, Math.round(w.activeS || (w.end - w.start) / 1000))}s`,
        metricsSummary: metrics,
        ...(w.notes ? { notes: w.notes } : {})
      }
    };
  }

  function send(w) {
    if (!enabled() || !clientId()) return;
    queue.push({ id: w.id, label: w.label, body: bodyFor(w) });
    store(K.q, queue);
    mark(w.id, token() ? 'Google Health: sending…' : 'Google Health: waiting for sign-in');
    refresh(); flush();
  }

  async function flush() {
    if (flushing || !queue.length) return;
    const t = token();
    if (!t) { refresh(); return; }
    flushing = true;
    try {
      while (queue.length) {
        const item = queue[0];
        let res;
        try {
          res = await fetch(API, { method: 'POST', headers: { Authorization: 'Bearer ' + t.access_token, 'Content-Type': 'application/json' },
                                   body: JSON.stringify(item.body) });
        } catch (e) {   // network down, or the browser blocked the call (CORS)
          lastError = navigator.onLine === false ? 'Offline: will retry.' :
            'The browser could not reach Google Health (blocked or offline). Will retry; if it keeps failing, tell Claude.';
          mark(item.id, 'Google Health: not sent yet', 'bad');
          break;
        }
        if (res.status === 401) { store(K.tok, null, sessionStorage); lastError = 'Google sign-in expired: tap Connect.'; mark(item.id, 'Google Health: waiting for sign-in'); break; }
        if (!res.ok) {
          let msg = res.status + '';
          try { const j = await res.json(); msg += ' ' + ((j.error && j.error.message) || ''); } catch (_) {}
          lastError = 'Google Health refused a workout: ' + msg.trim();
          mark(item.id, 'Google Health: refused', 'bad');
          queue.shift(); store(K.q, queue);       // don't retry a bad request forever
          continue;
        }
        queue.shift(); store(K.q, queue);
        mark(item.id, 'Google Health: sent', 'ok');
        lastError = '';
      }
    } finally { flushing = false; refresh(); }
  }

  // Settings card. opts.runType: show the Auto / Running / Walking choice (Running page).
  function ui(container, opts = {}) {
    const render = () => {
      const t = token(), cid = clientId(), on = enabled();
      const mins = t ? Math.round((t.exp - Date.now()) / 60000) : 0;
      container.innerHTML = `
        <div class="row" style="align-items:center;justify-content:space-between;gap:8px">
          <h2 style="margin:0">Google Health</h2>
          <label style="display:flex;align-items:center;gap:6px;font-size:.9rem"><input type="checkbox" class="gh-on"${on ? ' checked' : ''}> Send workouts</label>
        </div>
        ${on && !cid ? `<p class="note">Paste the OAuth client ID from your Google Cloud project (one time, saved on this phone):</p>
          <div class="row"><input type="text" class="gh-cid" placeholder="1234…apps.googleusercontent.com" style="flex:1"><button class="small gh-save">Save</button></div>` : ''}
        ${on && cid ? `<div class="row" style="align-items:center;margin-top:10px">
            <button class="${t ? 'small' : 'primary'} gh-connect" style="${t ? '' : 'flex:1'}">${t ? 'Reconnect' : 'Connect Google Health'}</button>
            <span class="note" style="margin:0">${t ? `Connected for about ${mins} more min` : 'Not connected'}${queue.length ? ` · ${queue.length} waiting to send` : ''}</span>
          </div>
          ${opts.runType ? `<label class="who-row" style="margin:12px 0 0"><span>Log runs as</span>
            <select class="gh-type"><option value="AUTO">Auto (by cadence)</option><option value="RUNNING">Running</option><option value="WALKING">Walking</option></select></label>` : ''}` : ''}
        ${lastError && on ? `<p class="note warn-text">${lastError}</p>` : ''}
        ${!on ? '<p class="note">Turn on to add each finished workout to Google Health as an exercise session.</p>' : ''}`;
      container.querySelector('.gh-on').onchange = e => { store(K.on, e.target.checked); if (e.target.checked) prepare(); render(); };
      const save = container.querySelector('.gh-save');
      if (save) save.onclick = () => { const v = container.querySelector('.gh-cid').value.trim(); if (v) { store(K.cid, v); prepare(); render(); } };
      const c = container.querySelector('.gh-connect');
      if (c) c.onclick = connect;
      const ty = container.querySelector('.gh-type');
      if (ty) { ty.value = load('gh_run_type', 'AUTO'); ty.onchange = () => store('gh_run_type', ty.value); }
    };
    uis.push(render);
    render();
    setInterval(render, 60000);
  }

  const runType = cadence => {
    const pick = load('gh_run_type', 'AUTO');
    if (pick !== 'AUTO') return pick;
    return cadence && cadence >= 140 ? 'RUNNING' : 'WALKING';
  };

  window.addEventListener('online', flush);
  prepare();
  return { send, flush, ui, badge, runType, bodyFor };
})();
