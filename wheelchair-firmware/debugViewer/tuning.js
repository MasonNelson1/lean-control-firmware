'use strict';

/**
 * Rider tuning page: walks the routine in docs/TUNING-ROUTINE.md one step at a
 * time. Each step shows its one setting with the value read back from the
 * chair, sends a change (DISARM only, retried until acknowledged or refused),
 * reads it back, says READY or NOT READY in so many words, scores every LEAN
 * attempt with tuning-score.js and records what was chosen. At the end: the
 * rider's values, exported to a file named for the rider and loaded back.
 *
 * Writes go through the dashboard's one configuration link (config-protocol.js).
 * It never sends 110 (bench test) or 111 (battery regen limit).
 */
const TuningPage = (() => {
  const {commands, types, editors} = ConfigWire;
  // Wire types of the routine's settings (src/config/DriveSettings.cpp). The
  // schema the Configuration page discovered wins when it is loaded; these let
  // the page work without it, and the firmware's own checks are the authority.
  const known = {
    91: {name: 'Deadzone', type: types.f32, min: 0, max: 0.5, units: 'in'},
    92: {name: 'Full lean forward', type: types.f32, min: 1.2, max: 6, units: 'in'},
    93: {name: 'Full lean back', type: types.f32, min: 1.2, max: 6, units: 'in'},
    94: {name: 'Full lean left', type: types.f32, min: 1.2, max: 6, units: 'in'},
    95: {name: 'Full lean right', type: types.f32, min: 1.2, max: 6, units: 'in'},
    30: {name: 'Lean forward response', type: types.profile, editor: editors.signedPower, parameters: [{min: 0.001, max: 0.999}, {min: 0.001, max: 0.999}], units: 'knee x, y'},
    31: {name: 'Lean turning response', type: types.profile, editor: editors.signedPower, parameters: [{min: 0.001, max: 0.999}, {min: 0.001, max: 0.999}], units: 'knee x, y'},
    70: {name: 'Forward smoothing (low-speed time constant)', type: types.f32, min: 0.005, max: 0.5, units: 's'},
    97: {name: 'Braking lean compensation', type: types.f32, min: 0, max: 3, units: 'in per m/s²'},
    123: {name: 'Launch lean compensation', type: types.f32, min: 0, max: 1.5, units: 'in per m/s²'},
    125: {name: 'Turn lean compensation', type: types.f32, min: 0, max: 0.3, units: 'in per m/s²'},
    120: {name: 'Turn response time', type: types.f32, min: 0.01, max: 0.5, units: 's'},
    121: {name: 'Turn max rate', type: types.f32, min: 50, max: 1000, units: 'RPM/s'},
    128: {name: 'Pivot spin speed', type: types.f32, min: 30, max: 90, units: 'RPM'},
    130: {name: 'Pivot lead limit', type: types.f32, min: 0, max: 80, units: 'RPM'}
  };
  // Where each value lives across a power-on, on build 8512b7dc (main.cpp,
  // docs/TUNING-ROUTINE.md "What survives a power-on").
  const keep = id => [92, 93, 94, 95].includes(id) ? 'saved when pinned (a reach calibration alone is lost at power-off)' :
    [123, 125, 120, 121, 128, 130].includes(id) ? 'tuning store: kept 1 s after the change in DISARM; a firmware flash that bumps the tuning generation resets it' :
      'saved (the page sends Save after each change); a stored profile picked by the profile knob at power-on replaces it';
  const FORBIDDEN = TuningScore.neverSend;
  const MAX_TRIES = 6;

  // ---- values --------------------------------------------------------------
  const f32 = v => Math.fround(v);
  function sameValue(field, a, b) {
    if (Array.isArray(a) || Array.isArray(b)) return Array.isArray(a) && Array.isArray(b) && a.length === b.length && a.every((v, i) => f32(v) === f32(b[i]));
    if (field.type === types.boolean) return Boolean(a) === Boolean(b);
    return f32(a) === f32(b);
  }
  function formatValue(value) {
    const one = v => { for (let d = 1; d <= 9; d++) { const c = Number(v.toPrecision(d)); if (f32(c) === f32(v)) return String(c); } return String(v); };
    if (Array.isArray(value)) return value.map(one).join(', ');
    return typeof value === 'number' ? one(value) : String(value);
  }
  function parseValue(field, text) {
    const parts = String(text).split(',').map(s => s.trim()).filter(Boolean);
    const check = (v, lo, hi) => {
      if (!Number.isFinite(v)) throw new Error('Enter a number.');
      if (v < lo || v > hi) throw new Error(`Enter a value from ${formatValue(lo)} to ${formatValue(hi)}.`);
      return f32(v);
    };
    if (field.type === types.profile) {
      if (parts.length !== field.parameters.length) throw new Error(`Enter ${field.parameters.length} numbers separated by a comma.`);
      return parts.map((p, i) => check(Number(p), field.parameters[i].min, field.parameters[i].max));
    }
    if (parts.length !== 1) throw new Error('Enter one number.');
    return check(Number(parts[0]), field.min, field.max);
  }

  // ---- the link ------------------------------------------------------------
  /**
   * deps: {link, fieldOf(id), mode() -> 'DISARM'|'LEAN'|...|null (null = stale),
   * sleep(ms), log(text)}. Every method resolves; none throws for link trouble.
   */
  function createController(deps) {
    const sleep = deps.sleep || (ms => new Promise(r => setTimeout(r, ms)));
    function fieldOf(id) {
      const k = known[id];
      const discovered = deps.fieldOf?.(id);
      if (discovered && k && (discovered.type !== k.type || (k.editor && discovered.editor !== k.editor)))
        throw new Error(`Setting ${id} has a different type in this firmware: not touching it.`);
      return discovered ? {...k, ...discovered} : k ? {id, ...k} : null;
    }
    // The link has one request slot, shared with the Configuration page.
    async function request(command, body) {
      for (let waited = 0; ; waited += 200) {
        try {
          return await deps.link.request(command, body);
        } catch (error) {
          if (!/in progress/.test(error.message) || waited > 10000) throw error;
          await sleep(200);
        }
      }
    }
    async function read(id) {
      const field = fieldOf(id);
      if (!field) return {ok: false, why: `unknown setting ${id}`};
      try {
        const reply = await request(commands.read, ConfigWire.idBody(id));
        const value = ConfigWire.readValue(field, reply);
        reply.done();
        return {ok: true, value};
      } catch (error) {
        return {ok: false, why: error.message, status: error.status};
      }
    }
    /**
     * Sends one setting until the chair acknowledges or refuses it. A lost
     * reply is not a refusal: the value is read back, and the write is sent
     * again only if the chair does not hold it. Never sent outside DISARM.
     * Result: {result: 'acknowledged'|'refused'|'not sent'|'no answer', value, tries, why}.
     */
    async function write(id, value) {
      if (FORBIDDEN.has(id)) return {result: 'not sent', tries: 0, why: `setting ${id} is never changed by the tuning routine`};
      let field;
      try { field = fieldOf(id); } catch (error) { return {result: 'not sent', tries: 0, why: error.message}; }
      if (!field) return {result: 'not sent', tries: 0, why: `unknown setting ${id}`};
      let tries = 0, lastWhy = '';
      while (tries < MAX_TRIES) {
        if (deps.mode() !== 'DISARM') return {result: 'not sent', tries, why: deps.mode() ? `the chair is in ${deps.mode()}: switch to DISARM` : 'no fresh telemetry: is the chair connected and in DISARM?'};
        tries++;
        try {
          const reply = await request(commands.set, ConfigWire.setBody(field, value));
          const accepted = ConfigWire.readValue(field, reply);
          reply.done();
          return {result: 'acknowledged', value: accepted, tries};
        } catch (error) {
          if (error.status) return {result: 'refused', tries, why: error.message, status: error.status};
          if (/Connect the wheelchair/.test(error.message)) return {result: 'not sent', tries, why: error.message};
          lastWhy = error.message;
          deps.log?.(`${id}: no reply (try ${tries}), reading it back`);
          const back = await read(id);
          if (back.ok && sameValue(field, back.value, value)) return {result: 'acknowledged', value: back.value, tries, why: 'reply lost; the read-back shows the new value'};
          if (!back.ok && back.status) return {result: 'refused', tries, why: back.why, status: back.status};
        }
      }
      return {result: 'no answer', tries, why: lastWhy || 'no reply'};
    }
    // Save (6): the main bank, so a change is kept after power-off now, not 2 s later.
    async function save() {
      let tries = 0;
      while (tries < 3) {
        if (deps.mode() !== 'DISARM') return {result: 'not sent', tries, why: 'not in DISARM'};
        tries++;
        try {
          const reply = await request(commands.save);
          reply.done();
          return {result: 'acknowledged', tries};
        } catch (error) {
          if (error.status) return {result: 'refused', tries, why: error.message};
        }
      }
      return {result: 'no answer', tries};
    }
    // Write, read back, save: the one path every change takes.
    async function change(id, value) {
      const w = await write(id, value);
      if (w.result !== 'acknowledged') return {...w, readBack: null};
      const back = await read(id);
      const field = fieldOf(id);
      const matches = back.ok && sameValue(field, back.value, value);
      const s = matches ? await save() : {result: 'not sent'};
      return {...w, readBack: back.ok ? back.value : null, matches, saved: s.result};
    }
    async function sendAll(values, onEach) {
      const results = [];
      for (const [id, value] of values) {
        const r = await change(id, value);
        results.push([id, r]);
        onEach?.(id, r);
        if (r.result === 'not sent' || r.result === 'refused' && r.status === 5) break; // left DISARM: stop
      }
      return results;
    }
    return {read, write, save, change, sendAll, fieldOf};
  }

  // ---- rider file ----------------------------------------------------------
  const slug = name => String(name || 'rider').trim().toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '') || 'rider';
  function riderFileName(name, date = new Date()) {
    return `lean-rider-${slug(name)}-${date.toISOString().slice(0, 10)}.json`;
  }
  function encodeRider(session) {
    const values = {};
    for (const id of TuningScore.riderSettings) if (session.values[id] !== undefined) values[id] = session.values[id];
    return JSON.stringify({
      format: 'lean-rider', version: 1, rider: session.rider || '', saved: new Date().toISOString(),
      firmware: session.firmware || null, weightReference: session.weight ?? null,
      values, choices: session.choices || []
    }, null, 2);
  }
  // Refuses anything it does not recognise as a whole: a bad file never sends half.
  function decodeRider(text) {
    let data;
    try { data = JSON.parse(text); } catch { throw new Error('Not a rider file (not JSON).'); }
    if (data?.format !== 'lean-rider' || data.version !== 1 || typeof data.values !== 'object') throw new Error('Not a rider file (format lean-rider, version 1).');
    const values = {};
    for (const [key, value] of Object.entries(data.values)) {
      const id = Number(key);
      if (FORBIDDEN.has(id)) throw new Error(`The file sets ${id}, which the tuning routine never changes. Not loaded.`);
      const field = known[id];
      if (!field || !TuningScore.riderSettings.includes(id)) throw new Error(`The file has setting ${key}, which is not part of the routine. Not loaded.`);
      values[id] = parseValue({id, ...field}, Array.isArray(value) ? value.join(',') : String(value));
    }
    return {rider: String(data.rider || ''), firmware: data.firmware || null, weight: data.weightReference ?? null, values, choices: Array.isArray(data.choices) ? data.choices : []};
  }

  // ---- the page -------------------------------------------------------------
  function mount() {
    const byId = id => document.getElementById(id);
    const root = byId('tuning-page');
    if (!root) return null;
    const el = (tag, cls, text) => { const n = document.createElement(tag); if (cls) n.className = cls; if (text !== undefined) n.textContent = text; return n; };
    const btn = (label, onclick, title) => { const b = el('button', '', label); b.type = 'button'; b.onclick = onclick; if (title) b.title = title; return b; };

    const score = TuningScore.createState();
    let mode = null, connected = false, busy = false, restartSeen = false;
    const STORE = 'lean-tuning-session';
    let session = (() => { try { return JSON.parse(localStorage.getItem(STORE)) || null; } catch { return null; } })() ||
      {rider: '', step: 0, values: {}, readAt: {}, choices: [], history: {}, firmware: null, weight: null};
    session.readAt = {}; // read-backs belong to one connection
    const persist = () => { try { localStorage.setItem(STORE, JSON.stringify(session)); } catch {} };
    let logText = '', stepMessage = '';
    const log = text => {
      logText = (`${new Date().toLocaleTimeString()} ${text}` + String.fromCharCode(10) + logText).slice(0, 4000);
      const p = byId('tuning-log');
      if (p) p.textContent = logText;
    };
    const say = text => { stepMessage = text; const m = byId('tuning-msg'); if (m) m.textContent = text; };
    const controller = createController({
      link: window.configLink, fieldOf: id => window.configurationField?.(id) || null, mode: () => mode, log
    });
    let lastWrite = {};
    const typed = new Map(); // what the operator typed, kept across re-renders until sent or read
    let seenAttempts = 0;

    const step = () => TuningScore.steps[session.step];
    const settingsCtx = () => ({settings: session.values});
    function recordAttempts() {
      while (seenAttempts < score.attempts.length && TuningScore.settled(score, score.attempts[seenAttempts])) {
        const a = score.attempts[seenAttempts++];
        const s = step();
        const result = TuningScore.score(s.key, a, settingsCtx());
        if (!result.headline) continue;
        (session.history[s.key] ||= []).push({
          at: new Date().toLocaleTimeString(), value: s.settings.map(id => session.values[id]),
          headline: result.headline, guard: result.guard ? {label: result.guard.label, value: result.guard.value, ok: result.guard.ok} : null, found: result.found
        });
        persist();
        if (!root.hidden) render();
      }
      if (seenAttempts > 20) { score.attempts.splice(0, seenAttempts); seenAttempts = 0; }
    }

    function readyState() {
      const s = step();
      if (!connected) return [false, 'NOT READY: connect the chair (Bluetooth, or Bluetooth via the tap).'];
      if (busy) return [false, 'NOT READY: talking to the chair…'];
      if (restartSeen) return [false, 'NOT READY: the chair restarted. Check it against the rider (bottom of the page) before anyone rides.'];
      const unread = s.settings.filter(id => !session.readAt[id]);
      if (unread.length) return [false, `NOT READY: read back ${unread.join(', ')} first (Read back).`];
      const failed = s.settings.filter(id => lastWrite[id] && lastWrite[id].result !== 'acknowledged');
      if (failed.length) return [false, `NOT READY: the last change to ${failed.join(', ')} was ${lastWrite[failed[0]].result}${lastWrite[failed[0]].why ? ` (${lastWrite[failed[0]].why})` : ''}.`];
      const values = s.settings.map(id => `${id} = ${formatValue(session.values[id])}`).join(', ');
      return [true, `READY: ${values}, read back from the chair. Rider may go (LEAN).`];
    }

    async function readStep(ids = step().settings) {
      busy = true; render();
      for (const id of ids) {
        const r = await controller.read(id);
        if (r.ok) { typed.delete(id); session.values[id] = r.value; session.readAt[id] = Date.now(); window.configurationNoteValue?.(id, r.value); }
        else log(`read ${id}: ${r.why}`);
      }
      busy = false;
      // A full read after a restart that matches every chosen value clears the warning.
      if (restartSeen && ids === TuningScore.riderSettings && ids.every(id => session.readAt[id])) {
        const differs = session.choices.some(c => c.settings.some((id, i) => !sameValue(known[id], c.value[i], session.values[id])));
        if (!differs) { restartSeen = false; log('all values read back and match the rider'); }
        else log('read back: some values differ from the rider (marked): send the rider file');
      }
      persist(); render();
    }
    async function sendStep(inputs) {
      const s = step();
      const updates = [];
      try {
        for (const [id, input] of inputs) {
          const field = controller.fieldOf(id);
          const value = parseValue(field, input.value);
          if (session.readAt[id] && sameValue(field, value, session.values[id])) continue;
          updates.push([id, value]);
        }
      } catch (error) { log(error.message); say(error.message); return; }
      if (!updates.length) { say('Nothing changed.'); return; }
      if (mode !== 'DISARM') { say(`Not sent: settings only change in DISARM (the chair is ${mode || 'not reporting'}).`); return; }
      busy = true; render();
      await controller.sendAll(updates, (id, r) => {
        lastWrite[id] = r;
        const note = `${id} → ${formatValue(updates.find(u => u[0] === id)[1])}: ${r.result}${r.tries > 1 ? ` after ${r.tries} tries` : ''}${r.why ? ` (${r.why})` : ''}` +
          (r.result === 'acknowledged' ? `; read back ${r.readBack === null ? 'failed' : formatValue(r.readBack)}${r.matches ? '' : ' (DIFFERENT)'}; save ${r.saved}` : '');
        log(note);
        if (r.result === 'acknowledged' && r.readBack !== null) {
          typed.delete(id);
          session.values[id] = r.readBack; session.readAt[id] = Date.now();
          window.configurationNoteValue?.(id, r.readBack);
          if (!r.matches) lastWrite[id] = {result: 'different on read-back'};
        } else delete session.readAt[id];
      });
      busy = false; persist(); render();
      say(s.settings.map(id => lastWrite[id] ? `${id}: ${lastWrite[id].result}` : '').filter(Boolean).join(' · '));
    }
    function choose() {
      const s = step();
      const last = (session.history[s.key] || []).at(-1);
      session.choices = session.choices.filter(c => c.step !== s.key);
      session.choices.push({step: s.key, settings: s.settings, value: s.settings.map(id => session.values[id]), score: last?.headline || null, at: new Date().toISOString()});
      persist();
      log(`${s.title}: chose ${s.settings.map(id => `${id} = ${formatValue(session.values[id])}`).join(', ')}`);
      render();
    }

    function renderStepCard(container) {
      const s = step();
      const [ready, readyText] = readyState();
      const banner = el('div', `tuning-ready ${ready ? 'ready' : 'not-ready'}`, readyText);
      banner.setAttribute('role', 'status');
      container.append(banner);
      const head = el('div', 'tuning-step-head');
      head.append(el('h3', '', `Step ${session.step + 1} of ${TuningScore.steps.length}: ${s.title}`));
      container.append(head);
      const what = el('dl', 'tuning-what');
      for (const [k, v] of [['Do', s.maneuver], ['Notice', s.notice], ['Better is', s.better]]) { what.append(el('dt', '', k), el('dd', '', v)); }
      container.append(what);
      container.append(el('p', 'tuning-rule', 'Settings change only in DISARM. Ask for DISARM and for the rider to stay there; change; wait for READY; then the rider may go.'));

      const table = el('div', 'tuning-setting');
      const inputs = [];
      for (const id of s.settings) {
        let field;
        try { field = controller.fieldOf(id); } catch (error) { table.append(el('p', 'tuning-warn', error.message)); continue; }
        const row = el('div', 'tuning-setting-row');
        const label = el('label', '', `${id} · ${field.name}`);
        const input = el('input');
        input.value = typed.has(id) ? typed.get(id) : session.values[id] === undefined ? '' : formatValue(session.values[id]);
        input.oninput = () => typed.set(id, input.value);
        input.setAttribute('aria-label', `${field.name} (${id})`);
        input.size = 12;
        label.append(input);
        row.append(label, el('span', 'tuning-meta', `${field.units} · chair: ${session.readAt[id] ? formatValue(session.values[id]) : 'not read'} · ${keep(id)}`));
        table.append(row);
        inputs.push([id, input]);
      }
      container.append(table);
      const actions = el('div', 'controls');
      const send = btn('Send to chair', () => sendStep(inputs), 'DISARM only. Retries until the chair acknowledges or refuses, then reads it back and saves.');
      send.disabled = busy || !connected || mode !== 'DISARM';
      const read = btn('Read back', () => readStep(), 'Read this step\'s setting from the chair.');
      read.disabled = busy || !connected;
      actions.append(send, read, btn('Keep this value for the rider', choose));
      container.append(actions, el('p', 'tuning-msg', stepMessage));
      container.lastChild.id = 'tuning-msg';
      if (s.key === 'reach') container.append(el('p', 'tuning-warn', 'A reach calibration is lost at power-off (docs/CONTROL-SYSTEM.md known issue 1, seen on 12/08). After the rider picks a reach: type the four values above and Send, which writes and saves them ("pin").'));
    }

    function renderScore(container) {
      const s = step();
      const live = TuningScore.current(score);
      const last = live || score.attempts.at(-1) || null;
      const result = TuningScore.score(s.key, last, settingsCtx());
      const box = el('section', 'tuning-score');
      box.append(el('h3', '', live ? 'This attempt (live)' : 'Last attempt'));
      if (last) box.append(el('p', 'tuning-meta', `${TuningScore.summary(last).seconds.toFixed(0)} s in LEAN · found: ${result.found}`));
      if (result.headline) {
        const h = el('div', 'tuning-headline');
        h.append(el('strong', '', `${result.headline.value ?? '—'}`), el('span', '', ` ${result.headline.unit} · ${result.headline.label} (${result.headline.better} is better)`));
        box.append(h);
      }
      if (result.guard) box.append(el('p', result.guard.ok ? 'tuning-guard' : 'tuning-guard bad', `${result.guard.label}: ${result.guard.text}`));
      const dl = el('dl', 'tuning-details');
      for (const [k, v] of result.details) dl.append(el('dt', '', k), el('dd', '', v));
      box.append(dl, el('p', 'tuning-advice', result.advice));
      const hist = session.history[s.key] || [];
      if (hist.length) {
        const t = el('table', 'tuning-history');
        const hr = el('tr'); for (const c of ['Time', 'Value', result.headline?.label || 'Score', 'Check']) hr.append(el('th', '', c)); t.append(hr);
        for (const h of hist.slice(-12)) {
          const r = el('tr');
          r.append(el('td', '', h.at), el('td', '', h.value.map(v => v === undefined ? '?' : formatValue(v)).join(' / ')),
            el('td', '', `${h.headline.value} ${h.headline.unit}`), el('td', h.guard && !h.guard.ok ? 'bad' : '', h.guard ? `${h.guard.label} ${h.guard.value ?? ''}` : ''));
          t.append(r);
        }
        box.append(el('h4', '', 'Attempts on this step'), t);
      }
      container.append(box);
    }

    function renderRider(container) {
      const box = el('section', 'tuning-rider');
      box.append(el('h3', '', 'Rider'));
      const name = el('input'); name.value = session.rider; name.placeholder = 'Rider name'; name.setAttribute('aria-label', 'Rider name');
      name.onchange = () => { session.rider = name.value.trim(); persist(); };
      const weight = score.lastWeight;
      box.append(name, el('span', 'tuning-meta', ` weight reference now ${weight ?? '—'}${session.weight ? `, file ${session.weight}` : ''}${weight && session.weight && Math.abs(weight - session.weight) > 0.15 * session.weight ? ' — differs by over 15%: is this the same rider?' : ''}`));
      const t = el('table', 'tuning-history');
      const hr = el('tr'); for (const c of ['Setting', 'Chair (read back)', 'Chosen', 'After a power-on']) hr.append(el('th', '', c)); t.append(hr);
      for (const id of TuningScore.riderSettings) {
        const chosen = session.choices.find(c => c.settings.includes(id));
        const v = chosen ? chosen.value[chosen.settings.indexOf(id)] : undefined;
        const r = el('tr');
        r.append(el('td', '', `${id} · ${known[id].name}`), el('td', '', session.readAt[id] ? formatValue(session.values[id]) : 'not read'),
          el('td', v !== undefined && session.readAt[id] && !sameValue(known[id], v, session.values[id]) ? 'bad' : '', v === undefined ? '—' : formatValue(v)), el('td', 'tuning-meta', keep(id)));
        t.append(r);
      }
      box.append(t);
      const actions = el('div', 'controls');
      const all = btn('Read all from chair', () => readStep(TuningScore.riderSettings));
      all.disabled = busy || !connected;
      const exp = btn('Export rider file', () => {
        if (!session.rider) { byId('tuning-msg2').textContent = 'Type the rider\'s name first.'; return; }
        const values = {};
        for (const id of TuningScore.riderSettings) {
          const c = session.choices.find(x => x.settings.includes(id));
          if (c) values[id] = c.value[c.settings.indexOf(id)];
          else if (session.readAt[id]) values[id] = session.values[id];
        }
        const blob = new Blob([encodeRider({...session, values, firmware: score.boot, weight: score.lastWeight ?? session.weight})], {type: 'application/json'});
        const a = el('a'); a.href = URL.createObjectURL(blob); a.download = riderFileName(session.rider); a.click();
        setTimeout(() => URL.revokeObjectURL(a.href), 1000);
        log(`exported ${a.download}`);
      }, 'Chosen values, and for steps not chosen yet the value read back from the chair.');
      const file = el('input'); file.type = 'file'; file.accept = '.json,application/json'; file.setAttribute('aria-label', 'Load rider file');
      file.onchange = async () => {
        const f = file.files?.[0]; if (!f) return;
        try {
          const rider = decodeRider(await f.text());
          session.rider = rider.rider; session.weight = rider.weight;
          session.choices = Object.entries(rider.values).map(([id, value]) => ({step: 'file', settings: [Number(id)], value: [value], score: null, at: 'file'}));
          persist(); render();
          byId('tuning-msg2').textContent = `Loaded ${f.name}: ${Object.keys(rider.values).length} settings. Check them against the chair, then Send rider file to chair (DISARM).`;
        } catch (error) { byId('tuning-msg2').textContent = error.message; }
      };
      const sendFile = btn('Send rider file to chair', async () => {
        const values = session.choices.flatMap(c => c.settings.map((id, i) => [id, c.value[i]])).filter(([id]) => !FORBIDDEN.has(id));
        if (!values.length) { byId('tuning-msg2').textContent = 'No chosen values to send.'; return; }
        if (mode !== 'DISARM') { byId('tuning-msg2').textContent = 'Not sent: settings only change in DISARM.'; return; }
        busy = true; render();
        const results = await controller.sendAll(values, (id, r) => {
          lastWrite[id] = r;
          if (r.result === 'acknowledged' && r.readBack !== null) { session.values[id] = r.readBack; session.readAt[id] = Date.now(); window.configurationNoteValue?.(id, r.readBack); }
          log(`${id}: ${r.result}${r.tries > 1 ? ` after ${r.tries} tries` : ''}${r.matches === false ? ' (read-back DIFFERENT)' : ''}${r.why ? ` (${r.why})` : ''}`);
        });
        busy = false;
        const bad = results.filter(([, r]) => r.result !== 'acknowledged' || !r.matches);
        if (!bad.length && results.length === values.length) restartSeen = false;
        persist(); render();
        byId('tuning-msg2').textContent = bad.length || results.length < values.length ? `NOT READY: ${bad.map(([id, r]) => `${id} ${r.result}`).join(', ') || 'stopped early'}.` : `All ${values.length} acknowledged, read back and saved.`;
      }, 'DISARM only. Each value is retried until acknowledged or refused, read back and saved.');
      sendFile.disabled = busy || !connected || mode !== 'DISARM';
      actions.append(all, exp, file, sendFile);
      box.append(actions, el('p', 'tuning-msg', ''));
      box.lastChild.id = 'tuning-msg2';
      box.append(el('p', 'tuning-meta', 'After every power-on: connect, Read all from chair, compare with Chosen (differences are marked), and Send rider file to chair in DISARM. Never sends the regen limit (111).'));
      container.append(box);
    }

    function render() {
      if (root.hidden) return;
      const body = byId('tuning-body');
      const scrollY = window.scrollY;
      body.replaceChildren();
      const nav = el('div', 'controls tuning-nav');
      const select = el('select');
      select.setAttribute('aria-label', 'Step');
      TuningScore.steps.forEach((s, i) => { const o = el('option', '', `${i + 1}. ${s.title} (${s.settings.join(', ')})${session.choices.some(c => c.step === s.key) ? ' ✓' : ''}`); o.value = String(i); if (i === session.step) o.selected = true; select.append(o); });
      select.onchange = () => { session.step = Number(select.value); seenAttempts = score.attempts.length; persist(); render(); if (connected) readStep(); };
      nav.append(btn('◀ Back', () => { if (session.step > 0) { session.step--; seenAttempts = score.attempts.length; persist(); render(); if (connected) readStep(); } }), select,
        btn('Next ▶', () => { if (session.step < TuningScore.steps.length - 1) { session.step++; seenAttempts = score.attempts.length; persist(); render(); if (connected) readStep(); } }),
        btn('New rider', () => { if (window.confirm('Clear the rider name, choices and attempts on this page? The chair is not changed.')) { session = {rider: '', step: 0, values: {}, readAt: {}, choices: [], history: {}, firmware: null, weight: null}; persist(); render(); } }));
      body.append(nav);
      const cols = el('div', 'tuning-cols');
      const left = el('div'), right = el('div');
      renderStepCard(left);
      renderScore(right);
      cols.append(left, right);
      body.append(cols);
      renderRider(body);
      const pre = el('pre', 'tuning-log', logText); pre.id = 'tuning-log'; body.append(el('h4', '', 'Link log'), pre);
      window.scrollTo?.(0, scrollY);
    }

    // Hooks from bluetooth.js and configuration.js.
    window.tuningRow = row => { TuningScore.handleRow(score, row); recordAttempts(); };
    window.tuningLine = line => {
      if (/^DBG EVT \d+ tuning-loaded/.test(line) || (/^DBG BOOT /.test(line) && /up=([0-9]+)/.exec(line) && Number(/up=([0-9]+)/.exec(line)[1]) < 15 && connected)) {
        if (!restartSeen) { restartSeen = true; session.readAt = {}; log('the chair restarted: read everything back before anyone rides'); if (!root.hidden) render(); }
      }
      TuningScore.handleLine(score, line);
    };
    window.tuningMode = next => { if (next !== mode) { mode = next; if (!root.hidden) render(); } };
    window.tuningConnectionChanged = port => { connected = Boolean(port); session.readAt = {}; lastWrite = {}; if (!root.hidden) render(); if (connected && !root.hidden) setTimeout(() => readStep(), 1500); };
    window.tuningShown = () => { render(); if (connected && !busy) readStep(); };
    setInterval(() => { if (!root.hidden && !busy && TuningScore.current(score)) render(); }, 1000);
    return {render};
  }

  return {known, createController, encodeRider, decodeRider, riderFileName, parseValue, formatValue, sameValue, keep, mount};
})();
if (typeof document !== 'undefined') TuningPage.mount();
