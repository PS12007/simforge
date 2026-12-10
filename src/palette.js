// Command palette (Ctrl/⌘ K or /): fuzzy-search every mode, map, planner and action, then run it with Enter.
// Items: { group, label, hint?, keys?, run }. Matching is subsequence-based, scored so that word starts
// and consecutive letters rank first; recent picks float to the top when the query is empty.

const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

// subsequence match → { score, hits } or null
export function fuzzy(q, text) {
  q = q.toLowerCase(); const t = text.toLowerCase(); if (!q) return { score: 0, hits: [] };
  let ti = 0, score = 0, prev = -2; const hits = [];
  for (const ch of q) {
    if (ch === ' ') continue;
    const i = t.indexOf(ch, ti); if (i < 0) return null;
    const start = i === 0 || /[\s·\-_/(]/.test(t[i - 1]);
    score += 1 + (i === prev + 1 ? 3 : 0) + (start ? 4 : 0) - Math.min(3, (i - ti) * 0.05);
    hits.push(i); prev = i; ti = i + 1;
  }
  if (t.startsWith(q)) score += 6;
  return { score: score - t.length * 0.01, hits };
}
const mark = (text, hits) => { const set = new Set(hits); return [...text].map((c, i) => set.has(i) ? `<b>${esc(c)}</b>` : esc(c)).join(''); };

export function createPalette(getItems) {
  const root = document.createElement('div'); root.className = 'cmdk'; root.hidden = true;
  root.innerHTML = `<div class="cmdk-box" role="dialog" aria-label="Command palette">
    <div class="cmdk-in"><svg viewBox="0 0 24 24"><circle cx="11" cy="11" r="6.5" fill="none" stroke="currentColor" stroke-width="1.7"/><path d="M16 16l4.5 4.5" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"/></svg>
      <input placeholder="Search modes, maps, planners, actions…" spellcheck="false" autocomplete="off"><kbd>Esc</kbd></div>
    <div class="cmdk-list" role="listbox"></div>
    <div class="cmdk-foot"><span><kbd>↑</kbd><kbd>↓</kbd> move</span><span><kbd>↵</kbd> run</span><span class="cmdk-n"></span></div></div>`;
  document.body.appendChild(root);
  const input = root.querySelector('input'), list = root.querySelector('.cmdk-list'), count = root.querySelector('.cmdk-n');
  let rows = [], sel = 0, recent = JSON.parse(localStorage.getItem('sf.cmdk') || '[]');

  const render = () => {
    const q = input.value.trim(), items = getItems();
    if (!q) {
      const byLabel = new Map(items.map(it => [it.group + '|' + it.label, it]));
      const rec = recent.map(k => byLabel.get(k)).filter(Boolean).map(it => ({ it: { ...it, group: 'Recent' }, hits: [] }));
      rows = [...rec, ...items.map(it => ({ it, hits: [] }))];
    } else {
      // label: fuzzy, but scattered single letters must not count (needs ~2.5 points per typed letter);
      // keys (descriptions): plain substring, ranked below label hits
      const need = q.replace(/ /g, '').length * 2.5;
      rows = items.map(it => { let m = fuzzy(q, it.label); if (m && m.score < need) m = null; if (!m && it.keys && it.keys.toLowerCase().includes(q.toLowerCase())) m = { score: need - 1, hits: [] }; return m && { it, hits: m.hits, score: m.score }; })
        .filter(Boolean).sort((a, b) => b.score - a.score).slice(0, 40);
    }
    sel = Math.min(sel, Math.max(0, rows.length - 1));
    let html = '', g = null;
    rows.forEach((r, i) => {
      if (!q && r.it.group !== g) { g = r.it.group; html += `<div class="cmdk-g">${esc(g)}</div>`; }
      html += `<div class="cmdk-row${i === sel ? ' on' : ''}" data-i="${i}" role="option"><span class="cmdk-ic">${r.it.icon || '›'}</span><span class="cmdk-l">${mark(r.it.label, r.hits)}</span>${q ? `<span class="cmdk-gr">${esc(r.it.group)}</span>` : ''}${r.it.hint ? `<kbd>${esc(r.it.hint)}</kbd>` : ''}</div>`;
    });
    list.innerHTML = html || `<div class="cmdk-empty">Nothing matches “${esc(q)}”</div>`;
    count.textContent = `${rows.length} result${rows.length === 1 ? '' : 's'}`;
    list.querySelector('.cmdk-row.on')?.scrollIntoView({ block: 'nearest' });
  };
  const run = i => {
    const r = rows[i]; if (!r) return; close();
    const key = (r.it.group === 'Recent' ? getItems().find(x => x.label === r.it.label)?.group : r.it.group) + '|' + r.it.label;
    recent = [key, ...recent.filter(k => k !== key)].slice(0, 4); localStorage.setItem('sf.cmdk', JSON.stringify(recent));
    setTimeout(() => r.it.run(), 0);
  };
  const open = () => { root.hidden = false; input.value = ''; sel = 0; render(); input.focus(); requestAnimationFrame(() => root.classList.add('show')); };
  const close = () => { root.classList.remove('show'); root.hidden = true; };
  input.addEventListener('input', () => { sel = 0; render(); });
  input.addEventListener('keydown', e => {
    if (e.key === 'ArrowDown') { e.preventDefault(); sel = (sel + 1) % Math.max(1, rows.length); render(); }
    else if (e.key === 'ArrowUp') { e.preventDefault(); sel = (sel - 1 + rows.length) % Math.max(1, rows.length); render(); }
    else if (e.key === 'Enter') { e.preventDefault(); run(sel); }
    else if (e.key === 'Escape') { e.preventDefault(); close(); }
    e.stopPropagation();
  });
  list.addEventListener('mousemove', e => { const r = e.target.closest('.cmdk-row'); if (r && +r.dataset.i !== sel) { sel = +r.dataset.i; list.querySelectorAll('.cmdk-row').forEach(x => x.classList.toggle('on', +x.dataset.i === sel)); } });
  list.addEventListener('click', e => { const r = e.target.closest('.cmdk-row'); if (r) run(+r.dataset.i); });
  root.addEventListener('mousedown', e => { if (e.target === root) close(); });
  document.addEventListener('keydown', e => {
    if ((e.key === 'k' || e.key === 'K') && (e.ctrlKey || e.metaKey)) { e.preventDefault(); e.stopPropagation(); root.hidden ? open() : close(); }
    else if (e.key === '/' && root.hidden && !e.target.matches('input, textarea, select')) { e.preventDefault(); e.stopPropagation(); open(); }
  }, true);
  return { open, close, el: root };
}
