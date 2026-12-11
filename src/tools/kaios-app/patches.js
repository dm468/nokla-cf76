// EL71 «Патчи прошивки»: firmware patches (VKP) from github.com/siemens-mobile-hacks/patches (patches/EL71v45),
// ticked here, applied by the runner at the next EL71 start (runner/include/rtpatch.h).  Everything on the phone side
// goes through card('patch ...') -> el71.sh -> /data/local/el71n/patches.sh (download with curl, dry-run checks with
// el71run --rtpatch-check).  The list is drawn as a window of rows (450+ patches stay smooth on the 2780), the
// search field filters by name / title / description, details open with the left soft key.
// Headers (title, description; cp1251) are cached in localStorage by git sha: a refresh downloads only what changed.
var pm = (function () {
  var P = { active: false };
  var root, head, bar, barIn, srch, list, info, det;
  var items = [];          // all patches: {name, sha, size, en, have, t, t2, d, id, au, ver, compat, why, last, lastWhy}
  var view = [];           // filtered: indexes into items; rows 0/1 are the action rows
  var sel = 0, top = 0, rowsVis = 8, filter = 0, query = '', mode = 'list', detScroll = 0, polling = null, loading = false;
  var FILTERS = ['все', 'включённые', 'доступные'];
  var ACT = 2;             // action rows before the patches: refresh, filter

  function el(tag, cls, parent) { var d = document.createElement(tag); if (cls) d.className = cls; if (parent) parent.appendChild(d); return d; }
  function build() {
    if (root) return;
    var st = document.createElement('style');
    st.textContent =
      '#pm{display:none;flex:1;min-height:0;flex-direction:column}' +
      '#pmhead{padding:2px 6px;font-size:12px;color:#ccc;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}' +
      '#pmbar{height:4px;margin:0 6px;background:#333;display:none}#pmbar div{height:4px;width:0;background:#e8701e}' +
      '#pmsrch{margin:2px 6px;padding:2px 4px;font-size:14px;background:#111;color:#fff;border:1px solid #555;border-radius:3px}' +
      '#pmsrch:focus{border-color:#e8701e;outline:none}' +
      '#pmlist{flex:1;min-height:0;overflow:hidden;padding:0 6px;position:relative}' +
      '.pr{height:24px;line-height:24px;margin:1px 0;padding:0 4px;font-size:14px;border-radius:3px;background:#1c1c1c;' +
      'white-space:nowrap;overflow:hidden;text-overflow:ellipsis}' +
      '.pr.sel{background:#e8701e;color:#fff}.pr.na{color:#777}.pr.sel.na{color:#eee;background:#8a5a33}' +
      '.cb{display:inline-block;width:11px;height:11px;margin-right:6px;border:2px solid #aaa;border-radius:2px;vertical-align:-2px}' +
      '.cb.on{background:#e8701e;border-color:#fff}.cb.bi{background:#3c9a4c;border-color:#3c9a4c}' +
      '.cb.na{border-style:dashed;border-color:#666}.cb.warn{background:#c0392b;border-color:#fff}.cb.act{border-color:transparent}' +
      '.pr.sel .cb.on{background:#fff;border-color:#fff}.pr.sel .cb.bi{border-color:#fff}' +
      '#pminfo{height:58px;white-space:pre-line;padding:3px 8px;font-size:12px;line-height:1.25;color:#ddd;overflow:hidden;border-top:1px solid #333}' +
      '#pmdet{display:none;flex:1;min-height:0;overflow:hidden;padding:4px 8px;font-size:13px;line-height:1.3;white-space:pre-wrap}' +
      '#pmdet b{color:#ffb070}.pmst{margin:4px 0;padding:3px;border-radius:3px;background:#222}';
    document.head.appendChild(st);
    root = el('div', '', null); root.id = 'pm';
    document.body.insertBefore(root, document.getElementById('sk'));
    head = el('div', '', root); head.id = 'pmhead';
    bar = el('div', '', root); bar.id = 'pmbar'; barIn = el('div', '', bar);
    srch = el('input', '', root); srch.id = 'pmsrch'; srch.type = 'text'; srch.placeholder = 'Поиск: ↓ — к списку';
    srch.addEventListener('input', function () { query = srch.value.toLowerCase(); refilter(); draw(); });
    list = el('div', '', root); list.id = 'pmlist';
    info = el('div', '', root); info.id = 'pminfo';
    det = el('div', '', root); det.id = 'pmdet';
  }

  // ---------------------------------------------------------------- header parsing (VKP: cp1251, ';' lines, /* */)
  function decode(b64) {      // GitHub copies are UTF-8 (the header may end inside a character), older ones cp1251
    var bin = atob(b64), u = new Uint8Array(bin.length);
    for (var i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
    for (var cut = 0; cut < 4 && cut < u.length; cut++)
      try { return new TextDecoder('utf-8', { fatal: true }).decode(u.subarray(0, u.length - cut)); } catch (x) {}
    try { return new TextDecoder('windows-1251').decode(u); } catch (x) { return bin; }
  }
  function parseHdr(text, name) {
    var lines = text.split(/\r?\n/), title = [], desc = [], m = {}, inBlk = false, data = false;
    for (var i = 0; i < lines.length; i++) {
      var l = lines[i], t = l.trim();
      if (inBlk) {
        var e = l.indexOf('*/');
        if (e >= 0) { inBlk = false; if (l.slice(0, e).trim()) desc.push(l.slice(0, e).trim()); } else desc.push(l.replace(/\s+$/, ''));
        continue;
      }
      if (t.indexOf('/*') === 0) {
        var rest = t.slice(2), e2 = rest.indexOf('*/');
        if (e2 >= 0) { if (rest.slice(0, e2).trim()) desc.push(rest.slice(0, e2).trim()); } else { inBlk = true; if (rest.trim()) desc.push(rest.trim()); }
        continue;
      }
      if (t.charAt(0) === ';' || t.indexOf('//') === 0) {
        var s = t.replace(/^(;+|\/\/)/, '').trim();
        if (!s || /^[-=*_~ ]+$/.test(s) || /^-+ *end *-+$/i.test(s)) continue;
        var k = /^(PatchID|Details|Version|Author|Автор|Версия)\s*:\s*(.*)$/i.exec(s);
        if (k) { m[k[1].toLowerCase()] = k[2]; continue; }
        if (/^\(c\)|^©|^copyright/i.test(s)) { m.author = s.replace(/^\(c\)\s*|^©\s*|^copyright\s*/i, ''); continue; }
        if (!title.length && /^EL71/i.test(s) && s.length < 12) continue;      // ";EL71v45"
        if (title.length < 2 && !desc.length) title.push(s); else desc.push(s);
        continue;
      }
      if (/^(0x)?[0-9a-f]+:/i.test(t)) { data = true; break; }
    }
    while (desc.length && !desc[desc.length - 1].trim()) desc.pop();
    while (desc.length && !desc[0].trim()) desc.shift();
    var id = m.patchid || (/^(\d+)-/.exec(name) || [])[1] || '';
    return { t: title[0] || name.replace(/^\d+-/, '').replace(/\.vkp$/, '').replace(/_/g, ' '), t2: title[1] || '',
             d: desc.join('\n'), id: id, au: m.author || m['автор'] || '', ver: m.version || m['версия'] || '', cut: !data };
  }

  // ---------------------------------------------------------------- states
  var WHY = [
    [/^mismatch.*free space/, 'место уже занято другим патчем этой прошивки'],
    [/^mismatch/, 'не подходит к этой прошивке (исходные байты другие)'],
    [/^el71-native/, 'конфликт с el71-native (хук раннера)'],
    [/^conflict.*patch (\S+)/, 'конфликт с патчем $1'],
    [/^area/, 'пишет в EEPROM / FFS / загрузчик — запрещено'],
    [/^placeholders/, 'нужно вручную вписать значения (xx/yy)'],
    [/^syntax/, 'ошибка в файле патча'],
    [/^missing/, 'файл не скачан'],
    [/^empty/, 'в файле нет правок']];
  function why(r) {
    for (var i = 0; i < WHY.length; i++) { var m = WHY[i][0].exec(r || ''); if (m) return WHY[i][1].replace('$1', (m[1] || '').replace(/^(\d+)-.*/, '$1')); }
    return r || '';
  }
  function state(p) {          // 'on' | 'warn' | 'bi' | 'na' | 'off'
    if (p.en) return p.last === 'skipped' ? 'warn' : 'on';
    if (p.compat === 'builtin') return 'bi';
    if (p.compat === 'skipped' || !p.have) return 'na';
    return 'off';
  }
  function stateText(p) {
    var s = state(p);
    if (s === 'on') return p.last === 'applied' ? 'Включён: применён при последнем запуске EL71.' :
      'Включён: применится при следующем запуске EL71.';
    if (s === 'warn') return 'Включён, но при последнем запуске ПРОПУЩЕН: ' + why(p.lastWhy);
    if (s === 'bi') return 'Уже встроен в прошивку el71-native.';
    if (s === 'na') return 'Недоступен: ' + (p.have ? why(p.why) : 'файл не скачан');
    return p.compat ? 'Доступен. OK — включить.' : 'OK — включить (проверка при включении).';
  }

  // ---------------------------------------------------------------- list
  function refilter() {
    view = [];
    for (var i = 0; i < items.length; i++) {
      var p = items[i], s = state(p);
      if (filter === 1 && !p.en) continue;
      if (filter === 2 && (s === 'na' || s === 'bi')) continue;
      if (query && (p.name + ' ' + p.t + ' ' + p.t2 + ' ' + p.d).toLowerCase().indexOf(query) < 0) continue;
      view.push(i);
    }
    var n = view.length + ACT;
    if (sel >= n) sel = n - 1;
    if (sel < 0) sel = 0;
  }
  function nOn() { var n = 0; items.forEach(function (p) { if (p.en) n++; }); return n; }
  function headText(t) { head.textContent = t || ('Патчи EL71v45: ' + items.length + ', включено ' + nOn() + (query || filter ? ', показано ' + view.length : '')); }
  function rowsHtml(n) {
    list.innerHTML = '';
    for (var r = top; r < Math.min(n, top + 14); r++) {
      var d = el('div', 'pr' + (r === sel ? ' sel' : ''), list), cb = el('span', 'cb act', d);
      if (r === 0) { d.appendChild(document.createTextNode(loading ? 'Обновляется…' : 'Обновить с GitHub')); continue; }
      if (r === 1) { d.appendChild(document.createTextNode('Показать: ' + FILTERS[filter] + ' ◀▶')); continue; }
      var p = items[view[r - ACT]], s = state(p);
      cb.className = 'cb' + (s === 'off' ? '' : ' ' + s);
      if (s === 'na') d.className += ' na';
      d.appendChild(document.createTextNode((p.id ? p.id + ' ' : '') + p.t));
    }
  }
  function fits() {          // rows that fit the list box completely
    var h = list.clientHeight, k = 0;
    for (var i = 0; i < list.children.length; i++) if (list.children[i].offsetTop + list.children[i].offsetHeight <= h + 1) k++;
    return Math.max(1, k);
  }
  function draw() {
    if (mode !== 'list') return;
    var n = view.length + ACT;
    if (sel < top) top = sel;
    rowsHtml(n);
    rowsVis = fits();
    if (sel >= top + rowsVis) { top = sel - rowsVis + 1; rowsHtml(n); }
    else if (top > 0 && top + rowsVis > n) { top = Math.max(0, n - rowsVis); rowsHtml(n); }
    if (!view.length && items.length) el('div', 'pr na', list).textContent = 'Ничего не найдено';
    if (!items.length && !loading) el('div', 'pr na', list).textContent = 'Список пуст: Обновить с GitHub';
    headText();
    var typing = document.activeElement === srch;
    if (typing) { var sr = list.querySelector('.sel'); if (sr) sr.className = sr.className.replace(' sel', ''); }
    sk(typing ? ['', 'К СПИСКУ', 'Назад'] : sel === 0 ? ['', 'ОБНОВИТЬ', 'Назад'] : sel === 1 ? ['', 'ДАЛЕЕ', 'Назад'] :
      ['Подробно', curP() && curP().en ? 'ВЫКЛ' : 'ВКЛ', 'Назад']);
    var p2 = curP();
    if (sel === 0) info.textContent = 'Скачать / обновить список и файлы патчей (siemens-mobile-hacks/patches, EL71v45). Нужен интернет.' +
      (lastSync ? '\n' + lastSync : '');
    else if (sel === 1) info.textContent = 'Какие патчи показывать. ◀ ▶ или OK.\nВключённые применяются при запуске EL71.';
    else if (p2) info.textContent = (p2.t2 ? p2.t2 + '\n' : '') + stateText(p2);
  }
  function curP() { return sel >= ACT && view.length ? items[view[sel - ACT]] : null; }
  function sk(a) { skl.textContent = a[0]; skc.textContent = a[1]; skr.textContent = a[2]; }

  // ---------------------------------------------------------------- details
  function openDet() {
    var p = curP();
    if (!p) return;
    mode = 'det'; detScroll = 0;
    list.style.display = info.style.display = srch.style.display = 'none';
    det.style.display = 'block';
    renderDet(p);
    sk(['', p.en ? 'ВЫКЛ' : 'ВКЛ', 'Назад']);
    if (p.have && !p.full) card('patch hdrf ' + p.name).then(function (out) {
      var l = (out || '').trim().split(' ');
      if (l[0] === p.name && l[1]) { var h = parseHdr(decode(l[1]), p.name); p.d = h.d; p.full = true; if (mode === 'det') renderDet(p); }
    }, function () {});
  }
  function renderDet(p) {
    det.innerHTML = '';
    var b = el('b', '', det); b.textContent = p.t;
    var t = (p.t2 ? '\n' + p.t2 : '') + '\n' + p.name + (p.id ? '  ·  ID ' + p.id : '') + (p.au ? '\nАвтор: ' + p.au : '') +
      (p.ver ? '  ·  версия ' + p.ver : '') + '\n';
    det.appendChild(document.createTextNode(t));
    var s = el('div', 'pmst', det);
    s.textContent = stateText(p) + (p.why && state(p) === 'na' ? '\n(' + p.why + ')' : '') +
      (p.lastWhy && p.en ? '\n(' + p.lastWhy + ')' : '');
    det.appendChild(document.createTextNode((p.d || '(без описания)') + (p.full || !p.d ? '' : '\n…')));
    det.scrollTop = detScroll;
  }
  function closeDet() {
    mode = 'list';
    det.style.display = 'none';
    list.style.display = info.style.display = srch.style.display = '';
    draw();
  }

  // ---------------------------------------------------------------- phone side
  var lastSync = '';
  function lsGet(k) { try { return JSON.parse(localStorage.getItem(k) || 'null'); } catch (x) { return null; } }
  function lsSet(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch (x) {} }
  function load() {
    loading = true; draw();
    var hc = lsGet('el71.pm.hdr') || {};
    return card('patch index').then(function (out) {
      var old = {};
      items.forEach(function (p) { old[p.name] = p; });
      items = [];
      (out || '').split('\n').forEach(function (l) {
        var f = l.trim().split(' ');
        if (f.length < 5 || !/\.vkp$/.test(f[0])) return;
        var p = { name: f[0], sha: f[1], size: +f[2], en: f[3] === '1', have: f[4] === '1' }, c = hc[p.name];
        if (c && c.sha === p.sha) { p.t = c.t; p.t2 = c.t2; p.d = c.d; p.id = c.id; p.au = c.au; p.ver = c.ver; }
        else p.t = null;
        items.push(p);
      });
      // headers of new / changed files: pages of 60 index lines that hold at least one of them
      var pages = [], done = 0, total = 0;
      for (var k = 0; k < items.length; k += 60) {
        var c = 0;
        for (var j = k; j < Math.min(items.length, k + 60); j++) if (items[j].t === null && items[j].have) c++;
        if (c) { pages.push(k); total += c; }
      }
      var chain = Promise.resolve();
      pages.forEach(function (from) {
        chain = chain.then(function () {
          headText('Описания патчей: ' + done + ' из ' + total + '…');
          return card('patch hdr ' + (from + 1) + ' 60');
        }).then(function (o) {
          (o || '').split('\n').forEach(function (l) {
            var f = l.trim().split(' ');
            if (f.length < 2) return;
            for (var j = 0; j < items.length; j++) if (items[j].name === f[0]) {
              var p = items[j];
              if (p.t !== null) break;
              var h = parseHdr(decode(f[1]), f[0]);
              p.t = h.t; p.t2 = h.t2; p.d = h.d; p.id = h.id; p.au = h.au; p.ver = h.ver;
              hc[p.name] = { sha: p.sha, t: h.t, t2: h.t2, d: h.d, id: h.id, au: h.au, ver: h.ver };
              done++;
              break;
            }
          });
        });
      });
      return chain;
    }).then(function () {
      items.forEach(function (p) { if (p.t === null) { var h = parseHdr('', p.name); p.t = h.t; p.id = h.id; } });
      var keep = {};
      items.forEach(function (p) { if (hc[p.name]) keep[p.name] = hc[p.name]; });
      lsSet('el71.pm.hdr', keep);
      headText('Проверка совместимости…');
      return card('patch compat');
    }).then(function (out) {
      var m = {};
      (out || '').split('\n').forEach(function (l) {
        var r = /^(\S+\.vkp) (applied|builtin|skipped)\s*(.*)$/.exec(l.trim());
        if (r) m[r[1]] = r;
      });
      items.forEach(function (p) { var r = m[p.name]; if (r) { p.compat = r[2]; p.why = r[2] === 'skipped' ? r[3] : ''; } });
      return card('patch status');
    }).then(function (out) {
      var m = {};
      (out || '').split('\n').forEach(function (l) {
        var r = /^(\S+\.vkp) (applied|builtin|skipped)\s*(.*)$/.exec(l.trim());
        if (r) m[r[1]] = r;
      });
      items.forEach(function (p) { var r = m[p.name]; p.last = r ? r[2] : ''; p.lastWhy = r && r[2] === 'skipped' ? r[3] : ''; });
      return card('patch state');
    }).then(function (st) {
      lastSync = /^done/.test(st || '') ? 'Последнее обновление: ' + (st.match(/\d{4}-\d\d-\d\d \d\d:\d\d/) || [''])[0] :
        /^error/.test(st || '') ? 'Ошибка обновления: ' + st.slice(6, 120) : '';
      loading = false; refilter(); draw();
    }, function (e) { loading = false; refilter(); draw(); info.textContent = 'Ошибка: ' + describe(e); });
  }
  function refresh() {
    if (loading) return;
    loading = true; bar.style.display = 'block'; barIn.style.width = '0'; draw();
    headText('Обновление: запуск…');
    card('patch refresh').then(function () {
      polling = setInterval(poll, 1500);
    }, function (e) { loading = false; bar.style.display = 'none'; draw(); info.textContent = 'Ошибка: ' + describe(e); });
  }
  function poll() {
    card('patch state').then(function (s) {
      s = (s || '').trim();
      var m = /^running (\d+)\/(\d+)/.exec(s);
      if (m) { barIn.style.width = Math.round(100 * m[1] / Math.max(1, m[2])) + '%'; headText('Загрузка патчей: ' + m[1] + ' из ' + m[2]); }
      else if (/^running list/.test(s)) headText('Обновление: список с GitHub…');
      else if (/^running check/.test(s)) { barIn.style.width = '100%'; headText('Проверка совместимости…'); }
      else if (/^running/.test(s)) headText('Обновление…');
      else {
        clearInterval(polling); polling = null; bar.style.display = 'none';
        var ok = /^done/.test(s);
        load().then(function () {
          info.textContent = ok ? 'Готово: ' + s.replace(/^done /, '').replace('n=', 'патчей ').replace('new=', 'новых/изменённых ')
            .replace('failed=', 'ошибок ') : 'Не удалось обновить (показан сохранённый список):\n' + s.replace(/^error /, '');
        });
      }
    }, function () {});
  }
  function toggle(p) {
    if (busy || !p) return;
    var s = state(p);
    if (!p.en && (s === 'na' || s === 'bi')) { info.textContent = stateText(p) + '\nВключить нельзя.'; return; }
    busy = true;
    info.textContent = p.en ? 'Выключаю…' : 'Проверяю вместе с включёнными…';
    card('patch ' + (p.en ? 'off ' : 'on ') + p.name).then(function (out) {
      busy = false;
      if (/^disabled /m.test(out)) { p.en = false; p.last = ''; }
      else if (/^enabled /m.test(out)) { p.en = true; p.last = ''; }
      refilter(); draw();
      if (mode === 'det') { renderDet(p); sk(['', p.en ? 'ВЫКЛ' : 'ВКЛ', 'Назад']); }
      var r = /^\S+\.vkp skipped (.*)$/m.exec(out || '');
      if (r) info.textContent = 'Не включён: ' + why(r[1]) + '\n(' + r[1] + ')';
      else info.textContent = (p.en ? 'Включён' : 'Выключен') + ': со следующего запуска EL71.';
      if (mode === 'det') { var st = det.querySelector('.pmst'); if (st) st.textContent = info.textContent; }
    }, function (e) { busy = false; info.textContent = 'Ошибка: ' + describe(e); });
  }

  // ---------------------------------------------------------------- keys
  P.key = function (e) {
    var key = e.key;
    if (key === 'Backspace' && document.activeElement === srch && srch.value) return;   // delete a letter
    if (key === 'SoftRight' || key === 'Backspace' || key === 'GoBack') key = 'Back';
    if (document.activeElement === srch) {
      if (key === 'ArrowDown' || key === 'Enter') { e.preventDefault(); srch.blur(); sel = Math.min(ACT, view.length + ACT - 1); draw(); }
      else if (key === 'Back') { e.preventDefault(); srch.blur(); P.close(); }
      return;
    }
    e.preventDefault();
    if (mode === 'det') {
      if (key === 'ArrowUp' || key === 'ArrowDown') { det.scrollTop += (key === 'ArrowDown' ? 1 : -1) * 48; detScroll = det.scrollTop; }
      else if (key === 'Enter') toggle(curP());
      else if (key === 'Back' || key === 'SoftLeft') closeDet();
      return;
    }
    var n = view.length + ACT;
    if (key === 'ArrowUp') { if (sel === 0) { srch.focus(); sk(['', 'К СПИСКУ', 'Назад']); return; } sel--; draw(); }
    else if (key === 'ArrowDown') { sel = (sel + 1) % n; draw(); }
    else if (key === 'ArrowLeft' || key === 'ArrowRight') {
      if (sel === 1) { filter = (filter + (key === 'ArrowRight' ? 1 : 2)) % 3; refilter(); draw(); }
      else { sel = Math.max(0, Math.min(n - 1, sel + (key === 'ArrowRight' ? rowsVis : -rowsVis))); draw(); }   // page
    }
    else if (key === 'Enter') {
      if (sel === 0) refresh();
      else if (sel === 1) { filter = (filter + 1) % 3; refilter(); draw(); }
      else toggle(curP());
    }
    else if (key === 'SoftLeft') openDet();
    else if (key === 'Back') P.close();
    else if (key === '*' || key === '#') { sel = key === '*' ? 0 : n - 1; draw(); }
  };
  P.open = function () {
    build();
    P.active = true; mode = 'list';
    document.getElementById('menu').style.display = 'none';
    msg.style.display = 'none';
    root.style.display = 'flex';
    document.querySelector('h1').textContent = 'Патчи прошивки';
    refilter(); draw();
    load();
  };
  P.close = function () {
    if (polling) { clearInterval(polling); polling = null; }
    loading = false;
    P.active = false;
    if (typeof patchOn !== 'undefined') patchOn = nOn();
    root.style.display = 'none';
    det.style.display = 'none'; list.style.display = info.style.display = srch.style.display = '';
    document.getElementById('menu').style.display = '';
    msg.style.display = '';
    document.querySelector('h1').textContent = 'BenQ-Siemens EL71';
    mainScreen();
  };
  P.count = nOn;
  P.parseHdr = parseHdr;    // tests
  return P;
})();
