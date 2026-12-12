// EL71 launcher: "Запустить EL71" = start(), "Режим прошивки" = startFlash(), "Карта памяти" = settings of the EL71
// memory card 4:\ (card(args) -> el71.sh card ...: image file + size + on/off, folder browser over /data/local/el71n,
// the Nokia's internal storage and a mounted microSD), "Кабель: авто/выкл" = the EL71 data cable (card('cable auto|off'),
// flag NO_CABLE: авто = plugged only while a PC program is connected to it, выкл = never; a plugged cable locks the vibra),
// "Патчи прошивки" (patches.js: VKP from GitHub, ticked ones applied by the runner at the next start),
// "DSP: замена/настоящий" (card('dsp on|off'), flag DSP_LLE) and "Доп. ОЗУ" (card('mem on|off|set JAVA cap CAP'), flag NO_EXTHEAP + mem.conf).  All calls go to the api-daemon remote service "El71" (root,
// /data/local/service/api-daemon/remote/El71, installed by tools/el71-phone.sh install) — the way OStore calls
// Sideload.  KaiOS stops while EL71 runs; exit = switch EL71 off (hold the red key), KaiOS comes back by itself.
// The text panel at the bottom scrolls by itself when its text is longer (and with * / #).  Overlay files moved to the
// microSD after EL71 (card('moved')) -> a KaiOS notification the next time the app opens.
var msg = document.getElementById('msg');
var menu = document.getElementById('menu');
var skl = document.getElementById('skl'), skc = document.getElementById('skc'), skr = document.getElementById('skr');
var busy = false;
var svc = null;
// the text panel at the bottom: a longer text scrolls by itself (down slowly, pause, back to the top); * / # scroll it
var scrollTmr = null, scrollPause = 0;
function show(t, err) {
  msg.textContent = t; msg.className = err ? 'err' : '';
  msg.scrollTop = 0;
  scrollPause = 25;              // 2.5 s before it starts moving
}
function scrollTick() {
  var max = msg.scrollHeight - msg.clientHeight;
  if (max <= 0) return;
  if (scrollPause > 0) { scrollPause--; return; }
  if (msg.scrollTop >= max - 1) { msg.scrollTop = 0; scrollPause = 30; return; }
  msg.scrollTop = msg.scrollTop + 1;
  if (msg.scrollTop >= max - 1) scrollPause = 25;   // pause at the end, then back to the top
}
scrollTmr = setInterval(scrollTick, 100);
function describe(e) {
  if (!e) return 'unknown error';
  if (typeof e === 'string') return e;
  if (e.message) return e.message;
  if (e.reason) return e.reason + (e.value !== undefined ? ' ' + JSON.stringify(e.value) : '');
  try { return JSON.stringify(e); } catch (x) { return String(e); }
}
function connect() {
  if (svc) return Promise.resolve(svc);
  if (!navigator.b2g || !navigator.b2g.externalapi) return Promise.reject('externalapi missing');
  if (typeof lib_session === 'undefined' || typeof lib_el71 === 'undefined') return Promise.reject('lib_session/lib_el71 missing');
  return navigator.b2g.externalapi.getToken().then(function (token) {
    return new Promise(function (resolve, reject) {
      var session = new lib_session.Session();
      var timer = setTimeout(function () { reject('session timeout'); }, 6000);
      session.open('websocket', '127.0.0.1', token, {
        onsessionconnected: function () { clearTimeout(timer); resolve(session); },
        onsessiondisconnected: function () { clearTimeout(timer); svc = null; reject('session closed'); },
        onsessionconnectionerror: function () { clearTimeout(timer); reject('session error'); }
      }, true);
    });
  }).then(function (session) { return lib_el71.El71.get(session); })
    .then(function (s) { svc = s; return s; });
}
var HELP = '\nСлужба El71 не найдена или устарела. С ПК: tools/el71-phone.sh install, затем перезагрузка.';
function fail(e) {
  busy = false;
  var t = describe(e);
  show('Ошибка: ' + t + (/MissingPermission|UnknownService|Fingerprint|session|missing|startFlash|card|not a function/i.test(t) ? HELP : ''), true);
}
function card(args) {
  return connect().then(function (s) {
    if (typeof s.card !== 'function') throw 'card: service too old';
    return s.card(args);
  });
}
function kv(line) {             // "a=1 b=x" -> {a:'1', b:'x'}
  var o = {};
  (line || '').split(/\s+/).forEach(function (t) { var i = t.indexOf('='); if (i > 0) o[t.slice(0, i)] = t.slice(i + 1); });
  return o;
}
function getLine(out, prefix) {
  var l = (out || '').split('\n');
  for (var i = 0; i < l.length; i++) if (l[i].indexOf(prefix) === 0) return l[i];
  return '';
}
var AVAIL = { ok: '', nodir: 'папки нет', unmounted: 'карта microSD не вставлена / не смонтирована', badroot: 'недопустимое место',
  badname: 'недопустимые символы в пути' };

// ------------------------------------------------------------------ screens
// a screen = { items: [{t: text, k: key}], sel, sk: [left, center, right], onSel(item), onKey(key, item) }
var scr = null;
function render() {
  menu.innerHTML = '';
  scr.items.forEach(function (it, k) {
    var d = document.createElement('div');
    d.className = 'it' + (k === scr.sel ? ' sel' : '') + (it.small ? ' sm' : '');
    d.textContent = it.t;
    menu.appendChild(d);
  });
  var s = menu.children[scr.sel];
  if (s && s.scrollIntoView) s.scrollIntoView({ block: 'nearest' });
  skl.textContent = scr.sk[0]; skc.textContent = scr.sk[1]; skr.textContent = scr.sk[2];
  if (scr.onSel) scr.onSel(scr.items[scr.sel]);
}
function go(s) { scr = s; if (scr.sel >= scr.items.length) scr.sel = 0; render(); }

// ---- main
var patchOn = 0;      // ticked firmware patches (patches.js, card('patch status'))
var mainSel = 0, cardLine = '', cableMode = '', dspMode = '', gsmMode = '', memMode = '', memElf = 86, memJava = 0, memCap = 0, memWin = false;   // sound always on, microphone on (no switches: user 2026-12-07)
function mainScreen() {
  var c = kv(cardLine);
  var ct = 'Карта памяти' + (c.on === '1' ? (c.src === 'sd' ? ': microSD' + (c.sd === '1' ? ' ' + c.sd_mb + ' МБ' : ' (нет)') :
    ': ' + (c.exists === '1' ? c.size_mb : c.mb) + ' МБ') : c.on === '0' ? ': выкл' : '');
  go({
    sel: mainSel, sk: ['', 'ВЫБОР', 'Выход'],
    items: [{ t: 'Запустить EL71', k: 'run' }, { t: 'Режим прошивки', k: 'flash' }, { t: ct, k: 'card' },
            { t: 'Кабель: ' + (cableMode === 'off' ? 'выкл' : 'авто'), k: 'cable' },
            { t: 'Связь (SIM Nokia): ' + (gsmMode === 'off' ? 'выкл' : 'вкл'), k: 'gsm' },
            { t: 'DSP: ' + (dspMode === 'on' ? 'настоящий' : 'замена'), k: 'dsp' },
            { t: 'Доп. ОЗУ: ' + memText(), k: 'mem' },
            { t: 'Патчи прошивки' + (patchOn ? ': включено ' + patchOn : ''), k: 'patch' }],
    onSel: function (it) {
      mainSel = scr.sel;
      if (busy) return;
      var NEXT = '\nOK — переключить (со след. запуска).';
      if (it.k === 'run') show((movedNote ? movedNote + '\n' : '') + 'Выход из EL71: держите красную клавишу.' + cardNote());
      else if (it.k === 'flash') show('siepatcher / V_Klay по USB (adb).\nНа ПК: tools/el71-flash.sh\nВыход: красная или «Назад».');
      else if (it.k === 'cable') show('Дата-кабель EL71 (OBEX, AT).\nавто — пока на ПК подключена программа; выкл — никогда. ' +
        'С кабелем EL71 не вибрирует.' + NEXT);
      else if (it.k === 'gsm') show('Звонки, SMS, USSD через SIM Nokia. Пока EL71 запущен, их получает он, а не KaiOS.' + NEXT);
      else if (it.k === 'dsp') show('Звук. замена — свой MIDI, мало CPU; настоящий — эмуляция DSP, родной звук, ~75 % ядра.' + NEXT);
      else if (it.k === 'patch') show('Патчи (VKP) с GitHub siemens-mobile-hacks для EL71v45: отметьте нужные, они применятся ' +
        'при следующем запуске EL71.\nOK — список.');
      else if (it.k === 'mem') show((memWin ? 'Режим windows: эльфам и Java вместе до 86 МБ, Java до 45 МБ.' :
        'Эльфам — вся свободная ОЗУ Nokia (минус запас 48 МБ для Linux). Размер кучи Java задаётся отдельно.') +
        '\nOK — настроить (со след. запуска).');
      else show('Диск 4:\\ EL71: файл-образ или сама microSD Nokia.\nOK — настройки.');
    },
    onKey: function (key, it) {
      if (key === 'Enter') {
        if (it.k === 'card') cardScreen();
        else if (it.k === 'patch') pm.open();
        else if (it.k === 'mem') memScreen();
        else if (it.k === 'cable' || it.k === 'dsp' || it.k === 'gsm') {
          if (busy) return;
          busy = true;
          var arg = it.k === 'cable' ? (cableMode === 'off' ? 'auto' : 'off') :
                    it.k === 'dsp' ? (dspMode === 'on' ? 'off' : 'on') :
                    it.k === 'gsm' ? (gsmMode === 'off' ? 'on' : 'off') : (memMode === 'off' ? 'on' : 'off');
          card(it.k + ' ' + arg).then(function (out) {
            busy = false;
            parseModes(out);
            mainScreen();
          }, function (e) { busy = false; fail(e); });
        }
        else start(it.k === 'flash');
      }
      else if (key === 'Back') window.close();
    }
  });
}
function cardNote() {
  var c = kv(cardLine);
  if (c.on !== '1') return '';
  if (c.src === 'sd') return c.sd === '1' ? '\n4:\\ = microSD Nokia, ' + c.sd_mb + ' МБ (KaiOS её пока не видит).' :
    '\nmicroSD нет: EL71 будет без 4:\\.';
  if (c.avail && c.avail !== 'ok') return '\nКарта недоступна (' + (AVAIL[c.avail] || c.avail) + '): EL71 будет без 4:\\.';
  if (c.exists === '0') return '\nСоздастся образ ' + c.mb + ' МБ:\n' + c.path;
  return '\n4:\\ = ' + c.path + ' (' + c.size_mb + ' МБ)';
}
function refreshCard() {
  return card('get').then(function (out) { cardLine = getLine(out, 'on='); }, function () { cardLine = ''; })
    .then(function () { return card('cable'); })
    .then(parseModes, function () {})
    .then(function () { return card('gsm'); })
    .then(parseModes, function () {})
    .then(function () { return card('dsp'); })
    .then(parseModes, function () {})
    .then(function () { return card('mem'); })
    .then(parseModes, function () {})
    .then(function () { return card('patch status'); })
    .then(function (out) { var m = /^enabled (\d+)/m.exec(out || ''); patchOn = m ? +m[1] : 0; }, function () {});
}
function parseModes(out) {
  var m;
  if ((m = /cable (auto|off)/.exec(out || ''))) cableMode = m[1];
  if ((m = /dsp (on|off)/.exec(out || ''))) dspMode = m[1];
  if ((m = /gsm (on|off)/.exec(out || ''))) gsmMode = m[1];
  if ((m = /mem (on|off) mode=(\w+) java=(\d+) cap=(\d+) elf=(\d+)/.exec(out || ''))) {
    memMode = m[1]; memWin = m[2] === 'windows'; memJava = +m[3]; memCap = +m[4]; memElf = +m[5];
  }
}

// ---- extra RAM (el71.sh card mem; runner dev/exthp.c).  Mode big (default): ELFs get all free Nokia RAM minus a
// reserve for Linux, optional cap; the Java heap is one block of it.  Mode windows (EL71_EXTHEAP_MODE=windows in
// el71.conf): the old pool of at most 86 MB split between ELFs and Java (<= 45 MB).
var JAVA_STEPS = [0, 4, 8, 16, 24, 32], CAP_STEPS = [0, 32, 64, 128];
var WIN_STEPS = [0, 4, 8, 16, 24, 32, 40, 45, 50, 60, 70, 80, 86];
var JAVA_TESTED = 16;
var ms = null;
function memText() {
  if (memMode === 'off') return 'выкл';
  if (memWin) return 'эльфам ' + memElf + ', Java ' + memJava + ' МБ';
  return (memCap ? 'до ' + memCap + ' МБ' : 'вся свободная') + ', Java ' + (memJava || '3,5') + ' МБ';
}
function memStep(steps, v, dir, max) {
  var i, n = v;
  if (dir > 0) { for (i = 0; i < steps.length; i++) if (steps[i] > v) { n = steps[i]; break; } }
  else { for (i = steps.length - 1; i >= 0; i--) if (steps[i] < v) { n = steps[i]; break; } }
  return Math.max(0, Math.min(n, max));
}
function capOk(cap, java) { return !cap || cap >= java + 16; }   // el71.sh: cap >= Java + 16 MB
function capStep(v, dir, java) {
  var n = v;
  do { var p = n; n = memStep(CAP_STEPS, n, dir, 128); if (n === p) return v; } while (!capOk(n, java));
  return n;
}
function memScreen() {
  ms = { on: memMode !== 'off', elf: memElf, java: memJava, cap: memCap, sel: 0 };
  memDraw();
}
function memDraw() {
  var items = [{ t: 'Доп. ОЗУ: ' + (ms.on ? 'ВКЛ' : 'выкл'), k: 'on' }];
  if (memWin) items.push({ t: 'Эльфам: ◀ ' + ms.elf + ' МБ ▶', k: 'elf' });
  items.push({ t: 'Java: ◀ ' + (ms.java ? ms.java + ' МБ' + (!memWin && ms.java > JAVA_TESTED ? ' (?)' : '') : '3,5 МБ (родная)') + ' ▶', k: 'java' });
  if (!memWin) items.push({ t: 'Эльфам: ◀ ' + (ms.cap ? 'до ' + ms.cap + ' МБ' : 'без огранич.') + ' ▶', k: 'cap' });
  items.push({ t: 'Сохранить', k: 'save' });
  go({
    sel: ms.sel, sk: ['Сохранить', 'ВЫБОР', 'Назад'], items: items,
    onSel: function (it) {
      ms.sel = scr.sel;
      var t;
      if (it.k === 'on') t = 'OK — включить / выключить доп. ОЗУ.\nвыкл — только родные 16 МБ EL71.';
      else if (it.k === 'elf') t = '◀ ▶ — память для эльфов (malloc).\nСвободно в общем пуле: ' + (86 - ms.java) + ' МБ.';
      else if (it.k === 'java') t = '◀ ▶ — размер кучи Java (0 = родные 3,5 МБ). До ' + (memWin ? 45 : 32) + ' МБ.' +
        (memWin ? '' : ' Берётся из той же памяти, что у эльфов.') + '\nБольше ' + JAVA_TESTED + ' МБ не проверялось: ' +
        'если Java начнёт падать, верните ' + JAVA_TESTED + '.';
      else if (it.k === 'cap') t = '◀ ▶ — потолок памяти эльфов (вместе с Java). Без ограничения — вся свободная ОЗУ Nokia ' +
        'минус 48 МБ для Linux.' + (ms.java ? '\nНе меньше Java + 16 МБ.' : '');
      else t = 'Сохранить (действует со следующего запуска EL71).';
      show(t + (memWin ? '\n\nИтого: эльфам ' + ms.elf + ' МБ + Java ' + ms.java + ' МБ = ' + (ms.elf + ms.java) + ' из 86 МБ.' : ''), false);
    },
    onKey: function (key, it) {
      if (key === 'Back') { mainScreen(); return; }
      if (key === 'SoftLeft') { memSave(); return; }
      var dir = key === 'ArrowRight' ? 1 : key === 'ArrowLeft' ? -1 : 0;
      if (dir && it.k === 'elf') { ms.elf = memStep(WIN_STEPS, ms.elf, dir, 86 - ms.java); memDraw(); return; }
      if (dir && it.k === 'java') {
        if (memWin) ms.java = memStep(WIN_STEPS, ms.java, dir, Math.min(45, 86 - ms.elf));
        else {
          ms.java = memStep(JAVA_STEPS, ms.java, dir, 32);
          if (!capOk(ms.cap, ms.java)) ms.cap = 0;
        }
        memDraw(); return;
      }
      if (dir && it.k === 'cap') { ms.cap = capStep(ms.cap, dir, ms.java); memDraw(); return; }
      if (key !== 'Enter') return;
      if (it.k === 'on') { ms.on = !ms.on; memDraw(); }
      else if (it.k === 'save') memSave();
    }
  });
}
function memSave() {
  if (busy) return;
  if (ms.on && memWin && ms.elf + ms.java === 0) { show('Эльфам и Java по 0 МБ: выключите доп. ОЗУ.', true); return; }
  busy = true;
  show('Сохранение…');
  var set = memWin ? 'mem set ' + ms.elf + ' ' + ms.java : 'mem set ' + ms.java + ' cap ' + ms.cap;
  var p = ms.on ? card(set).then(function (out) {
    return out.indexOf('error') >= 0 ? out : card('mem on');
  }) : card('mem off');
  p.then(function (out) {
    busy = false;
    if (out.indexOf('error') >= 0) { show(out.replace(/^error: /, 'Ошибка: '), true); return; }
    parseModes(out);
    mainScreen();
    show('Сохранено: ' + (memMode === 'off' ? 'доп. ОЗУ выкл' : memText()) +
      '.\nДействует со следующего запуска EL71.', false);
  }, function (e) { busy = false; fail(e); });
}
var startConfirmed = false;
function start(flash) {
  if (busy) return;
  var c = kv(cardLine);
  if (!flash && c.on === '1' && c.src === 'sd' && c.sd !== '1' && !startConfirmed) {
    show('microSD в Nokia нет.\nOK ещё раз — EL71 без 4:\\, «Назад» — отмена.', true);
    startConfirmed = true;
    return;
  }
  if (!flash && c.on === '1' && c.src !== 'sd' && c.avail && c.avail !== 'ok' && !startConfirmed) {
    show('Карта недоступна: ' + (AVAIL[c.avail] || c.avail) + '\nOK ещё раз — EL71 без 4:\\, «Назад» — отмена.', true);
    startConfirmed = true;
    return;
  }
  startConfirmed = false;
  busy = true;
  show(flash ? 'Запуск режима прошивки…' : 'Запуск EL71…');
  connect().then(function (s) { return flash ? s.startFlash() : s.start(); }).then(function (r) {
    show(r === 'running' ? 'EL71 уже запущен (или идёт тест — попробуйте позже).' : flash ?
      'Режим прошивки, KaiOS закроется.\nНа ПК: tools/el71-flash.sh.\nВыход: красная или «Назад».' :
      'EL71 запускается, KaiOS закроется.\nВыход: держите красную клавишу — KaiOS вернётся сам.');
    setTimeout(function () { busy = false; }, 8000);
  }, fail);
}

// ---- card settings
var SIZES = [64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768];   // > 2048: SDHC, FAT32
var cs = null;                  // edited settings {on, mb, dir, name, sel}; info = last 'get'
function splitPath(p) { var i = p.lastIndexOf('/'); return { dir: p.slice(0, i) || '/', name: p.slice(i + 1) }; }
function cardScreen(keepEdits) {
  show('Чтение настроек…');
  card('get').then(function (out) {
    cardLine = getLine(out, 'on=');
    var c = kv(cardLine);
    if (!keepEdits || !cs) {
      var sp = splitPath(c.path || '/data/local/el71n/mmc.img');
      cs = { on: c.on === '1', mb: parseInt(c.mb, 10) || 256, dir: sp.dir, name: sp.name, sel: 0, sd: c.src === 'sd' };
    }
    cs.info = c;
    cardDraw();
  }, function (e) { mainScreen(); fail(e); });
}
function cardPath() { return (cs.dir === '/' ? '' : cs.dir) + '/' + cs.name; }
function cardDraw() {
  var c = cs.info || {};
  go({
    sel: cs.sel, sk: ['Сохранить', 'ВЫБОР', 'Назад'],
    items: cs.sd ? [
      { t: 'Карта: ' + (cs.on ? 'ВКЛ' : 'выкл'), k: 'on' },
      { t: 'Что: карта microSD Nokia', k: 'src' },
      { t: 'Сохранить', k: 'save' }
    ] : [
      { t: 'Карта: ' + (cs.on ? 'ВКЛ' : 'выкл'), k: 'on' },
      { t: 'Что: файл-образ', k: 'src' },
      { t: 'Размер: ◀ ' + cs.mb + ' МБ ▶', k: 'mb' },
      { t: 'Папка: ' + cs.dir, k: 'dir', small: true },
      { t: 'Файл: ' + cs.name, k: 'name' },
      { t: 'Сохранить', k: 'save' },
      { t: 'Пересоздать образ (стереть всё)', k: 'recreate' }
    ],
    onSel: function (it) {
      cs.sel = scr.sel;
      var same = cardPath() === c.path;
      var t = '';
      if (it.k === 'on') t = 'OK — включить / выключить карту 4:\\ в EL71.';
      else if (it.k === 'src') t = 'OK — файл-образ или вся microSD Nokia (FAT16/32, до 32 ГБ; пока EL71 запущен, KaiOS её не видит).';
      else if (it.k === 'mb') t = '◀ ▶ или цифрами: 64…32768 МБ (больше 2048 — FAT32).';
      else if (it.k === 'dir') t = 'OK — выбрать папку или готовый образ .img.';
      else if (it.k === 'name') t = 'OK — имя файла (латиница, цифры, . _ - +; .img).';
      else if (it.k === 'save') t = 'Сохранить (со следующего запуска EL71).';
      else t = 'Стирает образ: пустая карта выбранного размера. Все файлы на 4:\\ пропадут!';
      if (cs.sd) {
        t += c.sd === '1' ? '\nmicroSD: ' + c.sd_mb + ' МБ' + (c.sd_fs && c.sd_fs !== '-' ? ', ' + c.sd_fs : '') + '.' :
          '\nmicroSD в Nokia нет.';
        show(t, false);
        return;
      }
      if (same && c.avail === 'ok') {
        t += '\n' + (c.exists === '1' ? 'Образ ' + c.size_mb + ' МБ' : 'Образа нет (создастся)') + '; свободно ' + c.free_mb +
          ' МБ, можно до ' + c.max_mb + ' МБ.';
        if (c.exists === '1' && parseInt(c.size_mb, 10) !== cs.mb) t += '\nДругой размер — только «Пересоздать».';
      } else if (same && c.avail) t += '\nМесто недоступно: ' + (AVAIL[c.avail] || c.avail);
      else if (!same) t += '\nНовый путь: ' + cardPath();
      show(t, false);
    },
    onKey: function (key, it) {
      if (key === 'Back') { refreshCard().then(mainScreen); return; }
      if (key === 'SoftLeft') { cardSave(); return; }
      if (it.k === 'mb') {
        var i = SIZES.indexOf(cs.mb);
        if (key === 'ArrowRight') { cs.mb = SIZES[i < 0 ? 2 : Math.min(i + 1, SIZES.length - 1)]; cs.typed = ''; cardDraw(); return; }
        if (key === 'ArrowLeft') { cs.mb = SIZES[i < 0 ? 2 : Math.max(i - 1, 0)]; cs.typed = ''; cardDraw(); return; }
        if (/^[0-9]$/.test(key)) { cs.typed = ((cs.typed || '') + key).slice(-5); cs.mb = parseInt(cs.typed, 10); cardDraw(); return; }
      } else cs.typed = '';
      if (key !== 'Enter') return;
      if (it.k === 'on') { cs.on = !cs.on; cardDraw(); }
      else if (it.k === 'src') { cs.sd = !cs.sd; cs.sel = 1; cardDraw(); }
      else if (it.k === 'mb') { var j = SIZES.indexOf(cs.mb); cs.mb = SIZES[(j + 1) % SIZES.length]; cs.typed = ''; cardDraw(); }
      else if (it.k === 'dir') browse(cs.dir);
      else if (it.k === 'name') {
        var n = window.prompt('Имя файла образа (.img)', cs.name);
        if (n) {
          n = n.trim(); if (!/\.img$/i.test(n)) n += '.img';
          if (/^[A-Za-z0-9._+-]+$/.test(n) && n.indexOf('..') < 0) cs.name = n; else { cardDraw(); show('Недопустимое имя: ' + n, true); return; }
        }
        cardDraw();
      } else if (it.k === 'save') cardSave();
      else if (it.k === 'recreate') cardRecreate();
    }
  });
}
function cardSave(then) {
  if (busy) return;
  if (cs.sd) {                   // the Nokia's microSD itself: no image path / size
    busy = true;
    show('Сохранение…');
    card('source sd ' + (cs.on ? 1 : 0)).then(function () { return card('get'); }).then(function (out) {
      busy = false;
      cardLine = getLine(out, 'on='); cs.info = kv(cardLine);
      if (then) { then(); return; }
      cardDraw();
      var c = cs.info;
      show('Сохранено.' + (cs.on ? '\n4:\\ = microSD Nokia' + (c.sd === '1' ? ' (' + c.sd_mb + ' МБ).' : ': сейчас не вставлена.') :
        '\nКарта выключена: EL71 без 4:\\.'));
    }, fail);
    return;
  }
  if (!(cs.mb >= 16 && cs.mb <= 32768)) { show('Размер: 16…32768 МБ', true); return; }
  busy = true;
  show('Сохранение…');
  card('set ' + (cs.on ? 1 : 0) + ' ' + cs.mb + ' ' + cardPath()).then(function (out) {
    if (out.indexOf('ok') === 0 && (cs.info || {}).src === 'sd') return card('source image').then(function () { return card('get'); })
      .then(function (o2) { return 'ok\n' + getLine(o2, 'on='); });
    return out;
  }).then(function (out) {
    busy = false;
    if (out.indexOf('ok') !== 0) { show(out.replace(/^error: /, 'Ошибка: '), true); return; }
    cardLine = getLine(out, 'on=');
    cs.info = kv(cardLine);
    if (then) { then(); return; }
    cardDraw();
    var c = cs.info;
    show('Сохранено.' + (cs.on ? (c.exists === '1' ? '\nОбраз ' + c.size_mb + ' МБ: ' + c.path +
      (parseInt(c.size_mb, 10) !== cs.mb ? '\nДругой размер — только «Пересоздать».' : '') :
      '\nОбраз ' + cs.mb + ' МБ создастся при запуске.') : '\nКарта выключена: EL71 без 4:\\.'));
  }, fail);
}
function cardRecreate() {
  if (busy) return;
  if (!cs.confirm) {
    cs.confirm = true;
    show('ПЕРЕСОЗДАТЬ образ ' + cs.mb + ' МБ? ВСЕ файлы на 4:\\ пропадут!\nOK ещё раз — да, другая клавиша — отмена.', true);
    return;
  }
  cs.confirm = false;
  cardSave(function () {
    busy = true;
    show('Создание образа ' + cs.mb + ' МБ…');
    card('create force').then(function (out) {
      busy = false;
      var ok = /^created/.test(out);
      card('get').then(function (o2) {
        cardLine = getLine(o2, 'on='); cs.info = kv(cardLine); cardDraw();
        show(ok ? 'Готово: пустая карта ' + cs.mb + ' МБ.\n' + cardPath() : out.replace(/^error: /, 'Ошибка: '), !ok);
      }, fail);
    }, fail);
  });
}

// ---- folder browser (roots: EL71 folder, phone storage, microSD of the Nokia)
var ROOTNAME = { el71: 'Папка EL71', phone: 'Память телефона', sd: 'Карта microSD' };
var roots = [];
function browse(dir) {
  show('Чтение…');
  card('roots').then(function (out) {
    roots = [];
    out.split('\n').forEach(function (l) {
      var p = l.trim().split(/\s+/);
      if (p[0] === 'root') roots.push({ path: p[1], kind: p[2], fs: p[3] || '' });
    });
    if (!dir || !roots.some(function (r) { return dir === r.path || dir.indexOf(r.path + '/') === 0; })) browseRoots();
    else browseDir(dir);
  }, fail);
}
function rootOf(dir) {
  var best = null;
  roots.forEach(function (r) { if ((dir === r.path || dir.indexOf(r.path + '/') === 0) && (!best || r.path.length > best.path.length)) best = r; });
  return best;
}
function browseRoots() {
  var items = roots.map(function (r) {
    return { t: (ROOTNAME[r.kind] || r.kind) + (r.fs ? ' (' + r.fs + ')' : ''), k: 'root', path: r.path };
  });
  if (!roots.some(function (r) { return r.kind === 'sd'; }))
    items.push({ t: '(карта microSD не вставлена)', k: 'none' });
  go({
    sel: 0, sk: ['', 'ОТКРЫТЬ', 'Отмена'], items: items,
    onSel: function (it) { show(it.path ? it.path : 'Вставьте карту microSD в Nokia — она появится здесь.'); },
    onKey: function (key, it) {
      if (key === 'Back') cardDraw();
      else if (key === 'Enter' && it.path) browseDir(it.path);
    }
  });
}
function browseDir(dir) {
  show('Чтение ' + dir + '…');
  card('ls ' + dir).then(function (out) {
    var lines = out.split('\n');
    if (lines[0].indexOf('dir ') !== 0) { browseRoots(); show('Папка недоступна: ' + (AVAIL[lines[0].slice(7)] || lines[0]), true); return; }
    var head = kv(lines[0]);
    var items = [{ t: '[Выбрать эту папку]', k: 'here' }, { t: '.. (вверх)', k: 'up' }];
    lines.slice(1).forEach(function (l) {
      var m = /^d (.+)$/.exec(l.trim()), f = /^f (\S+) (\d+)$/.exec(l.trim());
      if (m) items.push({ t: '▸ ' + m[1], k: 'd', name: m[1] });
      else if (f) items.push({ t: '◆ ' + f[1] + ' (' + f[2] + ' МБ)', k: 'f', name: f[1], mb: parseInt(f[2], 10) });
    });
    var r = rootOf(dir), isRoot = !r || r.path === dir;
    go({
      sel: 0, sk: ['Выбрать', 'ОТКРЫТЬ', 'Назад'], items: items,
      onSel: function (it) {
        var t = dir + '\nСвободно ' + head.free_mb + ' МБ' + (head.fs ? ' (' + head.fs + ')' : '') + ', образ до ' + head.max_mb + ' МБ.';
        if (it.k === 'f') t += '\nOK — взять этот образ (' + it.mb + ' МБ).';
        else if (it.k === 'here') t += '\nOK — образ «' + cs.name + '» здесь.';
        show(t);
      },
      onKey: function (key, it) {
        var up = function () { if (isRoot) browseRoots(); else browseDir(dir.slice(0, dir.lastIndexOf('/')) || '/'); };
        if (key === 'Back') { up(); return; }
        if (key === 'SoftLeft' || (key === 'Enter' && it.k === 'here')) { cs.dir = dir; cs.sel = 3; cardDraw(); return; }
        if (key !== 'Enter') return;
        if (it.k === 'up') up();
        else if (it.k === 'd') browseDir(dir + '/' + it.name);
        else if (it.k === 'f') { cs.dir = dir; cs.name = it.name; cs.mb = it.mb; cs.sel = 4; cardDraw(); }
      }
    });
  }, fail);
}

// ------------------------------------------------------------------ keys
window.addEventListener('keydown', function (e) {
  if (typeof pm !== 'undefined' && pm.active) { pm.key(e); return; }   // «Патчи прошивки» screen (patches.js)
  var key = e.key;
  if (key === 'SoftRight' || key === 'Backspace' || key === 'GoBack') key = 'Back';
  if (!scr) return;
  if (key === '*' || key === '#') {              // scroll the text panel by hand (KaiOS has no touch)
    e.preventDefault();
    msg.scrollTop = Math.max(0, msg.scrollTop + (key === '#' ? 1 : -1) * Math.round(msg.clientHeight * 0.6));
    scrollPause = 60;
    return;
  }
  if (key === 'ArrowUp' || key === 'ArrowDown') {
    e.preventDefault();
    scr.sel = (scr.sel + (key === 'ArrowUp' ? -1 : 1) + scr.items.length) % scr.items.length;
    if (cs) cs.confirm = false;
    startConfirmed = false;
    render();
    return;
  }
  if (['Enter', 'Back', 'SoftLeft', 'ArrowLeft', 'ArrowRight'].indexOf(key) >= 0 || /^[0-9]$/.test(key)) {
    e.preventDefault();
    if (key !== 'Enter') { if (cs) cs.confirm = false; startConfirmed = false; }
    if (busy && key !== 'Back') return;
    scr.onKey(key, scr.items[scr.sel]);
  }
});
// overlay screenshots / videos moved to the microSD after EL71 exited (sd.sh moveshots -> out/moved.txt, el71.sh card
// moved): a KaiOS notification once per move (and the line on the main screen).  The app has to run for it: KaiOS
// gives a shell no way to post a notification, so it comes the next time EL71 (this app) is opened.
var movedNote = '';
function plural(n, a, b, c) { var m = n % 10, h = n % 100; return m === 1 && h !== 11 ? a : m >= 2 && m <= 4 && (h < 12 || h > 14) ? b : c; }
function checkMoved() {
  return card('moved').then(function (out) {
    var m = kv(getLine(out, 't=')), t = parseInt(m.t, 10), n = parseInt(m.n, 10);
    if (!t || !n) return;
    var text = n + ' ' + plural(n, 'файл перенесён', 'файла перенесено', 'файлов перенесено') + ' на флешку (EL71)';
    var seen = 0;
    try { seen = parseInt(localStorage.getItem('el71.moved.t'), 10) || 0; } catch (x) {}
    if (t <= seen) return;
    movedNote = text + '.';
    try { localStorage.setItem('el71.moved.t', String(t)); } catch (x) {}
    var post = function () {
      try { new Notification('EL71', { body: text + ': EL71/Screenshots, EL71/Videos', icon: 'icon56.png', tag: 'el71-moved' }); } catch (x) {}
    };
    if (typeof Notification === 'undefined') return;
    if (Notification.permission === 'granted') post();
    else if (Notification.permission !== 'denied') Notification.requestPermission().then(function (p) { if (p === 'granted') post(); }, function () {});
  }, function () {});
}
mainScreen();
refreshCard().then(checkMoved).then(function () { if (scr && scr.items[0].k === 'run') mainScreen(); });
