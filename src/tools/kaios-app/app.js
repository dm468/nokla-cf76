// EL71 launcher: "Запустить EL71" = start(), "Режим прошивки" = startFlash(), "Карта памяти" = settings of the EL71
// memory card 4:\ (card(args) -> el71.sh card ...: image file + size + on/off, folder browser over /data/local/el71n,
// the Nokia's internal storage and a mounted microSD), "Кабель: авто/выкл" = the EL71 data cable (card('cable auto|off'),
// flag NO_CABLE: авто = plugged only while a PC program is connected to it, выкл = never; a plugged cable locks the vibra),
// "DSP: замена/настоящий" (card('dsp on|off'), flag DSP_LLE) and "Доп. ОЗУ: вкл/выкл" (card('mem on|off'), flag NO_EXTHEAP).  All calls go to the api-daemon remote service "El71" (root,
// /data/local/service/api-daemon/remote/El71, installed by tools/el71-phone.sh install) — the way OStore calls
// Sideload.  KaiOS stops while EL71 runs; exit = switch EL71 off (hold the red key), KaiOS comes back by itself.
var msg = document.getElementById('msg');
var menu = document.getElementById('menu');
var skl = document.getElementById('skl'), skc = document.getElementById('skc'), skr = document.getElementById('skr');
var busy = false;
var svc = null;
function show(t, err) { msg.textContent = t; msg.className = err ? 'err' : ''; }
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
var HELP = '\n\nСлужба El71 не найдена, устарела или нет разрешения.\nУстановите с ПК: tools/el71-phone.sh install\n' +
  '(затем перезагрузка телефона или перезапуск api-daemon).';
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
var mainSel = 0, cardLine = '', cableMode = '', dspMode = '', gsmMode = '', memMode = '', memElf = 86, memJava = 0;   // sound always on, microphone on (no switches: user 2026-12-07)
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
            { t: 'Доп. ОЗУ: ' + (memMode === 'off' ? 'выкл' : 'эльфам ' + memElf + ', Java ' + memJava + ' МБ'), k: 'mem' }],
    onSel: function (it) {
      mainSel = scr.sel;
      if (busy) return;
      if (it.k === 'run') show('EL71 на экране Nokia.\nВыход: выключите EL71 — держите красную клавишу.' + cardNote());
      else if (it.k === 'flash') show('Режим прошивки: EL71 ждёт siepatcher / V_Klay через кабель USB (adb).\nНа ПК: tools/el71-flash.sh\n' +
        'Выход: красная клавиша или «Назад».');
      else if (it.k === 'cable') show('Дата-кабель EL71 (связь с ПК: OBEX, AT).\nавто — EL71 видит кабель только пока ' +
        'к нему подключена программа на ПК; выкл — никогда.\nПока кабель «вставлен», EL71 не вибрирует.\nOK — переключить ' +
        '(действует со следующего запуска EL71).');
      else if (it.k === 'gsm') show('Звонки, SMS и USSD EL71 через SIM и модем Nokia.\nвкл — EL71 видит сеть оператора, звонит и ' +
        'принимает звонки и SMS (пока EL71 запущен, их получает EL71, а не KaiOS).\nвыкл — EL71 без SIM.\nOK — переключить ' +
        '(действует со следующего запуска EL71).');
      else if (it.k === 'dsp') show('Звук EL71.\nзамена — свой синтезатор MIDI и генератор тонов, почти не грузит процессор.\n' +
        'настоящий — эмуляция DSP EL71: родной звук MIDI, но ~75 % одного ядра.\nOK — переключить ' +
        '(действует со следующего запуска EL71).');
      else if (it.k === 'mem') show('Дополнительная оперативная память сверх родных 16 МБ EL71: сколько эльфам и сколько Java ' +
        '(вместе до 86 МБ, Java до 45 МБ).\nOK — настроить (действует со следующего запуска EL71).');
      else show('Карта памяти EL71 (диск 4:\\) — файл-образ в памяти Nokia или на её карте microSD, или сама карта microSD Nokia.\nOK — настройки.');
    },
    onKey: function (key, it) {
      if (key === 'Enter') {
        if (it.k === 'card') cardScreen();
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
  if (c.src === 'sd') return c.sd === '1' ? '\n\nКарта 4:\\: microSD Nokia (' + c.sd_mb + ' МБ). Пока EL71 запущен, KaiOS её не видит.' :
    '\n\nВнимание: microSD в Nokia не вставлена: EL71 запустится без 4:\\.';
  if (c.avail && c.avail !== 'ok') return '\n\nВнимание: карта памяти недоступна (' + (AVAIL[c.avail] || c.avail) + '): EL71 запустится без 4:\\.';
  if (c.exists === '0') return '\n\nПри запуске будет создан образ карты ' + c.mb + ' МБ:\n' + c.path;
  return '\n\nКарта 4:\\: ' + c.path + ' (' + c.size_mb + ' МБ)';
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
    .then(parseModes, function () {});
}
function parseModes(out) {
  var m;
  if ((m = /cable (auto|off)/.exec(out || ''))) cableMode = m[1];
  if ((m = /dsp (on|off)/.exec(out || ''))) dspMode = m[1];
  if ((m = /gsm (on|off)/.exec(out || ''))) gsmMode = m[1];
  if ((m = /mem (on|off) elf=(\d+) java=(\d+)/.exec(out || ''))) { memMode = m[1]; memElf = +m[2]; memJava = +m[3]; }
}

// ---- extra RAM: one pool of at most 86 MB, Java heap is one block of it (<= 45 MB)
var MEM_STEPS = [0, 4, 8, 16, 24, 32, 40, 45, 50, 60, 70, 80, 86];
var ms = null;
function memStep(v, dir, max) {
  var i, n = v;
  if (dir > 0) { for (i = 0; i < MEM_STEPS.length; i++) if (MEM_STEPS[i] > v) { n = MEM_STEPS[i]; break; } }
  else { for (i = MEM_STEPS.length - 1; i >= 0; i--) if (MEM_STEPS[i] < v) { n = MEM_STEPS[i]; break; } }
  return Math.max(0, Math.min(n, max));
}
function memScreen() {
  ms = { on: memMode !== 'off', elf: memElf, java: memJava, sel: 0 };
  memDraw();
}
function memDraw() {
  go({
    sel: ms.sel, sk: ['Сохранить', 'ВЫБОР', 'Назад'],
    items: [
      { t: 'Доп. ОЗУ: ' + (ms.on ? 'ВКЛ' : 'выкл'), k: 'on' },
      { t: 'Эльфам: ◀ ' + ms.elf + ' МБ ▶', k: 'elf' },
      { t: 'Java: ◀ ' + ms.java + ' МБ ▶', k: 'java' },
      { t: 'Сохранить', k: 'save' }
    ],
    onSel: function (it) {
      ms.sel = scr.sel;
      var t;
      if (it.k === 'on') t = 'OK — включить / выключить доп. ОЗУ.\nвыкл — только родные 16 МБ EL71.';
      else if (it.k === 'elf') t = '◀ ▶ — память для эльфов (malloc).\nСвободно в общем пуле: ' + (86 - ms.java) + ' МБ.';
      else if (it.k === 'java') t = '◀ ▶ — размер кучи Java (0 = родные 3,5 МБ). До 45 МБ.\nБольше 16 МБ не проверялось: если Java ' +
        'начнёт падать, верните 16.';
      else t = 'Сохранить (действует со следующего запуска EL71).';
      show(t + '\n\nИтого: эльфам ' + ms.elf + ' МБ + Java ' + ms.java + ' МБ = ' + (ms.elf + ms.java) + ' из 86 МБ.', false);
    },
    onKey: function (key, it) {
      if (key === 'Back') { mainScreen(); return; }
      if (key === 'SoftLeft') { memSave(); return; }
      if (it.k === 'elf' && (key === 'ArrowRight' || key === 'ArrowLeft')) {
        ms.elf = memStep(ms.elf, key === 'ArrowRight' ? 1 : -1, 86 - ms.java); memDraw(); return;
      }
      if (it.k === 'java' && (key === 'ArrowRight' || key === 'ArrowLeft')) {
        ms.java = memStep(ms.java, key === 'ArrowRight' ? 1 : -1, Math.min(45, 86 - ms.elf)); memDraw(); return;
      }
      if (key !== 'Enter') return;
      if (it.k === 'on') { ms.on = !ms.on; memDraw(); }
      else if (it.k === 'save') memSave();
    }
  });
}
function memSave() {
  if (busy) return;
  if (ms.on && ms.elf + ms.java === 0) { show('Эльфам и Java по 0 МБ: выключите доп. ОЗУ.', true); return; }
  busy = true;
  show('Сохранение…');
  var p = ms.on ? card('mem set ' + ms.elf + ' ' + ms.java).then(function () { return card('mem on'); }) : card('mem off');
  p.then(function (out) {
    busy = false;
    if (out.indexOf('error') >= 0) { show(out.replace(/^error: /, 'Ошибка: '), true); return; }
    parseModes(out);
    mainScreen();
    show('Сохранено: ' + (memMode === 'off' ? 'доп. ОЗУ выкл' : 'эльфам ' + memElf + ' МБ, Java ' + memJava + ' МБ') +
      '.\nДействует со следующего запуска EL71.', false);
  }, function (e) { busy = false; fail(e); });
}
var startConfirmed = false;
function start(flash) {
  if (busy) return;
  var c = kv(cardLine);
  if (!flash && c.on === '1' && c.src === 'sd' && c.sd !== '1' && !startConfirmed) {
    show('microSD в Nokia не вставлена.\n\nOK ещё раз — запустить EL71 без карты 4:\\, «Назад» — отмена.', true);
    startConfirmed = true;
    return;
  }
  if (!flash && c.on === '1' && c.src !== 'sd' && c.avail && c.avail !== 'ok' && !startConfirmed) {
    show('Карта памяти недоступна: ' + (AVAIL[c.avail] || c.avail) + '\n' + c.path +
      '\n\nOK ещё раз — запустить EL71 без карты 4:\\, «Назад» — отмена.', true);
    startConfirmed = true;
    return;
  }
  startConfirmed = false;
  busy = true;
  show(flash ? 'Запуск режима прошивки…' : 'Запуск EL71…');
  connect().then(function (s) { return flash ? s.startFlash() : s.start(); }).then(function (r) {
    show(r === 'running' ? 'EL71 уже запущен (или идёт тест — попробуйте позже).' : flash ?
      'Режим прошивки запускается, KaiOS сейчас закроется.\n\nНа ПК: tools/el71-flash.sh siepatcher … или vbox.\n' +
      'Выход: красная клавиша или «Назад» на Nokia. KaiOS вернётся сам.' :
      'EL71 запускается, KaiOS сейчас закроется.\n\nВыход из EL71: выключите его — держите красную клавишу.\nKaiOS вернётся сам.');
    setTimeout(function () { busy = false; }, 8000);
  }, fail);
}

// ---- card settings
var SIZES = [64, 128, 256, 512, 1024, 2048];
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
      else if (it.k === 'src') t = 'OK — файл-образ (в памяти Nokia или на microSD) или сама карта microSD Nokia целиком.\n' +
        'microSD: EL71 работает прямо с картой (FAT16/FAT32, до 2 ГБ); пока EL71 запущен, KaiOS её не видит, после выхода ' +
        'подключает обратно.' + (c.sd === '1' ? '\nВ Nokia: microSD ' + c.sd_mb + ' МБ' + (c.sd_fs && c.sd_fs !== '-' ? ', ' + c.sd_fs : '') + '.' :
        '\nmicroSD в Nokia сейчас нет.');
      else if (it.k === 'mb') t = '◀ ▶ — 64…2048 МБ, или наберите число цифрами.\nEL71 понимает карты до 2 ГБ (FAT16).';
      else if (it.k === 'dir') t = 'OK — выбрать папку (EL71, память телефона, карта microSD в Nokia) или готовый образ .img.';
      else if (it.k === 'name') t = 'OK — ввести имя файла (латиница, цифры, . _ - +; окончание .img).';
      else if (it.k === 'save') t = 'Сохранить настройки (применяются при следующем запуске EL71).';
      else t = 'Удаляет образ и создаёт пустую отформатированную карту выбранного размера. Все файлы на 4:\\ пропадут!';
      if (cs.sd) {
        if (it.k !== 'src') t += c.sd === '1' ? '\n\nmicroSD Nokia: ' + c.sd_mb + ' МБ' +
          (c.sd_fs && c.sd_fs !== '-' ? ' (' + c.sd_fs + ')' : '') + '.' : '\n\nmicroSD в Nokia не вставлена.';
        show(t, false);
        return;
      }
      if (same && c.avail === 'ok') {
        t += '\n\nСейчас: ' + (c.exists === '1' ? 'образ есть, ' + c.size_mb + ' МБ' : 'образа ещё нет (создастся при запуске)') +
          '; свободно ' + c.free_mb + ' МБ' + (c.fs && c.fs !== '-' ? ' (' + c.fs + ')' : '') + ', можно до ' + c.max_mb + ' МБ.';
        if (c.exists === '1' && parseInt(c.size_mb, 10) !== cs.mb)
          t += '\nРазмер образа (' + c.size_mb + ' МБ) другой: новый размер — только через «Пересоздать».';
      } else if (same && c.avail) t += '\n\nМесто недоступно: ' + (AVAIL[c.avail] || c.avail);
      else if (!same) t += '\n\nНовый путь: ' + cardPath() + ' (проверится при сохранении).';
      show(t, false);
    },
    onKey: function (key, it) {
      if (key === 'Back') { refreshCard().then(mainScreen); return; }
      if (key === 'SoftLeft') { cardSave(); return; }
      if (it.k === 'mb') {
        var i = SIZES.indexOf(cs.mb);
        if (key === 'ArrowRight') { cs.mb = SIZES[i < 0 ? 2 : Math.min(i + 1, SIZES.length - 1)]; cs.typed = ''; cardDraw(); return; }
        if (key === 'ArrowLeft') { cs.mb = SIZES[i < 0 ? 2 : Math.max(i - 1, 0)]; cs.typed = ''; cardDraw(); return; }
        if (/^[0-9]$/.test(key)) { cs.typed = ((cs.typed || '') + key).slice(-4); cs.mb = parseInt(cs.typed, 10); cardDraw(); return; }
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
      show('Сохранено.' + (cs.on ? '\nКарта 4:\\ = microSD Nokia' + (c.sd === '1' ? ' (' + c.sd_mb + ' МБ).' : ': сейчас не вставлена.') +
        '\nПока EL71 запущен, KaiOS её не видит.' : '\nКарта выключена: EL71 без 4:\\.'));
    }, fail);
    return;
  }
  if (!(cs.mb >= 16 && cs.mb <= 2048)) { show('Размер: 16…2048 МБ', true); return; }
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
      (parseInt(c.size_mb, 10) !== cs.mb ? '\nРазмер другой, чем выбран: новый размер — только через «Пересоздать».' : '') :
      '\nОбраз ' + cs.mb + ' МБ создастся при запуске EL71.') : '\nКарта выключена: EL71 без 4:\\.'));
  }, fail);
}
function cardRecreate() {
  if (busy) return;
  if (!cs.confirm) {
    cs.confirm = true;
    show('ПЕРЕСОЗДАТЬ образ ' + cardPath() + ' размером ' + cs.mb + ' МБ?\nВСЕ файлы на карте 4:\\ будут удалены!\n\n' +
      'OK ещё раз — да, любая другая клавиша — отмена.', true);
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
        var t = dir + '\nСвободно ' + head.free_mb + ' МБ' + (head.fs ? ' (' + head.fs + ')' : '') + ', для нового образа до ' + head.max_mb + ' МБ.';
        if (it.k === 'f') t += '\n\nOK — использовать этот образ (' + it.mb + ' МБ).';
        else if (it.k === 'here') t += '\n\nOK — образ «' + cs.name + '» в этой папке.';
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
  var key = e.key;
  if (key === 'SoftRight' || key === 'Backspace' || key === 'GoBack') key = 'Back';
  if (!scr) return;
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
mainScreen();
refreshCard().then(function () { if (scr && scr.items[0].k === 'run') mainScreen(); });
