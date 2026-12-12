# NOKLA CF76 — прошивка BenQ-Siemens EL71 на Nokia 2780 Flip

**English summary.** The original BenQ-Siemens EL71 (sw45) firmware running *natively* on a rooted Nokia 2780 Flip
(TA-1420, KaiOS 3.1): its ARM code runs directly on the Nokia's CPU inside one Linux process, `el71run` (think "Wine
for a Siemens phone"), which models the EL71 hardware on top of the Nokia's screen, keys, sound, camera, modem,
Bluetooth and network. `install.sh` installs `phone/` over adb; `src/` holds the sources. Runner: GPL-2.0.

## Что это

EL71 запускается на Nokia как приложение: пока он работает, KaiOS остановлен, экран и клавиши принадлежат EL71;
после выхода KaiOS возвращается сам. Работают звонки, SMS и USSD через SIM и модем Nokia (свой GSM-стек EL71
поверх модема, без эмуляции радиочасти), браузер через сеть Nokia, звук, камера (при «Premium» — полный кадр 5 Мп),
Bluetooth, карта памяти 4:\ (файлы прямо на разделе FAT образа или microSD), Java, эльфы, геймпад Xbox.

- Строка состояния: тип данных модема Nokia (GPRS / EDGE / 3G / 4G) рядом с полосками сигнала; громкость разговора
  клавишами EL71 в трубке и на громкой связи.
- Падение прошивки — экран «EL71 crashed» с причиной и отчётом: Restart (EL71 заново, без KaiOS) или Exit.
- Патчи прошивки из приложения: список .vkp с GitHub (siemens-mobile-hacks/patches) с галочками, применяются при
  следующем запуске EL71, снимаются снятием галочки.
- Игровой оверлей: меню по-английски, снимки и видео сразу на карту (4:\Pictures, 4:\Videos), яркость, сопряжение пада.
- Сон телефона: пока EL71 простаивает с погашенным экраном, Nokia засыпает; будят клавиши, звонки, SMS, будильник,
  зарядка и пакеты из сети (Wi-Fi остаётся подключённым). `EL71_SUSPEND=0` в el71.conf — выключить.
- Эльфам вся свободная память Nokia (~175 МБ вместо 86, один объект до ~166 МБ), эльф ramtest для проверки.
- GPS Nokia для эльфов (сервис раннера 0x800, `src/docs/GPS.md`) и эльф gpsview: координаты, скорость, спутники.
  Приёмник работает, только пока эльф открыт и телефон не спит.

Настройки — файл `el71.conf` на телефоне (образец `el71.conf.example`). Шуточное имя «NOKLA CF76» видно в приветствии,
в *#06# и в ответах AT-команд.

**Как пользоваться — [`src/README-phone.md`](src/README-phone.md).**

## Что нужно

- Nokia 2780 Flip TA-1420, KaiOS 3.1, после джейлбрейка (например, gogogoghost/nokia-2780-flip-jailbreak-tutorial):
  root adb (`adb shell id` → `uid=0`), SELinux permissive, `appscmd`, api-daemon с «удалёнными службами».
- ПК с Linux и `adb`; для обмена файлами — `python3`; для режима прошивки — `socat`, `go`, `git`.
- ~160 МБ свободно на `/data` телефона (+ размер карты памяти EL71, если её включить).

## Установка

```
./install.sh install      # всё из phone/ -> /data/local/el71n, приложение EL71 в меню KaiOS
adb reboot                # один раз после первой установки
```

Дальше: меню KaiOS → **EL71** → «Запустить EL71». Выход — держать красную клавишу.
Другие команды: `./install.sh start | stop | status | uninstall`. Подробно — `src/README-phone.md`.

## Содержимое

```
install.sh            установка, запуск, остановка, удаление (с ПК через adb)
phone/                то, что ставится в /data/local/el71n:
  el71run               раннер
  el71-native.bin       образ флеша EL71 sw45 (+ patches.bin, hle.tsv, ключи el71-native.bin.esn); рабочую копию
                        user.work (настройки и файлы EL71) раннер делает из него при первом запуске
  native-ranges.tsv     функции, подменённые раннером (для патчей из приложения; tools/rtp-native.py из hle.tsv)
  syms.tsv              имена функций прошивки для экрана падения
  *.sh                  скрипты запуска на телефоне
  el71.conf.example     образец настроек (копируется в el71.conf)
  camgrab, gpugl        помощники: камера Nokia, GPU для эльфов
  TimGM6mb.sf2          SoundFont для MIDI
  el71-svc-daemon, el71-app.zip   служба api-daemon и приложение KaiOS «EL71»
phone/elf/            ставятся вручную: el71ovl_ELKA.elf — необязательный игровой оверлей (в 4:\ZBin\Daemons);
                      sdbench_ELKA.elf — тест скорости карты 4:\ и памяти 0:\ (запускать как эльф)
                      ramtest_ELKA.elf — проверка памяти для эльфов (в 4:\ZBin, запускать как эльф)
                      gpsview_ELKA.elf — GPS: координаты и спутники (в 4:\ZBin, запускать как эльф)
src/                  исходники
```

## Сборка

Инструменты: `arm-linux-gnueabihf-gcc`, `qemu-arm` (тесты), `python3`, `arm-none-eabi-*` (netfw, NOKLA),
Rust 1.62 + Android NDK r21e (служба, camgrab, gpugl; ~5 ГБ, ставит `tools/el71-svc/build.sh setup`), `npm`, `go`.

```
cd src
make -C runner -j4                          # runner/el71run;  make -C runner test — тесты
fw/mkemu.sh СВОЙ_ФУЛЛФЛЕШ.bin               # fw/el71-emu.bin
cp СТОКОВЫЙ_EL71v45.bin fw/EL71v45.bin
mkdir -p build && cat patches/hle.tsv patches/exthp.tsv > build/hle.tsv
python3 tools/mkimage.py --hle build/hle.tsv --out-dir build   # build/el71-native.bin + patches.bin
tools/el71-svc/build.sh setup && tools/el71-svc/build.sh   # tools/el71-svc/dist/{daemon,el71_service.js}
tools/camgrab/build.sh
tools/gpugl/build.sh
cmake -B elf/overlay/build -S elf/overlay -DSDK_PATH=…/sdk && cmake --build elf/overlay/build   # оверлей
cmake -B elf/sdbench/build -S elf/sdbench -DSDK_PATH=…/sdk && cmake --build elf/sdbench/build   # SD Bench
cmake -B elf/gpsview/build -S elf/gpsview -DSDK_PATH=…/sdk && cmake --build elf/gpsview/build   # gpsview
cmake -B elf/ramtest/build -S elf/ramtest -DSDK_PATH=…/sdk && cmake --build elf/ramtest/build   # ramtest
python3 tools/rtp-native.py build/hle.tsv build/native-ranges.tsv
patches/nokla/build.sh ОБРАЗ_БЕЗ_NOKLA      # VKP «NOKLA CF76» (готовый: patches/nokla_EL71v45.vkp)
```

- Нужны свой фуллфлеш EL71 sw45 (считать V_Klay/siepatcher) и стоковый sw45; в репозиторий они не входят. ESN/IMEI
  своего фуллфлеша — файл `el71-native.bin.esn` (формат pmb887x-emu: `ESN=`, `IMEI=`, `BKEY/SKEY/HASH`).
- Свой `phone/`: `runner/el71run`, `build/el71-native.bin`, `build/patches.bin`, `build/hle.tsv`,
  `build/native-ranges.tsv`, `patches/syms.tsv`, свой `.esn`, `tools/phone/*.sh` и `el71.conf.example`,
  `tools/camgrab/camgrab`, `tools/gpugl/gpugl`,
  `tools/el71-svc/dist/daemon` (как `el71-svc-daemon`), zip из `tools/kaios-app/*` + `el71_service.js` (как
  `el71-app.zip`), SoundFont.
- `netfw/` (интернет через сеть Nokia) собирается только в дереве проекта bt-pan; готовый патч —
  `patches/netfw_EL71v45.vkp`.
- Устройство: `src/EMULATION.md` (коротко), `src/DESIGN.md` (подробно). `src/scn/` — сценарии клавиш для
  `tools/run-pc.sh` (прогон на ПК под qemu-arm), `src/research/` — заметки исследования.

## Лицензии

- **Раннер `el71run` (`src/runner`) — GPL-2.0** (`LICENSE`). Часть моделей устройств — порты
  [pmb887x-emu](https://github.com/Azq2/pmb887x-emu) (Azq2, GPL-2.0); `runner/src/dsplle/` — DSP Teak из
  pmb887x-emu-web (GPL-2.0-or-later, см. `LICENSE-NOTE` там).
- `runner/dsprom/0801-*.bin` — дамп ПЗУ DSP PMB8876 (код Infineon, из pmb887x-emu-web), встроен в `el71run`.
- [TinySoundFont](https://github.com/schellingb/TinySoundFont) — MIT; [BearSSL](https://bearssl.org/) 0.6 — MIT.
- `TimGM6mb.sf2` (Tim Brechbill, David Bolton) — GPL-2.
- opencore-amrnb 0.1.6 — Apache-2.0. FSF считает Apache-2.0 несовместимой с GPLv2-only; если это важно — собирать
  раннер без AMR (нужен только для AMR и диктофона) или получить у авторов pmb887x-emu разрешение на
  GPL-2.0-or-later и распространять под GPLv3.
- Служба El71 (`src/tools/el71-svc`) собирается внутри [kaiostech/api-daemon](https://github.com/kaiostech/api-daemon)
  (Apache-2.0); `phone/el71-svc-daemon` — производная от него.
- siepatcher и goserial **не включены**: `src/tools/siepatcher/build.sh` скачивает их и накладывает
  `emulator-boot.patch`.
- Остальной код проекта — GPL-2.0.
- **Прошивка.** `phone/el71-native.bin` — прошивка BenQ-Siemens EL71 sw45 (© Siemens /
  BenQ Mobile) с изменениями; прав на неё у проекта нет, она выложена «как есть», как принято в сообществе
  Siemens-моддинга. Образ содержит **IMEI и ESN настоящего EL71** автора — у всех пользователей образа они
  одинаковые. Не используйте этот IMEI в настоящем GSM-телефоне.
- `src/fw/functions.tsv` — имена функций прошивки (результат разбора), `src/fw/emu-patches.vkp` — патчи для работы
  без радиочасти.
- Патч прошивки «SDHC memory card support» v1.5 (карты больше 2 ГБ) — Evgr,
  [patches.kibab.com id 10541](https://patches.kibab.com/patches/details.php5?id=10541); в образе, исходник —
  `src/patches/sdhc15_EL71v45.vkp`.
