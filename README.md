# NOKLA CF76 — прошивка BenQ-Siemens EL71 на Nokia 2780 Flip

**English summary.** "NOKLA CF76" is the original BenQ-Siemens EL71 (sw45) phone firmware running *natively* on a
rooted Nokia 2780 Flip (TA-1420, KaiOS 3.1). It is not an instruction emulator: the EL71's ARM/Thumb code runs
directly on the Nokia's Cortex-A53 inside one static Linux process, `el71run` (think "Wine for a Siemens phone").
The runner models the EL71 hardware (display, keypad, timers, flash, DMA, PMIC, camera, Bluetooth UART, memory
card, data cable…) on top of the Nokia's screen, keys, sound, camera, Bluetooth controller and network.
`phone/` holds everything that goes onto the phone (ready to run), `install.sh` installs it over adb, `src/`
holds the sources to rebuild it. The flash image in `phone/` is BenQ-Siemens firmware and contains the IMEI/ESN
of the author's EL71. The runner is GPL-2.0 (it contains ports of pmb887x-emu), see "Лицензии" below.

---

## Что это

Прошивка EL71 работает на Nokia как обычная программа `el71run`. Пока работает EL71, KaiOS остановлен: экран
Nokia и все клавиши принадлежат EL71. После выхода из EL71 KaiOS запускается сам (10–20 с). Шуточное имя
«NOKLA CF76» показывают приветствие при включении, *#06# → «About phone» и ответы AT-команд по кабелю; Java-игры,
эльфы, V_Klay и браузер по-прежнему видят EL71.

Как это устроено: `src/EMULATION.md` (коротко), `src/DESIGN.md` (подробно), `src/README-phone.md` (подробная
инструкция для разработчика).

## Что нужно

- **Nokia 2780 Flip TA-1420** с KaiOS 3.1 после джейлбрейка (например, gogogoghost/nokia-2780-flip-jailbreak-tutorial):
  root `adbd` (`adb shell id` → `uid=0`), SELinux permissive, `appscmd`, api-daemon с «удалёнными службами»
  (`/data/local/service/api-daemon/remote_services.toml`).
- ПК с Linux и `adb`. Для обмена файлами — `python3`; для режима прошивки — `socat`, `go`, `git`.
- Свободно на `/data` телефона ~160 МБ (+ размер карты памяти, если её включить).

## Установка

```
./install.sh install            # всё из phone/ -> /data/local/el71n, приложение EL71, служба El71
adb reboot                      # один раз после первой установки (api-daemon подхватывает службу El71)
```

`install` копирует раннер, образ флеша и скрипты в `/data/local/el71n`, ставит приложение **EL71** в меню
KaiOS (`appscmd`) и службу **El71** в api-daemon (`remote/El71/daemon` + строка `El71=3` в
`remote_services.toml`; копия до правки — `remote_services.toml.orig`). `/system` не трогается.
Рабочая копия флеша `phone/user.work` (все настройки и файлы EL71) кладётся, только если на телефоне её ещё нет;
повторный `install` её сохраняет (`FORCE_FLASH=1 ./install.sh install` — заменить, старая останется как
`user.work.bak`). Один раз создаётся свой случайный Bluetooth-адрес (`/data/local/el71n/BT_ADDR`).
Вместо перезагрузки можно `RESTART_API=1 ./install.sh install` (перезапуск api-daemon = перезапуск KaiOS).

Несколько устройств или Wi-Fi adb: `ADB_SERIAL=серийник ./install.sh …`, `ADB_WIFI=192.168.x.y:5555 ./install.sh …`.

**Удаление:** `./install.sh uninstall` (удаляет приложение, службу и `/data/local/el71n` вместе с флешем EL71),
затем `adb reboot`.

## Как пользоваться

- **Запуск:** меню KaiOS → **EL71** → «Запустить EL71». Через ~10 с на экране EL71. Работает без ПК и после
  перезагрузки телефона. С ПК: `./install.sh start` (`start 2` — лимит сеанса 2 ч; по умолчанию без лимита).
- **Выход:** держать **красную** клавишу (~2–3 с, как выключение настоящего EL71) или меню EL71 → «Выключить».
  Запасные пути: `./install.sh stop`; `adb shell sh /data/local/el71n/el71.sh stop`.
- **Флип = слайдер EL71:** закрыли — EL71 считает слайдер закрытым (может заблокировать клавиатуру и погасить
  экран), открыли — проснётся (разблокировка — OK дважды).
- **Клавиши:** цифры, `*`, `#`, джойстик, OK, софт-клавиши, зелёная, красная — как у EL71; «назад/C» = PLAY/PAUSE,
  громкость ± = громкость, боковая клавиша = CAMERA. «меню» = левая софт-клавиша EL71; если установлен
  (необязательный) игровой оверлей — открывает/закрывает оверлей (ниже). `EL71_MENU_KEY=music|lsoft|overlay`.
- **Внешний экран** (на крышке): часы, дата, заряд батареи Nokia, значок Bluetooth; светится ~10 с после закрытия
  флипа, будится боковой клавишей/громкостью. Выключить: `adb shell touch /data/local/el71n/NO_SUBLCD`.
- **Батарея/зарядка/вибро/часы** — от Nokia (уровень заряда, кабель, вибромотор, время Nokia + часовой пояс EL71).
- **Звук:** через динамик Nokia: мелодия включения, рингтоны, медиаплеер (MP3, AAC/M4A, WAV, AMR, звук 3GP),
  тоны клавиш, **MIDI** (синтезатор на хосте: TinySoundFont + `TimGM6mb.sf2`). **Микрофон:** диктофон EL71
  пишет AMR с микрофона Nokia (микрофон открыт только во время записи).
- **Камера:** Меню → Камера — задняя камера Nokia; снимки 1280x1024 в `0:\Pictures`, видео 176x144 в `0:\Videos`
  (на экране предпросмотр снимка/записи в неверных цветах — в файлах цвета правильные).
  Поворот: `adb shell 'echo 270 > /data/local/el71n/CAM_ROT'` (0/90/180/270).
- **Интернет:** встроенный браузер EL71 ходит в сеть через Wi-Fi/мобильные данные Nokia (Интернет → Закладки /
  «Ввести адрес», на «GPRS: Go online?» — «Да»). Работают простые http/WAP-сайты и загрузки; https — нет.
  Внимание: в «режиме прошивки» не ставьте `bt-pan-fw`, `btnet`, `menuext` — они затрут встроенный netfw.
- **Bluetooth:** стек EL71 через Bluetooth-контроллер Nokia (поиск, спаривание, приём/отправка файлов OPP).
  В KaiOS Bluetooth при этом должен быть выключен. Отключить для EL71: `adb shell EL71_BT=off sh /data/local/el71n/el71.sh start`.
- **Карта памяти 4:\:** в приложении EL71 → «Карта памяти»: включить, размер (16…2048 МБ), где лежит файл-образ
  (`/data/local/el71n`, память телефона или microSD Nokia). Образ — обычный диск MBR+FAT16 (`mtools`, раздел с 1 МиБ).
  Или сама карта **microSD Nokia** целиком («Что: … карта microSD Nokia»; FAT16/FAT32, до 2 ГБ): пока EL71 запущен,
  KaiOS её не видит, после выхода подключает обратно. Подробно — `src/README-phone.md`.
- **Файлы по «дата-кабелю» (OBEX)**, пока EL71 работает (на экране ничего подтверждать не надо, ~12–15 КБ/с):
  ```
  src/tools/el71-obex.sh ls '0:\'
  src/tools/el71-obex.sh put game.jar '0:\Java\'
  src/tools/el71-obex.sh get '0:\Pictures\img001.jpg' .
  src/tools/el71-obex.sh putdir ZBin '4:\ZBin'          # папка целиком
  src/tools/el71-obex.sh rm '0:\old.txt' | mkdir | rmtree | info
  ```
- **Режим прошивки (V_Klay / siepatcher):** приложение EL71 → «Режим прошивки». Как EL71 на кабеле в режиме
  загрузки: **зелёная** клавиша Nokia = кнопка включения EL71; программы прошивки грузят загрузчик Chaos и
  читают/пишут флеш (это и есть `user.work`, изменения видны при следующем запуске). Патчи (.vkp) ставятся и
  снимаются как на настоящем телефоне. Выход — «Назад» или красная 1 с.
  ```
  src/tools/el71-flash.sh siepatcher -read_flash -flash_file ff.bin            # фуллфлеш 64 МБ
  src/tools/el71-flash.sh siepatcher -apply_patch -patch_file patch.vkp [-dry_run]
  src/tools/el71-flash.sh siepatcher -revert_patch -patch_file patch.vkp
  src/tools/el71-flash.sh vbox                                                 # V_Klay в VirtualBox (COM1 по TCP)
  ```
  siepatcher скачивается и собирается при первом вызове (`src/tools/siepatcher/build.sh`). Код из записанных
  патчей при следующем запуске проверяется и безопасно перекодируется (привилегированные инструкции), см.
  `src/README-phone.md`.
- **Геймпад Xbox (Bluetooth LE):** `adb shell sh /data/local/el71n/el71.sh pad-pair`, на паде держать кнопку
  спаривания; дальше пад подключается сам по кнопке Xbox. Клавиши, `pad.map`, режимы — `src/README-phone.md`,
  раздел «Геймпад». Выключить: `EL71_PAD=0`.
- **Игровой оверлей (необязательно):** скопировать `phone/elf/el71ovl_ELKA.elf` в `4:\ZBin\Daemons` на карте
  памяти EL71 (нужен ElfPack; `phone/elf/el71ovl.ini` — по желанию в `4:\ZBin\etc`). Кнопка Xbox геймпада или клавиша
  «меню» Nokia открывает поверх игры меню (без оверлея «меню» — левая софт-клавиша): снимок экрана (PNG), запись видео (AVI MJPEG, красная точка во время записи), громкость. Файлы —
  `/sdcard/EL71/Screenshots` и `/sdcard/EL71/Videos` на Nokia. Подробно — `src/README-phone.md`.
- **Если что-то зависло:** `adb shell sh /data/local/el71n/el71.sh stop`; не помогло —
  `adb shell 'pkill -9 -x el71run; start vendor.hwcomposer-2-1; start b2g'`; крайний случай — `adb reboot`.
  Журналы: `/data/local/el71n/out/el71/run.log`.

## Ограничения

- Нет GSM: SIM-слот пустой, нет сети, звонков, SMS/MMS; поиск сети не заканчивается.
- Нет FM-радио и ИК-порта. Браузер — только http/WAP, без https.
- Звук в записанном видео — тишина. Полная эмуляция DSP (`/data/local/el71n/DSP_LLE`) — только для отладки
  (медленнее реального времени).
- Предпросмотр снимка/видео на экране камеры — в неверных цветах (файлы правильные).
- Патчи, меняющие функции, которые раннер подменил своей реализацией (`src/patches/hle.tsv`), не действуют.
- Все пользователи этого образа получают один и тот же IMEI/ESN (см. ниже).

## Содержимое

```
install.sh          установка/удаление/запуск с ПК (adb)
phone/              то, что ложится в /data/local/el71n на телефоне:
  el71run             раннер (статический ARM ELF)
  el71-native.bin     образ флеша EL71 sw45 (64 МБ, подготовлен tools/mkimage.py) + patches.bin, hle.tsv
  el71-native.bin.esn ключи OTP (ESN/IMEI) этого образа
  user.work(.meta)    начальная рабочая копия флеша (FFS, настройки EL71)
  el71.sh runh.sh wd.sh snd.sh sd.sh   запуск/сторож/звук/microSD на телефоне;  camgrab — кадры камеры Nokia
  TimGM6mb.sf2        General MIDI SoundFont для MIDI
  el71-svc-daemon     служба api-daemon El71 (запуск с иконки);  el71-app.zip — приложение KaiOS EL71
  gpugl               помощник GPU (Android, Adreno): GL-потоки эльфов (swilib 0x3F7), запускает runh.sh
phone/elf/          не для /data/local/el71n: эльф игрового оверлея el71ovl_ELKA.elf (+ el71ovl.ini), см. ниже
src/                исходники (см. «Сборка»)
```

## Сборка из исходников

Инструменты: `arm-linux-gnueabihf-gcc` (раннер), `qemu-arm` (тесты и запуск на ПК), `python3`;
для netfw/NOKLA — `arm-none-eabi-*`; для службы и camgrab — Rust 1.62 + NDK r21e (~5 ГБ, ставит
`src/tools/el71-svc/build.sh setup`); `npm` (JS-клиент службы); `go` (siepatcher).

```
cd src
make -C runner -j4                    # runner/el71run;  make -C runner test — тесты под qemu-arm
fw/mkemu.sh СВОЙ_ФУЛЛФЛЕШ.bin         # fw/el71-emu.bin = фуллфлеш EL71 sw45 + emu-patches.vkp
cp СТОКОВЫЙ_EL71v45.bin fw/EL71v45.bin  # стоковый sw45 (отличить свои патчи пользователя от кода Siemens)
python3 tools/mkimage.py --out-dir build   # build/el71-native.bin + patches.bin (VKP из patches/vkp.list)
tools/el71-svc/build.sh setup && tools/el71-svc/build.sh   # tools/el71-svc/dist/{daemon,el71_service.js}
tools/camgrab/build.sh                # tools/camgrab/camgrab (NDK)
tools/gpugl/build.sh                  # tools/gpugl/gpugl (NDK, как camgrab)
cmake -B elf/overlay/build -S elf/overlay -DSDK_PATH=…/sdk && cmake --build elf/overlay/build   # el71ovl_ELKA.elf
patches/nokla/build.sh ОБРАЗ_БЕЗ_NOKLA    # VKP «NOKLA CF76» (готовый: patches/nokla_EL71v45.vkp)
```

`mkimage` нужен **базовый фуллфлеш** настоящего EL71 sw45 (считать V_Klay/siepatcher) и стоковый sw45; оба не
входят в репозиторий (свой фуллфлеш содержит IMEI/ESN своего телефона — `.gitignore` не даёт его закоммитить).
ESN/IMEI своего фуллфлеша — файл `el71-native.bin.esn` (формат pmb887x-emu: `ESN="…"`, `IMEI="…"`, ключи
`BKEY/SKEY/HASH`). `mkimage.py` из этого `src/` воспроизводит образ автора бит-в-бит (md5
57baf061d05d54966c38675b18d95625); `phone/el71-native.bin` — это он же, но 95 блоков файловой системы/EEPROM
(A2380000 и A2840000…A3FFFFFF) заменены текущим состоянием флеша (`phone/user.work`, файл тот же самый).
Чтобы собрать свой `phone/`: положить `runner/el71run`, `build/el71-native.bin`, `build/patches.bin`,
`patches/hle.tsv`, свой `.esn`, скрипты `tools/phone/*.sh`, `tools/camgrab/camgrab`, `tools/el71-svc/dist/daemon`
(как `el71-svc-daemon`), zip из `tools/kaios-app/*` + `el71_service.js` (как `el71-app.zip`) и
`runner/third_party/soundfont/` SoundFont (берётся из `phone/TimGM6mb.sf2`); `user.work` создаётся раннером сам
при первом запуске, если его нет (для install.sh — скопировать `el71-native.bin` в `user.work`; `.meta` не нужна).

`netfw/` (интернет через сеть Nokia, копия bt-pan-fw) собирается только внутри дерева проекта bt-pan (Makefile
ссылается на `../../bt-pan-release`, `../../menuext`, SDK); готовый патч — `patches/netfw_EL71v45.vkp`.
`scn/` — сценарии клавиш для `tools/run-pc.sh` (прогон на ПК под qemu-arm; эталонные снимки экрана не включены).
`research/` — заметки исследования (карта памяти, инструкции, периферия, Nucleus, платформа Nokia).

## Лицензии и чужой код

- **Раннер `el71run` (`src/runner`) — GPL-2.0** (`LICENSE`). Часть моделей устройств — порты
  [pmb887x-emu](https://github.com/Azq2/pmb887x-emu) (Azq2; GPL-2.0): flash, VIC, DMAC, DIF, JBT6K71, STM, TPU,
  GPTU, CAPCOM, RTC, ADC, I2C/PMIC D1094, GPIO, keypad, SCU/EBU, USART, SIM, `include/cpu_regs.h` (дословно);
  `src/runner/src/dsplle/` — DSP Teak LLE из pmb887x-emu-web (QEMU, GPL-2.0-or-later, см. `LICENSE-NOTE` там).
  Поэтому раннер целиком распространяется на условиях GPL-2.0.
- `runner/dsprom/0801-*.bin` — дамп масочного ПЗУ DSP PMB8876 (из pmb887x-emu-web `bsp/rom/dsp/`), встроен в
  `el71run`; это код Infineon, не наш.
- [TinySoundFont](https://github.com/schellingb/TinySoundFont) (`runner/third_party/tinysoundfont`) — MIT.
- [BearSSL](https://bearssl.org/) 0.6, часть файлов без изменений (`runner/third_party/bearssl`) — MIT
  (SHA-256, AEAD, X25519, P-256 для сервисов раннера и спаривания геймпада).
- `TimGM6mb.sf2` (Tim Brechbill, David Bolton; пакет Debian timgm6mb-soundfont) — GPL-2
  (`runner/third_party/soundfont/`).
- opencore-amrnb 0.1.6 (`runner/third_party/opencore-amrnb`) — Apache-2.0 (`LICENSE` там).
  Замечание: FSF считает Apache-2.0 несовместимой с GPL**v2-only** (совместима с GPLv3). Файлы pmb887x-emu
  не указывают «or later», поэтому если это важно — либо собирать раннер без AMR (кодек нужен только для
  диктофона/AMR-плеера), либо получить у авторов pmb887x-emu разрешение на GPL-2.0-or-later и распространять
  сборку под GPLv3.
- Служба El71 (`src/tools/el71-svc`) собирается внутри [kaiostech/api-daemon](https://github.com/kaiostech/api-daemon)
  (Apache-2.0) и линкуется с его крейтами; бинарь `phone/el71-svc-daemon` — производная от api-daemon.
- siepatcher ([siemens-mobile-hacks/siepatcher](https://github.com/siemens-mobile-hacks/siepatcher), в апстриме
  нет файла лицензии) и goserial (kibab/goserial) **не включены**: `src/tools/siepatcher/build.sh` скачивает их
  и накладывает наш маленький патч `emulator-boot.patch`.
- Остальное (`runner` кроме перечисленного, `tools/` (вкл. `gpugl`), `elf/overlay`, `patches/`, `netfw/`, `scn/`, `kaios-app`, скрипты) — наша
  работа, распространяется на условиях GPL-2.0, как раннер.
- **Прошивка.** `phone/el71-native.bin` и `phone/user.work` — это прошивка BenQ-Siemens EL71 sw45 (© Siemens /
  BenQ Mobile) с изменениями (патчи раннера, netfw, NOKLA CF76) и файловой системой телефона. Прав на неё у этого
  проекта нет; она выложена «как есть», как это принято в сообществе Siemens-моддинга. Образ, `user.work` и
  `el71-native.bin.esn` содержат **IMEI и ESN настоящего EL71 автора** (так же, как любой фуллфлеш). Сотовой
  связи у NOKLA CF76 нет, но не используйте этот IMEI в настоящем GSM-телефоне.
- `src/fw/functions.tsv` — таблица имён функций прошивки (результат разбора), `src/fw/emu-patches.vkp` — патчи
  для работы без радиочасти.
