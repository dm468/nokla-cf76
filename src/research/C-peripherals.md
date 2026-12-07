# C. Инвентаризация периферии EL71 (sw45, PMB8876) для el71-native

Дата: 2026-12-06. Источники: `pmb887x-emu` (локальное дерево `siemens/pmb887x-emu`, далее **emu**;
новое дерево веб-форка `builds/pmb887x-emu-web/qemu`, далее **web**), board
`bsp/lib/data/board/siemens-el71.toml` + `include/siemens-sg2-elka.toml`, `qemu/hw/arm/pmb887x/gen/cpu_regs.h`,
`gen/cpu_modules.c`, декомпиляция `fwsrc/decomp3/raw/*.c`, `fwsrc/fw/{names,nucleus}.tsv`, заметки
`ghidra-el71/{boot-chain,cpu-clock,eeprom-map,el71-emulator}.txt`, дамп `flashes/EL71v45.bin`.

Метки: **[V]** = проверено в этой сессии (дизасм/декомпиляция/байты дампа), **[I]** = вывод/предположение,
**[E]** = взято из модели emu (как её написал автор эмулятора, не сверено с железом).

Как считались обращения: Ghidra почти никогда не показывает базу MMIO литералом (драйверы держат базу в
регистре), поэтому (а) просканированы выровненные 32-битные литералы `F0000000..F8FFFFFF` в коде
A0000000-A1A00000 (`scratch`-скрипт, только в памяти, numpy memmap — один экземпляр флеша), (б) найдены все
регистрации прерываний через `FUN_a05485e0` (см. §2), (в) статическая таблица MMU A0840924/A0840AF0.

---

## 0. Главное (TL;DR)

* **Тик Nucleus = TPU_INT0, IRQ 119 (0x77)**, тип 3 в таблице диспетчера → встроенный `TMT_Timer_Interrupt`
  (A12DD7F8 → A12DDC80, инкремент `TMD_System_Clock` @A8E2A574). Период = `TPU_OVERFLOW`+1 = 10000 тиков TPU
  при fTPU = fSYS(52 МГц)/RMC(1)·K/L(1/4)/6 = 2.1667 МГц → **4.615 мс = кадр GSM TDMA, ≈216.7 Гц** [V код /
  I частота: fSYS=52 МГц из cpu-clock.txt, формула из tpu.c]. Настройка: `FUN_a07fe55c` (A07FE55C).
  Это НЕ STM и НЕ GPTU (в cpu-clock.txt сказано «OS timers (STM on FPI2)» — для тика Nucleus это неверно;
  STM — свободный счётчик для задержек/времени).
* **IRQ-контроллер**: VIC F2800000. Ассемблерный IRQ-вход (копия A12DD5B8.. в 0x00000000, вектор IRQ = 0x1C8 =
  A12DD780) читает `VIC_IRQ_CURRENT` (F280001C), берёт тип из байтовой таблицы **0x00002E38[irq]** и обработчик из
  **0x00002ED8[irq]** (по 160 линий), подтверждает `VIC_IRQ_ACK` (запись 1 в F2800014). [V]
* **LCD**: панель Toshiba **JBT6K71** (device code 0x7114, ILI932x-подобные 16-бит регистры) на **DIF**
  (F7100000, 8-битная 8080-шина CS1/CD/WR/RD), пиксели идут **DMA (DMAC, AHB2 req 4) из RAM-буфера в TX-FIFO DIF**
  (строки драйвера "PerDIF_Semaphore", "Setup DMA failed", "DMA phys. address failed" в A0609xxx-A060Bxxx). Буфер
  экрана MMI: **`RamScreenBuffer` = 0xA8DA8080, 240×320 RGB565 (153 600 байт)** — [V по шаблону SDK
  `patterns.toml` [0E0] ELKA (совпадение в A08DC424) и `el71v45-ghidra-symbols.txt`; I: что именно его
  DMA гонит в панель — не проверено запуском]. В `EL71.json` стоит 0xA8DF3130 — это, видимо, другая
  переменная (рядом `Ram_LCD_Overlay_Layer` A8DF3144), не верить. Поворот в board.toml: rotation=180.
* **Клавиатура**: KEYPAD F4D00000; IRQ **108** (INT0, нажатие, ISR A0518044) и **111** (INT3, отпускание, ISR A0517F30);
  ISR читает матрицу `PORT0..2` (F4D00018/1C/20, active-low, 4 выхода × 8 входов на порт) и будит HISR. [V]
* **Прочие таймеры ОС**: STM (F4B00000, 1 МГц свободный счётчик, без IRQ), GPTU1 (IRQ 100-102, «аппаратные
  таймеры TM» в A00A3xxx, единицы мкс×26), GPTU0 (IRQ 92/93), CAPCOM0/1 (IRQ 72,73,82,83 — 16 таймер-слотов). [V]
* Нижняя память **0x00000000-0x00018000** (зеркало внутренней SRAM 96 КБ @0x00800000) используется: векторы,
  таблицы IRQ (0x2E38/0x2ED8), стеки (0x82B48, 0x83248…), TT MMU (0x8C000). На Nokia `vm.mmap_min_addr=32768` →
  нужно `sysctl vm.mmap_min_addr=0` (root есть) или патчить адреса. [V адреса / I решение]

---

## 1. Карта памяти, которую строит сама прошивка (таблица MMU) [V]

`FUN_a05467a4` строит TT (0x0008C000) из двух статических таблиц по 5 слов (virt, phys, size, flag, attr).

Память (A0840924..):

| virt | phys | size | attr | что |
|---|---|---|---|---|
| 00000000 | 00000000 | 0x2000 | 00 | низ SRAM (векторы; attr 0) |
| 00002000 | 00002000 | 0x2000 | C0 | таблицы IRQ 0x2E38/0x2ED8 |
| 00080000 | 00080000 | 0x1000 | C0 | SRAM |
| 00081000 | 00081000 | 0x9000 | F0 | SRAM (стеки исключений 0x82Axx-0x83Axx) |
| 0008A000 | 0008A000 | 0x2000 | 30 | SRAM |
| 0008C000 | 0008C000 | 0xC000 | 40 | SRAM (TT MMU) |
| 00400000 | 00400000 | 1 MB | 30 | BROM |
| A0000000 | A0000000 | 64 MB | 30 | NOR, кэшируемый (XIP) |
| B0000000 | A0000000 | 64 MB | C0 | NOR, некэшируемый алиас (драйвер флеша читает через B…) |
| A8000000 | A8000000 | 0x17000 | F0 | SDRAM |
| A8D80000 | A8D80000 | 0x227000 | F0 | SDRAM (тут RamScreenBuffer, Nucleus TMD_* A8E2A5xx) |
| A8FA7000 | — | 0x9000 | 30 | SDRAM (код драйвера флеша в RAM, копия A12F1CEC) |
| A8FB0000 | — | 0x50000 | B0 | SDRAM |
| A9000000..A9003FFF | | 4×4 KB | C0/E0/F0 | |
| AC000000 | AC000000 | 24 MB | F0 | «AD-bank» куча (0xAD000000 в el71-emulator.txt) — [I] окно EBU/SDRAM, уточнить ADDRSEL в прогоне emu |
| C0000000 | C0000000 | 1 MB | C0 | ? |

(Записи A8000000 и A8D80000 частичные — остальное SDRAM 16 МБ доступно через собственное MMU прошивки.)

IO (A0840AF0..): по 1 МБ, virt=phys:
F0000000 EBU, F1000000 USART0, F1100000 SSC, F1300000 SIM, F1800000 USART1, F2200000 USB, F2800000 VIC,
F3000000 DMAC, **F3300000 (нет модели)**, F4000000 CAPCOM0, F4100000 CAPCOM1, F4300000 GPIO/PCL, F4400000 SCU,
F4500000 CGU, F4600000 SCCU, F4700000 RTC, F4900000 GPTU0, F4A00000 GPTU1, F4B00000 STM, F4C00000 ADC,
F4D00000 KEYPAD, F6000000 DSP, F6200000 GPRSCU, F6300000 AFC, F6400000 TPU, F7000000 CIF, F7100000 DIF,
**F7200000 (нет модели)**, F7300000 MMCI(+MCI F7301000), **F7400000 (нет модели)**, F7500000 USIF, F7600000 I2C,
F8000000 MMICIF (16 МБ), F9000000/FA000000/FB000000 (по 16 МБ, нет модели).

Для host-слоя: всё IO — это 0xF0000000-0xFBFFFFFF, т.е. **выше user-space Linux (VMSPLIT_3G, ~0xBF000000)** —
отобразить mmap'ом туда нельзя; любое обращение к F… даст SIGSEGV. Варианты: ловить SIGSEGV и
декодировать инструкцию (ldr/str/ldm/strh/ldrb… ARM+Thumb) — «trap-and-emulate», или статически
перенаправить литералы баз F… в доступное окно (например 0x7F000000 + (addr-0xF0000000)) и защитить это
окно PROT_NONE для перехвата. [I] Важно: кроме литералов баз (см. счётчики ниже) есть и литералы
`база+смещение` (напр. F280001C, F49000F8), и вычисляемые адреса.

---

## 2. Как прошивка регистрирует прерывания [V]

`FUN_a05485e0(irq, {u8 type, u8 prio, ..., u32 handler}, old*)`:
`0x2ED8[irq] = handler`, `0x2E38[irq] = type`, `*(F2800030 + irq*4) = prio (биты 0-3) | (type==0 ? 0x100 : 0)`.
Таблица переходов IRQ-входа (A12DD7A4): тип 0 → вечный цикл (не IRQ; бит 0x100 = FIQ [I]), тип 1 → прямой
вызов обработчика, тип 2 → обёртка Nucleus (TCT_Interrupt_Context_Save A00A2F18 / handler / ACK / Restore
A00A302C), **тип 3 → TMT_Timer_Interrupt (тик ОС)**. FIQ-вход (0xE0 = A12DD698) читает F2800018
(`VIC_FIQ_CURRENT`), берёт обработчик из той же 0x2ED8 и пишет 1 в F2800008.
Nucleus `NU_Register_LISR` (A009C920) принимает только векторы <0x17 — реальная диспетчеризация своя.

Статически найденные регистрации (вызовы FUN_a05485e0 в decomp3):

| IRQ | имя (cpu_regs.h) | где регистрируется | тип/prio |
|---|---|---|---|
| 4,6,7,9,10,11 | USART0 TX/RX/ERR/ABDET/ABSTART/TMO | A0534504, A0533F1C, A0534A58… | 2/— |
| 22,23,24 | SIM ERR/IN/OK | A06297D4 | 2/5 |
| 25 | USB | A053B2D8, A053B76C, A053BAA8 | 2/14 |
| 26,28,29,31,32,33 | USART1 * | A05347C0…A0534FAC | 2/— |
| 35 | DMAC_ERR | A04D0094 | 2/9 |
| 36-43 | DMAC CH0-7 | A04D0094 (цикл 0x24..0x2B) | 2/8 |
| 46 | RTC | A057B62C | 2/2 |
| 48-55 | SCU EXTI0-7 | A0548138/A0548330/A0548394 (динамически, напр. VSYNC LCD "VS_IR") | 2/1 |
| 56 | SCU_PM_INT | A04FA29C | 2/3 |
| 57-60 | SCU_DSP0-3 | A098571C (через thunk A0C1B0A4) | 2/10 |
| 64 | SCCU_WAKE | A054EB94 | |
| 65 | CGU | A054E3A0 | |
| 70 | ADC_INT0 | A01ACB88 | |
| 72,73 / 82,83 | CAPCOM0 T0/T1, CAPCOM1 T0/T1 | A054CF90 (16 слотов по 0x18) | 2/1 |
| 92,93 | GPTU0 SRC7/SRC6 | A04D771C | 2/14 |
| 100,101,102 | GPTU1 SRC7/6/5 (T0/T1/T2) | A00A3940/A00A3B80 (сервис «TM») | 1 или 2 |
| 108, 111 | KEYPAD INT0 (press), INT3 (release) | A0518158 | 2/2 |
| 114 | TPU_INT_GP1 | A06F1ED0 | 2/8 |
| **119** | **TPU_INT0 — тик Nucleus** | **A07FE55C** (+A07FE67C перерегистрация) | **3/8** |
| 120 | TPU_INT1 | A0623404/A06234E4/A0623560 | 2/8 |
| 138,139,140 | CIF (камера) | A0602FDC | 2/8 |
| 148 | MCI (SD) | A04E16C8 | 2/1 |
| 155-158 | I2C SINGLE/BURST/ERROR/PROTOCOL | A057A8E4 | 2/6 |

DIF IRQ 134-137 статически не регистрируются (конец передачи кадра узнаётся по DMA CH IRQ) [I].

---

## 3. Блоки: что это, модель в emu, что нужно прошивке, класс

Классы: **1** = эмулировать честно (на уровне регистров), иначе не загрузится; **2** = заглушка (регистровый
файл/константы); **3** = высокоуровневая замена (framebuffer, evdev, файл, ALSA, gsmnet).
«lit» = число выровненных 32-бит литералов в пределах базы..база+0xFFF в коде (база + часто используемые
смещения). Строки моделей: emu / web.

| Блок | База | IRQ | Модель (строк emu / web) | lit | Нужно прошивке | Класс |
|---|---|---|---|---|---|---|
| EBU | F0000000 | — | ebu.c 417 | 700* | ADDRSEL0-6 (F0000080..B0), BUSCON (F0000100..130, F0000160/170) пишутся в bootcore/OS reset и драйвером флеша (A12E0C20). *много шума | 2 (запись-игнор, чтение = записанное) |
| NOR flash (через EBU CS0) | A0000000/B0000000 | — | flash.c 1305 / web hw/block/cfi-flash/{cfi-flash 854,intel 1023,parts 165} | — | ST M18 0x0020/0x8819 (64 МБ, 128 КБ блоки, MLC object/control mode), команды 0x90/0x98 (ID/CFI), 0x70 статус, 0x40/0x41/0x10 program, 0xE8/0xE9 buffered, 0x20 erase, **0x24/0x44/0x64 EFA**, 0x60 lock, 0xC0 OTP/protection; OTP0 @0x80 (0x12 слов), OTP1 @0x89 (0x102). Драйвер флеша работает из RAM A8FA7000 (копия A12F1CEC, 0x83A0 байт), асинхронные «движки» на чип; очередь A07FF42C program / A07FF434 erase (eeprom-map.txt §8) | 3: флеш = mmap файла (RO, MAP_PRIVATE или shared), записи — либо trap CFI-команд в SIGSEGV-обработчике (порт intel.c), либо высокоуровневый хук A07FF42C/A07FF434 → pwrite в файл. OTP/ESN — константы (IMEI/ESN как в fwsrc/emu: `--siemens-esn/imei`) |
| USART0 | F1000000 | 4-11 | usart.c 999 | 33 | разъём (AT-команды, трасса), детект кабеля (gpio AC_RX/AC_RTS=1) | 2 (+опц. pty для AT/трассы) |
| SSC | F1100000 | 12-15 | ssc.c 567 (+ssc/lcd_* для других телефонов) | 5 | на EL71 LCD не на SSC; мало обращений | 2 |
| SIM | F1300000 | 22-24 | sim.c 761 + sim/*.c ~1340 | 12 | ISO7816 через SIM-модуль | 3: «нет SIM» или vsim gsmnet (там же A8D9B2BC и т.п.) |
| USART1 | F1800000 | 26-33 | usart.c | 27 | BT (BT_RX/TX/RTS/CTS по gpio-алиасам) | 2 (BT выкл.) |
| USB | F2200000 | 25 | usb.c 177 | 9 | USB device (usb-stack.txt) | 2 (кабель не подключён) |
| **VIC** | F2800000 | — | vic.c 375 / 394 | 11 | IRQ_CURRENT +1C, IRQ_ACK +14, FIQ_CURRENT +18, +08, CON0..(+30+4·n) приоритет/маска; приоритетная маскировка (IRQ_CON MASK_PRIORITY) | **1** (простая: pending-битмап + приоритеты; ~200 строк C) |
| **DMAC** | F3000000 | 35-43 | dmac.c 1064 / 1651 (+dmac.h) | 17 | PL080-подобный, 8 каналов: DIF TX (AHB2 req 4), DIF RX 5, MCI 13/6, I2C 9, USIF 10/5, USART1, SSC, SIM; IRQ по TC | **1** (упрощённо: при Enable канала синхронно выполнить копию в «устройство», выставить TC + IRQ) |
| ? | F3300000 | — | нет (unknown → 0) | 0 | смаплено MMU, литералов нет | 2 (нули) |
| CAPCOM0/1 | F4000000/F4100000 | 72,73 / 82,83 | capcom.c 489 / 787 | 19/22 | T0/T1 как таймер-сервис (16 слотов, A054CF90), регистры +14/+18, +D8..+F4 (SRC); ШИМ (подсветка/вибро? [I]) | **1** для T0/T1 (таймеры), ШИМ-выходы — 2 |
| GPIO (PCL) | F4300000 | (через SCU EXTI) | gpio.c 313 + board/gpio.c 280 | 45 | регистр на пин (+0x20+4·n): входы HW_DET_MOB_TYPE1..4 = 0,0,0,1 (HWID 407), HW_DET_BLUETOOTH 0, BAND_SEL 0, **слайдер OPEN_CLOSE_SW2 (=DIF_HD) = 1**, MMC_CD (FCDP_RB), AC_RX/AC_RTS=1 | 1-лайт (регистровый файл + таблица входов из board.toml) |
| SCU | F4400000 | 48-63 | scu.c 723 / 740 | 42 | watchdog (F4400048 ← 0x100 в boot), EXTI0-7 (SRC +B8..+D8), PM_INT, DSP IRQ0-3, сброс/ID чипа (cpu_uid), ROM-mirror | 2 с поведением (EXTI SRC, WDT игнор, reset → exit) |
| CGU (PLL) | F4500000 | 65 | pll.c 434 / cgu.c 548 | 9 | OSC=0x30000 (PLL 104 МГц), CON0/1/2, уровни 52/104/208 (A054E734, cpu-clock.txt), ждёт lock | 2 (вернуть «захвачено», хранить записи) |
| SCCU | F4600000 | 63,64 | sccu.c 436 | 6 | сон/пробуждение ядра в idle | 2/3: «sleep» = ждать сигнал (futex/ppoll) до следующего IRQ |
| RTC | F4700000 | 46 | rtc.c 419 / 418 | 6 | часы 32 кГц, будильник IRQ 46 (A057B62C) | 1-лайт: от host `clock_gettime(CLOCK_REALTIME)` + timerfd для будильника |
| GPTU0 | F4900000 | 92-99 | gptu.c 1324 / 1541 | 6 | SRC7/SRC6 (F49000FC/F8), сервис A04D771C/A04D7AAC (prio 14) | **1** (только используемые режимы T0/T1 overflow→SRC) |
| GPTU1 | F4A00000 | 100-107 | gptu.c | 7 | «TM»-таймеры ядра A00A3xxx: T0 (T0DCBA/T0RDCBA +34/+3C), T1 (+44/+4C), T2 (+54), RUN +60, SRC5-7 (+F4/F8/FC ← 0x5000); единицы мкс·26 (26 МГц). Пользователи: FFS 1 мс (A04F572C «FmActiveTimer»), A06F0C60, A07845A8 | **1** (one-shot/periodic по timerfd) |
| **STM** | F4B00000 | нет | stm.c 215 / 254 | 4 | CLC ← 0x001A1A14 (RMC=0x1A → 26 МГц/26 = **1 МГц**), TIM0 (+10) младшие 32 бита, CAP (+2C) старшие; A12DFE74 = 64-бит время, A12DFEB8 = busy-wait | **1**, тривиально: `clock_gettime(MONOTONIC)` в мкс |
| ADC | F4C00000 | 70,71 | adc.c 397 | 11 | батарея/температура/аксессуары; board [analog] M_0=9300 Ом, M_1 делитель 3.7 В, M_7, M_9 | 2/3: константы «батарея 3.7 В, 25 °C, нет аксессуара» (иначе выключится по разряду) |
| **KEYPAD** | F4D00000 | 108-111 | keypad.c 288 / 282 | 3 | CON (+10) ← 0x101; PORT0..2 (+18/+1C/+20); SRC INT0 (+F0, нажатие), INT1 (+F4 повтор, выкл.), INT2, INT3 (+FC, отпускание); 0x1000 = SRE, 0x4000 = CLRR | 3 (evdev) поверх тонкой регистровой модели (см. §5) |
| DSP (Teak) | F6000000 | через SCU 57-60 | dsp.c 1583 + dsp/*.c ~12 000 (+tcg 4925) / web 760 + teakra | 3 | общая RAM ARM↔DSP, загрузка DSP-кода, L1 GSM, аудио-кодеки | 3: заглушка «DSP есть, сети нет» или виртуальный L1 (gsm-virtual-l1.txt, gsmnet). Аудио — отдельный хук Obs/AuMa |
| GPRSCU | F6200000 | 121,122 | gprscu.c 301 | 6 | шифрование GPRS | 2 |
| AFC | F6300000 | — | afc.c 122 | 4 | подстройка частоты | 2 |
| **TPU** | F6400000 | 113-120 | tpu.c 930 + tpu2.c 517 / 1347 | 24 | CLC +00 ←0x100, OVERFLOW +20 ←0x270F, INT0 +24 ←0, INT1 +28 ←0x7530, OFFSET +2C, EAPT/EAPB/TGER +3C/+40/+44, PARAM +5C ←3 (TINI), GSMCLK1/2/3 +68/6C/70 ←1/4/2, SRC0 +F8 (|=SRE), RAM F6401000-F6401800 (события RF/GSM) | **1** для счётчика + INT0/INT1 (тик ОС!), GSM-события — 2 |
| CIF | F7000000 | 138-140 | только регистры в cpu_meta (unknown) | 20 | камера | 2 |
| **DIF** | F7100000 | 134-137 | dif_v2.c 1448 / 2341 + LCD: ssc/lcd_jbt6k71.c 200 + lcd_common.c 633 (emu) / hw/lcd/lcd.c 787 (web) | 6 | CLC, RUNCTRL, CON, CSREG (BSCONF 1x8/2x8…), LCDTIM1/2, TX/RX FIFO (CFG/TPS_CTRL/TXFFS_STAT), RIS/IMSC; драйвер «PerDIF» A0608C18..A060B8xx, DIF+0xC4/+0xCC; display-драйвер с таблицей типов дисплеев (0x68 байт на дисплей, A060B658 = диспетчер "update") | 3 (fb), но см. §4 — либо тонкий DIF+JBT6K71, либо хук выше |
| ? | F7200000 | — | нет | 5 | +0x14, +0x400 | 2 |
| MMCI / MCI | F7300000 / F7301000 | 148 | mmci.c 139 (обёртка CLC) / web mci.c 1286 (PL180 + qemu sd) | 3 / 44 | SD-карта (4:\), 1-бит, 12 МГц (sd-card-speed.txt), DMA 13/6 | 3: «карты нет» (MMC_CD) на старте; позже — блочное устройство-файл (порт web mci.c) или подмена на уровне FS-драйвера (cepid 0x4100) |
| ? | F7400000 | — | нет | 4 | +F80, +FC4 | 2 |
| USIF | F7500000 | — | usif.c 221 | 2 | BT HCI транспорт | 2 |
| **I2C** | F7600000 | 155-158 | i2c_v2.c 931 / 1029 + i2c/d1094xx.c 216 (+gen/peripheral/D1094XX.h 327) | 10 | мастер I2C, **PMIC Dialog D1094xx @0x31, revision 0xED** (питание, зарядка, подсветка, звонок/усилители, кнопка питания [I]); драйвер PASIC_* A04FC06C..A04FD51C (EL71_errors.json: PASIC_ReadReg A04FCF44, PASIC_PowerOff A04FD51C) | 1 для протокола I2C v2 (single/burst, IRQ), PMIC — 3 (регистровая модель d1094xx с константами + хук PowerOff→exit) |
| MMICIF | F8000000 | — | mmicif.c 422 | 554* | внешний мультимедиа-чип (на CX75 — Epson); на EL71 к нему ничего не подключено в board.toml (*литералы F8… — в основном шум RGB-масок) | 2 |
| ? | F9/FA/FB000000 | — | нет | — | по 16 МБ в MMU | 2 |
| TCM (CP15) | — | — | tcm.c 154 | — | ITCM/DTCM через CP15 | вне MMIO: CP15 mcr/mrc → SIGILL-trap/патч |

---

## 4. Как картинка попадает на панель [V код / I детали]

1. MMI рисует слои (`LCDLAYER`, `Ram_Layer_Base_Ptr` A8E6A7B8, `Ram_LCD_Overlay_Layer` A8DF3144,
   `LCDLAYER_Redraw` A0954060, `UpdateDisplayByLayerPtr` A095679C, `MMI_CanvasBuffer_FlushV` A05C5A95) и
   сводит их в экранный буфер **`RamScreenBuffer` = 0xA8DA8080**, RGB565, 240×320 (= 0x25800 байт,
   до A8DCD880) — SDK: «Pointer to the current LCD buffer… RGB565 screen buffer» (gui.h, SWI 0x80E0).
2. Display-драйвер (диспетчер A060B658 по типу дисплея, строки "wrong display type - init/ReInit/Off/
   Contrast/Partial Mode/Idle Mode/TempCorr/ID") через DIF шлёт панели команды (индекс регистра + 16-бит
   значение) — окно GRAM (H/V RAM START/END, RAM ADDRESS), ENTRY_MODE, затем команду GRAM_DATA (0x22).
3. Сами пиксели передаёт **DMAC в TX-FIFO DIF** (`FUN_a060a67c`: "DMA phys. address failed", кусками до
   0xFF0 слов; DIF DMA = AHB2 TX req 4 / RX 5 по `gen/cpu_modules.c`). VSYNC панели ("VS_IR … set LISR /
   set edge") — через GPIO+SCU EXTI.
4. JBT6K71: 8-битная шина, 2 байта на 16-бит слово, формат по ENTRY_MODE (TRI/DFM): RGB565 по умолчанию,
   режимы RGB666 возможны; должен отвечать device code **0x7114** на чтение OSCILLATION (иначе "wrong
   display type").

Варианты для el71-native:
* **А (проще, рекомендуется для старта)**: не эмулировать DIF/JBT6K71 вообще, а хукнуть место, где
  драйвер запускает передачу (функция «update» дисплея / DMA-setup в A060A67C или выше —
  `UpdateDisplayByLayerPtr`), и копировать `RamScreenBuffer` (или переданный прямоугольник) в
  `/dev/graphics/fb0` с поворотом 180° и конверсией RGB565→формат fb0; сразу сообщить «DMA done» (TC IRQ).
  Риск: драйвер при init читает ID панели через DIF RX — нужна заглушка DIF RX, отдающая 0x7114 [I].
* **Б (точнее)**: тонкая модель DIF (регистровый файл + TX FIFO) + DMAC-канал → декодер команд JBT6K71
  (≈200 строк из lcd_jbt6k71.c + оконная логика из lcd_common.c ≈600) → своя GRAM 240×320 → fb0.
  Это ловит частичные обновления и поворот, но тянет логику DIF (CSREG/BSCONF, CD-пин).

---

## 5. Клавиатура [V]

* Init `FUN_a0518158`: `KEYPAD_CON` (+0x10) = 0x101; IRQ 108 (INT0_SRC +0xF0, нажатие) → `FUN_a0518044`,
  IRQ 111 (INT3_SRC +0xFC, отпускание) → `FUN_a0517F30`; оба SRC: SRE (0x1000) + CLRR (0x4000); INT1/INT2
  (+0xF4/+0xF8, автоповтор) выключены (сброс бита 0x1000).
* ISR: снимает SRE с INT0/INT3, копирует `PORT0/1/2` (F4D00018/1C/20) в RAM-структуру A8E0A940+8/+C/+10,
  будит HISR (`FUN_a009b2d8`), ставит CLRR.
* Кодировка матрицы (keypad.c): порт = OUT/4, байт = OUT%4, бит = IN; **active-low** (нажатая клавиша = 0).
  Раскладка EL71 (siemens-sg2-elka.toml `[keyboard]`, [OUT, IN]): NAV_UP [0,3], RIGHT [1,3], CENTER [2,3],
  LEFT [3,3], DOWN [4,3]; SEND [0,6], MUSIC [1,6], PLAY_PAUSE [2,6], SOFT_LEFT [3,6], SOFT_RIGHT [4,6];
  1/2/3 = [1,0..2], 4/5/6 = [2,0..2], 7/8/9 = [3,0..2], */0/# = [4,0..2]; END_CALL / CAMERA / PTT / VOL_UP /
  VOL_DOWN = OUT 0..4 «со всеми входами» ([x, 0..8] — целая строка; KP_IN5 = KP_OUT6). Слайдер — не клавиша,
  а GPIO OPEN_CLOSE_SW2 (=DIF_HD), EXTI.
* Для host: evdev Nokia (`/dev/input/event*`) → таблица → обновить PORTx → поднять SRR у INT0/INT3 → IRQ 108/111.

---

## 6. Таймеры и тик ОС — детали [V]

* Тик: `FUN_a07fe55c`: регистрирует IRQ 0x77 тип 3 prio 8; TPU CLC=0x100, GSMCLK1=1, GSMCLK2=4, GSMCLK3=2
  (INIT), очищает TPU RAM F6401800 (0x200 слов), события в F6401000+0x800.., EAPT=6, EAPB=0, TGER=0x80000000,
  **OVERFLOW = 0x270F**, OFFSET=0, SRC0 |= 0x4000, **INT0 = 0**, INT1 = 0x7530, PARAM = 3.
  IRQ-вход: тип 3 → A12DD7F8: ACK VIC, переход в A12DDC80 = `TMT_Timer_Interrupt`: `TMD_System_Clock`
  (A8E2A574)++, декремент `TMD_Timer` (A8E2A57C)/time-slice (A8E2A584), установка `TMD_Timer_State`
  (A8E2A580)=2 и активация HISR таймеров (A8E2A590). `NU_Set_Clock` A00A3200 / `GetSessionAge` A00A320C
  читают ту же A8E2A574.
* Для host: periodic timerfd 4.615 мс (1000000·120/26 нс = 4 615 384 нс) → IRQ 119. L1 GSM может
  перепрограммировать TPU (OFFSET/CORRECTION) — при «нет сети» достаточно периодики [I].
* GPTU1-сервис («TM», A00A3804 init, A00A3940 create, A00A3B80 modify, A00A3A98 delete, A00A37A4 ISR для
  IRQ 100/101/102): handle = 0x544D0000 | (gen<<3) | ch; период мкс·0x1A при 26 МГц; T0/T1 — 32-бит
  обратный счёт (T0DCBA/T1DCBA), T2 — +0x54. Используется FFS (1 мс, периодический), A06F0C60, A07845A8.
* STM: 1 МГц, 56/64 бит; читается без IRQ (A12DFE74/A12DFEB8 в коде драйвера флеша и задержках).

---

## 7. Повторное использование кода pmb887x-emu

* Лицензия: `pmb887x-emu/LICENSE` = GPL-2.0; `qemu/` — форк QEMU (GPL-2.0-or-later), файлы
  `hw/arm/pmb887x/*.c` без собственных заголовков → наследуют GPL QEMU; `bsp/` = MIT. Перенос кода в
  el71-native делает host-слой GPL-2.0 (для личного проекта нормально). Генерированные `gen/cpu_regs.h`
  (7592 строк, имена/смещения/биты всех регистров) и `gen/flash-info.c` (CFI-таблицы 0020:8819) —
  **берутся как есть**, это чистые #define/таблицы без QEMU API.
* Сцепка с QEMU у моделей: QOM (`SysBusDevice`, `OBJECT_CHECK`, `DeviceClass`, properties), `MemoryRegionOps`
  (read/write(opaque, haddr, size) — это ровно интерфейс, нужный SIGSEGV-диспетчеру), `qemu_irq`/
  `qemu_set_irq`, `QEMUTimer`/`qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)`, `Chardev`, `I2CSlave`, `clock_update_hz`,
  `IO_DUMP_*`/`DPRINTF` (regs_dump.c, trace), общие хелперы `mod.c` (CLC/SRC-регистры, 283 строки).
  Порт = заменить 5-6 примитивов шимом (~150 строк): irq → бит в нашем VIC, timer → timerfd/список дедлайнов,
  clock → CLOCK_MONOTONIC, memory → прямые указатели.
* Хорошо портируемые (логика компактна, QEMU-зависимость поверхностная): **vic.c (375)**, **stm.c (215)**,
  **keypad.c (288)**, mod.c, **rtc.c (419)**, **pll.c/cgu.c** (только расчёт частот), **i2c/d1094xx.c (216)**,
  **ssc/lcd_jbt6k71.c (200) + lcd_common.c** (декодер команд/окна GRAM), tpu.c (счётчик+INT0/INT1 часть,
  ~300 из 930).
* Средне: gptu.c (1324; много режимов — взять только T0/T1/T2 periodic/one-shot, `gptu_t01_*` из web),
  capcom.c (489), i2c_v2.c (931), dmac.c (1064; в web 1651 с fast-path'ами — брать локальную версию),
  usart.c (999), web mci.c (1286, тянет qemu sd-card → заменить своим SD-эмулятором или FS-хуком).
* Не переносить: dif_v2.c (1448/2341, завязан на таймеры шины, lazy/fed-пути под vcpu-timers), dsp.c +
  dsp/* (Teak-эмулятор с TCG, ~15 000 строк — противоречит идее «не эмулятор»), flash.c целиком (можно взять
  командную машину intel.c из web как справочник), sim/* (лучше vsim gsmnet), board/* (QOM-сборка).

---

## 8. Что прошивке нужно «чтобы дойти до MMI» (минимальный набор) [I, по опыту emu]

1. VIC + диспетчер (честно), TPU-тик IRQ 119, STM, GPTU0/GPTU1/CAPCOM таймеры, RTC.
2. CGU/SCU/SCCU/EBU как регистровые файлы с правильными «готов/lock» битами; WDT игнор.
3. Флеш: чтение через mmap (A0000000 и алиас B0000000), CFI ID/статус для драйвера флеша, запись FFS/EEPROM
   (EEFULL A3F40000/A3F80000, EELITE A0040000 — в стоковом дампе стёрты, см. eeprom-map.txt) → файл.
   ESN/IMEI проверка (SExit 0x202, A0D5D514) — нужны правильные OTP/ESN (как в fwsrc/emu README).
4. I2C + PMIC D1094xx (rev 0xED) с разумными ответами; ADC с «живой» батареей.
5. DMAC (минимум: DIF TX и MCI), DIF/LCD (или хук §4), KEYPAD, GPIO-входы (HWID 407, слайдер=1, нет карты).
6. DSP/L1: в emu L1 ловил SExit "l1bbc" (A0984E2E) из-за таймингов TDMA — emu-patches.vkp его обходит; в
   native без DSP понадобится тот же патч + заглушка L1 («нет сети»), либо gsmnet.
7. Известные стоп-точки: SExit A04D319C (r0 = код, `ghidra-el71/sexit.txt`), холостой цикл PC 0x00400190 (BROM).

---

## 9. Открытые вопросы

* AC000000-AD800000 (24 МБ, MMU F0): физический смысл (зеркало SDRAM через EBU ADDRSEL?) — проверить в прогоне
  emu (`monitor info mtree`) значения F0000080..B0.
* Точный путь DMA → DIF и формат при частичных обновлениях: поставить в emu hbreak на A060A67C и
  посмотреть src/len (одна сессия emu, по правилам — не больше одного экземпляра).
* F3300000 / F7200000 / F7400000 / F9-FB000000: смаплены, моделей нет (emu отдаёт 0 и грузится) → можно нулями.
* FIQ: кто регистрирует тип 0 (бит 0x100 в VIC_CON) — статически не найдено.
