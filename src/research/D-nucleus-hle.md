# D. Швы ОС для HLE: Nucleus PLUS, GBS/CSM, LCD, клавиатура, idle — и модель исполнения для el71-native

Дата: 2026-12-06. Прошивка EL71 sw45 (`flashes/EL71v45.bin`). Адреса только для sw45; нечётный адрес = THUMB.

Обозначения: **[V]** — проверено (дизассемблер, флеш, живой дамп памяти `flashes/EL71-ramdump/`, исходники);
**[I]** — вывод из кода, напрямую не проверено; **[G]** — догадка.

Опирается на A-memmap-boot.md, B-insn-census.md, C-peripherals.md (их не повторяю, только ссылаюсь и поправляю).
Промежуточные файлы: `el71-native/scratch/D/`:
- `tct.s` — дизасм A00A2900..A00A3300;
- `itcm0.s` и `itcm1400.s` — дизасм образов ITCM A12DD5B8 и A12DE228;
- `tasks.txt` — живой список задач/HISR;
- `walk.py` — обход списков Nucleus по дампу;
- `blscan.py` — поиск BL/BLX/литералов по флешу через mmap;
- `swi-el71.txt` — таблица SWI из `library-el71-sw45.vkp`.

Всё сделано через mmap и `dd` кусками. Ghidra и эмулятор не запускались.

---

## 0. Коротко

1. **Nucleus PLUS 1.15, порт «Integrator RVCT»** (строка `Copyright MGC 2004 - Nucleus PLUS - Integrator RVCT v. 1.15` в A00A3408) [V].
   - Ядро лежит в A0096000–A00A4000.
   - C-службы (TCC/TCS/QUC/SMC/EVC/TMC/DMC/PMC…) совпадают с эталоном 1.14 (`fw/nucleus.tsv`).
   - Ассемблерная часть TCT/TMT: **A00A2910–A00A33F8** во флеше.
   - Обработчики исключений и `TMT_Timer_Interrupt`: в ITCM (копия A12DD5B8 → 0x0).
2. Siemens изменили порт так:
   - **задачи и HISR работают в режиме USR** [V];
   - сервисы входят в ядро через `svc 0` со счётчиком вложенности в TCB+0xAC (задача) / HCB+0x5C (HISR) [V];
   - при каждом диспетчеризовании вызывается хук A00A3294 (пишет A8EA9924) [V];
   - HISR одного приоритета делят один стек [V, дамп].

   Значит, весь C-код ядра и прошивки **уже рассчитан на USR**. Привилегированные места — только около 25 ассемблерных процедур TCT/TMT и векторы ITCM.
3. Живой дамп (`EL71v45-RAM/VMALLOC`): **51 задача, 37 HISR**, uptime 145202 тиков (≈670 с) [V]:
   - системный стек `TCD_System_Stack` = 0x27FC (DTCM);
   - стек HISR таймера («SYSTEM HISR») = DTCM 0x2000;
   - задача idle (prio 254, вход A04D7F28) работает на стеке SRAM 0x812F4.

   Полный список — приложение A.
4. **Idle/WFI.** Планировщик `TCT_Schedule` A00A2B74 сам **не** спит: это голый цикл опроса. Спит задача idle:
   - вход A04D7F28;
   - цикл: `irq_save` → переключатель по уровню сна (байт `*(0x81030+0x54)`, в дампе = 3) → лёгкий idle A04D7CF4 (ITCM 0x1420/0x1424 = WFI) или глубокий сон A04D7DF4 (ITCM 0x1530) → `irq_restore`.

   WFI вызывается **с маской I=1**: пробуждается по ожидающему IRQ, само IRQ берётся после `irq_restore` [V].
5. **Тик ОС** = IRQ 119 (тип 3) → ITCM 0x6C8 (флеш A12DDC80) = `TMT_Timer_Interrupt` [V]. По шагам:
   - `TMD_System_Clock++`;
   - отсчёт `TMD_Timer` и тайм-слайса;
   - Siemens-хук тика ITCM 0x67C: вызывает `*(0x81AF0)`=A0984EAF и `*(0x81AF4)`=A04D2008, ACK TPU;
   - при истечении — `TCT_Activate_HISR(TMD_HISR A8E2A590)`;
   - HISR таймера = `TMC_Timer_HISR` A009E4EC.
6. **GBS = одна задача Nucleus на группу процессов** (cepid>>8).
   - Диспетчер группы: A0095362. Ждёт `NU_Receive_From_Mailbox(grp+0xEC)` и вызывает обработчик процесса proc+0x3C.
   - `GBS_SendMessage` A0091EAA → `PostMsg` A0094480 → `NU_Send_To_Mailbox` A009D6D0 [V].
   - MMI 0x4209 и очередь LCD 0x4200 живут в группе 0x42 = задача `T_MMIMN` (prio 91) [V дамп + radio/SLEEP-PRIORITY.md].
7. **LCD** [V код, I семантика аргументов]. Путь кадра:
   - MMI рисует в слой `LCDLAYER` (главный слой в дампе: 240×320, depth 4 = RGB565, буфер AD300014, 0x25800 байт);
   - `LCDLAYER_Redraw` A0954060;
   - GBS-сообщение процессу **LCD_DISPLAYQUEUE 0x4200** (создаётся в A0953FF8, обработчик **A0953F26**);
   - `UpdateDisplayByLayerPtr` **A095679C** (SWI 0x7A);
   - **A051D8FC(client, x, y, w, h)** — передача прямоугольника из буфера «клиента LCD» в панель (DMA + DIF);
   - завершение: HISR `LCDDMACB` (вход A051E740 = `NU_Release_Semaphore`).

   **Лучший хук экрана — A051D8FC** (4 внешних вызова + thunk A0C1ADAC).
8. **Клавиатура** [V до PostMsg, I дальше]:
   - IRQ 108/111 → ISR A0518044/A0517F30: копирует PORT0..2 в A8E0A940, будит HISR через A009B2D8;
   - HISR `H_Keypad` A04B79E4 → A04B7940 (декод) → A04B6930 (дифф матрицы) → A04B6878 → A04B683C → A04B66B8 (код клавиши);
   - GBS-сигнал (константы 0x40E7 / 0x1961, данные {0, key}) через A00942AE + A0094480;
   - дальше — до MMI 0x4209 `KEY_DOWN 0x193 / KEY_UP 0x194 / LONG_PRESS 0x195` [I].
9. **Рекомендация: модель (1)** — «Nucleus как есть»: один хостовый поток исполняет **весь** код прошивки, включая C-ядро Nucleus. HLE (замена на функции хоста) получают только:
   - ~25 ассемблерных процедур TCT/TMT;
   - вход/выход IRQ;
   - помощники маски прерываний;
   - WFI.

   Виртуальные IRQ приходят асинхронно (сигнал от хостового I/O-потока → правка `ucontext`) и в безопасных точках (снятие маски).

   Драйверы заменяются **на уровне функций** (экран A051D8FC, idle), а не на уровне ядра. Это и есть «гибрид» (3), но **ядро не заменяется**.

   Модель (2) (pthread на задачу) отвергается. Код прошивки ~400 раз читает глобальный `TCD_Current_Thread` A8D95BCC инлайн и трогает поля TCB. GBS, таймеры и NU_Check_Stack завязаны на структуры Nucleus. Параллельные потоки сломают всё это. Если же добавить «большой замок», модель (2) вырождается в (1), только дороже.
10. elfloader3-linux **не исполняет прошивку**: это переписанный на C++ API swilib (своя GBS на std::thread, свой GUI-рисовальщик, FFS из папок, Nucleus в основном заглушки). Поднять оттуда можно:
    - IPC-протокол экрана/клавиш и скрипты-сценарии (`duke3d/tests/emu/run_elf.py`) — для безголового прогона на ПК под qemu-arm;
    - таблицу клавиш;
    - трюк SIGILL-«джамперов».

    Ядро, GBS и GUI оттуда не нужны: прошивка делает это сама.

---

## 1. Nucleus в EL71v45

### 1.1 Глобальные данные (TCD_/TMD_) [V: литералы TCT + значения в дампе]

| адрес | имя (по эталону tcd.c/tmd.c) | значение в дампе | кто читает |
|---|---|---|---|
| A8D95774 | TCD_Created_Tasks_List | AD01xxxx | TCF_* (A00A0BDC) |
| A8D95778 | TCD_Total_Tasks | 51 | A00A0B54 |
| A8D95BA4 | TCD_Execute_Task | AD013ED4 (T_ICL0) | TCT_Schedule |
| A8D95BA8 | TCD_Created_HISRs_List | A8E2A590 | |
| A8D95BAC | TCD_Total_HISRs | 37 | A00A0B68 |
| A8D95BB0 / A8D95BBC | TCD_Active_HISR_Heads[3] / Tails[3] | 0 | TCT_Activate_HISR, HISR_Shell |
| A8D95BC8 | TCD_Execute_HISR | 0 | TCT_Schedule |
| **A8D95BCC** | **TCD_Current_Thread** | AD013ED4 | **≈400 инлайн-мест [I: число = svc 0 из B]** (svc0-последовательности: `*(cur+0xC)=='TASK' ? cur+0xAC : cur+0x5C`) |
| A8D95BD0 | TCD_System_Stack | **0x000027FC** (DTCM) | Control_To_System, Context_Save |
| A8D95C10 | TCD_Interrupt_Count | 0 | Context_Save/Restore |
| A8D95C38 | TCD_Interrupt_Level | 0 | TCT_Control_Interrupts, Schedule |
| A8F6852C | значение `sl` для системного стека | | Control_To_System |
| A8F57A68 | скретч для восстановления r0–r2,pc | | A00A3338/A00A3370 |
| A8E2A574 | TMD_System_Clock | 0x23732 = 145202 | TMT, NU_Retrieve_Clock |
| A8E2A57C / A8E2A580 | TMD_Timer / TMD_Timer_State (0 активен, 1 нет, 2 истёк) | 1 / 0 | TMT |
| A8E2A584 / A8E2A588 / A8E2A58C | TMD_Time_Slice / _Task / _State | 0 / 0 / 1 | TMT |
| A8E2A590 | TMD_HISR (HCB «SYSTEM HISR», вход A009E4EC, стек 0x2000/1024) | | TMT |
| A8EA9924 | Siemens: «контекст потока» из TCB+0xB0 / HCB+0x60 | 0 | хук A00A3294 [назначение I] |

TC_TCB совпадает с `ref-nucleus/tc_defs.h` [V по дампу]:

- +0C — id 'TASK'/'HISR';
- +10 — имя[8];
- +18 — статус (0 ready, 2 sleep, 3 mailbox, 4 queue, 7 partition);
- +1A — приоритет;
- +1C — scheduled;
- +24 / +28 — начало / конец стека;
- +2C — сохранённый SP;
- +30 / +34 — размер / минимум;
- +38 — current_protect;
- +3C — saved_sp (у HCB — active_next);
- +40 — time_slice (у HCB — activation_count);
- +44 — у HCB вход;
- +5C — вход задачи.

Добавки Siemens: +0xAC (задача) / +0x5C (HISR) — счётчик svc; +0xB0 / +0x60 — то, что хук кладёт в A8EA9924 [V].

### 1.2 Ассемблерная часть TCT/TMT (флеш) [V дизасм `scratch/D/tct.s`]

| адрес | имя | что делает | привилегии | HLE в модели 1 |
|---|---|---|---|---|
| A00A2910 | TCT_Control_Interrupts (NU_, SWI 0x34E) | уровень I/F + TCD_Interrupt_Level | mrs/msr | vcpsr |
| A00A293C | TCT_Local_Control_Interrupts (SWI 0x34F) | | mrs/msr | vcpsr |
| A00A2954 | TCT_Restore_Interrupts (SWI 0x350) | | mrs/msr | vcpsr + доставка ожидающих |
| A00A2978 | TCT_Build_Task_Stack | **interrupt-кадр** (18 слов, 0x48): `[1][cpsr=USR(+T)][r0..r8=0][r9][sl=stack_start][fp][ip][sp][lr=0][pc=TCC_Task_Shell A009C674]` | `msr cpsr_f`, mrs | можно оставить (`msr cpsr_f` работает в USR; mrs вернёт USR — то, что нужно) [I] |
| A00A2A2C | TCT_Build_HISR_Stack | solicited-кадр 0x30: `[0][cpsr][r4..r12][lr=HISR_Shell A00A3104]` | то же | оставить [I] |
| A00A2AA8 | TCT_Build_Signal_Frame | вход TCC_Signal_Shell A009C704 | то же | оставить [I] |
| A00A2B18 | TCT_Check_Stack (NU_Check_Stack) | SP вне [start,end] → `ERC_System_Error(3)` A009D4B0 | нет | оставить (SP всегда на стеке прошивки) |
| **A00A2B74** | **TCT_Schedule** | цикл: `Execute_HISR ?: Execute_Task`, без WFI; затем `Current_Thread=`, `scheduled++`, тайм-слайс, `sp=tcb+0x2C`, `pop type, cpsr` → A00A3338 (тип 1) / A00A33D0 (тип 0) | mrs/msr, `ldm ^` | **хост** |
| **A00A2C08** | **TCT_Control_To_System** | solicited-кадр `{0, cpsr(+T из lr), r4–r12, lr}` на стек задачи, сброс тайм-слайса, `sp=System_Stack` → Schedule | mrs/msr | **хост** |
| A00A2C80 | TCT_Signal_Exit | | mrs/msr | хост |
| A00A2CE8 / A00A2CF4 | TCT_Current_Thread / TCT_Set_Execute_Task | | нет | оставить |
| **A00A2D00** | **TCT_Protect** (NU_Protect) | спин на занятой защите → A00A2EB8 | mrs/msr | хост (vcpsr) |
| **A00A2D68** | **TCT_Unprotect** | при ожидающих → Control_To_System | mrs/msr | хост |
| A00A2DC8 | TCT_Unprotect_Specific | | | хост |
| A00A2E5C | TCT_Set_Current_Protect | | нет | оставить |
| A00A2E70 | TCT_Protect_Switch | | mrs/msr | хост |
| A00A2EB8 | TCT_Schedule_Protected | переключение на владельца защиты | mrs | хост |
| **A00A2F18** | **TCT_Interrupt_Context_Save** | вложенность в A8D95C10; на 1-м уровне — interrupt-кадр на стек задачи, `sp=System_Stack` | mrs spsr, смена режима | **хост (вход IRQ)** |
| **A00A302C** | **TCT_Interrupt_Context_Restore** | вложенность−1; на 0 → `Current_Thread=0`, Schedule | | **хост** |
| **A00A3074** | **TCT_Activate_HISR** | activation_count, очередь по приоритету (+0x1A: 0..2), `Execute_HISR=` | mrs/msr | хост (или оставить под vcpsr-HLE) |
| **A00A3104** | **TCT_HISR_Shell** | `A00A32E0(hcb)` → вход HCB+0x44 → **`svc 0`** → цикл по activation_count → выход в Schedule | svc, mrs/msr | **хост** |
| A00A31D0 | «SPSR := SVC» (Siemens) | | msr spsr | no-op |
| A00A3200 / 320C / 3218 / 3224 / 323C / 3264 / 3274 | TMT_Set_Clock / Retrieve_Clock / Read_Timer / Enable_Timer / Adjust_Timer / Disable_Timer / Retrieve_TS_Task | | Adjust: mrs/msr | оставить (Adjust — HLE под vcpsr) |
| A00A3294 | **Siemens-хук диспетчера**: `v = tcb.id=='TASK' ? tcb[0xB0] : tcb[0x60]; if (*A8EA9924 != v) *A8EA9924 = v` | ставит `sp` = System_Stack (в SVC безвредно; в USR сломает стек!) | | повторить в хосте |
| A00A32E0 | Siemens: вход HISR в USR (счётчик HCB+0x5C−1; при 0 → USR + уровень из A8D95C38; при 0 на входе → ERC_System_Error(5)) | | msr | хост: только счётчик |
| A00A3338 | возврат в interrupt-кадр (тип 1): r0–r2,pc через скретч A8F57A68, `msr spsr`, `bl A00A3294`, `ldm {r0-r2,pc}^` | | | **хост** |
| A00A3370 | вложенное IRQ: возврат | | | хост |
| A00A33A4 | get_cpsr (`mrs r0,cpsr`) — 109 вызывающих | | | `return vcpsr` |
| A00A33AC | SYS+маска, `sp=System_Stack` → Schedule (стартовый вход в планировщик [I]) | | | хост |
| A00A33D0 | возврат в solicited-кадр (тип 0): `msr spsr`, `bl A00A3294`, `ldm {r4-r12,pc}^` | | | **хост** |
| A00A33F4 | set_cpsr (`msr cpsr_fsxc,r0`, из NU_USER_MODE через A009E080) | | | `vcpsr=r0` |

Форматы кадров на стеке задачи [V]:
- **тип 0 (solicited):** `[0][cpsr][r4..r12][lr/pc]` — 0x30 байт;
- **тип 1 (interrupt):** `[1][cpsr][r0..r12][sp][lr][pc]` — 0x48 байт.

Оба восстанавливаются **в USR без привилегий** короткой процедурой хоста:
1. `msr APSR_nzcvq`;
2. для типа 1: положить r_x и pc под целевой SP;
3. `ldm`/`pop {.., pc}` — на ARMv7 загрузка PC из LDM интерворкит по биту 0.

Обёртки Siemens вокруг C-служб [V]:
- A009B878 `NU_USER_MODE` (+ венир A12F9474);
- A009B4E0 / A009B748 — NU_Protect / NU_Unprotect с svc0-счётчиком;
- **A009B2D8 — «Activate HISR» для ISR**: проверка id 'HISR' → TCT_Activate_HISR. Используется ISR клавиатуры и ITCM-вениром 0xC60;
- A00976FE / A009777A — LockSched / UnlockSched (SWI 0x69/0x6A) = `NU_Change_Preemption(NO_PREEMPT/PREEMPT)` для текущей задачи;
- A009A38E — создание задачи по дескриптору (вызывается для idle в A04D8214) [I].

### 1.3 Векторы и IRQ (ITCM, копия A12DD5B8 → 0x0, 0xC70 байт) [V `itcm0.s`]

Векторы: reset A0090000, undef 0x374, **SWI 0x278**, prefetch 0x124, dabort 0x40, **IRQ 0x1C8**, **FIQ 0xE0**.

- **IRQ 0x1C8.** Номер берётся из `VIC_IRQ_CURRENT` F280001C, тип — из `0x2E38[n]`, переход по таблице 0x1F4.

  | тип | путь | что делает |
  |---|---|---|
  | 0 | 0x260 | вечный цикл |
  | 1 | 0x21C | обработчик `0x2ED8[n]` напрямую, потом ACK (`F2800014 = 1`) |
  | **2** | **0x900** | LISR Nucleus: `TCT_Interrupt_Context_Save` A00A2F18 → обработчик `0x2ED8[n]` → ACK → режим SYS → `TCT_Interrupt_Context_Restore` A00A302C |
  | **3** | **0x240** | ACK → 0x6C8 `TMT_Timer_Interrupt` |

  B-insn-census §7 называет тип 3 «фатал» — это **неверно**, прав C-peripherals.
- **FIQ 0xE0:** `F2800018` → `0x2ED8[n]` → возврат на 0x104 → `F2800008 = 1`, `movs pc, r9`.
- **SWI 0x278.** Номер берётся из инструкции.

  | номер | что делает |
  |---|---|
  | 0 | SPSR := SYS, счётчик TCB+0xAC / HCB+0x5C := 1 |
  | 1 | маска I/F в SPSR |
  | 2 | маска + 0x7E0 (дамп регистров = SExit) |
  | 3 | 0xBA8 → 1 ? 0x7E0 : 0x890 (предупреждение) |
  | 4 | SPSR := SYS |

  Остальные номера — просто возврат.
- Живая таблица IRQ из дампа TCM.
  - Все занятые линии — **тип 2**, кроме **119 (тип 3, тик)**.
  - Пустые линии ведут на 0x7DC (`bx lr`).
  - Некоторые обработчики сами лежат в ITCM: 35 → 0x434; 36–43 → 0x4F8 (DMA); 64 → 0x8E8; 65 → 0x8AC; 70 → 0x9C8; 114 → 0x9EC; 120 → 0x9A4; 119 → 0x6C8.

    Это позиционно-независимый ARM-код без привилегий (ACK в I/O + вызов через вениры 0xB88–0xC6C с абсолютными литералами). Поэтому **его можно исполнять из флеш-копии: адрес = A12DD5B8 + off** [V по дизасму 0x8AC–0x9F8; I для 0x434/0x4F8].
  - Остальные обработчики — во флеше (108 → A0518044, 111 → A0517F30, 155–158 → I2C A057Axxx, 148 → MMCI A04E13B8, 46 → RTC A062A3CC, 100 → A00A37A4 и т.д.; полный список выводит `walk.py`).
- Регистрация: `FUN_a05485e0(irq, {type, prio, handler})` (C-peripherals §2). `NU_Register_LISR` A009C920 для реальных линий не используется.

### 1.4 Тик и таймеры [V]

ITCM 0x6C8 (`TMT_Timer_Interrupt`, флеш A12DDC80):

1. `TMD_System_Clock++`.
2. Если `Timer_State==0` и `--TMD_Timer==0` → `State=2`.
3. Если `Time_Slice_State==0` и `--Time_Slice==0` → `State=2`, `TS_Task = Current_Thread`, `tcb+0x20 = 1`.
4. `bl 0xC08` → `TCT_Interrupt_Context_Save`.
5. `bl 0x67C` — Siemens-хук тика.
   - Структура SRAM 0x81AEC: +0xC — счётчик тиков (в дампе 0x17133); `F6400000+0xF8 |= 0x4000` (ACK TPU INT0).
   - Вызов `*(0x81AF0)` = **A0984EAF** (THUMB, рядом с HISR `H_GSMFRM` A0984F93 — L1/TDMA [I]).
   - Хвостовой вызов `*(0x81AF4)` = **A04D2008** [назначение не разобрано].
6. Если что-то истекло → `bl 0xC10` = `TCT_Activate_HISR(A8E2A590)`.
7. `b 0xC18` → `TCT_Interrupt_Context_Restore`.

Свойства таймеров:
- HISR таймера: «SYSTEM HISR», вход **A009E4EC** (TMC_Timer_HISR, обрабатывает `NU_*_Timer`, `NU_Sleep`, тайм-ауты suspend), стек DTCM 0x2000 (1 КБ). **DTCM 0x2000–0x27FF обязателен** (там же системный стек 0x27FC), нужен `vm.mmap_min_addr ≤ 0x2000` — см. A.
- Период тика 4.615 мс (TPU, C §6).
- GBS-таймеры (`GBS_StartTimer` A009258A, `GBS_StartTimerProc` A0092530, `GBS_StopTimer` A0097B1A, `GBS_DelTimer` A0097A52) поверх таймеров Nucleus/GBS. В диспетчере группы они видны как сообщения типов 0x41/0x42 [V A0095362].
- Внимание: L1 в эмуляторе проверяет тайминг TDMA и падает (SExit «l1bbc», A0984E40.., `fwsrc/emu/emu-patches.vkp`). При виртуальном времени это повторится, если тик и кадр GSM не согласованы.

### 1.5 Idle / WFI [V]

- Задача idle: TCB AD013AF4 (имя в дампе — мусор «ðåðå»), prio 254, вход **A04D7F28** (ARM), стек SRAM 0x812F4–0x814EC (512 байт). Создаётся в A04D81D0..A04D8214 через A009A38E; дескриптор `pm+0x2B8`, pm = SRAM **0x81030**.
- Цикл A04D7F28:
  1. `irq_save` A07FCA28;
  2. учёт времени;
  3. `switch(pm+0x54)` (0..6, таблица A04D8000):
     - 1 и 4 → **A04D7CF4** (лёгкий idle: по маске периферии `A04D6C5C()&*(A04D8248)` → венир **A07FEBF4 → ITCM 0x1424** (WFI + SDRAM self-refresh через EBU F0000040) или **A07FEBFC → ITCM 0x1420** (= 0x1404: drain WB + WFI));
     - 3 → **A04D7DF4** (глубокий сон: `A054ED14`, `A054EC1C` (ITCM 0x1424), **ITCM 0x1530(n−1)** — сон на n кадров TDMA с 32 кГц-таймером; иначе лёгкий);
     - 5 → `NU_Sleep(21)` A009CD50 + A04D7CAC (сон без конца);
     - 6 → `NU_Sleep(10)`;
  4. `irq_restore` A07FCA48;
  5. снова с начала.
- **Другие пользователи WFI** — драйвер флеша ждёт готовности чипа через ITCM 0x1404:
  - A056FC84 (`bl` A056FCE8 → A07FF3F4);
  - A0658BE0 (A0658BD0);
  - RAM-код A12F5140 → A8FA9xxx (A12F51BC → A12F94BC).

  В нативном раннере флеш = файл, так что эти места либо не исполняются (HLE драйвера флеша, тема C/A), либо WFI = «ждать IRQ».
- Планировщик `TCT_Schedule` A00A2B74 — голый spin без WFI. На практике idle-задача всегда готова, и спина нет [I].

### 1.6 Живой снимок (приложение A — полностью)

- GBS-задачи с входом **A0095363** (диспетчер группы):
  - T_ICL0 (64);
  - T_FS (80);
  - **T_MMIMN (91, стек 32 КБ)**;
  - T_MMIMSC (100);
  - T_RAP (110);
  - T_LPRIO (65);
  - PhyWAS (63);
  - BASICMMI (72);
  - WAS_Mana (68);
  - Security (74);
  - WAS_Cont (66);
  - T_PIMAE (95);
  - 10×T_SIE (128).
- Задачи с входом A00959BF — другой тип группы (TMOPISYS, T_TRACL, Task_Aud, T_APPL_M, CNV_*, OBS_GRP …) [I].
- Свои задачи драйверов:
  - MODEMAN (prio 2, A0548FE8);
  - I2C_TASK (A057AD4C);
  - «Task Fm» ×2 / FmA (A04F6098 / A04F5458 / A04F6088 — драйвер флеша/FFS);
  - CARDSRV ×3;
  - MMCI (A055A9B4);
  - VhmDefra (A054C940);
  - idle.
- HISR по приоритетам. Стеки общие на приоритет: prio0 AD021760, prio1 AD021F70, prio2 AD022780 (по 2 КБ), плюс свои у SYSTEM HISR (0x2000), DMA_HISR, FFS_HISR.
  - **H_GSMFRM** prio 0, 414508 запусков;
  - **H_INTGP0** prio 0, 240522;
  - AddWireS ×8 prio 1 (до 981501 — самый горячий);
  - **SYSTEM HISR** prio 2, 154405 (≈ каждый тик);
  - MMCI 168411;
  - **H_Keypad** A04B79E4 prio 2;
  - **LCDDMACB** A051E740 prio 1;
  - I2C_HISR, Pasic_HI (PMIC), H_RTC, H_SIM, H_Audio*, BTADD_RX/TX, USB_Hisr, H_Capcom ×4.

  HISR одного приоритета **делят стек**, значит не блокируются и выполняются до конца. HISR = просто вызов функции на стеке приоритета [V дамп, I вывод].

---

## 2. GBS и CSM

### 2.1 GBS (MOPI) [V код, таблица групп — radio/SLEEP-PRIORITY.md]

| что | адрес |
|---|---|
| таблица групп `PGROUP {id, name, prio, stack, maxmembers}` (флеш) | A0809540 |
| таблица групп в RAM (`grp = *(tbl+8+(cepid>>8)*4)`; tbl из A009525C = A8DF6158) | A0095128 |
| диспетчер группы (вход задачи A0095363): `NU_Receive_From_Mailbox(grp+0xEC, …, SUSPEND)` → для каждого сообщения proc: `proc+0x40` (состояние), обработчик `proc+0x3C`, таймеры 0x41/0x42, «GrpMsgNotConsumed» | **A0095362** |
| `CreateGBSproc` (SWI 0x105) | A0092220 (венир A0C18BE8) |
| `GetGBSProcAddress` (SWI 0x385) | A0095FDC |
| `GBS_SendMessage` (SWI 0x100): A0091766 (выделение) → A0094480 `PostMsg` (→ `NU_Send_To_Mailbox` A009D6D0 под A009B4E0/A009B748) | A0091EAA |
| `GBS_ReciveMessage` / `GBS_AcceptMessage` / `GBS_ClearMessage` / `GBS_PendMessage` / `GBS_RecActDstMessage` / `GBS_WaitForMsg` / `GBS_GetCurCepid` / `GBS_DestroyMessage` | A009130A / A0091854 / A009153A / A00917B8 / A0091258 / A0091C32 / A009618A / A0091D7A |
| `KillGBSproc` | A0096140 |

Свойства:
- Группы:
  - 0x40 T_ICL0 — ENIP 0x40B4, LMAN 0x40DD;
  - 0x41 T_FS;
  - **0x42 T_MMIMN — MMI 0x4209, LCD_DISPLAYQUEUE 0x4200, медиа**;
  - 0x43 T_MMIMSC;
  - 0x44 T_RAP — HELPER 0x440A.
- Процесс: +0x0C cepid, +0x3C обработчик, +0x40 состояние [V A0095362].
- Обработчик MMI 0x4209: на ходу `GetGBSProcAddress(0x4209)+0x3C` (так делает gsmnet/vnlink). Статически не найден — `CreateGBSproc` для 0x4209 вызывается с вычисленным cepid [I].
- Внутри HISR `GBS_GetCurCepid() = 0xFFFF`; `GBS_SendMessage` из HISR безопасен (ghidra-el71/card-refresh.txt).

**Вывод для HLE:** GBS — чистый C поверх mailbox/protect Nucleus, без привилегий. В модели (1) **его не трогаем**.

### 2.2 CSM / MMI [V адреса из symbols/library]

| что | адрес |
|---|---|
| `CSM_root()` | A8E90098 |
| `CreateCSM` | A09506E2 |
| `FindCSMbyID` | A09506F4 |
| `DoIDLE` | A09507BE |
| `CloseCSM` | A09507F8 |
| `FindCSM` | A0A1415E |
| `AddKeybMsgHook` / `_end` / `Remove` | A095089A / A09508A2 / A09508AA |
| `DirectRedrawGUI` / `_ID` / `PendedRedrawGUI` | A09593DA / A09593F2 / A09593E6 |
| `CreateGUI_ID` | A09592A2 |
| `GUI_NewTimer` | A09568EA |
| `IsIdleUiOnTop` | A066ECAA |
| `SetIDLETMR` / `RestartIDLETMR` / `DisableIDLETMR` | A0959356 / A0959366 / A0959372 |

Всё это — код MMI в задаче T_MMIMN. Для HLE он интересен только как место инжекции (клавиши в 0x4209, отладка). Заменять его не нужно.

---

## 3. LCD: где пиксели [V код/дамп, I семантика]

```
MMI (CSM/GUI, DrawObject2Layer A08DC18A, PushDRWOBJOnLAYER A095235A)
  └─ LCDLAYER (gui.h). Главный слой в дампе (Ram_Layer_Base_Ptr A8E6A7B8 → A8EA9D00):
       w=240 h=320, buffer=AD300014 (куча VMALLOC, блок «FBFBFBFB»+0x25813), depth=4 (RGB565), alloc 0x25800
  └─ LCDLAYER_Redraw A0954060 (SWI 0x384) → GBS-сообщение процессу 0x4200
       LCD_DISPLAYQUEUE: CreateGBSproc(0x4200,"LCD_DISPLAYQUEUE",A0953F27) в A0953FF8
       обработчик A0953F26: по типу слоя (+0x30: 1/2) → A095679C
  └─ UpdateDisplayByLayerPtr A095679C (SWI 0x7A, в SDK «LCDLAYER_Flush»):
       если invalidate-прямоугольник не пуст: A051D0D0 / A051D0E8 (выбор режима вывода под MutexLock)
       → A051D8FC(client=+0x28, x1, y1, x2-x1+1, y2-y1+1) → A0956390 (сброс invalidate)
  └─ A051D8FC(client, x, y, w, h): таблица «клиентов LCD» по 0x68 байт (до 20; база из A051C97C):
       −0x64 буфер, −0x30 ширина, −0x2C высота, −0x4A режим (1/2).
       Проверки «client is 0 / not assigned / buffer invalid / xStart out of range…»
       → DMA в TX-FIFO DIF (A060A67C «Setup/Start DMA failed»), ожидание семафора
  └─ IRQ DMA (36–43, ITCM 0x4F8) → HISR LCDDMACB (A051E740 = NU_Release_Semaphore) → драйвер продолжает
```

Другие вызывающие A051D8FC [V]: A04BC20C и A04BD4F8 (рядом с `SetIllumination` A04BD61C), A051C154, A051FED4 (внутри LCD-модуля: второй слой/оверлей или камера [I]), thunk A0C1ADAC.

Формат: RGB565, 240×320, ряд = ширина клиента (−0x30).
- [V] структура главного слоя.
- [I] что буфер клиента = буфер слоя.

Пиксели в дампе не проверены: и `RamScreenBuffer` A8DA8080, и AD300014 в дампе нулевые. Вероятно, подсветка была выключена или дамп VMALLOC снят не по этой странице.

**Хуки экрана (по убыванию предпочтения):**
1. **A051D8FC (ARM)** — HLE целиком:
   - взять буфер/ширину клиента;
   - скопировать прямоугольник в теневой кадр 240×320;
   - отметить грязную область;
   - вернуть 0.

   Хостовый flush-поток (не исполняет код прошивки) раз в vsync или по событию переносит кадр в `/dev/graphics/fb0` (поворот и формат — по C §4).

   Семафор LCDDMACB при этом не нужен, если HLE A051D8FC синхронный. Проверить, не ждёт ли вызывающий его отдельно — тогда активировать HISR LCDDMACB (A009B2D8 на его HCB AD01260C) [I].
2. A095679C (THUMB) — если окажется, что A051D8FC работает и с не-MMI-клиентами, которых мы не понимаем.
3. Регистровая модель DIF + JBT6K71 (C §4 вариант Б) — только для точности (Java/видео-пути напрямую через DIF, если найдутся).

Подсветка: `SetIllumination` A04BD61C → PMIC (I2C) → хост: яркость Nokia `/sys/class/backlight` или игнор.

---

## 4. Клавиатура: путь ISR → MMI [V до PostMsg, I дальше]

1. IRQ 108 (INT0, нажатие) → **A0518044**; IRQ 111 (INT3, отпускание) → **A0517F30** (тип 2, LISR в контексте Context_Save).
2. ISR: снять SRE у INT0/INT3, PORT0..2 (F4D00018/1C/20) → A8E0A940+8/+C/+10, `A009B2D8(*(A8E0A940+4))` = активировать HISR `H_Keypad` (HCB AD0122C4), CLRR.
3. HISR **A04B79E4**:
   - A05184D0/A0518460 — проверка;
   - **A04B7940** — декод (0xFD = нет события);
   - **A04B6930(ev)** — дифф матрицы до 64 записей, структура A8D86E90;
   - **A04B6698** — запомнить текущее состояние как старое;
   - снова SRE.
4. A04B6930 → A04B6878 → **A04B683C(a,b)**:
   - `key = A04B66B8(a,b)` — матрица → код;
   - `A00942AE(&m, 0x40E7, 0x1961, 2)` — выделить сигнал, данные `{0, key}`;
   - `A0094480` (PostMsg).

   Кто из 0x40E7 и 0x1961 — получатель, а кто — id сигнала, не разобрано [I].
5. Дальше — драйвер клавиатуры/HMI → GBS в MMI 0x4209 `KEY_DOWN 0x193 / KEY_UP 0x194 / LONG_PRESS 0x195`, `submess` = код (`gui.h`).

   Хуки MMI: `AddKeybMsgHook` A095089A; `RamPressedKey` A8DF31AC; `KbdLock` A08DD8A3 [I для этого шага].

**Варианты инжекции:**
- **(а) рекомендуется — снизу.** evdev Nokia → таблица матрицы (C §5) → регистры KEYPAD в модели I/O (SIGSEGV-ловушка F4D00000) → поднять IRQ 108/111 в виртуальном VIC.

  Прошивка сама делает дребезг, автоповтор/долгое нажатие, блокировку, подсветку и звук клавиш. Цена — минимальная модель KEYPAD (C §5) и корректный VIC.
- **(б) сверху, для отладки/IPC.** `GBS_SendMessage(0x4209, KEY_DOWN/KEY_UP/LONG_PRESS, code)` из хоста — как делает elfloader3-linux (`src/swi/proc/mmi.cpp`).

  Исполнять из «HLE-контекста» внутри потока прошивки (в безопасной точке, как HISR). Обходит драйвер, LONG_PRESS надо генерировать самому.

---

## 5. Три модели исполнения

Общие факты, от которых зависит выбор:
- **Код задач и HISR и так работает в USR** [V].
- Привилегированного кода мало, около 45 функций (B §2).
- 400 инлайн svc0-последовательностей и куча кода читают `TCD_Current_Thread` A8D95BCC и поля TCB/HCB напрямую [V B §3 + этот документ].
- Ядро однопроцессорное: вся синхронизация прошивки = маска I (A07FCA28/48, 272/189 вызывающих) + `TCT_Protect` + запрет вытеснения (LockSched).
- Задач 51, HISR 37. Активны единицы: T_MMIMN, T_FS, T_ICL0, idle, L1-HISR.

### 5.1 Модель (1): Nucleus как есть, один хостовый поток, виртуальные IRQ

Что делается:
- **Один поток (поток F) исполняет весь код прошивки**: C-ядро Nucleus, GBS, MMI, драйверы.
- Хост держит `vcpu`: `vcpsr` (I, F, режим), `vic.pending[160]`, приоритеты/маски VIC, «в IRQ»/вложенность.
- HLE (заменяем входом `ldr pc,[pc,#-4]; .word host` в образе `EL71v45-native.bin`, см. B §9):
  - помощники маски: A07FCA28 / A07FCA48 / A07FCA68 / 78 / 88 / 98, A00A2910 / 293C / 2954, A00A33A4 / A00A33F4, A00A323C;
  - NU_USER_MODE A009B878 → `bx lr` (svc 0 → NOP, B §3);
  - вся ассемблерная часть TCT из §1.2 (Schedule, Control_To_System, Signal_Exit, Protect*, Interrupt_Context_Save/Restore, Activate_HISR, HISR_Shell, возвраты A00A3338 / 3370 / 33D0, A00A33AC).

  Это ~600 байт оригинального ассемблера, ~300–400 строк C+asm хоста. Форматы кадров — родные (тип 0 / тип 1), поэтому TCT_Build_* и C-код ядра остаются как есть.
- **Переключение контекста** = «зелёные потоки» внутри потока F: сохранить регистры в кадр на стеке задачи прошивки, `tcb+0x2C = sp`, выбрать следующую (`Execute_HISR` / `Execute_Task`), восстановить.

  Плюс повторить хук A00A3294 (запись A8EA9924) и `Current_Thread`, `scheduled++`, тайм-слайс как в A00A2BB8..A00A2BE8.
- **Вход IRQ (виртуальный):**
  1. условие: `vcpsr.I==0` и есть ожидающий незамаскированный n;
  2. сохранить interrupt-кадр текущего потока (как A00A2F78..A00A2FD4);
  3. перейти на системный стек `*A8D95BD0` (0x27FC);
  4. `Interrupt_Count++`, `vcpsr.I = 1`;
  5. обработчик по типу из `0x2E38[n]` / `0x2ED8[n]` (адрес < 0x2000 → флеш-копия A12DD5B8+off);
  6. тип 3 → свой C-тик (§1.4), включая `*(0x81AF0)` / `*(0x81AF4)` и активацию TMD_HISR;
  7. ACK в виртуальном VIC;
  8. Restore: если `Interrupt_Count == 0` → `Current_Thread = 0` → Schedule (тот может выбрать HISR или более приоритетную задачу), иначе вернуться в прерванный кадр.
- **Доставка:**
  - **асинхронно:** хостовый I/O-поток (timerfd тика 4.615 мс, evdev, сокеты gsmnet, завершения файлового I/O) ставит бит pending и шлёт `tgkill(F, SIGRTMIN)`. Обработчик в F:
    - если `vcpsr.I==0` и прерванный PC — в коде прошивки (A0000000–A3FFFFFF, A8xxxxxx/ACxxxxxx RAM-код, 0x8A000 SRAM-код), а не в хостовом HLE/libc, — подменяет `uc_mcontext` (сохраняет 16 регистров + cpsr в кадр, pc := хостовый IRQ-трамплин);
    - иначе ставит флаг «доставить при выходе из HLE»;
  - **синхронно (безопасные точки):** выход из `irq_restore` / `Restore_Interrupts` / `Control_Interrupts`, `TCT_Unprotect`, NU_USER_MODE, idle-WFI.
- **WFI** — ITCM 0x1404/0x1420/0x1424/0x1530 через вениры A07FEBF4, A07FEBFC, A07FF3F4, A07FEBEC, A12F94BC (+ A080609C → 0x45C). HLE: `ppoll`/`futex` до любого pending (даже при `vcpsr.I=1`, как ARM926).

  Глубокий сон 0x1530(n) = «спать n кадров, вернуть, сколько проспали». Хост может просто ждать до следующего дедлайна, а при ранней интересной причине вернуть меньше [I по A04D7DF4].
- **Время** — виртуальное, привязанное к monotonic: тик = timerfd. Если F занят дольше тика, тики копятся в счётчике и доставляются пачкой. Для L1/TDMA (l1bbc) может понадобиться режим «время = счётчик тиков» (как QEMU icount) [I].

Плюсы:
- Ядро прошивки, GBS, таймеры, приоритеты и вытеснение работают **точно как на телефоне**: тот же C-код, та же очередь готовности.
- Нет гонок: одно ядро, как ARM926.
- Детерминизм: можно писать трассу и воспроизводить.
- gdb: один поток.
- Память: ничего сверх образа; стеки задач — в памяти прошивки (VMALLOC). +1–2 хостовых потока по 64 КБ.
- Скорость: A53 1.3 ГГц против ARM926 104 МГц. Один поток с запасом ~10×. Переключение контекста ~50–100 нс без ловушек.

Минусы и риски:
- Асинхронная подмена `ucontext` требует точной классификации PC «в прошивке / в хосте». Атомарность HLE-стабов обеспечивается флагом «в HLE» и проверкой `vcpsr` в обработчике сигнала.
- Инлайн `msr cpsr_c` вне HLE-функций **молча не работают** в USR (B §2: 58 мест MSR CPSR, 24 в функциях / 19 orphan / 15 IRAM). Каждое такое место надо заменить в образе, иначе код думает, что замаскировал IRQ, а сигнал придёт. Список — `B-insn-sites.tsv`.
- Код, крутящийся в ожидании флага от ISR, требует асинхронной доставки — она есть.

### 5.2 Модель (2): примитивы Nucleus → pthreads/ucontext хоста

Что делается: `NU_Create_Task` → pthread (или ucontext), mailbox/queue/semaphore/event/timer → хостовые аналоги, TCT_* не нужны.

Почему не годится для **исполнения оригинальной прошивки**:
1. **Глобальное состояние Nucleus читается мимо API.**
   - `TCD_Current_Thread` A8D95BCC читают ~400 инлайн svc0-мест.
   - TCB+0xAC/+0x5C трогают инлайн; GBS_GetCurCepid A009618A ходит в структуры потока.
   - Idle и ISR читают `*A8D95BCC` прямо (A04D7F28, A04B79E4, A060B658).
   - Параллельно работающие потоки дадут гонки и неверный «текущий поток» → нужен **один исполняющий поток за раз**, то есть «большой замок».
2. **Вытеснение по приоритету и прерывания** (ISR → HISR → более приоритетная задача) на pthreads требуют насильно останавливать работающий поток. С «большим замком» это делается сигналом + ожиданием в обработчике — та же подмена контекста, что в (1), только между потоками ОС (медленнее, недетерминированно, SCHED_FIFO на Android/KaiOS ограничен).
3. **Объём:** ~100 точек входа + семантика suspend/resume/таймаутов/сигналов задач, partition/memory pools (DMC_Allocate_Memory A009EE9C — кучи прошивки!), `NU_Check_Stack` (стек задачи должен лежать в [tcb+0x24, tcb+0x28]), тайм-слайс для равных приоритетов (T_SIE ×10, CARDSRV ×3). Всё это уже реализовано в прошивке и проверено.
4. **Стеки:**
   - pthread со стеком прошивки (`pthread_attr_setstack`): glibc кладёт TLS/TCB на верх переданного стека и затирает данные прошивки;
   - хостовые стеки: `NU_Check_Stack` и TCB+0x2C перестают соответствовать.
5. elfloader3-linux идёт именно так (поток на группу GBS, `src/swi/gbs/MOPIProcessGroup.cpp`, `src/swi/nucleus.cpp`), но там **нет** прошивки: всё API переписано заново, и большая часть Nucleus — `not implemented`.

### 5.3 Модель (3): гибрид

Есть два варианта гибрида:
- **(3а) «ядро — хост, остальное — прошивка»**, то есть частичная модель 2 (например, только mailbox/queue на хосте). Наследует все проблемы (2): структуры Nucleus и HISR/IRQ-логика остаются общими.
- **(3б) «ядро — прошивка (модель 1), драйверы — хост».** Поверх модели (1) заменяются целые драйверные функции, а хостовые потоки делают I/O и никогда не исполняют код прошивки:
  - экран (A051D8FC);
  - WFI/idle;
  - флеш-драйвер (тема A/C);
  - MMC (A04E14B8 / A055A9B4 — HISR/задача MMCI);
  - звук/DSP;
  - L1 (gsmnet).

  Завершения хостовых операций приходят как виртуальные IRQ/HISR через тот же механизм.

### 5.4 Рекомендация

**Модель 1 для ядра + 3б для периферии.** То есть Nucleus, GBS, CSM/MMI исполняются нативно как есть, а хост реализует только:
1. процессор: `vcpsr`, вход/выход IRQ, переключение кадров;
2. виртуальный VIC + таймер тика;
3. драйверы на уровне функций или регистров.

Порядок работ:
1. HLE TCT (§6, группа A) + маска IRQ (группа B) + svc 0 → NOP.
2. Тик (группа C) + idle (группа D).
3. Экран A051D8FC (группа E).
4. Клавиатура через KEYPAD-регистры (группа F).

Остальное (флеш, MMC, L1) — по темам A/C.

---

## 6. Сводная таблица хуков

Обозначения режима: A — ARM, T — THUMB (адрес нечётный при вызове).

**A. Ядро Nucleus (обязательно)**

| адрес | режим | функция | действие |
|---|---|---|---|
| A00A2B74 | A | TCT_Schedule | хост: выбрать `*A8D95BC8 ?: *A8D95BA4`; если оба 0 → ждать IRQ (как WFI); `Current_Thread=`, `scheduled++` (+0x1C), тайм-слайс (A8E2A58C/A8E2A584 ← tcb+0x20), хук A8EA9924, восстановить кадр |
| A00A2C08 | A | TCT_Control_To_System | хост: solicited-кадр, `tcb+0x2C=sp`, сброс тайм-слайса, `tcb+0x38→0`, → Schedule |
| A00A2C80 | A | TCT_Signal_Exit | хост (как ref tct.S) |
| A00A2D00 / 2D68 / 2DC8 / 2E70 / 2EB8 | A | TCT_Protect / Unprotect / Unprotect_Specific / Protect_Switch / Schedule_Protected | хост, логика ref tct.S + vcpsr |
| A00A2F18 / A00A302C | A | Interrupt_Context_Save / Restore | хост (часть IRQ-трамплина); вызываются из ITCM-кода (вениры 0xC08/0xC18, LISR-обёртка 0x900) [V]; прямые вызовы из флеша не искались [I] |
| A00A3074 | A | TCT_Activate_HISR | хост (или оставить: C-подобный, только mrs/msr → vcpsr) |
| A00A3104 | A | TCT_HISR_Shell | хост: `hcb+0x44()` в цикле по +0x40, без svc |
| A00A3338 / 3370 / 33D0 / 33AC | A | возвраты/старт планировщика | хост |
| A00A3294 / A00A32E0 | A | Siemens-хук диспетчера / вход HISR | повторить семантику в хосте, оригиналы не вызывать (ставят sp) |
| A00A33A4 / A00A33F4 | A | get_cpsr / set_cpsr | `return vcpsr` / `vcpsr = r0` |
| A009B878 (+венир A12F9474) | A | NU_USER_MODE | `bx lr` |
| ≈402 места `svc 0` | A/T | NU_SUPERVISOR_MODE | → NOP (B §3) |

**B. Маска прерываний**

| адрес | режим | функция | действие |
|---|---|---|---|
| A07FCA28 / A07FCA48 | A | irq_save / irq_restore | vcpsr; на restore — доставка pending |
| A07FCA68 / 78 / 88 / 98 | A | IRQ/FIQ on/off | vcpsr |
| A00A2910 / 293C / 2954 / A00A323C | A | NU_Control_Interrupts / Local / Restore / TMT_Adjust_Timer | vcpsr |
| места из B-insn-sites.tsv с `msr cpsr_c` / `mrs cpsr` вне этих функций | | | переписать на вызов vcpsr-стабов |

**C. Прерывания и тик**

| адрес | режим | функция | действие |
|---|---|---|---|
| (вектор IRQ, ITCM 0x1C8) | | вход IRQ | хостовый трамплин; тип/обработчик — из DTCM 0x2E38/0x2ED8 (таблица живая, её пишет A05485E0) |
| обработчики < 0x2000 | | ITCM-обработчики | исполнять флеш-копию A12DD5B8+off |
| ITCM 0x6C8 (флеш A12DDC80) | | TMT_Timer_Interrupt | хостовый C по §1.4, вызывая `*(0x81AF0)`, `*(0x81AF4)` (в контексте IRQ, на системном стеке) |
| A009E4EC | A | TMC_Timer_HISR | оставить |
| A07FE55C | | регистрация тика (IRQ 119, TPU) | оставить; TPU-модель отдаёт IRQ 119 по timerfd 4.615 мс |

**D. Idle/WFI**

| адрес | функция | действие |
|---|---|---|
| вениры A07FEBFC (→0x1420), A07FEBF4 (→0x1424), A07FF3F4 (→0x1404), A12F94BC / A8FA-копия (→0x1404) | WFI | литерал → хостовая `wfi()`: ждать pending (`ppoll` на eventfd) |
| A07FEBEC (→0x1530) | глубокий сон на n кадров | `wfi_frames(n)`: ждать до min(n кадров, pending), вернуть проспанное |
| A080609C (→0x45C) | не разобрано | разобрать |

Альтернатива: HLE A04D7CF4 и A04D7DF4 целиком (`return` после `wfi()`).

**E. Экран**

| адрес | режим | функция | действие |
|---|---|---|---|
| A051D8FC | A | передача rect клиента LCD | HLE: копия в теневой кадр → fb0 (хост-поток), `return 0` |
| A095679C | T | UpdateDisplayByLayerPtr | запасной хук |
| A0953F26 | T | обработчик LCD_DISPLAYQUEUE 0x4200 | трассировка/отладка |
| A04BD61C | | SetIllumination | → подсветка Nokia |

**F. Клавиатура**

| адрес | функция | действие |
|---|---|---|
| F4D00000 (I/O) + IRQ 108/111 | регистры KEYPAD | модель регистров + VIC |
| A04B683C | точка выше матрицы, код клавиши готов | отладка |
| `GBS_SendMessage(0x4209, 0x193/0x194/0x195, code)` | инжекция сверху | отладка/IPC |

**G. Ошибки**

| что | действие |
|---|---|
| ERC_System_Error A009D4B0 | хостовый лог + стек |
| svc 2/3 → udf (B §3) | SExit-HLE |
| SExit-обработчик ITCM 0x7E0 | не нужен, если svc2 → udf |

---

## 7. elfloader3-linux: что это и что взять

Что это [V `src/main.cpp`, `src/swi/*`]:
- ARM Linux-процесс (armhf, на ПК под qemu-arm). Грузит **эльфы**, а не прошивку.
- Таблица SWI (`src/swilib/switab.c`, 4097 слотов) заполнена **своими реализациями** API Siemens.
- `swihook.cpp` ловит SIGILL на `svc`/`udf` в эльфе и прыгает через «джамперы» (`jumpers.S`: `BX<cond> IP`) в SWILIB[n]. Для `0x8xxx` возвращает указатель.
- **GBS:** `MOPIProcessGroup` — `std::thread` на группу, своя очередь с приоритетами, `SCHED_FIFO` по приоритету группы.
- **Nucleus:** `nucleus.cpp`. Задачи — `std::thread` (локальная доработка для duke3d). Почти все остальные `NU_*` — `not implemented`.
- **MMI:** `src/swi/proc/mmi.cpp`. Свои процессы `LCD_DISPLAYQUEUE` (0x4200, на redraw — `LCDLAYER_Flush`) и `MMI` (0x4209): клавиши → `GUI_RunKeyHooks` → `onMessage` CSM сверху вниз → `GUI_HandleKeyPress`.
- **Рисование:** свой `gui/Painter.cpp` в буфер `IPC::m_screen`, кадр уходит по TCP (`IPC_CMD_SCREEN` / `IPC_CMD_REDRAW`).
- **Клавиши:** `IPC_CMD_KEY_EVENT` → `GBS_SendMessage(MMI_CEPID, KEY_DOWN/KEY_UP/LONG_PRESS, code)`.
- **Файлы:** `FFS.cpp` мапит 0:/1:/2:/4: на папки хоста.

Что поднять в el71-native:
1. **IPC-протокол** (`common/IpcProto.h`: SCREEN/REDRAW/KEY_EVENT) и сценарный драйвер `duke3d/tests/emu/run_elf.py`. Раннер el71-native может отдавать тот же протокол.

   Тогда прошивку можно гонять **безголово на ПК под qemu-arm** (32-битный ARM-процесс, тот же бинарник раннера, что для Nokia) с теми же скриптами скриншотов/клавиш, без телефона. Оговорки [I]: seccomp в qemu-user не работает — там нужна только статическая замена svc; поведение `msr cpsr_c` в qemu-user (игнор) совпадает с A53.
2. **Таблица клавиш** `_getKeyCodeFromEvent` (раскладка цифр, софт-клавиши) — как стартовая карта для варианта (б) инжекции.
3. **Джамперы** `BX<cond> IP` + SIGILL-диспетчер — готовый шаблон для «udf → HLE» (svc 2/3, редкие места). Горячие места — прямым патчем на `ldr pc`.
4. Знание констант: `LCD_DISPLAYQUEUE_CEPID 0x4200`, `MMI_CEPID 0x4209`, `HELPER_CEPID 0x440A`, структуры CSM/GUI (`sdk/swilib`).

Что **не** брать:
- GBS (MOPIProcessGroup);
- Nucleus (`nucleus.cpp`);
- GUI/Painter, CSM;
- FFS-папки;
- `switab.c`.

В нативном запуске всё это делает сама прошивка. Эльфы же исполняются **библиотекой самой прошивки** (ElfPack в фуллфлеше), без stub-таблицы.

---

## 8. Что проверить дальше (без тяжёлых инструментов)

1. Сколько раз в секунду вызываются irq_save/restore, TCT_Protect и Control_To_System. Например, счётчики в HLE-стабах первого прототипа. Это определяет, нужна ли асинхронная доставка или хватит безопасных точек.
2. A051D8FC: синхронна ли передача (ждёт ли вызывающий семафор LCDDMACB сам). Что за клиенты (A051FED4, A04BC20C). Где поле +0x28 «клиент» у главного слоя (в дампе +0x28 = 0 — либо слой не тот, либо смещения иные) [открыто].
3. Ровно ли 400 инлайн-мест svc0 читают A8D95BCC. Есть ли код, сравнивающий SP с границами стека задачи вне `NU_Check_Stack`.
4. Назначение A8EA9924 и `*(0x81AF4)` = A04D2008.
5. Кто превращает сигнал 0x1961 / 0x40E7 в `KEY_DOWN` для 0x4209 (одна точка, удобная для отладочного хука клавиш).
6. Список задач/HISR из приложения A сравнить с прогоном в pmb887x-emu (`fwsrc/emu/run.py`) — порядок создания нужен для отладки старта раннера.

---

## Приложение A. Задачи и HISR живого EL71 (дамп `flashes/EL71-ramdump`, `scratch/D/walk.py`) [V]

Колонки:
- задачи: TCB, имя, статус (0 ready, 1 pure, 2 sleep, 3 mailbox, 4 queue, 7 partition), приоритет, вытеснение, scheduled, стек, размер, минимум свободного, вход;
- HISR: HCB, имя, приоритет, scheduled, стек, размер, минимум, вход.

```
Total tasks 51 HISRs 37 cur 0xad013ed4 sysclk 145202
T A8E276C4 MODEMAN  st=4 prio=  2 preempt=0 sched=183 stk=A8E27778-A8E29774 size= 8192 min= 7152 entry=A0548FE8
T AD0157D4 TMOPISYS st=3 prio=  1 preempt=1 sched=5 stk=AD240014-AD24100C size= 4096 min= 3828 entry=A00959BF
T AD013ED4 T_ICL0   st=0 prio= 64 preempt=1 sched=687982 stk=AD241114-AD24310C size= 8192 min= 6092 entry=A0095363
T AD014014 T_FS     st=3 prio= 80 preempt=1 sched=251975 stk=AD249A14-AD24BA0C size= 8192 min= 4548 entry=A0095363
T AD014154 T_MMIMN  st=3 prio= 91 preempt=1 sched=24245 stk=AD210014-AD21800C size=32768 min=26804 entry=A0095363
T AD014294 T_MMIMSC st=3 prio=100 preempt=1 sched=2863 stk=AD24D314-AD24F30C size= 8192 min= 2772 entry=A0095363
T AD0143D4 T_RAP    st=3 prio=110 preempt=1 sched=11177 stk=AD250D14-AD256D0C size=24576 min=16156 entry=A0095363
T AD014514 T_LPRIO  st=0 prio= 65 preempt=1 sched=169614 stk=AD257614-AD25960C size= 8192 min= 7932 entry=A0095363
T AD01594C T_TRACL  st=3 prio= 50 preempt=1 sched=1 stk=AD259714-AD25B70C size= 8192 min= 8028 entry=A00959BF
T AD013524 VhmDefra st=2 prio=241 preempt=1 sched=2257 stk=A8E2A354-A8E2A54C size=  512 min=  324 entry=A054C940
T AD01361C I2C_TASK st=4 prio= 60 preempt=1 sched=1326 stk=AD25B814-AD25C00C size= 2048 min= 1724 entry=A057AD4C
T AD014654 PhyWAS   st=3 prio= 63 preempt=1 sched=105 stk=AD25C114-AD25E10C size= 8192 min= 7868 entry=A0095363
T AD013714 Task Fm  st=7 prio= 69 preempt=1 sched=1465141 stk=A8FB00B0-A8FB06AC size= 1536 min= 1160 entry=A04F6098
T AD01380C Task FmA st=1 prio=240 preempt=1 sched=5720 stk=A8FB06B0-A8FB08AC size=  512 min=  408 entry=A04F6088
T AD013904 Task Fm  st=2 prio=242 preempt=1 sched=510015 stk=A8FB08B0-A8FB0AAC size=  512 min=  336 entry=A04F5458
T AD014794 BASICMMI st=3 prio= 72 preempt=1 sched=13 stk=AD25E214-AD26020C size= 8192 min= 7804 entry=A0095363
T AD0148D4 WAS_Mana st=3 prio= 68 preempt=1 sched=84 stk=AD260314-AD26230C size= 8192 min= 7740 entry=A0095363
T AD014A14 Security st=3 prio= 74 preempt=1 sched=10 stk=AD262414-AD26440C size= 8192 min= 7540 entry=A0095363
T AD014B54 WAS_Cont st=3 prio= 66 preempt=1 sched=72 stk=AD264514-AD26650C size= 8192 min= 7580 entry=A0095363
T A8D95E8C CARDSRV  st=7 prio= 76 preempt=1 sched=27 stk=A8D95F40-A8D9633C size= 1024 min=  576 entry=A04DF640
T A8D96340 CARDSRV  st=3 prio= 76 preempt=1 sched=219884 stk=A8D963F4-A8D967EC size= 1024 min=  524 entry=A04DF0DC
T A8E2AAE4 CARDSRV  st=3 prio= 76 preempt=1 sched=1 stk=A8E2AB98-A8E2BF94 size= 5120 min=  704 entry=A055960C
T AD015AC4 Task_Aud st=3 prio= 71 preempt=1 sched=28 stk=AD266614-AD26860C size= 8192 min= 7276 entry=A00959BF
T AD0139FC T_ADDTHR st=4 prio= 85 preempt=1 sched=19 stk=AD268714-AD26A70C size= 8192 min= 7132 entry=A04B233F
T AD015C3C CamBFCGr st=3 prio= 89 preempt=1 sched=1 stk=AD26A814-AD26C80C size= 8192 min= 8028 entry=A00959BF
T AD015DB4 BASICMMI st=3 prio= 71 preempt=1 sched=1970 stk=AD26C914-AD26E90C size= 8192 min= 7876 entry=A00959BF
T A8E2C54C MMCI     st=3 prio= 75 preempt=1 sched=1 stk=A8E2C600-A8E2D9FC size= 5120 min=  768 entry=A055A9B4
T AD015F2C T_APPL_M st=3 prio=  5 preempt=1 sched=413 stk=AD220014-AD22200C size= 8192 min= 3948 entry=A00959BF
T AD014C94 T_PIMAE  st=3 prio= 95 preempt=1 sched=14909 stk=AD222114-AD22410C size= 8192 min= 2524 entry=A0095363
T AD0160A4 AccPDS_G st=3 prio= 88 preempt=1 sched=8 stk=AD224214-AD22620C size= 8192 min= 7908 entry=A00959BF
T AD013AF4 (idle)   st=0 prio=254 preempt=1 sched=3677212 stk=000812F4-000814EC size=  512 min=  440 entry=A04D7F28
T AD01621C CNCTAPI  st=3 prio= 89 preempt=1 sched=184 stk=AD280014-AD28200C size= 8192 min= 7548 entry=A00959BF
T AD016394 T_Explor st=3 prio=101 preempt=1 sched=22 stk=AD282114-AD28410C size= 8192 min= 7788 entry=A00959BF
T AD01650C T_PPHAE  st=3 prio=112 preempt=1 sched=304 stk=AD284214-AD28620C size= 8192 min= 5292 entry=A00959BF
T AD016684 FILECACH st=3 prio=108 preempt=1 sched=1 stk=AD286D14-AD288D0C size= 8192 min= 8028 entry=A00959BF
T AD0167FC OBS_GRP  st=3 prio= 92 preempt=1 sched=661 stk=AD290014-AD29200C size= 8192 min= 7732 entry=A00959BF
T AD016974 CNV_RT_G st=3 prio= 87 preempt=1 sched=69 stk=AD292114-AD29810C size=24576 min=23900 entry=A00959BF
T AD016AEC CNV_1_GR st=3 prio= 99 preempt=1 sched=1 stk=AD2A0014-AD2A600C size=24576 min=24412 entry=A00959BF
T AD016C64 CNV_2_GR st=3 prio=109 preempt=1 sched=1912 stk=AD2B0014-AD2B600C size=24576 min=23860 entry=A00959BF
T AD016DDC CNV_3_GR st=3 prio=111 preempt=1 sched=423 stk=AD2C0014-AD2C600C size=24576 min=22956 entry=A00959BF
T AD016F54 P_usb_mo st=3 prio= 70 preempt=1 sched=5 stk=AD2C8414-AD2C8C0C size= 2048 min= 1748 entry=A00959BF
T AD014DD4..AD017244 T_SIE ×10 st=3 prio=128 sched=1 stk 32 KB each (AD63/68/69/6A/6B/6C/6D/6E/6F/70 0014) entry=A0095363
H A8E2A590 SYSTEM H prio=2 sched=154405 stk=00002000 size= 1024 min=  688 entry=A009E4EC
H A8D802F0 DMA_HISR prio=2 sched=0      stk=A8D80160 size=  400 min=  352 entry=A04AF084
H AD011454 Usart0Wa prio=1 sched=0      stk=AD021F70 size= 2048 entry=A04C280C
H AD0114FC Usart1Wa prio=1 sched=3      stk=AD021F70 size= 2048 entry=A04C266C
H AD0115A4..AD01179C H_Capcom ×4 prio=1 entry=A0625214/A0625208/A06251FC/A06251F0
H AD011844 I2C_HISR prio=2 sched=615    stk=AD022780 entry=A057ABB0
H AD0118EC Pasic_HI prio=2 sched=8      stk=AD022780 entry=A04FD6D4
H AD011994 USB_Hisr prio=2 sched=0      stk=AD022780 entry=A04CA84C
H AD011A3C..AD011ED4 AddWireS ×8 prio=1 sched=981501/231016/78936/38/0/0/0/0 entry=A061CC68/CC54/CC48/CC2C/CD9C/CD84/CD78/CD5C
H A8D9B870 FFS_HISR prio=2 sched=5539   stk=A8D9B8D4 size=256 entry=A04F6000
H AD011F7C H_RTC    prio=2 sched=0      entry=A062A694
H AD012024 H_INTGP0 prio=0 sched=240522 stk=AD021760 entry=A01B075C
H AD0120CC H_ADCREA prio=0 sched=0      stk=AD021760 entry=A01B02C4
H AD012174 H_Cam    prio=1 sched=0      entry=A0602C3C
H AD0122C4 H_Keypad prio=2 sched=6      stk=AD022780 entry=A04B79E4
H AD01236C MMCI     prio=2 sched=168411 stk=AD022780 entry=A04E14B8
H AD012414 H_AudioP prio=1 sched=244    entry=A04B3ABB
H AD0124BC H_AudioR prio=1 sched=0      entry=A04B3A83
H AD012564 H_AudioV prio=1 sched=0      entry=A04B3A49
H AD01260C LCDDMACB prio=1 sched=220    stk=AD021F70 entry=A051E740
H AD01221C HISR_SLI prio=2 sched=0      entry=A04B8240
H AD0126B4 H_FSLON  prio=2 sched=0      entry=A0521D64
H AD01275C H_FSLOFF prio=2 sched=0      entry=A0521D3C
H AD012804 H_SIM    prio=2 sched=0      entry=A0629AAC
H AD0128AC H_GSMFRM prio=0 sched=414508 stk=AD021760 entry=A0984F93
H AD012954 BTADD_RX prio=1 sched=290    entry=A052ACF4
H AD0129FC BTADD_TX prio=1 sched=166    entry=A052BA60
```
