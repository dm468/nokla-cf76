#include "dsp_compat.h"
#include "p_internal.h"
#include "tcg.h"
#include "runtime.h"
#ifdef CONFIG_TCG_WASM64
#endif

#define DSP_SLICE_CYCLES	4096
#define DSP_RESET_VECTOR_WORDS	2
#define DSP_BRANCH_ALWAYS_WORD	0x4180U
#define DSP_PROGRAM_ROM_ENTRY_OFFSET	2

struct dsp_runtime_t {
	const pmb887x_dsp_config_t *config;
	DebugChannel dbg;
	const uint8_t *program_rom;
	const uint8_t *data_rom;
	void *device_opaque;
	void (*notify_activity)(void *opaque);
	void (*notify_comm)(void *opaque, uint16_t flags, bool set);
	int64_t (*get_time_ns)(void *opaque);
	teak_tcg_core_t core;
	dsp_bus_t *bus;
	uint16_t *program;
	uint16_t *data;
	uint16_t *data_banks;
	uint16_t *shared;	/* el71-native: shared RAM (D000..) lives in the runner's DSP RAM alias */
	const pmb887x_dsp_peripheral_config_t *modulator;
	uint16_t modulator_ram_stored_bits;
	size_t active_program_bank;
	size_t active_data_bank;
	uint32_t program_generation;
	bool idle;
	bool halted;
	bool core_disabled;
	bool pram_cache_active;
	bool program_dirty;
	bool program_warming;
	bool mutable_program_started;
	bool program_start;
	bool reschedule;
	/* el71-native: the slice being executed (dsp_runtime_run): an I2S register write only cuts it when the event
	 * horizon it changes falls before the slice end (see dsp_runtime_events_changed) */
	bool in_slice;
	size_t slice_end;
	bool bank_unmapped;	/* EL71_DSP_BANK_LAZY: the data ROM bank range is unmapped ... */
	uint8_t bank_mapped[0x50];	/* ... but these pages (of the active bank), mapped since the last switch */
	unsigned bank_nmapped;
	uint32_t program_start_pc;
	uint32_t clock_divider;
};

static inline uint16_t *dsp_runtime_word(dsp_runtime_t *runtime, uint16_t address) {
	uint16_t off = address - runtime->config->shared_base;
	if (runtime->shared != NULL && off < runtime->config->shared_size)
		return &runtime->shared[off];
	return &runtime->data[address];
}

void dsp_runtime_set_shared(dsp_runtime_t *runtime, uint16_t *shared) {
	runtime->shared = shared;
	/* el71-native: slow-path reads of the shared RAM straight from it (dread_space), not via memory.data.read */
	if (runtime->core.memory.wait_state_size == runtime->config->shared_size &&
		runtime->core.memory.wait_state_base == runtime->config->shared_base)
		runtime->core.memory.wait_state_host = shared;
}

static uint16_t dsp_runtime_read_u16(const uint8_t *data) {
	return (data[0] | ((uint16_t) data[1] << 8));
}

static void dsp_runtime_load_words(uint16_t *destination, const uint8_t *source, size_t words) {
	for (size_t i = 0; i < words; i++)
		qatomic_set(&destination[i], dsp_runtime_read_u16(source + i * sizeof(uint16_t)));
}

void dsp_runtime_wake(dsp_runtime_t *runtime) {
	qatomic_set(&runtime->idle, false);
}

static void dsp_runtime_kick(dsp_runtime_t *runtime) {
	dsp_runtime_wake(runtime);
	qatomic_set(&runtime->reschedule, true);
	teak_tcg_request_exit(&runtime->core);
}

void dsp_runtime_request_reschedule(dsp_runtime_t *runtime) {
	dsp_runtime_kick(runtime);
}

static void dsp_runtime_update_program_context(dsp_runtime_t *runtime) {
	uint32_t bank = runtime->active_program_bank == SIZE_MAX ? 0 : runtime->active_program_bank;
	teak_tcg_set_program_context(&runtime->core,
		runtime->program_generation * runtime->config->program_bank_count + bank);
}

extern uint64_t dsp_slice_stats[5];
static void dsp_runtime_map_program_bank(dsp_runtime_t *runtime, size_t bank) {
	const pmb887x_dsp_config_t *config = runtime->config;

	if (runtime->active_program_bank == bank)
		return;

	if (bank >= config->program_bank_count) {
		DEBUG_LOG(&runtime->dbg, "unknown program ROM bank: cpu=%s bank=%zu count=%zu\n", config->name, bank, config->program_bank_count);
		return;
	}

	/* el71-native: no exit request here.  The DSP switches program banks ~25 000 times a second under MIDI; the
	 * decoded-block cache and the JIT key and chain links all include the program context, so the next block
	 * after a switch is looked up in the new bank anyway (an exit request only cut the slice and every chain). */
	dsp_slice_stats[3]++;	/* program bank switches */
	runtime->active_program_bank = bank;
	dsp_runtime_update_program_context(runtime);
}

static const uint16_t *dsp_runtime_data_bank(const dsp_runtime_t *runtime, size_t bank) {
	const pmb887x_dsp_config_t *config = runtime->config;
	return runtime->data_banks + bank * (config->shared_base - config->data_bank_base);
}

static bool dsp_runtime_is_data_bank(const dsp_runtime_t *runtime, uint16_t address) {
	const pmb887x_dsp_config_t *config = runtime->config;
	return address >= config->data_bank_base && address < config->shared_base;
}

static uint16_t dsp_runtime_data_bank_read(const dsp_runtime_t *runtime, uint16_t address) {
	const uint16_t *bank = dsp_runtime_data_bank(runtime, runtime->active_data_bank);
	return bank[address - runtime->config->data_bank_base];
}

int dsp_bank_lazy = 1;	/* el71-native: EL71_DSP_BANK_LAZY=0: map the data ROM banks again (dev/dsp_lle.c) */
static void dsp_runtime_map_data_bank(dsp_runtime_t *runtime, size_t bank) {
	const pmb887x_dsp_config_t *config = runtime->config;
	size_t bank_words = config->shared_base - config->data_bank_base;

	if (runtime->active_data_bank == bank)
		return;

	if (bank >= config->data_bank_count) {
		DEBUG_LOG(&runtime->dbg, "unknown data ROM bank: cpu=%s bank=%zu count=%zu\n", config->name, bank, config->data_bank_count);
		return;
	}

	/* el71-native (EL71_DSP_BANK_LAZY=1, default): the data ROM bank pages are mapped one by one when read
	 * (dsp_runtime_data_read: the first read of a page after a switch maps it) and a switch unmaps only those.
	 * The DSP interrupt handlers switch banks ~30000 times a second under AAC without touching bank data:
	 * remapping 80 pages x 4 tables each time was ~2.4 % of the DSP thread; the MIDI synth reads a few bank
	 * pages heavily (all unmapped: slow reads, ~10 % slower) */
	if (dsp_bank_lazy) {
		if (!runtime->bank_unmapped) {
			teak_data_unmap_read(&runtime->core, config->data_bank_base, bank_words);
			runtime->bank_unmapped = true;
			runtime->bank_nmapped = 0;
		}
		for (unsigned i = 0; i < runtime->bank_nmapped; i++)
			teak_data_unmap_read(&runtime->core, (uint32_t) runtime->bank_mapped[i] << TEAK_DATA_PAGE_SHIFT,
				TEAK_DATA_PAGE_WORDS);
		runtime->bank_nmapped = 0;
	} else {
		teak_data_map_read(&runtime->core, config->data_bank_base, bank_words, dsp_runtime_data_bank(runtime, bank));
	}
	dsp_slice_stats[4]++;	/* el71-native: data bank switches */
	runtime->active_data_bank = bank;
}

static void dsp_runtime_set_page(void *opaque, uint16_t page) {
	dsp_runtime_t *runtime = opaque;
	const pmb887x_dsp_config_t *config = runtime->config;
	uint16_t program_page_mask = (config->page_field_mask << config->program_page_shift);
	uint16_t page_mask = (program_page_mask | config->page_field_mask);

	if ((page & ~page_mask) != 0)
		DEBUG_LOG(&runtime->dbg, "unknown DSP page bits: cpu=%s value=%04X unknown=%04X\n", config->name, page, (page & ~page_mask));

	dsp_runtime_map_program_bank(runtime, (page >> config->program_page_shift) & config->page_field_mask);
	dsp_runtime_map_data_bank(runtime, (page & config->page_field_mask));
}

static void dsp_runtime_set_core_disabled(void *opaque, bool disabled) {
	dsp_runtime_t *runtime = opaque;

	qatomic_set(&runtime->core_disabled, disabled);
	if (disabled)
		teak_tcg_request_exit(&runtime->core);
}

static void dsp_runtime_set_interrupt_lines(void *opaque, uint8_t lines) {
	dsp_runtime_t *runtime = opaque;

	teak_tcg_update_irq_lines(&runtime->core, lines);
	if (lines != 0) {
		dsp_runtime_wake(runtime);
		runtime->notify_activity(runtime->device_opaque);
	}
}

static void dsp_runtime_comm_changed(void *opaque, uint16_t flags, bool set) {
	dsp_runtime_t *runtime = opaque;

	runtime->notify_comm(runtime->device_opaque, flags, set);
	dsp_runtime_kick(runtime);
}

int dsp_events_lazy = 1;	/* el71-native: EL71_DSP_EVENTS_LAZY=0: every events change cuts the slice (old) */
static void dsp_runtime_events_changed(void *opaque) {
	dsp_runtime_t *runtime = opaque;
	/* el71-native: the slice was sized to end at the next peripheral event; an I2S register write (the DSP's
	 * interrupt handlers move the ring interrupt address ~27000 times a second under AAC) changes that event.
	 * The bus is synchronized to the access (timed device), so the new event is advanced_cycles + ev into the
	 * slice: only when that is before the slice end must the slice be cut (else the exit and the new slice cost
	 * a C round trip for nothing: the new slice would reach at least as far). */
	if (dsp_events_lazy && runtime->in_slice) {
		size_t ev = dsp_bus_get_cycles_until_event(runtime->bus);
		if (ev != SIZE_MAX)
			ev /= runtime->clock_divider;
		if (ev == SIZE_MAX || (size_t) runtime->core.advanced_cycles + ev >= runtime->slice_end)
			return;
	}
	teak_tcg_request_exit(&runtime->core);
}

static int64_t dsp_runtime_get_time_ns(void *opaque) {
	dsp_runtime_t *runtime = opaque;
	return runtime->get_time_ns(runtime->device_opaque);
}

static uint16_t dsp_runtime_program_read(void *opaque, uint32_t address) {
	dsp_runtime_t *runtime = opaque;
	const pmb887x_dsp_config_t *config = runtime->config;

	if (address >= PMB887X_DSP_ADDRESS_SPACE_WORDS) {
		DEBUG_LOG(&runtime->dbg, "program read outside address space: address=%05X pc=%05X\n", address, runtime->core.state.pc);
		return UINT16_MAX;
	}
	if (address >= config->program_bank_base) {
		size_t fixed_words = config->program_bank_base - config->program_rom_base;
		size_t bank_words = PMB887X_DSP_ADDRESS_SPACE_WORDS - config->program_bank_base;
		size_t bank_offset = fixed_words + runtime->active_program_bank * bank_words;

		return dsp_runtime_read_u16(runtime->program_rom +
			(bank_offset + address - config->program_bank_base) * sizeof(uint16_t));
	}
	return qatomic_read(&runtime->program[address]);
}

uint64_t dsp_program_writes;	/* el71-native debug: PRAM writes and their address range */
uint32_t dsp_program_write_min = 0xFFFFFFFFU, dsp_program_write_max;
static void dsp_runtime_program_write(void *opaque, uint32_t address, uint16_t value) {
	dsp_runtime_t *runtime = opaque;

	if (address >= PMB887X_DSP_ADDRESS_SPACE_WORDS) {
		DEBUG_LOG(&runtime->dbg, "program write outside address space: address=%05X value=%04X pc=%05X\n",
			address, value, runtime->core.state.pc);
		return;
	}
	if (address < DSP_RESET_VECTOR_WORDS)
		return;
	if (address >= runtime->config->program_rom_base)
		return;
	if (qatomic_read(&runtime->program[address]) == value)
		return;

	if (!qatomic_read(&runtime->program_warming))
		qatomic_set(&runtime->program_dirty, true);
	qatomic_set(&runtime->program[address], value);
	dsp_program_writes++;
	if (address < dsp_program_write_min)
		dsp_program_write_min = address;
	if (address > dsp_program_write_max)
		dsp_program_write_max = address;
	if (!qatomic_read(&runtime->pram_cache_active)) {
		runtime->program_generation++;
		dsp_runtime_update_program_context(runtime);
	}
	teak_tcg_request_exit(&runtime->core);
}

static bool dsp_runtime_program_should_invalidate(void *opaque, uint32_t address) {
	dsp_runtime_t *runtime = opaque;
	return address < runtime->config->program_rom_base && qatomic_read(&runtime->pram_cache_active);
}

static bool dsp_runtime_is_mmio(const dsp_runtime_t *runtime, uint16_t address) {
	return address >= runtime->config->mmio_base && address - runtime->config->mmio_base < runtime->config->mmio_size;
}

static void dsp_runtime_advance_cycles(void *opaque, size_t cycles) {
	dsp_runtime_t *runtime = opaque;
	dsp_bus_advance(runtime->bus, cycles * runtime->clock_divider);
}

static uint16_t dsp_runtime_data_read(void *opaque, uint32_t address) {
	dsp_runtime_t *runtime = opaque;
	uint16_t data_address = (uint16_t) address;

	if (dsp_runtime_is_mmio(runtime, data_address))
		return dsp_bus_read_at(runtime->bus, data_address, runtime->core.state.trace_pc);
	if (dsp_runtime_is_data_bank(runtime, data_address)) {
		if (runtime->bank_unmapped && runtime->active_data_bank < runtime->config->data_bank_count &&
			runtime->bank_nmapped < ARRAY_SIZE(runtime->bank_mapped)) {	/* lazy bank mapping: this page now */
			uint32_t page = data_address >> TEAK_DATA_PAGE_SHIFT;
			const uint16_t *bank = dsp_runtime_data_bank(runtime, runtime->active_data_bank);
			teak_data_map_read(&runtime->core, page << TEAK_DATA_PAGE_SHIFT, TEAK_DATA_PAGE_WORDS,
				bank + ((page << TEAK_DATA_PAGE_SHIFT) - runtime->config->data_bank_base));
			runtime->bank_mapped[runtime->bank_nmapped++] = (uint8_t) page;
		}
		return dsp_runtime_data_bank_read(runtime, data_address);
	}
	if (data_address >= runtime->config->shared_base)
		return qatomic_read(dsp_runtime_word(runtime, data_address));
	return runtime->data[data_address];
}

static void dsp_runtime_data_write(void *opaque, uint32_t address, uint16_t value) {
	dsp_runtime_t *runtime = opaque;
	uint16_t data_address = (uint16_t) address;

	if (dsp_runtime_is_mmio(runtime, data_address)) {
		dsp_bus_write_at(runtime->bus, data_address, value, runtime->core.state.trace_pc);
		return;
	}
	if (runtime->modulator != NULL &&
		(uint16_t) (data_address - runtime->modulator->ram_base) < runtime->modulator->ram_size)
		value &= runtime->modulator_ram_stored_bits;
	if (data_address >= runtime->config->shared_base) {
		uint16_t offset = data_address - runtime->config->shared_base;
		qatomic_set(dsp_runtime_word(runtime, data_address), value);
		DEBUG_LOG(&runtime->dbg, "shared write: address=%04X offset=%04X value=%04X pc=%05X\n", data_address,
			offset, value, runtime->core.state.trace_pc);
		return;
	}

	if (data_address < runtime->config->data_rom_base)
		runtime->data[data_address] = value;
}

static uint16_t dsp_runtime_bus_data_read(void *opaque, uint16_t address) {
	dsp_runtime_t *runtime = opaque;
	if (dsp_runtime_is_data_bank(runtime, address))
		return dsp_runtime_data_bank_read(runtime, address);
	return qatomic_read(dsp_runtime_word(runtime, address));
}

static void dsp_runtime_bus_data_write(void *opaque, uint16_t address, uint16_t value) {
	dsp_runtime_t *runtime = opaque;
	qatomic_set(dsp_runtime_word(runtime, address), value);
}

/* el71-native: plain data RAM only (no MMIO, data ROM bank, shared RAM or modulator RAM in the range) */
static uint16_t *dsp_runtime_ram_ptr(void *opaque, uint16_t address, uint16_t words) {
	dsp_runtime_t *runtime = opaque;
	const pmb887x_dsp_config_t *config = runtime->config;
	uint32_t end = (uint32_t) address + words;
	if (end > 0x10000U || words == 0)
		return NULL;
	if (address < config->mmio_base + config->mmio_size && end > config->mmio_base)
		return NULL;
	if (address < config->shared_base + config->shared_size && end > config->data_bank_base)
		return NULL;	/* data ROM banks and shared RAM */
	if (address < config->data_rom_base + 0U && end > config->data_rom_base)
		return NULL;
	if (runtime->modulator != NULL && address < runtime->modulator->ram_base + runtime->modulator->ram_size &&
		end > runtime->modulator->ram_base)
		return NULL;
	return &runtime->data[address];
}

static uint16_t dsp_runtime_external_read(void *opaque, uint32_t index) {
	dsp_runtime_t *runtime = opaque;
	return dsp_bus_external_read(runtime->bus, index);
}

static void dsp_runtime_external_write(void *opaque, uint32_t index, uint16_t value) {
	dsp_runtime_t *runtime = opaque;
	dsp_bus_external_write(runtime->bus, index, value);
}

static void dsp_runtime_map_data(dsp_runtime_t *runtime) {
	const pmb887x_dsp_config_t *config = runtime->config;
	uint32_t high_base = config->mmio_base + config->mmio_size;
	uint32_t high_words = PMB887X_DSP_ADDRESS_SPACE_WORDS - high_base;

	teak_data_map_read(&runtime->core, 0, config->shared_base, runtime->data);
	teak_data_map_read(&runtime->core, high_base, high_words, runtime->data + high_base);
	teak_data_map_write(&runtime->core, 0, config->data_rom_base, runtime->data);
	teak_data_map_write(&runtime->core, high_base, high_words, runtime->data + high_base);
}

dsp_runtime_t *dsp_runtime_create(
	const pmb887x_dsp_config_t *config,
	const uint8_t *program_rom,
	const uint8_t *data_rom,
	void *device_opaque,
	void (*notify_activity)(void *opaque),
	void (*notify_comm)(void *opaque, uint16_t flags, bool set),
	int64_t (*get_time_ns)(void *opaque),
	uint32_t (*ssc_transfer)(void *opaque, uint32_t value),
	const dsp_ports_t *ports,
	const DebugChannel *dbg
) {
	dsp_runtime_t *runtime;
	teak_memory_t memory;
	dsp_host_t host;
	size_t fixed_data_words = config->data_bank_base - config->data_rom_base;
	size_t data_bank_words = config->shared_base - config->data_bank_base;

#ifdef CONFIG_TCG_WASM64
	/* WASM PORT FAST PATH (removable): the runtime, with the core's state, at the bottom of memory (qemu/w64-low.h) */
	QEMU_BUILD_BUG_ON(W64_LOW_DSP + sizeof(dsp_runtime_t) > W64_LOW_CPU);
	runtime = w64_low_place(W64_LOW_DSP, sizeof(dsp_runtime_t));
	if (runtime == NULL)
#endif
	runtime = g_new0(dsp_runtime_t, 1);
	debug_channel_init_child(&runtime->dbg, dbg, "TCG");
	runtime->config = config;
	runtime->program_rom = program_rom;
	runtime->data_rom = data_rom;
	runtime->device_opaque = device_opaque;
	runtime->notify_activity = notify_activity;
	runtime->notify_comm = notify_comm;
	runtime->get_time_ns = get_time_ns;
	runtime->program = g_new0(uint16_t, PMB887X_DSP_ADDRESS_SPACE_WORDS);
	runtime->data = g_new0(uint16_t, PMB887X_DSP_ADDRESS_SPACE_WORDS);
	runtime->data_banks = g_new(uint16_t, config->data_bank_count * data_bank_words);
	for (size_t bank = 0; bank < config->data_bank_count; bank++) {
		const uint8_t *bank_data = data_rom + (fixed_data_words + bank * data_bank_words) * sizeof(uint16_t);

		dsp_runtime_load_words(runtime->data_banks + bank * data_bank_words, bank_data, data_bank_words);
	}
	runtime->active_program_bank = SIZE_MAX;
	runtime->active_data_bank = SIZE_MAX;
	runtime->clock_divider = 1;
	for (size_t i = 0; i < config->peripheral_count; i++) {
		if (config->peripherals[i].type == PMB887X_DSP_PERIPHERAL_MODULATOR)
			runtime->modulator = &config->peripherals[i];
	}
	runtime->modulator_ram_stored_bits = modulator_ram_stored_bits(config->hardware_version);

	host = (dsp_host_t) {
		.opaque = runtime,
		.ssc_opaque = device_opaque,
		.set_page = dsp_runtime_set_page,
		.set_core_disabled = dsp_runtime_set_core_disabled,
		.set_interrupt_lines = dsp_runtime_set_interrupt_lines,
		.comm_changed = dsp_runtime_comm_changed,
		.events_changed = dsp_runtime_events_changed,
		.get_time_ns = dsp_runtime_get_time_ns,
		.data_read = dsp_runtime_bus_data_read,
		.data_write = dsp_runtime_bus_data_write,
		.ram_ptr = dsp_runtime_ram_ptr,
		.ssc_transfer = ssc_transfer,
	};
	runtime->bus = dsp_bus_create(config, &host, ports, dbg);

	memory = (teak_memory_t) {
		.program = {
			.opaque = runtime,
			.read = dsp_runtime_program_read,
			.write = dsp_runtime_program_write,
			.should_invalidate = dsp_runtime_program_should_invalidate,
		},
		.data = {
			.opaque = runtime,
			.read = dsp_runtime_data_read,
			.write = dsp_runtime_data_write,
		},
		.external = {
			.opaque = runtime,
			.read = dsp_runtime_external_read,
			.write = dsp_runtime_external_write,
		},
		.cycle_opaque = runtime,
		.advance_cycles = dsp_runtime_advance_cycles,
		.cycle_sensitive_base = config->mmio_base,
		.cycle_sensitive_size = config->mmio_size,
		.wait_state_base = config->shared_base,
		.wait_state_size = config->shared_size,
		.wait_state_cycles = 2,
		.y_space_base = config->y_space_base,
	};

	teak_tcg_init(&runtime->core, &memory);
	/* el71-native: the block JIT keys mask ROM blocks by bank only, not by the PRAM generation in the context */
	teak_jit_set_layout(config->program_rom_base, config->program_bank_base, (uint32_t) config->program_bank_count);
	dsp_runtime_map_data(runtime);
	dsp_runtime_reset(runtime);
	return runtime;
}

void dsp_runtime_set_clock_hz(dsp_runtime_t *runtime, uint32_t frequency_hz) {
	dsp_bus_set_clock_hz(runtime->bus, frequency_hz);
}

void dsp_runtime_set_ms_clock_hz(dsp_runtime_t *runtime, uint32_t frequency_hz) {
	dsp_bus_set_ms_clock_hz(runtime->bus, frequency_hz);
}

void dsp_runtime_destroy(dsp_runtime_t *runtime) {
	if (runtime == NULL)
		return;

	dsp_bus_destroy(runtime->bus);
	g_free(runtime->data_banks);
	g_free(runtime->data);
	g_free(runtime->program);
	debug_channel_cleanup(&runtime->dbg);
#ifdef CONFIG_TCG_WASM64
	if (w64_low_release(runtime))
		return;
#endif
	g_free(runtime);
}

void dsp_runtime_reset(dsp_runtime_t *runtime) {
	const pmb887x_dsp_config_t *config = runtime->config;
	size_t program_fixed_words = config->program_bank_base - config->program_rom_base;
	size_t data_fixed_words = config->data_bank_base - config->data_rom_base;
	uint16_t rom_entry = config->program_rom_base + DSP_PROGRAM_ROM_ENTRY_OFFSET;

	dsp_runtime_load_words(runtime->program + config->program_rom_base, runtime->program_rom, program_fixed_words);
	dsp_runtime_load_words(runtime->data + config->data_rom_base, runtime->data_rom, data_fixed_words);
	/* P:0000 is the reset vector (TeakLite 4.41, 3.6.1); hardware holds a br to the ROM entry and ignores writes. */
	qatomic_set(&runtime->program[0], DSP_BRANCH_ALWAYS_WORD);
	qatomic_set(&runtime->program[1], rom_entry);

	dsp_bus_reset(runtime->bus);
	teak_tcg_reset(&runtime->core, rom_entry);
	runtime->program_generation++;
	dsp_runtime_update_program_context(runtime);

	if (qatomic_xchg(&runtime->program_warming, false))
		qatomic_set(&runtime->program_dirty, true);
	qatomic_set(&runtime->mutable_program_started, false);
	qatomic_set(&runtime->program_start, false);
	qatomic_set(&runtime->reschedule, false);
	qatomic_set(&runtime->idle, false);
	qatomic_set(&runtime->core_disabled, false);
	runtime->halted = false;
}

uint64_t dsp_slice_stats[5];	/* el71-native: slices, cycles asked, cut by a peripheral event, program / data bank switches */
static size_t dsp_runtime_get_event_cycles(const dsp_runtime_t *runtime) {
	return MAX(dsp_bus_get_cycles_until_event(runtime->bus) / runtime->clock_divider, (size_t) 1);
}

size_t dsp_slice_cap = DSP_SLICE_CYCLES;	/* el71-native: EL71_DSP_SLICE (dev/dsp_lle.c) */
size_t dsp_runtime_run(dsp_runtime_t *runtime, size_t max_cycles, bool *deferred) {
	uint64_t cache_compiles = runtime->core.cache_compiles;
	uint64_t cache_decoded_hits = runtime->core.cache_decoded_hits;
	uint64_t cache_fast_hits = runtime->core.cache_fast_hits;
	uint64_t jit_entries = runtime->core.jit_entries;
	uint64_t chain_links = runtime->core.chain_links;
	uint64_t chain_interrupts = runtime->core.chain_interrupts;
	uint64_t chain_exit_stops = runtime->core.chain_exit_stops;
	uint64_t chain_budget_stops = runtime->core.chain_budget_stops;
	uint64_t chain_cache_stops = runtime->core.chain_cache_stops;
	size_t slices = 0;
	size_t cycles = 0;

	*deferred = false;
	runtime->core.chain_exit_pc = 0;
	qatomic_set(&runtime->idle, false);

	while (cycles < max_cycles && !runtime->halted) {
		uint8_t block_repeat_level;
		uint32_t block_pc;
		size_t remaining_cycles = max_cycles - cycles;
		size_t event_cycles = dsp_runtime_get_event_cycles(runtime);
		size_t slice_cycles = MIN(MIN(remaining_cycles, dsp_slice_cap), event_cycles);
		dsp_slice_stats[0]++;
		dsp_slice_stats[1] += slice_cycles;
		if (event_cycles < remaining_cycles && event_cycles < dsp_slice_cap)
			dsp_slice_stats[2]++;
		bool mutable_program = runtime->core.state.pc < runtime->config->program_rom_base;
		bool new_program_lifecycle = !qatomic_read(&runtime->mutable_program_started);
		bool program_changed = qatomic_read(&runtime->program_dirty);
		bool first_mutable_execution = mutable_program && (new_program_lifecycle || program_changed);

		if (first_mutable_execution) {
			qatomic_set(&runtime->program_start_pc, runtime->core.state.pc);
			qatomic_set(&runtime->program_start, true);
			qatomic_set(&runtime->program_dirty, false);
			qatomic_set(&runtime->program_warming, true);
			qatomic_set(&runtime->mutable_program_started, true);
			qatomic_set(&runtime->pram_cache_active, true);

			size_t precompiled = teak_tcg_precompile_entry(&runtime->core, runtime->core.state.pc);
			DEBUG_LOG(&runtime->dbg, "cold program precompile: pc=%05X blocks=%zu\n", runtime->core.state.pc, precompiled);
		}

		if (qatomic_read(&runtime->core_disabled)) {
			uint8_t active_lines;

			dsp_bus_advance(runtime->bus, 0);
			active_lines = dsp_bus_get_irq_lines(runtime->bus);
			if (active_lines == 0) {
				qatomic_set(&runtime->idle, true);
				break;
			}
			qatomic_set(&runtime->core_disabled, false);
		}

		if (qatomic_read(&runtime->core.state.interrupt_request) != 0)	/* el71-native: no barrier when clear */
			qatomic_xchg(&runtime->core.state.interrupt_request, 0);
		teak_tcg_service_interrupt(&runtime->core);
		block_pc = runtime->core.state.pc;
		block_repeat_level = runtime->core.state.bcn;
		runtime->core.state.exit_reason = TEAK_EXIT_NONE;
		runtime->in_slice = true;
		runtime->slice_end = slice_cycles;
		bool slice_ok = teak_tcg_execute_slice(&runtime->core, slice_cycles);
		runtime->in_slice = false;
		if (!slice_ok) {
			if (runtime->core.translation_error == TEAK_TRANSLATION_ERROR_RETRY) {
				*deferred = true;
				break;
			}

			teak_insn_t instruction;
			uint32_t pc = runtime->core.translation_error_address;
			uint16_t word = teak_program_read(&runtime->core, pc);
			bool decoded = teak_decode(&runtime->core, pc, &instruction);

			DEBUG_LOG(&runtime->dbg, "native execution stopped: cpu=%s pc=%05X opcode=%04X op=%u decoded=%u error=%u lp=%u bcn=%u\n",
				runtime->config->name, pc, word, instruction.opcode, decoded, runtime->core.translation_error,
				runtime->core.state.lp, runtime->core.state.bcn);
			if (runtime->core.state.lp) {
				uint8_t slot = teak_block_repeat_slot(runtime->core.state.bcn);
				DEBUG_LOG(&runtime->dbg, "active block repeat: slot=%u start=%04X end=%04X lc=%04X\n", slot,
					runtime->core.state.block_repeat_start[slot], runtime->core.state.block_repeat_end[slot],
					runtime->core.state.block_repeat_lc[slot]);
			}
			runtime->halted = true;
			break;
		}

		cycles += runtime->core.last_block_cycles;
		slices++;
		if (qatomic_read(&runtime->reschedule) && qatomic_xchg(&runtime->reschedule, false))
			break;

		if (runtime->core.state.bcn != block_repeat_level)
			DEBUG_LOG(&runtime->dbg, "block repeat nesting: pc=%05X next=%05X bcn=%u->%u lp=%u\n", block_pc,
				runtime->core.state.pc, block_repeat_level, runtime->core.state.bcn, runtime->core.state.lp);
	}

	if (slices != 0) {
		DEBUG_LOG(&runtime->dbg, "slices=%zu jit=%"PRIu64" cycles=%zu run=%u idle=%u pc=%04X\n", slices,
			runtime->core.jit_entries - jit_entries, cycles, !runtime->halted, qatomic_read(&runtime->idle),
			runtime->core.state.pc);
		DEBUG_LOG(&runtime->dbg, "cache=%"PRIu64"/%"PRIu64" compile=%"PRIu64" chain=%"PRIu64" irq=%"PRIu64
			" stop=%"PRIu64"/%"PRIu64"/%"PRIu64" exit_pc=%04X\n",
			runtime->core.cache_fast_hits - cache_fast_hits,
			runtime->core.cache_decoded_hits - cache_decoded_hits,
			runtime->core.cache_compiles - cache_compiles, runtime->core.chain_links - chain_links,
			runtime->core.chain_interrupts - chain_interrupts,
			runtime->core.chain_exit_stops - chain_exit_stops,
			runtime->core.chain_budget_stops - chain_budget_stops,
			runtime->core.chain_cache_stops - chain_cache_stops, runtime->core.chain_exit_pc);
	}
	return cycles;
}

size_t dsp_runtime_advance_idle_until_event(dsp_runtime_t *runtime, size_t max_cycles) {
	size_t cycles = MIN(max_cycles, dsp_runtime_get_event_cycles(runtime));

	dsp_bus_advance_idle(runtime->bus, cycles * runtime->clock_divider);
	return cycles;
}

void dsp_runtime_advance_idle(dsp_runtime_t *runtime, size_t cycles) {
	if (cycles != 0)
		dsp_bus_advance_idle(runtime->bus, cycles * runtime->clock_divider);
}

void dsp_runtime_set_clock_divider(dsp_runtime_t *runtime, uint32_t divider) {
	g_assert(divider != 0);
	runtime->clock_divider = divider;
}

void dsp_runtime_update_time(dsp_runtime_t *runtime) {
	dsp_bus_update_time(runtime->bus);
}

bool dsp_runtime_is_running(const dsp_runtime_t *runtime) {
	return !runtime->halted;
}

bool dsp_runtime_is_idle(const dsp_runtime_t *runtime) {
	return qatomic_read(&runtime->idle);
}

bool dsp_runtime_needs_core_catchup(const dsp_runtime_t *runtime) {
	return dsp_bus_needs_core_catchup(runtime->bus);
}

bool dsp_runtime_take_program_start(dsp_runtime_t *runtime, uint32_t *pc) {
	if (!qatomic_xchg(&runtime->program_start, false))
		return false;

	*pc = qatomic_read(&runtime->program_start_pc);
	return true;
}

bool dsp_runtime_is_program_warming(const dsp_runtime_t *runtime) {
	return qatomic_read(&runtime->program_warming);
}

void dsp_runtime_finish_program_warmup(dsp_runtime_t *runtime) {
	qatomic_set(&runtime->program_warming, false);
	qatomic_set(&runtime->program_start, false);
}

uint16_t dsp_runtime_shared_read(dsp_runtime_t *runtime, uint16_t offset) {
	g_assert(offset < runtime->config->shared_size);
	return qatomic_read(dsp_runtime_word(runtime, runtime->config->shared_base + offset));
}

void dsp_runtime_shared_write(dsp_runtime_t *runtime, uint16_t offset, uint16_t value) {
	g_assert(offset < runtime->config->shared_size);
	qatomic_set(dsp_runtime_word(runtime, runtime->config->shared_base + offset), value);
}

uint64_t dsp_runtime_shared_read_bytes(dsp_runtime_t *runtime, size_t offset, size_t size) {
	uint64_t value = 0;
	size_t value_shift = 0;

	g_assert(size <= sizeof(value));
	g_assert(offset + size <= runtime->config->shared_size * sizeof(uint16_t));

	while (size != 0) {
		size_t word_offset = offset / sizeof(uint16_t);
		size_t byte_offset = offset % sizeof(uint16_t);
		size_t bytes = MIN(size, sizeof(uint16_t) - byte_offset);
		uint16_t word = dsp_runtime_shared_read(runtime, word_offset);
		uint16_t mask = bytes == sizeof(uint16_t) ? UINT16_MAX : UINT8_MAX;

		value |= ((uint64_t) ((word >> (byte_offset * 8)) & mask) << value_shift);

		offset += bytes;
		size -= bytes;
		value_shift += bytes * 8;
	}
	return value;
}

void dsp_runtime_shared_write_bytes(dsp_runtime_t *runtime, size_t offset, uint64_t value, size_t size) {
	size_t value_shift = 0;

	g_assert(size <= sizeof(value));
	g_assert(offset + size <= runtime->config->shared_size * sizeof(uint16_t));

	while (size != 0) {
		size_t word_offset = offset / sizeof(uint16_t);
		size_t byte_offset = offset % sizeof(uint16_t);
		size_t bytes = MIN(size, sizeof(uint16_t) - byte_offset);
		uint16_t field_mask = bytes == sizeof(uint16_t) ? UINT16_MAX : UINT8_MAX;
		uint16_t mask = (field_mask << (byte_offset * 8));
		uint16_t field = (((uint16_t) (value >> value_shift) << (byte_offset * 8)) & mask);
		uint16_t *word = dsp_runtime_word(runtime, runtime->config->shared_base + word_offset);
		uint16_t previous;
		uint16_t updated;

		do {
			previous = qatomic_read(word);
			updated = (previous & ~mask);
			updated |= field;
		} while (qatomic_cmpxchg(word, previous, updated) != previous);

		offset += bytes;
		size -= bytes;
		value_shift += bytes * 8;
	}
}

void dsp_runtime_set_request(dsp_runtime_t *runtime, size_t index, bool level) {
	if (!level)
		return;

	dsp_bus_set_request(runtime->bus, index, level);
	dsp_runtime_wake(runtime);
}

void dsp_runtime_set_input(dsp_runtime_t *runtime, size_t index, bool level) {
	dsp_bus_set_input(runtime->bus, index, level);
}

void dsp_runtime_set_iq_bus(dsp_runtime_t *runtime, IQBus *iq_bus) {
	dsp_bus_set_iq_bus(runtime->bus, iq_bus);
}

void dsp_runtime_commit_transmit(dsp_runtime_t *runtime, int64_t idle_until_ns) {
	dsp_bus_commit_transmit(runtime->bus, idle_until_ns);
}

void dsp_runtime_set_gsm_signal(
	dsp_runtime_t *runtime,
	pmb887x_dsp_gsm_signal_t signal,
	bool level,
	int64_t timestamp_ns
) {
	dsp_bus_set_gsm_signal(runtime->bus, signal, level, timestamp_ns);

	dsp_runtime_wake(runtime);
	runtime->notify_activity(runtime->device_opaque);
}

uint16_t dsp_runtime_get_outputs(dsp_runtime_t *runtime) {
	return dsp_bus_get_outputs(runtime->bus);
}

uint32_t dsp_runtime_get_pc(const dsp_runtime_t *runtime) {
	return qatomic_read(&runtime->core.state.pc);
}

uint32_t dsp_runtime_get_trace_pc(const dsp_runtime_t *runtime) {
	return qatomic_read(&runtime->core.state.trace_pc);
}

uint64_t dsp_runtime_get_cache_compiles(const dsp_runtime_t *runtime) {
	return qatomic_read(&runtime->core.cache_compiles);
}

uint16_t dsp_runtime_take_output_events(dsp_runtime_t *runtime) {
	return dsp_bus_take_output_events(runtime->bus);
}

uint16_t dsp_runtime_get_comm(dsp_runtime_t *runtime) {
	return dsp_bus_get_comm(runtime->bus);
}

void dsp_runtime_set_comm(dsp_runtime_t *runtime, uint16_t value) {
	dsp_bus_set_comm(runtime->bus, value);

	dsp_runtime_wake(runtime);
}

void dsp_runtime_clear_comm(dsp_runtime_t *runtime, uint16_t value) {
	dsp_bus_clear_comm(runtime->bus, value);

	dsp_runtime_wake(runtime);
}

uint16_t dsp_runtime_take_comm_clear(dsp_runtime_t *runtime) {
	return dsp_bus_take_comm_clear(runtime->bus);
}

uint16_t dsp_runtime_take_mcu_irqs(dsp_runtime_t *runtime) {
	return dsp_bus_take_mcu_irqs(runtime->bus);
}

uint16_t dsp_runtime_get_mcu_semaphores(dsp_runtime_t *runtime) {
	return dsp_bus_get_mcu_semaphores(runtime->bus);
}

void dsp_runtime_request_mcu_semaphores(dsp_runtime_t *runtime, uint16_t value) {
	dsp_bus_request_mcu_semaphores(runtime->bus, value);

	dsp_runtime_wake(runtime);
}

void dsp_runtime_release_mcu_semaphores(dsp_runtime_t *runtime, uint16_t value) {
	dsp_bus_release_mcu_semaphores(runtime->bus, value);

	dsp_runtime_wake(runtime);
}

/* el71-native: DSP cycles until the next peripheral event (the idle DSP thread sleeps that long) */
uint64_t dsp_runtime_cycles_until_event(const dsp_runtime_t *runtime) {
	return dsp_bus_get_cycles_until_event(runtime->bus) / runtime->clock_divider;
}

/* el71-native: DSP interrupt controller flag group (DE00 = group 0: MCU requests in bits 0..2) */
uint16_t dsp_runtime_get_irq_flags(dsp_runtime_t *runtime, size_t group) {
	return dsp_bus_get_irq_flags(runtime->bus, group);
}

/* el71-native debug: block trace ring (teak_interp.c, EL71_DSP_TRACE=1) and program words around the pc */
extern uint32_t *teak_trace_ring;
extern unsigned teak_trace_pos;
void dsp_runtime_debug_trace(dsp_runtime_t *runtime) {
	static unsigned dumps;
	if (teak_trace_ring == NULL || dumps++ >= 2)
		return;
	fprintf(stderr, "dsp-trace: stuck at %05x ctx %x; blocks:", runtime->core.state.pc, runtime->core.program_context);
	for (unsigned k = 0; k < 64; k++)
		fprintf(stderr, " %x", teak_trace_ring[(teak_trace_pos + k) & 63]);
	fprintf(stderr, "\ndsp-trace: words");
	for (uint32_t a = (runtime->core.state.pc & ~0xFU) - 0x40; a < (runtime->core.state.pc & ~0xFU) + 0x10; a++)
		fprintf(stderr, "%s%04x", (a & 15) == 0 ? "\ndsp-trace:   " : " ", teak_program_read(&runtime->core, a));
	fprintf(stderr, "\n");
}

/* el71-native: one-line core / interrupt state for the dsp-lle liveness report */
int dsp_runtime_debug_state(dsp_runtime_t *runtime, char *buf, size_t size) {
	const teak_state_t *s = &runtime->core.state;
	return snprintf(buf, size, "pc %05x ie %u imask %x pend %x lines %x lp %u bcn %u rep %u disabled %u idle %u "
		"irq flags %04x/%04x/%04x/%04x pending %04x/%04x/%04x/%04x sp %04x r %04x %04x %04x %04x %04x %04x %04x %04x "
		"a0 %09llx a1 %09llx",
		s->pc, s->ie, s->interrupt_mask, s->pending_interrupts, s->interrupt_lines, s->lp, s->bcn, s->repeat_active,
		qatomic_read(&runtime->core_disabled), qatomic_read(&runtime->idle),
		dsp_bus_get_irq_flags(runtime->bus, 0), dsp_bus_get_irq_flags(runtime->bus, 1),
		dsp_bus_get_irq_flags(runtime->bus, 2), dsp_bus_get_irq_flags(runtime->bus, 3),
		dsp_bus_get_irq_pending_flags(runtime->bus, 0), dsp_bus_get_irq_pending_flags(runtime->bus, 1),
		dsp_bus_get_irq_pending_flags(runtime->bus, 2), dsp_bus_get_irq_pending_flags(runtime->bus, 3), s->sp,
		s->r[0], s->r[1], s->r[2], s->r[3], s->r[4], s->r[5], s->r[6], s->r[7],
		(unsigned long long) s->a[0] & 0xFFFFFFFFFULL, (unsigned long long) s->a[1] & 0xFFFFFFFFFULL);
}

/* el71-native debug: data memory [0, words) to a file (through the core's data read path, no MMIO) */
void dsp_runtime_debug_dump_data(dsp_runtime_t *runtime, const char *path, uint32_t words) {
	FILE *f = fopen(path, "wb");
	if (f == NULL)
		return;
	for (uint32_t a = 0; a < words; a++) {
		uint16_t v = dsp_runtime_is_mmio(runtime, (uint16_t) a) ? 0 : dsp_runtime_data_read(runtime, a);
		fwrite(&v, 2, 1, f);
	}
	fclose(f);
}

/* el71-native debug: program RAM [0, program_rom_base) to a file */
void dsp_runtime_debug_dump_program(dsp_runtime_t *runtime, const char *path) {
	FILE *f = fopen(path, "wb");
	if (f == NULL)
		return;
	fwrite(runtime->program, 2, runtime->config->program_rom_base, f);
	fclose(f);
}

void dsp_runtime_debug_fill_data(dsp_runtime_t *runtime, uint32_t from, uint32_t to, uint16_t value) {
	for (uint32_t a = from; a < to; a++)
		if (!dsp_runtime_is_mmio(runtime, (uint16_t) a))
			dsp_runtime_data_write(runtime, a, value);
}
