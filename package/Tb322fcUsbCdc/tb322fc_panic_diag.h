/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Included once by tb322fc_usb_console.c, after fb_draw_glyph.
 * This path stores classification state, never the panic text or a pointer.
 * No allocation, device access, sleeps, or waits for halted CPUs. */
#ifndef TB322FC_PANIC_DIAG_H
#define TB322FC_PANIC_DIAG_H

int tb322fc_diag_begin(unsigned long caller);
void tb322fc_diag_putc(char c);

#define YD_N(a) ((unsigned int)(sizeof(a) / sizeof((a)[0])))
#define YD_BYTES 768u
#define YD_RING 8192u
#define YD_COLS 56u
#define YD_BODY (1u << 24)
#define YD_CUT  (1u << 25)
#define YD_BUSY (1u << 26)
#define YD_HINT (1u << 27)
#define YD_OTHER 1u
#define YD_FIRST_TASK 18u
#define YD_FIRST_VAR 32u
#define YD_NO_EXEC 0xffffffffu

/* Every displayed name is a literal. Keep enums and indices private. */
static const char yd_names[][16] = {
	"-", "OTHER", "APFS_INODES", "VNODES", "VM OBJECTS", "BUF HEADERS",
	"NAMECACHE", "UBC INFO", "KALLOC.TYPE", "KALLOC.TYPE.VAR", "KALLOC.DATA",
	"IPC PORTS", "VM MAP ENTRIES", "THREADS", "TASKS", "OSDATA", "IOSURFACE", "PMAP",
	"KERNEL_TASK", "LAUNCHD", "WINDOWSERVER", "WATCHDOGD", "LOGINWINDOW",
	"FINDER", "DOCK", "LOGD", "CONFIGD", "OPENDIRECTORYD", "RUNNINGBOARDD"
};
_Static_assert(YD_N(yd_names) <= 32, "name set overflow");

/* Only publish the allocation class. The variable heap number is discarded.
 * Keep the suffix in a fixed table instead of rendering untrusted digits. */
#define YD_VAR_PREFIX "KALLOC.TYPE.VAR*."
#define YD_CLASS(n) YD_VAR_PREFIX #n
static const char yd_vars[][24] = {
	YD_CLASS(16), YD_CLASS(32), YD_CLASS(48), YD_CLASS(64), YD_CLASS(80),
	YD_CLASS(96), YD_CLASS(128), YD_CLASS(160), YD_CLASS(192), YD_CLASS(224),
	YD_CLASS(256), YD_CLASS(288), YD_CLASS(368), YD_CLASS(400), YD_CLASS(512),
	YD_CLASS(576), YD_CLASS(768), YD_CLASS(1024), YD_CLASS(1152), YD_CLASS(1280),
	YD_CLASS(1664), YD_CLASS(2048), YD_CLASS(3072), YD_CLASS(4096), YD_CLASS(6144),
	YD_CLASS(8192), YD_CLASS(12288), YD_CLASS(16384), YD_CLASS(32768)
};
_Static_assert(YD_N(yd_vars) < 32, "size set overflow");

enum {
	YD_UNKNOWN, YD_ZONE, YD_ZONE_WAIT, YD_DATA, YD_FETCH, YD_INSN, YD_UNALIGNED,
	YD_WATCH, YD_USER_WATCH, YD_SPACE, YD_OOM, YD_ASSERT, YD_STACK, YD_ZONE_ID,
	YD_INIT_EXIT, YD_INIT_FAIL, YD_PM, YD_PAGEOUT, YD_HALT, YD_CRIT, YD_PREINIT, YD_BIND_MAP, YD_BIND_UNMAP, YD_REASON_COUNT,
	YD_REQ, YD_MAX, YD_SERVICE
};
static const char yd_labels[][19] = {
	"UNCLASSIFIED", "ZONE MAP FULL", "ZONE MAP WAIT", "KERNEL DATA ABORT",
	"KERNEL FETCH ABORT", "UNDEFINED INSN", "UNALIGNED ABORT", "WATCHDOG TIMEOUT",
	"USER WATCHDOG", "NO SPACE", "OUT OF MEMORY", "ASSERTION FAILED", "STACK OVERFLOW",
	"ZONE REQUIRE", "INITPROC EXIT", "INITPROC START", "IO POWER TIMEOUT", "VM PAGEOUT",
	"HALT/RESET TIMEOUT", "CRITICAL EXIT", "PREINIT EXIT", "BINDFS MAP", "BINDFS UNMAP"
};
_Static_assert(YD_N(yd_labels) == YD_REASON_COUNT, "reason table mismatch");

static const struct {
	char key[36];
	uint8_t code;
} yd_rules[] = {
	{ "bindfs_pagein: ubc_upl_map()", YD_BIND_MAP }, { "bindfs_pagein: ubc_upl_unmap()", YD_BIND_UNMAP },
	{ "bindfs_pagein: ubc_upl_map_range", YD_BIND_MAP }, { "bindfs_pagein: ubc_upl_unmap_range", YD_BIND_UNMAP },
	{ "zone map exhausted", YD_ZONE }, { "zone map exhaustion:", YD_ZONE_WAIT },
	{ "unaligned kernel data abort", YD_UNALIGNED }, { "kernel data abort", YD_DATA },
	{ "kernel instruction fetch abort", YD_FETCH }, { "undefined kernel instruction", YD_INSN },
	{ "userspace watchdog timeout", YD_USER_WATCH }, { "watchdog timeout", YD_WATCH },
	{ "no space left", YD_SPACE }, { "enospc", YD_SPACE }, { "out of memory", YD_OOM },
	{ "assertion failed", YD_ASSERT }, { "stack overflow", YD_STACK },
	{ "zone_require failed", YD_ZONE_ID }, { "initproc exited", YD_INIT_EXIT },
	{ "initproc failed to start", YD_INIT_FAIL }, { "power state change timed out", YD_PM },
	{ "vm_pageout: no victim", YD_PAGEOUT },
	{ "halt/restart timed out", YD_HALT }, { "] exited", YD_CRIT },
	{ "lte preinit process exited", YD_PREINIT },
	{ "while allocating from zone [", YD_REQ }, { "likely due to memory leak in zone [", YD_MAX },
	{ "no checkins from ", YD_SERVICE }
};

struct yd_parser {
	uint32_t seen, word, mask, var_mask, proc_mask;
	uint8_t field, pos, var_pos, proc_pos, proc_id, digits, match[YD_N(yd_rules)];
};
static struct yd_parser yd_primary;
static uint32_t yd_exec, yd_record;
static uint32_t yd_bind;
static uint32_t yd_early, yd_stage;
static uint32_t yd_fault,yd_pc,yd_lr;
void tb522fu_exception_location(unsigned long pc,unsigned long lr,unsigned int esr);
void tb522fu_touch_note(unsigned int issue);

static uint32_t
yd_offset(unsigned long addr)
{
    extern vm_offset_t segKCTEXTEXECB;
    extern unsigned long segSizeKCTEXTEXEC;
    unsigned long base=segKCTEXTEXECB,size=segSizeKCTEXTEXEC;
    if(!base || !size || size>0x10000000ul || (addr&3ul) || addr<base || addr-base>=size)
        return YD_NO_EXEC;
    return (uint32_t)(addr-base)+1u;
}

void
tb522fu_exception_location(unsigned long pc,unsigned long lr,unsigned int esr)
{
    uint32_t zero=0;
    if(!__atomic_compare_exchange_n(&yd_fault,&zero,1u,0,__ATOMIC_ACQ_REL,__ATOMIC_RELAXED))return;
    yd_pc=yd_offset(pc);
    yd_lr=yd_offset(lr);
    __atomic_store_n(&yd_fault,0x100u|((esr>>26)&63u),__ATOMIC_RELEASE);
}

void tb522fu_touch_phase(unsigned int step);
void tb522fu_diag_early(unsigned long caller);

void
tb522fu_touch_phase(unsigned int step)
{
    __atomic_store_n(&yd_stage,step,__ATOMIC_RELEASE);
}

/* Record the first call site before console/debugger entry can fail.
 * No printing, allocation, panic arguments or absolute pointers here. */
void
tb522fu_diag_early(unsigned long caller)
{
    extern vm_offset_t segKCTEXTEXECB;
    extern unsigned long segSizeKCTEXTEXEC;
    unsigned long base=segKCTEXTEXECB, size=segSizeKCTEXTEXEC;
    uint32_t empty=0, value=YD_NO_EXEC;
    if(base && size && size<=0x10000000ul && !(caller&3ul) &&
       caller>=base && caller-base<size) {
        value=(uint32_t)(caller-base)+1u;
    }
    (void)__atomic_compare_exchange_n(&yd_early,&empty,value,0,__ATOMIC_RELEASE,__ATOMIC_RELAXED);
}

/* One packed event. No vnode names, pointers, page contents or credentials.
 * A later crash may be unrelated to this event, hence the LAST prefix. */
void tb322fc_diag_bindfs(unsigned int phase, unsigned int kr, unsigned int bytes);

void
tb322fc_diag_bindfs(unsigned int phase, unsigned int kr, unsigned int bytes)
{
	if (phase < 1u || phase > 4u || kr == 0u) {
		return;
	}
	/* This board uses 4 KiB pages. Round without adding to an untrusted size. */
	unsigned int pages = (bytes >> 12) + ((bytes & 4095u) != 0u);
	if (pages > 0xfffffu) {
		pages = 0xfffffu;
	}
	if (kr > 255u) {
		kr = 255u;
	}
	__atomic_store_n(&yd_bind, (phase << 28) | (kr << 20) | pages, __ATOMIC_RELEASE);
}

static uint8_t
yd_lower(uint8_t c)
{
	return (c >= 'A' && c <= 'Z') ? (uint8_t)(c + 'a' - 'A') : c;
}

/* Exact allowlist match within a single known field. No user-controlled
 * character is ever appended to a display string. */
static uint32_t
yd_name_mask(uint32_t mask, unsigned int at, uint8_t c)
{
	uint32_t next = 0;
	if (at >= sizeof(yd_names[0])) {
		return 0;
	}
	for (unsigned int i = 2; i < YD_N(yd_names); i++) {
		if ((mask & (1u << i)) && yd_lower((uint8_t)yd_names[i][at]) == yd_lower(c)) {
			next |= 1u << i;
		}
	}
	return next;
}

static uint32_t
yd_name_id(uint32_t mask)
{
	for (unsigned int i = 2; i < YD_N(yd_names); i++) {
		if (mask == (1u << i)) {
			return i;
		}
	}
	return YD_OTHER;
}

static uint32_t
yd_var(struct yd_parser *p, uint8_t c)
{
	static const char stem[] = "kalloc.type.var";
	const uint32_t n = sizeof(stem) - 1u;
	if (p->var_pos == 255u) {
		return 0;
	}
	if (!p->var_pos) {
		if (p->pos < n) {
			if (stem[p->pos] != c) {
				p->var_pos = 255u;
			}
		} else if (c == '.' && p->pos > n && p->pos <= n + 3u) {
			p->var_pos = 1;
			p->var_mask = (1u << YD_N(yd_vars)) - 1u;
		} else if (c == 'n' && p->pos == n) {
			p->var_pos = 254u;
		} else if (!(p->pos < n + 3u && c >= '0' && c <= '9')) {
			p->var_pos = 255u;
		}
		return 0;
	}
	if (p->var_pos == 254u) {
		p->var_pos = c == '.' ? 1u : 255u;
		p->var_mask = (1u << YD_N(yd_vars)) - 1u;
		return 0;
	}
	unsigned int idx = sizeof(YD_VAR_PREFIX) - 1u + p->var_pos - 1u;
	if (idx >= sizeof(yd_vars[0])) {
		p->var_pos = 255u;
		return 0;
	}
	for (unsigned int i = 0; i < YD_N(yd_vars); i++) {
		if ((p->var_mask & (1u << i)) && yd_vars[i][idx] != c) {
			p->var_mask &= ~(1u << i);
		}
		if (!c && (p->var_mask & (1u << i))) {
			return YD_FIRST_VAR + i;
		}
	}
	p->var_pos++;
	return 0;
}

/* kern_exit.c formats critical exits as "[CS_KILLED ]name[pid] exited".
 * Recognize only fixed system names. The PID is never retained. */
static void
yd_process(struct yd_parser *p, uint8_t c)
{
	if (c == '[') {
		p->proc_id = (uint8_t)yd_name_id(yd_name_mask(p->proc_mask, p->proc_pos, 0));
		p->digits = 1u;
	} else if (p->digits && p->digits <= 11u) {
		if (c == ']' && p->digits > 1u) {
			p->digits = 12u;
		} else if (c >= '0' && c <= '9' && p->digits < 11u) {
			p->digits++;
		} else {
			p->digits = 0;
		}
	} else if (c == ']') {
		p->digits = 0;
	}
	if (c <= 32u) {
		p->proc_pos = 0;
	} else if (p->proc_pos < sizeof(yd_names[0])) {
		uint32_t mask = p->proc_pos ? p->proc_mask : (~0u << YD_FIRST_TASK);
		p->proc_mask = yd_name_mask(mask, p->proc_pos, c);
		p->proc_pos++;
	}
}

static void
yd_feed(struct yd_parser *p, uint8_t c)
{
	if (p->seen >= YD_BYTES) {
		p->word |= YD_CUT;
		return;
	}
	p->seen++;
	c = yd_lower(c);
	if (c > 32u && c < 127u) {
		p->word |= YD_BODY;
	}
	if (p->field) {
		int service = p->field == YD_SERVICE;
		if (service ? (c <= 32u || c == ',' || c == ':') : c == ']') {
			uint32_t id = yd_name_id(yd_name_mask(p->mask, p->pos, 0));
			uint32_t var = service ? 0 : yd_var(p, 0);
			if (var) {
				id = var;
			}
			p->word |= id << (p->field == YD_MAX ? 16 : 8);
			p->field = 0;
		} else if (p->pos < sizeof(yd_vars[0]) && c) {
			if (!service) {
				(void)yd_var(p, c);
			}
			p->mask = c ? yd_name_mask(p->mask, p->pos, c) : 0;
			p->pos++;
		} else {
			p->mask = 0;
			p->var_pos = 255u;
		}
		return;
	}
	if (!(p->word & 255u)) {
		yd_process(p, c);
	}
	for (unsigned int i = 0; i < YD_N(yd_rules); i++) {
		const char *s = yd_rules[i].key;
		uint8_t n = p->match[i], k = yd_rules[i].code;
		n = (s[n] == c && c) ? (uint8_t)(n + 1u) : (uint8_t)(s[0] == c);
		if (s[n] == 0) {
			uint32_t reason = p->word & 255u;
			if (k == YD_CRIT && !reason) {
				if (p->digits == 12u) {
					p->word |= YD_CRIT | ((uint32_t)p->proc_id << 8);
				}
			} else if (k < YD_REASON_COUNT && !reason) {
				p->word |= k;
			} else if (((k == YD_REQ || k == YD_MAX) && reason == YD_ZONE) ||
			    (k == YD_SERVICE && (reason == YD_WATCH || reason == YD_USER_WATCH))) {
				unsigned int shift = k == YD_MAX ? 16u : 8u;
				if (!(p->word & (255u << shift))) {
					uint32_t task_mask = ~0u << YD_FIRST_TASK;
					p->field = k;
					p->mask = k == YD_SERVICE ? task_mask : ~task_mask;
					p->pos = 0;
					p->var_pos = 0;
				}
			}
			n = 0;
		}
		p->match[i] = n;
	}
}

/* The first DBOP_PANIC owns the stream. Offsets use the running fileset's
 * __TEXT_EXEC segment, including kexts. No absolute PC is retained. */
int
tb322fc_diag_begin(unsigned long caller)
{
	extern vm_offset_t segKCTEXTEXECB;
	extern unsigned long segSizeKCTEXTEXEC;
	unsigned long base = segKCTEXTEXECB, size = segSizeKCTEXTEXEC;
	uint32_t value = YD_NO_EXEC, empty = 0;
	if (base && size && size <= 0x10000000ul && !(caller & 3ul) &&
	    caller >= base && caller - base < size) {
		value = (uint32_t)(caller - base) + 1u;
	}
	if (!__atomic_compare_exchange_n(&yd_exec, &empty, value, 0, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
		return 0;
	}
	/* If the early console is still active, stop its ordinary GOP echo
	 * before XNU sends the raw header and body to the existing sink. */
	__atomic_store_n(&fb_active, 0, __ATOMIC_RELEASE);
	return 1;
}

void
tb322fc_diag_putc(char c)
{
	uint32_t old = yd_primary.word;
	if (!(old & YD_CUT)) {
		yd_feed(&yd_primary, (uint8_t)c);
		if (yd_primary.word != old) {
			__atomic_store_n(&yd_record, yd_primary.word, __ATOMIC_RELEASE);
		}
	}
	consdebug_putc(c); /* Existing XNU sink, exactly once. */
}

static uint8_t
yd_byte(uint64_t at)
{
	return ring[at % ELDEN_RING_BYTES];
}

/* Match only XNU's two whole-line panic prefixes. No ordinary USB/status
 * log message is accepted as the panic. Hold the existing lock only for a
 * bounded read and skip if an interrupted CPU already owns it. */
static int
yd_take(uint64_t *at, uint64_t end, const char *s)
{
	uint64_t pos = *at;
	while (*s) {
		if (pos >= end || yd_byte(pos++) != (uint8_t)*s++) {
			return 0;
		}
	}
	*at = pos;
	return 1;
}

static int
yd_header(uint64_t *at, uint64_t end)
{
	uint64_t pos = *at;
	if (yd_take(at, end, "panic: ")) {
		return 1;
	}
	if (!yd_take(&pos, end, "panic(cpu ")) {
		return 0;
	}
	uint64_t start = pos;
	while (pos < end && pos - start < 3u && yd_byte(pos) >= '0' && yd_byte(pos) <= '9') {
		pos++;
	}
	if (pos == start || !yd_take(&pos, end, " caller 0x")) {
		return 0;
	}
	start = pos;
	while (pos < end && pos - start < 16u) {
		uint8_t c = yd_lower(yd_byte(pos));
		if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) {
			break;
		}
		pos++;
	}
	if (pos == start || !yd_take(&pos, end, "): ")) {
		return 0;
	}
	*at = pos;
	return 1;
}

static uint32_t
yd_fallback(void)
{
	struct yd_parser hint = {0};
	if (!trylock(&ring_lock)) {
		return YD_BUSY;
	}
	uint64_t end = ring_end;
	uint64_t at = end > YD_RING ? end - YD_RING : 0;
	int bol = at == 0;
	while (at < end) {
		if (bol && yd_header(&at, end)) {
			while (at < end && !(hint.word & YD_CUT)) {
				uint8_t c = yd_byte(at++);
				if (c == '\r' || c == '\n') {
					break;
				}
				yd_feed(&hint, c);
			}
			hint.word |= YD_HINT;
			break;
		}
		uint8_t c = yd_byte(at++);
		bol = c == '\r' || c == '\n';
	}
	unlock(&ring_lock);
	return hint.word;
}

static const char *
yd_name(unsigned int id)
{
	if (id >= YD_FIRST_VAR && id - YD_FIRST_VAR < YD_N(yd_vars)) {
		return yd_vars[id - YD_FIRST_VAR];
	}
	return yd_names[id < YD_N(yd_names) ? id : YD_OTHER];
}

static unsigned int
yd_text(char *line, unsigned int at, const char *trusted)
{
	while (at < YD_COLS && *trusted) {
		line[at++] = *trusted++;
	}
	return at;
}

static unsigned int
yd_number(char *line, unsigned int at, uint32_t value)
{
	char digits[10];
	unsigned int n = 0;
	do {
		digits[n++] = (char)('0' + (value % 10u));
		value /= 10u;
	} while (value && n < sizeof(digits));
	while (n && at < YD_COLS) {
		line[at++] = digits[--n];
	}
	return at;
}

static void
yd_bind_line(char *line, uint32_t event)
{
	static const char phases[][8] = {"", "MAP", "SMALL", "UNMAP", "RETRIED"};
	uint32_t step = event >> 28;
	if (step && step < YD_N(phases)) {
		unsigned int n = yd_text(line, 0, "LAST BIND ");
		n = yd_text(line, n, phases[step]);
		n = yd_number(line, yd_text(line, n, " KR"), (event >> 20) & 255u);
		(void)yd_number(line, yd_text(line, n, " P"), event & 0xfffffu);
	}
}

static void
yd_phase_line(char *line, uint32_t step, uint32_t early)
{
    static const char names[][16]={"OFF","WAIT DISPLAY","NO DISPLAY","BOARD","OPEN","RESOURCES",
       "HID FAMILY","HID START","PINS","CHIP","ARM","READY","EDGE","CONTACT","CLEANUP","QUEUED","NO WORKER"};
    unsigned int n=yd_text(line,0,"NVT ");
    if (step < YD_N(names)) {
        n=yd_text(line,n,names[step]);
    } else if (step>=1000u && step<2000u) {
        n=yd_number(line,yd_text(line,n,"STOP "),step-1000u);
    } else {
        n=yd_text(line,n,"UNKNOWN");
    }
    if (early && early!=YD_NO_EXEC) {
        n=yd_text(line,n," EARLY+");
        for(unsigned int i=0;i<8u && n<YD_COLS;i++){
            line[n++]="0123456789ABCDEF"[((early-1u)>>(28u-4u*i))&15u];
        }
    } else if(early) {
        (void)yd_text(line,n," EARLY UNKNOWN");
    }
}

/* The original 16x32 glyph is too small on a 3840 pixel wide screen.
 * Double both axes there without changing normal console rendering. */
static void
yd_big(uint32_t col, uint32_t row, uint8_t ch)
{
	uint32_t x = 16u + col * 32u, y = 16u + row * 64u;
	const uint8_t *glyph = &iso_font[(uint32_t)ch * 16u];
	for (uint32_t dy = 0; dy < 64u; dy++) {
		volatile uint32_t *dst = (volatile uint32_t *)(fb_base + (uintptr_t)(y + dy) * fb_stride);
		uint8_t bits = glyph[dy / 4u];
		for (uint32_t dx = 0; dx < 32u; dx++) {
			dst[x + dx] = (bits & (1u << (dx / 4u))) ? fb_fg : fb_bg;
		}
	}
}

static unsigned int
yd_show_offset(char *line,unsigned int n,uint32_t value)
{
    if (!value || value==YD_NO_EXEC)return yd_text(line,n,"UNKNOWN");
    for (unsigned int i=0;i<8u && n<YD_COLS;i++)
        line[n++]="0123456789ABCDEF"[((value-1u)>>(28u-i*4u))&15u];
    return n;
}

/* Temporary status after a failed touch start. Reuse only the existing
 * visible GOP mapping, never re-enable the console or touch the cursor. */
void
tb522fu_touch_note(unsigned int issue)
{
    uint32_t w=fb_w,h=fb_h,stride=fb_stride;
    if(!issue || issue>=1000u || !fb_base || (fb_base&3u) || w<2000u || w>8192u ||
       h<352u || h>1536u || (stride&3u) || stride<w*4u || stride>65536u ||
       fb_base>~(uintptr_t)0-(uintptr_t)h*stride ||
       __atomic_load_n(&fb_active,__ATOMIC_ACQUIRE) ||
       __atomic_load_n(&panic_once,__ATOMIC_ACQUIRE) || !trylock(&fb_lock))return;
    char line[YD_COLS];
    for (unsigned int i=0;i<YD_COLS;i++)line[i]=' ';
    (void)yd_number(line,yd_text(line,0,"NVT STOP "),issue);
    for(uint32_t col=0;col<12u;col++){
        if(__atomic_load_n(&panic_once,__ATOMIC_ACQUIRE))break;
        yd_big(col,2,(uint8_t)line[col]);
    }
#if defined(__aarch64__) || defined(__arm64__)
    __asm__ volatile ("dsb sy" ::: "memory");
#endif
    unlock(&fb_lock);
}

/* The caller already owns panic_once and disabled interrupts. This paints
 * one fixed panel even after fb_release. Do not wait on fb_lock or move the
 * ordinary text cursor. No mapping, hardware query, printf, or raw log. */
static void
tb322fc_diag_draw(void)
{
	uint32_t w = fb_w, h = fb_h, stride = fb_stride;
	if (!fb_base || (fb_base & 3u) || w < 320u || w > 8192u || h < 200u || h > 1536u ||
	    (stride & 3u) || stride < w * 4u || stride > 65536u ||
	    fb_base > ~(uintptr_t)0 - (uintptr_t)h * stride) {
		return;
	}
	__atomic_store_n(&fb_active, 0, __ATOMIC_RELEASE);
	int big = w >= 2000u && h >= 352u;
	uint32_t cols = (w - 32u) / (big ? 32u : 16u);
	if (cols > YD_COLS) {
		cols = YD_COLS;
	}
	uint32_t exec = __atomic_load_n(&yd_exec, __ATOMIC_ACQUIRE);
    uint32_t early=__atomic_load_n(&yd_early,__ATOMIC_ACQUIRE);
    uint32_t step=__atomic_load_n(&yd_stage,__ATOMIC_ACQUIRE);
	uint32_t rec = __atomic_load_n(&yd_record, __ATOMIC_ACQUIRE);
	if (!(rec & YD_BODY)) {
		rec = yd_fallback();
	}
	uint32_t reason = rec & 255u;
	uint32_t first = (rec >> 8) & 255u, second = (rec >> 16) & 255u;
	const char *what = (rec & YD_BODY) ?
	    yd_labels[reason < YD_REASON_COUNT ? reason : 0] : "NO BODY";
	for (uint32_t row = 0; row < 5u; row++) {
		char line[YD_COLS];
		for (unsigned int i = 0; i < YD_COLS; i++) {
			line[i] = ' ';
		}
		unsigned int n = 0;
		if (row == 0) {
			n = yd_text(line, 0, "TB322FC PANIC ");
			n = yd_text(line, n, (rec & YD_HINT) ? "HINT" : (exec ? "CORE" : "NONE"));
			n = yd_text(line, n, active ? "  USB ON" : "  USB OFF");
			if (trace_ev || trace_a || trace_b) {
				(void)yd_text(line, n, " TRACE");
			}
		} else if (row == 1) {
			n = yd_text(line, 0, what);
			if (rec & YD_BUSY) {
				(void)yd_text(line, n, " RING BUSY");
			} else if (rec & YD_CUT) {
				(void)yd_text(line, n, " [CUT]");
			}
		} else if (row == 2) {
            if (step || early) {
                yd_phase_line(line,step,early);
            } else if (reason == YD_ZONE) {
				n = yd_text(line, yd_text(line, 0, "REQ "), yd_name(first));
				if (cols >= 54u) {
					(void)yd_text(line, yd_text(line, n, " MAX "), yd_name(second));
				}
			} else if (reason == YD_WATCH || reason == YD_USER_WATCH) {
				(void)yd_text(line, yd_text(line, 0, "CHECKIN "), yd_name(first));
			}
		} else if (row == 3) {
			uint32_t f=__atomic_load_n(&yd_fault,__ATOMIC_ACQUIRE);
            if(f&0x100u){
                n=yd_show_offset(line,yd_text(line,0,"PC+"),yd_pc);
                n=yd_show_offset(line,yd_text(line,n," LR+"),yd_lr);
                (void)yd_number(line,yd_text(line,n," EC "),f&63u);
            } else if (reason == YD_ZONE && cols < 54u) {
				(void)yd_text(line, yd_text(line, 0, "MAX "), yd_name(second));
			} else if (reason == YD_CRIT) {
				(void)yd_text(line, yd_text(line, 0, "TASK "), yd_name(first));
			} else if (reason == YD_INIT_EXIT || reason == YD_INIT_FAIL) {
				(void)yd_text(line, 0, "TASK INITPROC");
			} else {
				yd_bind_line(line, __atomic_load_n(&yd_bind, __ATOMIC_ACQUIRE));
			}
		} else if ((!exec || exec == YD_NO_EXEC) && (!early || early==YD_NO_EXEC)) {
            (void)yd_text(line, 0, "EXEC UNKNOWN");
		} else {
			if (!exec || exec==YD_NO_EXEC) {
                exec=early;
                n=yd_text(line,0,"EARLY+");
            } else {
                n = yd_text(line, 0, "EXEC+");
            }
			for (unsigned int i = 0; i < 8u; i++) {
				line[n + i] = "0123456789ABCDEF"[((exec - 1u) >> (28u - 4u * i)) & 15u];
			}
		}
		fb_fg = row == 0 ? 0x00ff5555u : row == 1 ? 0x00ffe066u : 0x00ffffffu;
		for (uint32_t col = 0; col < cols; col++) {
			if (big) {
				yd_big(col, row, (uint8_t)line[col]);
			} else {
				fb_draw_glyph(col, row, (uint8_t)line[col]);
			}
		}
	}
#if defined(__aarch64__) || defined(__arm64__)
	__asm__ volatile ("dsb sy" ::: "memory");
#endif
}

#endif
