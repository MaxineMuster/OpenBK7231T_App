// BL0937 pin finder for OpenBeken
//
// Phase 1 (5 s):  all free pins (role == None) are inputs with pull-up and interrupt.
//                 Pins with regular pulses are CF / CF1 (never driven).
//                 Pins with other edges are "noisy": an open SEL input (internal pull-down
//                 in the BL0937 against the MCU pull-up) sits near the switching threshold.
// Pull test (1 s): every other pin is read with pull-up and then with pull-down.
//                 Silent pins must follow the pulls. Noisy pins must read LOW with pull-down
//                 and their edge rate must drop strongly: a weakly held input calms down,
//                 an active output does not care about the internal pull.
//                 'force' skips this check (behaviour of the first version).
// Baseline (1 s): CF1 rate with all candidates at pull-down (= SEL LOW, not driven).
// Phase 2:        a group of candidates is driven HIGH (the only time pins are driven),
//                 then released to pull-down. If the CF1 rate changes, SEL is in the group.
//                 Noisy pins are tested one by one first, then divide and conquer for the
//                 rest: a negative left half means the right half contains SEL (no test).
//                 A negative test also refreshes the baseline (follows load drift).
// Confirm (4 s):  the single SEL hit is driven HIGH and released again, both must match.
//
// Needs mains on the BL0937 and a load of at least ~40 W during the scan.
// Non-blocking: one step per call of BL0937Scan_RunEverySecond().

#include "drv_bl0937_scan.h"
#include "../obk_config.h"

#if ENABLE_DRIVER_BL0937

#include <stdlib.h>
#include <string.h>
#include "../new_common.h"
#include "../cmnds/cmd_public.h"
#include "../hal/hal_pins.h"
#include "../logging/logging.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "drv_bl0937.h"

#define SCAN_P1_SECONDS   5       // length of phase 1
#define SCAN_MIN_EDGES    3       // min. edges in phase 1 to count as a pulse pin
#define SCAN_MAX_DHZ      200000  // 20 kHz (rates are in 0.1 Hz): faster is noise
#define SCAN_CHG_MIN_DHZ  50      // CF1 must reach at least 5 Hz in one SEL state
#define SCAN_CHG_RATIO    3       // and be at least this much higher than in the other
#define SCAN_READS        32      // digital reads per pin and pull state
#define SCAN_PD_EDGES     2       // edges with pull-down that are always accepted (switching)
#define SCAN_NOISE_DROP   8       // noisy pin: rate with pull-down must be this much lower
#define SCAN_STACK        80      // 64 noisy singles + split depth

#define PM(i)     ((uint64_t)1 << (i))
#define F_LEFT    1   // left half of a split, its sibling is on the stack below it
#define F_KNOWN   2   // contains SEL for sure (parent positive, sibling negative)
#define F_INV     4   // SEL inverted (valid with F_KNOWN)

#define LOGI(...) addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, __VA_ARGS__)
#define PNAME(p)  HAL_PIN_GetPinNameAlias(p)
#define HZ(r)     (unsigned)((r) / 10), (unsigned)((r) % 10)

typedef enum {
	SC_IDLE = 0, SC_P1, SC_PULL, SC_BASE,
	SC_HI_SETTLE, SC_HI_MEAS,
	SC_CF_HI_SETTLE, SC_CF_HI_MEAS, SC_CF_LO_SETTLE, SC_CF_LO_MEAS
} scState_t;
typedef struct { uint64_t m; int8_t cf1; uint8_t flags; } scEntry_t;

static volatile uint32_t s_cnt[PLATFORM_GPIO_MAX]; // free running, written by the ISR only
static uint32_t s_last[PLATFORM_GPIO_MAX];         // counter value at window start
static uint32_t s_rate[PLATFORM_GPIO_MAX];         // rate of the last window, 0.1 Hz
static uint32_t s_base[PLATFORM_GPIO_MAX];         // rate with all candidates at pull-down
static uint32_t s_p1Rate[PLATFORM_GPIO_MAX];       // rate in phase 1 (pull-up), 0.1 Hz
static uint32_t s_pdRef[PLATFORM_GPIO_MAX];        // counter right after switching to pull-down
static uint8_t s_upHi[PLATFORM_GPIO_MAX];          // HIGH reads of SCAN_READS with pull-up
static scState_t s_state = SC_IDLE;
static portTickType s_stamp, s_pdStamp;
static int s_ticks;
static int s_force;
static uint64_t s_excl, s_cand, s_pulse, s_noisy, s_drive, s_test;
static uint8_t s_testFlags;
static scEntry_t s_stack[SCAN_STACK];
static int s_sp;
static int s_nhits, s_hitSel, s_hitCf1, s_hitInv;
static int s_resValid, s_resSel, s_resCf1, s_resCf, s_resInv;

static void Scan_Isr(int pin)
{
	if(pin >= 0 && pin < PLATFORM_GPIO_MAX)
		s_cnt[pin]++;
}

#if PLATFORM_LN882H || PLATFORM_LN8825
static void Scan_NoopIsr(int pin)
{
	(void)pin;
}
#endif

static int Scan_Count(uint64_t m)
{
	int n = 0;
	for(; m; m &= m - 1)
		n++;
	return n;
}

static int Scan_First(uint64_t m)
{
	int i = 0;
	while(!(m & PM(i)))
		i++;
	return i;
}

static int Scan_IsCandidate(int i)
{
	if((s_excl & PM(i)) || PIN_GetPinRoleForPinIndex(i) != IOR_None)
		return 0;
#if PLATFORM_LN882H || PLATFORM_LN8825
	if(i > 12 && i < 19) // QSPI flash pins, touching them can crash the chip
		return 0;
#endif
	return 1;
}

// closes the current window: s_rate[] = rates (0.1 Hz) since the last call.
// Counters are never reset, so no ISR edge can be lost.
static void Scan_Window(void)
{
	portTickType now = xTaskGetTickCount();
	uint32_t ms = (uint32_t)(now - s_stamp) * portTICK_PERIOD_MS;
	int i;
	if(ms < 100)
		ms = 100;
	s_stamp = now;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		uint32_t c = s_cnt[i];
		s_rate[i] = (uint32_t)((uint64_t)(c - s_last[i]) * 10000u / ms);
		s_last[i] = c;
	}
}

// strong change of a CF1 rate between the two SEL states
static int Scan_Changed(uint32_t a, uint32_t b)
{
	uint32_t big = a > b ? a : b, small = a > b ? b : a;
	return big >= SCAN_CHG_MIN_DHZ && big > SCAN_CHG_RATIO * (small + 10);
}

static void Scan_Detach(int i)
{
	HAL_DetachInterrupt(i);
}

// HIGH = driven, otherwise released to pull-down (= SEL LOW without driving)
static void Scan_SetGroup(uint64_t m, int high)
{
	int i;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		if(!(m & PM(i)))
			continue;
		if(high)
			HAL_PIN_Setup_Output_Initial(i, 1); // no short LOW glitch before HIGH
		else
			HAL_PIN_Setup_Input_Pulldown(i);
	}
}

// pulse pins back to pull-up input, all others to pull-down (stops a floating SEL from
// toggling), interrupts off
static void Scan_ReleaseAll(void)
{
	int i;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		if(!(s_cand & PM(i)))
			continue;
		if(s_pulse & PM(i))
		{
			HAL_PIN_Setup_Input_Pullup(i);
			Scan_Detach(i);
		}
		else
		{
			HAL_PIN_Setup_Input_Pulldown(i);
			if(s_state <= SC_PULL)
				Scan_Detach(i); // later they are detached already
		}
	}
	s_state = SC_IDLE;
	BL0937_Init_Pins(); // bring the normal driver back
}

static void Scan_Stop(void)
{
	Scan_ReleaseAll();
}

// number of HIGH reads of SCAN_READS
static int Scan_HighReads(int i)
{
	int k, n = 0;
	for(k = 0; k < SCAN_READS; k++)
		if(HAL_PIN_ReadDigitalInput(i))
			n++;
	return n;
}

static void Scan_Push(uint64_t m, int cf1, uint8_t flags)
{
	if(!m || s_sp >= SCAN_STACK)
		return; // cannot overflow with <= 64 pins
	s_stack[s_sp].m = m;
	s_stack[s_sp].cf1 = (int8_t)cf1;
	s_stack[s_sp].flags = flags;
	s_sp++;
}

// group m contains SEL: single pin -> hit, otherwise split into two halves
static void Scan_Positive(uint64_t m, int cf1, int inv)
{
	uint64_t left = 0, rest = m;
	int n;
	if(Scan_Count(m) == 1)
	{
		int sel = Scan_First(m);
		LOGI("PinScan: SEL=%s (idx %i) switches CF1=%s (idx %i)%s",
			PNAME(sel), sel, PNAME(cf1), cf1, inv ? ", inverted" : "");
		if(s_nhits++ == 0)
		{
			s_hitSel = sel;
			s_hitCf1 = cf1;
			s_hitInv = inv;
		}
		return;
	}
	for(n = Scan_Count(m) / 2; n; n--)
	{
		uint64_t low = rest & (~rest + 1); // lowest set bit
		left |= low;
		rest &= ~low;
	}
	Scan_Push(rest, cf1, inv ? F_INV : 0); // right half, tested after the left one
	Scan_Push(left, cf1, F_LEFT);
}

static void Scan_Result(void)
{
	int i, cf = -1, cfCount = 0;

	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		if((s_pulse & PM(i)) && i != s_hitCf1)
		{
			cf = i;
			cfCount++;
		}
	}
	if(cfCount == 1)
	{
		s_resSel = s_hitSel;
		s_resCf1 = s_hitCf1;
		s_resCf = cf;
		s_resInv = s_hitInv;
		s_resValid = 1;
		LOGI("PinScan RESULT: SEL%s=%s (idx %i) CF1=%s (idx %i) CF=%s (idx %i) -> 'BL0937_PinScan apply' sets the roles",
			s_resInv ? "_n" : "", PNAME(s_resSel), s_resSel, PNAME(s_resCf1), s_resCf1, PNAME(cf), cf);
	}
	else
	{
		LOGI("PinScan: SEL and CF1 found, but %i CF candidates. %s",
			cfCount, cfCount ? "See phase 1 log." : "Connect a load (>=40W) and run again.");
	}
	Scan_ReleaseAll();
}

// all groups tested: confirm a single hit, otherwise report
static void Scan_Finish(void)
{
	if(s_nhits == 1)
	{
		Scan_SetGroup(PM(s_hitSel), 1);
		s_state = SC_CF_HI_SETTLE;
		return;
	}
	if(s_nhits == 0)
		LOGI("PinScan: no SEL found. SEL may have a role already, be excluded, held by the pull test ('BL0937_PinScan force' skips it), or the load/mains is missing.");
	else
		LOGI("PinScan: %i SEL candidates, ambiguous. Exclude pins (BL0937_PinScan <idx> ...) and run again.", s_nhits);
	Scan_ReleaseAll();
}

// takes the next group from the stack and drives it HIGH, or finishes the scan
static void Scan_NextTest(void)
{
	while(s_sp > 0)
	{
		scEntry_t e = s_stack[--s_sp];
		if(e.flags & F_KNOWN)
		{
			// parent positive and left sibling negative: no test needed
			Scan_Positive(e.m, e.cf1, (e.flags & F_INV) ? 1 : 0);
			continue;
		}
		s_test = e.m;
		s_testFlags = e.flags;
		Scan_SetGroup(s_test, 1);
		s_state = SC_HI_SETTLE;
		return;
	}
	Scan_Finish();
}

// end of phase 1: find pulse pins, read the others with pull-up, then switch to pull-down
static void Scan_EvalPhase1(void)
{
	int i;

	Scan_Window(); // s_rate[] = rates over the whole phase 1
	s_pulse = s_noisy = 0;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		uint32_t edges = s_last[i]; // counters started at 0 -> total of phase 1
		if(!(s_cand & PM(i)))
			continue;
		s_p1Rate[i] = s_rate[i];
		if(edges >= SCAN_MIN_EDGES && s_rate[i] < SCAN_MAX_DHZ)
		{
			s_pulse |= PM(i);
			LOGI("PinScan phase 1: %s (idx %i) pulses %u.%u Hz", PNAME(i), i, HZ(s_rate[i]));
			continue;
		}
		if(edges)
			s_noisy |= PM(i);
		s_upHi[i] = (uint8_t)Scan_HighReads(i);
	}
	if(!s_pulse)
	{
		LOGI("PinScan: no pulses found. Mains connected? Load >= 40W? Stopping.");
		Scan_Stop();
		return;
	}
	// pull-down on all non-pulse pins; the interrupt stays to see edges with pull-down
	Scan_SetGroup(s_cand & ~s_pulse, 0);
	// reference AFTER the switch: a noisy pin keeps toggling with pull-up until here
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
		s_pdRef[i] = s_cnt[i];
	s_pdStamp = xTaskGetTickCount();
	s_state = SC_PULL;
}

// pull test with pull-down, decides which pins may be driven, builds the test plan
static void Scan_EvalPull(void)
{
	uint64_t rest;
	uint32_t ms = (uint32_t)(xTaskGetTickCount() - s_pdStamp) * portTICK_PERIOD_MS;
	int i;

	Scan_Window(); // also the settle second for the baseline
	if(ms < 100)
		ms = 100;
	s_drive = 0;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		const char *why = 0;
		uint32_t pdEdges, pdRate;
		int pdHi, noisy;
		if(!(s_cand & PM(i)) || (s_pulse & PM(i)))
			continue;
		pdEdges = s_last[i] - s_pdRef[i];
		pdRate = (uint32_t)((uint64_t)pdEdges * 10000u / ms);
		pdHi = Scan_HighReads(i);
		noisy = (s_noisy & PM(i)) ? 1 : 0;
		if(pdHi)
			why = "HIGH with pull-down (held HIGH or active output)";
		else if(noisy)
		{
			// a weakly held input calms down with pull-down, an active output does not
			if(pdEdges > SCAN_PD_EDGES && (uint64_t)pdRate * SCAN_NOISE_DROP > s_p1Rate[i])
				why = "noise not reduced by pull-down (active output)";
		}
		else if(pdEdges > SCAN_PD_EDGES)
			why = "edges with pull-down only (active output)";
		else if(s_upHi[i] == 0)
			why = "LOW with pull-up too (held LOW)";
		else if(s_upHi[i] < SCAN_READS)
			why = "unstable with pull-up";
		if(why || noisy)
			LOGI("PinScan pull test: %s (idx %i) pull-up %u/%u HIGH %u.%u Hz, pull-down %u/%u HIGH %u.%u Hz -> %s%s",
				PNAME(i), i, (unsigned)s_upHi[i], SCAN_READS, HZ(s_p1Rate[i]),
				(unsigned)pdHi, SCAN_READS, HZ(pdRate),
				why ? why : "SEL-like, tested first",
				why ? (s_force ? ", driven anyway (force)" : ", not driven") : "");
		if(why && !s_force)
			continue;
		s_drive |= PM(i);
	}
	// from here on only the pulse pins need the interrupt
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
		if((s_cand & PM(i)) && !(s_pulse & PM(i)))
			Scan_Detach(i);

	if(!s_drive)
	{
		LOGI("PinScan: no pin left that may be driven as SEL. Stopping.");
		Scan_Stop();
		return;
	}
	// plan: noisy pins one by one first (popped first), then divide and conquer
	s_sp = 0;
	s_nhits = 0;
	rest = s_drive & ~s_noisy;
	Scan_Push(rest, -1, 0);
	for(i = PLATFORM_GPIO_MAX - 1; i >= 0; i--)
		if(s_drive & s_noisy & PM(i))
			Scan_Push(PM(i), -1, 0);
	LOGI("PinScan phase 2: %i pins may be driven (%i noisy first), %i pins not driven%s",
		Scan_Count(s_drive), Scan_Count(s_drive & s_noisy), Scan_Count(s_cand & ~s_pulse & ~s_drive),
		s_force ? " (force: pull test ignored)" : "");
	s_state = SC_BASE;
}

// pulse pin that changed strongly between s_base and s_rate, -1 if none.
// *inv = 1 if the rate fell with SEL HIGH. Two reacting pins count as an extra hit.
static int Scan_FindCf1(int *inv)
{
	int i, cf1 = -1;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		if(!(s_pulse & PM(i)) || !Scan_Changed(s_base[i], s_rate[i]))
			continue;
		if(cf1 >= 0)
			s_nhits++; // reported as ambiguous
		cf1 = i;
		// voltage (high rate) is expected with SEL=HIGH, otherwise SEL is inverted
		*inv = s_base[i] > s_rate[i];
	}
	return cf1;
}

static void Scan_EvalTest(void)
{
	int inv = 0, cf1 = Scan_FindCf1(&inv);

	Scan_SetGroup(s_test, 0); // released to pull-down
	if(cf1 >= 0)
	{
		Scan_Positive(s_test, cf1, inv);
	}
	else
	{
		memcpy(s_base, s_rate, sizeof(s_base)); // CF1 state unchanged: fresh baseline
		if((s_testFlags & F_LEFT) && s_sp > 0)
			s_stack[s_sp - 1].flags |= F_KNOWN; // left half negative -> right half has SEL
	}
	Scan_NextTest();
}

void BL0937Scan_RunEverySecond(void)
{
	int inv = 0;

	switch(s_state)
	{
	case SC_P1:
		if(++s_ticks >= SCAN_P1_SECONDS)
			Scan_EvalPhase1();
		break;
	case SC_PULL:
		Scan_EvalPull();
		break;
	case SC_BASE:
		Scan_Window();
		memcpy(s_base, s_rate, sizeof(s_base));
		Scan_NextTest();
		break;
	case SC_HI_SETTLE:
	case SC_CF_HI_SETTLE:
	case SC_CF_LO_SETTLE:
		Scan_Window(); // discard, SEL has just changed
		s_state = (scState_t)(s_state + 1);
		break;
	case SC_HI_MEAS:
		Scan_Window();
		Scan_EvalTest();
		break;
	case SC_CF_HI_MEAS:
		Scan_Window();
		Scan_SetGroup(PM(s_hitSel), 0);
		if(Scan_FindCf1(&inv) != s_hitCf1 || inv != s_hitInv || s_nhits != 1)
		{
			LOGI("PinScan: confirmation of SEL=%s failed (load changed?). Run again.", PNAME(s_hitSel));
			Scan_ReleaseAll();
			break;
		}
		s_state = SC_CF_LO_SETTLE;
		break;
	case SC_CF_LO_MEAS:
		Scan_Window();
		if(Scan_Changed(s_base[s_hitCf1], s_rate[s_hitCf1]))
		{
			LOGI("PinScan: CF1 did not return after releasing SEL=%s (load changed?). Run again.", PNAME(s_hitSel));
			Scan_ReleaseAll();
			break;
		}
		LOGI("PinScan: SEL=%s confirmed", PNAME(s_hitSel));
		Scan_Result();
		break;
	default:
		break;
	}
}

int BL0937Scan_IsActive(void)
{
	return s_state != SC_IDLE;
}

static void Scan_Start(void)
{
	int i, n;

	s_cand = 0;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
		if(Scan_IsCandidate(i))
			s_cand |= PM(i);
	n = Scan_Count(s_cand);
	if(n < 3)
	{
		addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "PinScan: only %i free pins, need at least 3", n);
		return;
	}
	LOGI("PinScan: %i free pins, starting%s. Keep mains and a load >= 40W connected. %s", n,
		s_force ? " with force" : "",
		s_force ? "ALL pins without a role and without pulses are driven HIGH!" : "Pins passing the pull test are driven HIGH!");

	memset((void *)s_cnt, 0, sizeof(s_cnt));
	memset(s_last, 0, sizeof(s_last));
	s_pulse = 0;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		if(!(s_cand & PM(i)))
			continue;
		HAL_PIN_Setup_Input_Pullup(i);
		HAL_AttachInterrupt(i, INTERRUPT_FALLING, Scan_Isr);
	}
	s_stamp = xTaskGetTickCount();
	s_ticks = 0;
	s_resValid = 0;
	s_state = SC_P1;
}

static commandResult_t CMD_PinScan(const void *context, const char *cmd, const char *args, int cmdFlags)
{
	const char *s = args ? args : "";

	while(*s == ' ')
		s++;
	if(!strncmp(s, "stop", 4))
	{
		if(s_state != SC_IDLE)
		{
			Scan_Stop();
			LOGI("PinScan: stopped");
		}
		return CMD_RES_OK;
	}
	if(!strncmp(s, "apply", 5))
	{
		if(!s_resValid)
		{
			addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "PinScan: no unambiguous result to apply");
			return CMD_RES_ERROR;
		}
		PIN_SetPinRoleForPinIndex(s_resSel, s_resInv ? IOR_BL0937_SEL_n : IOR_BL0937_SEL);
		PIN_SetPinRoleForPinIndex(s_resCf1, IOR_BL0937_CF1);
		PIN_SetPinRoleForPinIndex(s_resCf, IOR_BL0937_CF);
		CFG_Save_SetupTimer();
		BL0937_Init_Pins(); // use the new roles right away
		LOGI("PinScan: roles set and saved. Check voltage/current/power, then calibrate.");
		return CMD_RES_OK;
	}
	if(s_state != SC_IDLE)
	{
		addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "PinScan: already running ('BL0937_PinScan stop' aborts)");
		return CMD_RES_ERROR;
	}
	// optional: 'force' and a list of pin indexes to exclude
	s_force = strstr(s, "force") != NULL;
	s_excl = 0;
	while(*s)
	{
		char *end;
		long v = strtol(s, &end, 10);
		if(end == s)
		{
			s++;
			continue;
		}
		if(v >= 0 && v < PLATFORM_GPIO_MAX)
			s_excl |= PM(v);
		s = end;
	}
	Scan_Start();
	return CMD_RES_OK;
}

void BL0937Scan_Init(void)
{
	//cmddetail:{"name":"BL0937_PinScan","args":"[stop|apply|force] [ExcludedPinIndexes...]",
	//cmddetail:"descr":"Searches free pins for BL0937 CF, CF1 and SEL (needs mains and a load >= 40W). Pins with a role, pulse pins and pins held by an output (pull test) are never driven; 'force' skips the pull test. 'apply' sets the roles found, 'stop' aborts. Numbers are pin indexes to exclude.",
	//cmddetail:"fn":"CMD_PinScan","file":"driver/drv_bl0937_scan.c","requires":"",
	//cmddetail:"examples":"BL0937_PinScan<br>BL0937_PinScan 2 3<br>BL0937_PinScan force<br>BL0937_PinScan apply"}
	CMD_RegisterCommand("BL0937_PinScan", CMD_PinScan, NULL);
}

// close ENABLE_DRIVER_BL0937
#endif

