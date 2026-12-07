// BL0937 pin finder for OpenBeken
//
// Phase 1: all free pins (role == None) become inputs with pull-up and interrupt.
//          Pins that show regular pulses are CF / CF1 candidates.
// Phase 2: every remaining free pin is driven LOW and then HIGH as a SEL candidate.
//          If the pulse rate of exactly one pulse pin changes strongly, that
//          pin is CF1 and the driven pin is SEL. The pulse pin that stays
//          constant is CF.
//
// Needs mains on the BL0937 and a load of at least ~40 W during the scan.
// The scan is non-blocking: one step per call of BL0937Scan_RunEverySecond().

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

#define SCAN_MAX_PULSE      8
#define SCAN_P1_SECONDS     6      // length of phase 1
#define SCAN_P1_MIN_COUNT   3      // min. edges in phase 1 to count as a pulse pin
#define SCAN_P1_MAX_HZ      20000  // faster than this is considered noise
#define SCAN_CHANGE_MIN_HZ  5.0f   // CF1 must reach at least this in one SEL state
#define SCAN_CHANGE_RATIO   3.0f   // and be at least this much higher than in the other

typedef enum {
	SC_IDLE = 0,
	SC_P1,
	SC_P2_NEXT,
	SC_P2_LO_SETTLE,
	SC_P2_LO_MEASURE,
	SC_P2_HI_SETTLE,
	SC_P2_HI_MEASURE
} scState_t;

static volatile uint32_t g_cnt[PLATFORM_GPIO_MAX];
static uint32_t g_snap[PLATFORM_GPIO_MAX];
static scState_t g_state = SC_IDLE;
static uint64_t g_excl = 0;
static int g_ticks;
static portTickType g_stamp;

static int g_cand[PLATFORM_GPIO_MAX];
static int g_ncand;
static int g_pulse[SCAN_MAX_PULSE];
static float g_pulseHz[SCAN_MAX_PULSE];
static int g_npulse;
static int g_selPos;   // position in g_cand during phase 2
static int g_curSel;   // pin currently driven as SEL candidate
static float g_loHz[SCAN_MAX_PULSE];

static int g_hitSel[SCAN_MAX_PULSE];
static int g_hitCf1[SCAN_MAX_PULSE];
static int g_hitInv[SCAN_MAX_PULSE];
static int g_nhits;

static int g_resValid = 0;
static int g_resSel, g_resCf1, g_resCf, g_resInv;

static void Scan_Isr(int pin)
{
	if(pin >= 0 && pin < PLATFORM_GPIO_MAX)
		g_cnt[pin]++;
}

static void Scan_NoopIsr(int pin)
{
	(void)pin;
}

static int Scan_IsCandidate(int i)
{
	if(i < 0 || i >= PLATFORM_GPIO_MAX)
		return 0;
	if(g_excl & ((uint64_t)1 << i))
		return 0;
	// everything configured in the pin config (relay, LED, button, UART roles, ...) is left alone
	if(PIN_GetPinRoleForPinIndex(i) != IOR_None)
		return 0;
#if PLATFORM_LN882H || PLATFORM_LN8825
	// QSPI flash pins, touching them can crash the chip
	if(i > 12 && i < 19)
		return 0;
#endif
	return 1;
}

// copies and resets all counters, returns the length of the window in seconds
static float Scan_Window(void)
{
	portTickType now = xTaskGetTickCount();
	float sec = (float)(now - g_stamp) * (float)portTICK_PERIOD_MS / 1000.0f;
	int i;
	g_stamp = now;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		g_snap[i] = g_cnt[i];
		g_cnt[i] = 0;
	}
	if(sec < 0.1f)
		sec = 0.1f;
	return sec;
}

static void Scan_ReleasePins(void)
{
	int i;
	for(i = 0; i < g_ncand; i++)
	{
		int p = g_cand[i];
		HAL_PIN_Setup_Input_Pullup(p);
#if PLATFORM_LN882H || PLATFORM_LN8825
		// HAL_DetachInterrupt() there only clears the handler and not the pending IRQ flag,
		// so a harmless handler stays attached instead
		HAL_AttachInterrupt(p, INTERRUPT_FALLING, Scan_NoopIsr);
#else
		HAL_DetachInterrupt(p);
#endif
	}
}

static void Scan_Finish(void)
{
	int k, j;
	char buf[160];

	Scan_ReleasePins();
	g_resValid = 0;

	if(g_nhits == 1)
	{
		int cfCount = 0, cf = -1;
		for(k = 0; k < g_npulse; k++)
		{
			if(g_pulse[k] != g_hitCf1[0])
			{
				cf = g_pulse[k];
				cfCount++;
			}
		}
		if(cfCount == 1)
		{
			g_resSel = g_hitSel[0];
			g_resCf1 = g_hitCf1[0];
			g_resCf = cf;
			g_resInv = g_hitInv[0];
			g_resValid = 1;
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
				"PinScan RESULT: SEL%s=%s (idx %i)  CF1=%s (idx %i)  CF=%s (idx %i)  -> 'BL0937_PinScan apply' sets the roles",
				g_resInv ? "_n" : "", HAL_PIN_GetPinNameAlias(g_resSel), g_resSel,
				HAL_PIN_GetPinNameAlias(g_resCf1), g_resCf1, HAL_PIN_GetPinNameAlias(g_resCf), g_resCf);
		}
		else if(cfCount == 0)
		{
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
				"PinScan: SEL=%s (idx %i), CF1=%s (idx %i) found, but no CF pulses. Connect a load (>=40W) and run again.",
				HAL_PIN_GetPinNameAlias(g_hitSel[0]), g_hitSel[0], HAL_PIN_GetPinNameAlias(g_hitCf1[0]), g_hitCf1[0]);
		}
		else
		{
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
				"PinScan: SEL=%s (idx %i), CF1=%s (idx %i); CF is one of the other pulse pins (%i candidates, see log above).",
				HAL_PIN_GetPinNameAlias(g_hitSel[0]), g_hitSel[0], HAL_PIN_GetPinNameAlias(g_hitCf1[0]), g_hitCf1[0], cfCount);
		}
	}
	else if(g_nhits == 0)
	{
		buf[0] = 0;
		for(k = 0; k < g_npulse; k++)
		{
			j = (int)strlen(buf);
			snprintf(buf + j, sizeof(buf) - j, "%s(%.1fHz) ", HAL_PIN_GetPinNameAlias(g_pulse[k]), g_pulseHz[k]);
		}
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
			"PinScan: no SEL found. Pulse pins: %s. SEL may have a role already, be excluded, or the load/mains is missing.",
			buf);
	}
	else
	{
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
			"PinScan: %i SEL candidates, result is ambiguous. Exclude pins that are not meant (BL0937_PinScan <idx> ...) and run again.",
			g_nhits);
	}

	g_state = SC_IDLE;
	// bring the normal driver back (interrupts for the configured/default pins)
	BL0937_Init_Pins();
}

static void Scan_EvalPhase1(void)
{
	int i;
	float sec = Scan_Window();

	g_npulse = 0;
	for(i = 0; i < g_ncand; i++)
	{
		int p = g_cand[i];
		float hz = (float)g_snap[p] / sec;
		if(g_snap[p] >= SCAN_P1_MIN_COUNT && hz < (float)SCAN_P1_MAX_HZ)
		{
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "PinScan phase 1: pulses on %s (idx %i), %.1f Hz",
				HAL_PIN_GetPinNameAlias(p), p, hz);
			if(g_npulse < SCAN_MAX_PULSE)
			{
				g_pulse[g_npulse] = p;
				g_pulseHz[g_npulse] = hz;
				g_npulse++;
			}
		}
		else if(hz >= (float)SCAN_P1_MAX_HZ)
		{
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "PinScan phase 1: %s (idx %i) is noisy (%.0f Hz), ignored",
				HAL_PIN_GetPinNameAlias(p), p, hz);
		}
	}

	if(g_npulse == 0)
	{
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "PinScan: no pulses found. Mains connected? Load >= 40W? Stopping.");
		g_nhits = 0;
		Scan_ReleasePins();
		g_state = SC_IDLE;
		BL0937_Init_Pins();
		return;
	}
	g_nhits = 0;
	g_selPos = -1;
	g_state = SC_P2_NEXT;
}

static void Scan_NextSel(void)
{
	// find next candidate that is not a pulse pin
	for(;;)
	{
		int k, isPulse = 0, p;
		g_selPos++;
		if(g_selPos >= g_ncand)
		{
			Scan_Finish();
			return;
		}
		p = g_cand[g_selPos];
		for(k = 0; k < g_npulse; k++)
			if(g_pulse[k] == p)
				isPulse = 1;
		if(isPulse)
			continue;
		g_curSel = p;
		break;
	}
	HAL_PIN_Setup_Output(g_curSel);
	HAL_PIN_SetOutputValue(g_curSel, 0);
	g_state = SC_P2_LO_SETTLE;
}

void BL0937Scan_RunEverySecond(void)
{
	int k;
	float sec;

	switch(g_state)
	{
	case SC_P1:
		g_ticks++;
		if(g_ticks >= SCAN_P1_SECONDS)
			Scan_EvalPhase1();
		break;
	case SC_P2_NEXT:
		Scan_NextSel();
		break;
	case SC_P2_LO_SETTLE:
		Scan_Window(); // discard, SEL has just changed
		g_state = SC_P2_LO_MEASURE;
		break;
	case SC_P2_LO_MEASURE:
		sec = Scan_Window();
		for(k = 0; k < g_npulse; k++)
			g_loHz[k] = (float)g_snap[g_pulse[k]] / sec;
		HAL_PIN_SetOutputValue(g_curSel, 1);
		g_state = SC_P2_HI_SETTLE;
		break;
	case SC_P2_HI_SETTLE:
		Scan_Window();
		g_state = SC_P2_HI_MEASURE;
		break;
	case SC_P2_HI_MEASURE:
		sec = Scan_Window();
		for(k = 0; k < g_npulse; k++)
		{
			float lo = g_loHz[k];
			float hi = (float)g_snap[g_pulse[k]] / sec;
			float big = lo > hi ? lo : hi;
			float small = lo > hi ? hi : lo;
			if(big >= SCAN_CHANGE_MIN_HZ && big > SCAN_CHANGE_RATIO * (small + 1.0f))
			{
				addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
					"PinScan phase 2: SEL=%s (idx %i) switches %s (idx %i): LOW %.1f Hz, HIGH %.1f Hz",
					HAL_PIN_GetPinNameAlias(g_curSel), g_curSel, HAL_PIN_GetPinNameAlias(g_pulse[k]), g_pulse[k], lo, hi);
				if(g_nhits < SCAN_MAX_PULSE)
				{
					g_hitSel[g_nhits] = g_curSel;
					g_hitCf1[g_nhits] = g_pulse[k];
					// voltage (high rate) is expected with SEL=HIGH, otherwise the SEL is inverted
					g_hitInv[g_nhits] = (lo > hi) ? 1 : 0;
					g_nhits++;
				}
			}
		}
		// back to a neutral input
		HAL_PIN_Setup_Input_Pullup(g_curSel);
		g_state = SC_P2_NEXT;
		break;
	default:
		break;
	}
}

int BL0937Scan_IsActive(void)
{
	return g_state != SC_IDLE;
}

static void Scan_Start(void)
{
	int i;
	char buf[200];

	g_ncand = 0;
	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
	{
		if(Scan_IsCandidate(i))
			g_cand[g_ncand++] = i;
	}
	if(g_ncand < 3)
	{
		addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "PinScan: only %i free pins, need at least 3", g_ncand);
		return;
	}
	buf[0] = 0;
	for(i = 0; i < g_ncand; i++)
	{
		int j = (int)strlen(buf);
		if(j > (int)sizeof(buf) - 12)
			break;
		snprintf(buf + j, sizeof(buf) - j, "%s ", HAL_PIN_GetPinNameAlias(g_cand[i]));
	}
	addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "PinScan: %i free pins: %s", g_ncand, buf);
	addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER,
		"PinScan: starting, takes about %i s. Keep mains and a load >= 40W connected. Pins without a role are driven!",
		SCAN_P1_SECONDS + g_ncand * 5);

	for(i = 0; i < PLATFORM_GPIO_MAX; i++)
		g_cnt[i] = 0;
	for(i = 0; i < g_ncand; i++)
	{
		HAL_PIN_Setup_Input_Pullup(g_cand[i]);
		HAL_AttachInterrupt(g_cand[i], INTERRUPT_FALLING, Scan_Isr);
	}
	g_stamp = xTaskGetTickCount();
	g_ticks = 0;
	g_nhits = 0;
	g_resValid = 0;
	g_state = SC_P1;
}

static commandResult_t CMD_PinScan(const void *context, const char *cmd, const char *args, int cmdFlags)
{
	if(args != 0 && strncmp(args, "stop", 4) == 0)
	{
		if(g_state != SC_IDLE)
		{
			Scan_ReleasePins();
			g_state = SC_IDLE;
			BL0937_Init_Pins();
			addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "PinScan: stopped");
		}
		return CMD_RES_OK;
	}
	if(args != 0 && strncmp(args, "apply", 5) == 0)
	{
		if(!g_resValid)
		{
			addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "PinScan: no unambiguous result to apply");
			return CMD_RES_ERROR;
		}
		PIN_SetPinRoleForPinIndex(g_resSel, g_resInv ? IOR_BL0937_SEL_n : IOR_BL0937_SEL);
		PIN_SetPinRoleForPinIndex(g_resCf1, IOR_BL0937_CF1);
		PIN_SetPinRoleForPinIndex(g_resCf, IOR_BL0937_CF);
		CFG_Save_SetupTimer();
		addLogAdv(LOG_INFO, LOG_FEATURE_ENERGYMETER, "PinScan: roles set and saved. Check voltage/current/power, then calibrate.");
		return CMD_RES_OK;
	}
	if(g_state != SC_IDLE)
	{
		addLogAdv(LOG_ERROR, LOG_FEATURE_ENERGYMETER, "PinScan: already running ('BL0937_PinScan stop' aborts)");
		return CMD_RES_ERROR;
	}
	// optional: list of pin indexes to exclude
	g_excl = 0;
	if(args != 0)
	{
		const char *s = args;
		while(*s)
		{
			char *end;
			long v = strtol(s, &end, 10);
			if(end == s)
			{
				s++;
				continue;
			}
			if(v >= 0 && v < 64)
				g_excl |= ((uint64_t)1 << v);
			s = end;
		}
	}
	Scan_Start();
	return CMD_RES_OK;
}

void BL0937Scan_Init(void)
{
	//cmddetail:{"name":"BL0937_PinScan","args":"[stop|apply|ExcludedPinIndexes...]",
	//cmddetail:"descr":"Searches free pins for BL0937 CF, CF1 and SEL (needs mains and a load >= 40W). 'apply' sets the roles found, 'stop' aborts. Pins with a role are not touched, numbers are pin indexes to exclude too.",
	//cmddetail:"fn":"CMD_PinScan","file":"driver/drv_bl0937_scan.c","requires":"",
	//cmddetail:"examples":"BL0937_PinScan<br>BL0937_PinScan 2 3<br>BL0937_PinScan apply"}
	CMD_RegisterCommand("BL0937_PinScan", CMD_PinScan, NULL);
}

// close ENABLE_DRIVER_BL0937
#endif
