#include "drv_DCF77.h"
#include "../obk_config.h"

#if (ENABLE_DRIVER_DCF77)

#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include "../cmnds/cmd_public.h"
#include "../hal/hal_pins.h"
#include "../logging/logging.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "../libraries/obktime/obktime.h"	// for dateToEpoch()
#include "drv_deviceclock.h"

/*
 * DCF77 driver - overview
 * =======================
 *
 * DCF77 sends one pulse (carrier reduction) per second, the length of the pulse is the bit value:
 *
 *	100 ms pulse = "0"
 *	200 ms pulse = "1"
 *
 * In second 59 there is no pulse at all - this "missing pulse" marks the start of the next minute.
 * The 59 bits (second 0..58) received during one minute describe the time of the NEXT minute,
 * so the time is valid exactly at the edge that ends the minute mark (= second :00).
 *
 * Bit layout (second = bit number):
 *
 *	 0	start of minute, always 0
 *	 1-14	weather info / civil warning (not used here)
 *	15	call bit (antenna)
 *	16	announcement of DST switch
 *	17,18	Z1,Z2: 10 = CEST (summer time), 01 = CET (winter time)  (written as Z1 Z2)
 *	19	announcement of leap second
 *	20	start of time information, always 1
 *	21-27	minute (BCD)		28 parity minute
 *	29-34	hour (BCD)		35 parity hour
 *	36-41	day of month (BCD)
 *	42-44	weekday (1 = Monday .. 7 = Sunday)
 *	45-49	month (BCD)
 *	50-57	year within century (BCD)
 *	58	parity date (bits 36..57)
 *
 * How we receive the signal:
 *
 *	- the ISR does nothing but store the tick (ms) of every edge in a small ring buffer
 *	- DCF77_QuickTick() takes the edges from the buffer and evaluates the time BETWEEN two edges
 *	  ("gap"). We don't care whether an edge is rising or falling, so it does not matter if the
 *	  receiver module has an inverted output or not. Pulses and pauses alternate, so we always
 *	  know what kind of gap must come next:
 *
 *		expecting pulse:  40 .. 250 ms	-> pulse (100 / 200 ms) -> one bit
 *		expecting pause: 650 .. 1000 ms	-> pause (900 / 800 ms)
 *		                1500 .. 2100 ms	-> minute mark (1900 / 1800 ms)
 *		everything else			-> error, wait for next minute mark
 *
 *	- parity and fixed bits are checked "on the fly" while receiving
 *	- when a minute mark follows 59 bits (and the next pulse is a valid bit 0), the frame is handed
 *	  over to DCF77_OnEverySecond() together with the tick of the minute mark. There it's decoded and
 *	  the clock is set, if the frame is consistent with the previous one.
 *
 * Code size: all detailed log messages are only compiled with DCF77_DEBUG 1.
 */

//#define DCF77_DEBUG 1
#ifndef DCF77_DEBUG
#define DCF77_DEBUG 0
#endif
#if DCF77_DEBUG
#define DCF_LOG(...) addLogAdv(LOG_DEBUG, LOG_FEATURE_RAW, __VA_ARGS__)
#else
#define DCF_LOG(...) do {} while (0)
#endif

// Some platforms can trigger an interrupt on both edges ("CHANGE").
// All others can only trigger on rising OR falling edge, so after every interrupt we switch
// to the other edge in DCF77_QuickTick(). Which edge we start with doesn't matter.
#if PLATFORM_W600 || PLATFORM_W800 || PLATFORM_LN882H || PLATFORM_ESP8266 || PLATFORM_ESPIDF
#define IRQ_raise_and_fall 1
#endif

// ---------------------------------------------------------------------------
// Timing (all values in ms)
// ---------------------------------------------------------------------------
#define DCF77_GLITCH_MS      40		// two edges closer than this are a spike (noise) - both edges are dropped
#define DCF77_PULSE_MAX_MS  250		// longest valid pulse (a "1" is 200 ms)
#define DCF77_PAUSE_MIN_MS  650		// shortest valid pause between two pulses (800 ms after a "1")
#define DCF77_PAUSE_MAX_MS 1000		// longest valid pause between two pulses (900 ms after a "0")
#define DCF77_MARK_MIN_MS  1500		// minute mark: pause after bit 58 is 1800 or 1900 ms ...
#define DCF77_MARK_MAX_MS  2100		// ... (pulse of second 59 is missing)
#define DCF77_EDGE_BUF        8		// size of ring buffer for edges - must be a power of 2 (used as mask)

// option flags (arguments of "startDriver DCF77 ...")
#define OPT_HTTPSTAT  1			// "httpstat"  : show status line on main page
#define OPT_PULLUP    2			// "pullup"    : pull-up instead of pull-down (e.g. open collector output)
#define OPT_NOCONFIRM 4			// "noconfirm" : set time on every valid frame, don't wait for a second one

int GPIO_DCF77 = -1;			// pin of DCF77 signal, -1 = no pin
static uint8_t opts;			// OPT_xxx flags
// max duration for "0" bit and min duration of "1" bit - might be overridden by command line ("end0=" / "start1=")
// pulses between end0 and start1 are ambiguous and are treated as error (for bits 17..58)
static uint8_t end0 = 150;
static uint8_t start1 = 150;
#ifndef IRQ_raise_and_fall
static OBKInterruptType act_IRQ = INTERRUPT_RISING;	// actual edge if platform can't do "CHANGE"
#endif

// ---------------------------------------------------------------------------
// ISR -> QuickTick: ring buffer with the tick (ms) of every edge
//
//	edge_head is only written by the ISR, edge_tail only by QuickTick.
//	Both are uint8_t, so reading/writing them is atomic. They are never masked when stored,
//	only when used as index - so (head - tail) is the number of unread edges, even after
//	an overflow of the uint8_t (256 is a multiple of DCF77_EDGE_BUF).
// ---------------------------------------------------------------------------
static volatile uint32_t edge_ms[DCF77_EDGE_BUF];
static volatile uint8_t edge_head;
static uint8_t edge_tail;

// ---------------------------------------------------------------------------
// Receiver state (only used inside QuickTick)
// ---------------------------------------------------------------------------
static uint32_t t_prev, t_pend;		// t_prev: last edge already evaluated, t_pend: newest edge, not evaluated yet
static bool have_prev, have_pend;	// t_prev / t_pend are valid
static bool rx_expect_pulse;		// next gap must be a pulse (else: pause or minute mark)
static bool rx_synced;			// true after a minute mark: we know which bit is the next one
static uint8_t rx_count;		// number of bits received since last minute mark
static uint8_t rx_par;			// running parity (see rx_gap())
static uint64_t rx_bits;		// received bits, see rx_gap() how they are stored
static bool rx_frame;			// complete frame in frame_bits/frame_ms, waiting for check of bit 0

// ---------------------------------------------------------------------------
// QuickTick -> OnEverySecond: one complete frame
//
//	QuickTick only writes frame_bits/frame_ms while frame_ready is false and sets frame_ready
//	afterwards. OnEverySecond copies both values and then clears frame_ready.
//	So the frame is never changed while it's read, even if both functions run in different tasks.
// ---------------------------------------------------------------------------
static volatile bool frame_ready;
static uint64_t frame_bits;		// bit n = second n (LSB = bit 0)
static uint32_t frame_ms;		// tick of the edge ending the minute mark = second :00 of the decoded minute

// ---------------------------------------------------------------------------
// OnEverySecond / HTTP state
// ---------------------------------------------------------------------------
static uint64_t dcfbits_last;		// backup of last frame to show on main page if requested
static uint32_t last_epoch, last_ms;	// UTC and tick of last decoded frame (for confirmation), last_epoch 0 = none
static uint32_t lastset;		// g_secondsElapsed on last setting of time - 0 = never
					// (no extra flag needed: when the first frame arrives, the device runs > 60 s)

// ---------------------------------------------------------------------------
// Ticks in ms
//
//	xTaskGetTickCount() * portTICK_PERIOD_MS will overflow after 2^32 ms (~49.7 days).
//	This is no problem, as long as we only use differences of unsigned values (t2 - t1),
//	never compare them with "<" or ">".
// ---------------------------------------------------------------------------
static uint32_t get_ms_tick(void) {
#ifdef PLATFORM_W600
	// W600/W800: xTaskGetTickCount() is of type "portTickType", all others "TickType_t" , W600 has no definition for TickType_t
	// TickType_t doesn't appear in this function, but it's needed for the macro portTICK_PERIOD_MS, which
	// (as in FreeRTOS: ((TickType_t)1000 / configTICK_RATE_HZ)) contains a cast to TickType_t - keep this typedef!
	typedef portTickType TickType_t;
#endif
	return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

// ---------------------------------------------------------------------------
// Receiver (only called from QuickTick)
//
// Evaluate one gap: d = time between two edges, t = tick of the later edge
// ---------------------------------------------------------------------------
static void rx_gap(uint32_t d, uint32_t t) {
#if DCF77_DEBUG
	bool par_err = false;		// error is a parity error (only for the log)
#endif
	if (rx_expect_pulse) {
		// ---- gap must be a pulse ----
		rx_expect_pulse = false;
		if (d < DCF77_GLITCH_MS || d > DCF77_PULSE_MAX_MS) goto error;
		if (!rx_synced) return;			// don't know the bit number yet - wait for minute mark
		uint8_t n = rx_count;			// number of this bit (= second)
		// (rx_count is incremented at the end, only for a valid bit - so on an error it's the number
		// of the faulty bit, for the log)
		uint8_t bit = d > end0;			// pulse longer than a "0" -> "1"
		// more than 60 bits (59 + leap second): we missed the minute mark
		// ambiguous pulse length (between end0 and start1): error - but ignore length errors in bits 0..16
		// (weather info / call bit / DST announcement), we don't use them. From bit 17 on (Z1, Z2, time) they count.
		if (n >= 60 || (n >= 17 && bit && d < start1)) goto error;
		// Bit 0 is always 0 and it's the first pulse after the minute mark. Only if it's valid, the
		// minute mark was real and the frame is handed over to OnEverySecond. Example why this is needed:
		// a spike shortly before the end of the minute mark may look like the end of the mark - then
		// frame_ms would be too early and the clock might be set 1 s wrong. In that case the "pulse"
		// measured from the spike to the next edge has an invalid length and we get here with an error.
		if (n == 0) {
			if (bit) goto error;
			frame_ready = rx_frame;
			rx_frame = false;
		}
		// Parity "on the fly"
		//	DCF77 uses even parity: data bits + parity bit together have an even number of "1".
		//	So we xor all bits from 21 on into rx_par - at the parity bits 28, 35 and 58 rx_par must be 0.
		//	And since it's 0 then, it's automatically the correct start value for the next field.
		//	Note: parity only detects an odd number of wrong bits - that's why the time is only set
		//	if two frames are consistent (see OnEverySecond).
		if (n > 20) rx_par ^= bit;
		if ((n == 28 || n == 35 || n == 58) && rx_par) {
#if DCF77_DEBUG
			par_err = true;
#endif
			goto error;
		}
		// Store the bit
		//	Instead of "bits |= 1ULL << n" (a 64 bit shift by a variable count - expensive on a 32 bit MCU,
		//	may even be a library call) we shift the register right by 1 and insert the new bit at
		//	position 58. After 59 bits, bit 0 (second 0) has arrived at position 0, bit 58 is still at 58:
		//
		//	after bit 0:   b0 at 58
		//	after bit 1:   b0 at 57, b1 at 58
		//	...
		//	after bit 58:  b0 at 0, ..., b58 at 58
		//
		//	Nice side effect: bits of an older frame are pushed out, so we never have to clear rx_bits.
		//	Bit 59 (only on a leap second, always 0) is not stored, otherwise the frame would be shifted.
		if (n < 59) rx_bits = (rx_bits >> 1) | ((uint64_t)bit << 58);
		rx_count = n + 1;
		return;
	}
	// ---- gap after a pulse: pause or minute mark ----
	rx_expect_pulse = true;
	if (d >= DCF77_PAUSE_MIN_MS && d <= DCF77_PAUSE_MAX_MS) return;	// normal pause
	if (d < DCF77_MARK_MIN_MS || d > DCF77_MARK_MAX_MS) goto error;
	// A long gap is not necessarily a minute mark - a missing pulse (weak signal) looks just the same!
	// It's a minute mark only, if 59 bits (60 with leap second, more is an error above) were received since
	// the last one. Otherwise we just start a new frame (if it was a missing pulse, the next "minute mark"
	// will be at the wrong bit count, too, and we will sync again on the real one).
	// The frame is only stored here, it's handed over to OnEverySecond with the next pulse (bit 0).
	// rx_frame is set at every minute mark (true or false), so an old frame (e.g. from before a lost
	// sync or a buffer overflow) can never be handed over by mistake.
	// (A missing pulse is no error here - but all following bit numbers are wrong, so log it.)
	if (rx_synced && rx_count < 59) DCF_LOG("DCF77: mark after %u bits", rx_count);
	rx_frame = rx_synced && rx_count >= 59 && !frame_ready;
	if (rx_frame) {
		frame_bits = rx_bits;
		frame_ms = t;
	}
	rx_synced = true;
	rx_count = 0;
	rx_par = 0;
	return;
error:
#if DCF77_DEBUG
	// Log only if we were synced - otherwise the bit number is meaningless (and while searching for
	// the minute mark, there would be a lot of messages).
	// Only the kind of error is logged, the reason follows from bit number and gap length:
	//	"pulse"        : pulse length invalid (< 40, > 250 or between end0 and start1),
	//	                 bit 0 = 1 (gap > end0) or bit >= 60 (no minute mark)
	//	"parity"       : bit 28 (minute), 35 (hour) or 58 (date) - parity of this field wrong
	//	"pause before" : pause length invalid (< 650 or 1000..1500 ms or > 2100 ms)
	// rx_expect_pulse tells us for free if it was a pulse or a pause: it's already set for the NEXT gap
	// (false after a pulse, true after a pause).
	if (rx_synced) DCF_LOG("DCF77: error %s bit %u, %u ms",
		par_err ? "parity" : rx_expect_pulse ? "pause before" : "pulse", rx_count, d);
#endif
	rx_synced = rx_frame = false;
	// re-align the pulse/pause sequence: if this gap had the length of a pulse, a pause must follow,
	// otherwise a pulse. Without this we could stay "out of phase" forever.
	rx_expect_pulse = d > DCF77_PULSE_MAX_MS;
}

// DCF77 interrupt handler
//	Keep it as short as possible: only store the tick of the edge in the ring buffer.
//	Write the value first, then increment head - so QuickTick never reads a slot that is not yet written.
//	If the buffer is full, the oldest value is overwritten, QuickTick will detect this (head - tail > size).
//	FreeRTOS wants the "FromISR" variant inside an interrupt - important on ESP (dual core, spinlocks),
//	on the other platforms xTaskGetTickCount() is just a read of a variable.
static void DCF77_ISR_Common() {
	uint8_t h = edge_head;
#if PLATFORM_ESP8266 || PLATFORM_ESPIDF
	edge_ms[h & (DCF77_EDGE_BUF - 1)] = xTaskGetTickCountFromISR() * portTICK_PERIOD_MS;
#else
	edge_ms[h & (DCF77_EDGE_BUF - 1)] = get_ms_tick();
#endif
	edge_head = h + 1;
}

void DCF77_QuickTick(void) {
	uint8_t head = edge_head;	// read only once - ISR may change it at any time
	if (head == edge_tail) return;	// no new edge
#ifndef IRQ_raise_and_fall
	// platform can't trigger on both edges: after an edge, wait for the other one
	act_IRQ = (act_IRQ == INTERRUPT_RISING) ? INTERRUPT_FALLING : INTERRUPT_RISING;
	HAL_AttachInterrupt(GPIO_DCF77, act_IRQ, DCF77_ISR_Common);
#endif
	if ((uint8_t)(head - edge_tail) > DCF77_EDGE_BUF) {
		// buffer overflow - edges are lost, we can't trust anything: start from scratch
		edge_tail = head;
		have_prev = have_pend = rx_synced = false;
		return;
	}
	while (edge_tail != head) {
		uint32_t t = edge_ms[edge_tail++ & (DCF77_EDGE_BUF - 1)];
		// Spike filter
		//	The newest edge (t_pend) is not evaluated immediately, but only when the next edge arrives.
		//	If the next edge comes within DCF77_GLITCH_MS, both are a spike and are dropped together
		//	(two edges - so the sequence rising/falling stays intact):
		//
		//	signal  ___|''''|______|'|____________|''''
		//	edges      A    B      x y            C
		//	x,y are dropped -> gaps evaluated: A-B (pulse), B-C (pause)
		//
		//	The delay of one edge doesn't hurt: the minute mark ends with the start of the pulse of
		//	second 0, it's evaluated 100/200 ms later, but with the tick of that edge (frame_ms).
		if (have_pend) {
			if (t - t_pend < DCF77_GLITCH_MS) {
				have_pend = false;
				continue;
			}
			if (have_prev) rx_gap(t_pend - t_prev, t_pend);
			t_prev = t_pend;
			have_prev = true;
		}
		t_pend = t;
		have_pend = true;
	}
}

// ---------------------------------------------------------------------------
// Decoding
// ---------------------------------------------------------------------------

// BCD -> int ("magic" from the original version)
//	factors are: 1,2,4,8,10,20,40,80
//	we'll use some "magic" to calc with standard 1,2,4,8,16,32,64,128
//
//	what happens?
//	instead of 10 we use 16	 6 to much
//	instead of 20 we use 32	12 to much
//	instead of 40 we use 64	24 to much
//	instead of 80 we use 128 48 to much
//	you see the logic? it's, depending on the position 6, 2*6, 4*6, 8*6 to much
//	or: 2*3, 4*3, 8*3, 16*3
//	so we use the "regular" integer and substract the "overhead":
//	(x >> 4 & 15) * 6 = (x >> 3 & 30) * 3
//	Invalid BCD digits (> 9) are not detected - the range check and the confirmation by a second
//	frame will catch them.
#define BCD(x) ((x) - (((x) >> 3) & 30) * 3)

// Split frame into time fields (also used for the main page)
//	To avoid 64 bit operations, the frame is first split into two 32 bit words with fixed shifts:
//	lo = bits 21..52 (minute, hour), hi = bits 36..58 (date)
//	f[0] minute, f[1] hour, f[2] day, f[3] weekday, f[4] month, f[5] year (0..99)
static void dcf77_fields(uint64_t b, uint8_t *f) {
	uint32_t lo = (uint32_t)(b >> 21);
	uint32_t hi = (uint32_t)(b >> 36);
	f[0] = BCD(lo & 0x7F);			// minute:  bits 21-27 (7)
	f[1] = BCD((lo >> 8) & 0x3F);		// hour:    bits 29-34 (6)
	f[2] = BCD(hi & 0x3F);			// day:     bits 36-41 (6)
	f[3] = (hi >> 6) & 0x07;		// weekday: bits 42-44 (3) - only 1..7, no BCD needed
	f[4] = BCD((hi >> 9) & 0x1F);		// month:   bits 45-49 (5)
	f[5] = BCD((hi >> 14) & 0xFF);		// year:    bits 50-57 (8)
}

// ---------------------------------------------------------------------------
// Once per second: decode frame, plausibility check, set clock
// ---------------------------------------------------------------------------
void DCF77_OnEverySecond(void) {
#if DCF77_DEBUG
	// debug output: bits received so far in this minute (bit i is at position 59 - n + i, see rx_gap())
	// (rx_count/rx_bits are changed by QuickTick - only used for logging, so a race doesn't matter)
	{
		if (rx_synced) {
		    char str[60];
		    uint8_t n = rx_count < 59 ? rx_count : 59;
		    for (uint8_t i = 0; i < n; i++)
			str[i] = '0' + ((rx_bits >> (59 - n + i)) & 1);
		    str[n] = '\0';
		    DCF_LOG("DCF77: %02u bits: %s", n, str);
		} else {
		    DCF_LOG("DCF77: No Sync");
		}
	}
#endif
	if (!frame_ready) return;
	// copy frame first, then release buffer for QuickTick
	uint64_t b = frame_bits;
	uint32_t ms = frame_ms;
	frame_ready = false;
	dcfbits_last = b;

	// Fixed bits and summer-/winter-time in one test:
	//	bit 0 must be 0 (already checked in rx_gap(), but here it's for free), bit 20 must be 1,
	//	of Z1 (bit 17) and Z2 (bit 18) exactly one must be 1.
	//	Mask out these 4 bits - only two results are valid:
	//	0x120000 = bit 20 + bit 17 (Z1 = CEST),  0x140000 = bit 20 + bit 18 (Z2 = CET)
	uint32_t z = (uint32_t)b & 0x160001;
	if (z != 0x120000 && z != 0x140000) return;

	uint8_t f[6];
	dcf77_fields(b, f);
	// range check - important: dateToEpoch() may use month as index into a table!
	// "(uint8_t)(x - 1) > 30" is a single compare for "x < 1 || x > 31" (x = 0 becomes 255)
	if (f[0] > 59 || f[1] > 23 || (uint8_t)(f[2] - 1) > 30 || (uint8_t)(f[3] - 1) > 6 ||
	    (uint8_t)(f[4] - 1) > 11 || f[5] > 99) return;

	// DCF77 will always broadcast local time in Germany. So to get UTC:
	// summer time (Z1 set) sub 2h, winter time sub 1h
	uint32_t epoch = dateToEpoch(2000 + f[5], f[4], f[2], f[1], f[0], 0) - (z == 0x120000 ? 7200 : 3600);

	// As an additional sanity check: the time difference to the last decoded frame must match
	// the time elapsed between both frames (+-30 s). Frames don't have to be consecutive - if some
	// frames in between were bad, the check still works. Since we compare UTC, a DST switch between
	// both frames makes no difference.
	//	Instead of a division ((ms - last_ms) / 60000) we multiply: elapsed_ms - diff_s * 1000 must be
	//	in -30000..+30000. Adding 30000 and comparing unsigned with 60000 does both checks at once
	//	(a negative value becomes a huge unsigned one). Overflows of the uint32_t don't matter:
	//	all calculations are modulo 2^32, like the tick counter itself.
	bool ok = (opts & OPT_NOCONFIRM) ||
		(last_epoch && (uint32_t)(ms - last_ms - (epoch - last_epoch) * 1000 + 30000) < 60000);
	last_epoch = epoch;
	last_ms = ms;
	if (!ok) return;
	// epoch is the time of second :00 = tick frame_ms. In the meantime (up to ~2 s) time went on -> add it.
	//	Device time = g_epochOnStartup + g_secondsElapsed, and g_secondsElapsed only changes when it's
	//	refreshed in the OnEverySecond tick. So the displayed second always changes at the phase of this tick,
	//	not at the real second boundary - the device clock can't be more exact than +-0.5 s.
	//	We are called in exactly this tick, the value we set is shown for the next second:
	//	ROUND the elapsed time (+500) - then the shown second is off by at most 0.5 s (mean 0.25 s).
	//	Truncating would make the clock up to 1 s late (mean 0.5 s).
	//
	//	Important: the drivers' OnEverySecond functions are called BEFORE g_secondsElapsed is incremented /
	//	recalculated in this tick. So TIME_setDeviceTime() calculates g_epochOnStartup with the OLD value
	//	of g_secondsElapsed - right after us it's incremented and the clock would show "epoch + 1" for the
	//	next second, i.e. be about 1 s ahead. So we set "epoch - 1".
	//	(The division result may be 0, so "- 1" may make epoch smaller than the decoded minute -
	//	no problem, uint32_t arithmetic is exact modulo 2^32.)
	epoch += (get_ms_tick() - ms + 500) / 1000 - 1;
	TIME_setDeviceTime(epoch);
	lastset = g_secondsElapsed;
	addLogAdv(LOG_INFO, LOG_FEATURE_RAW, "DCF77: time set to %u (+1 with next tick)", epoch);
}

void DCF77_AppendInformationToHTTPIndexPage(http_request_t *request, int bPreState) {
	if (bPreState || !(opts & OPT_HTTPSTAT)) return;
	// show last frame "raw" (no checks) - also if decoding failed, so you can see what was received
	uint8_t f[6];
	dcf77_fields(dcfbits_last, f);
	hprintf255(request, "<h5>DCF77: last frame %02u.%02u.%u %02u:%02u, last set %i s ago (-1 = never)</h5>",
		f[2], f[4], 2000 + f[5], f[1], f[0], lastset ? (int)(g_secondsElapsed - lastset) : -1);
}

// ---------------------------------------------------------------------------
// Init / Stop
//
//	startDriver DCF77 <pin> [pullup] [httpstat] [noconfirm] [end0=<ms>] [start1=<ms>]
//
//	pullup		use internal pull-up instead of pull-down (e.g. for open collector outputs)
//	httpstat	show status line on main page
//	noconfirm	set time on every valid frame, don't wait for a second consistent one
//	end0=<ms>	max duration of "0" pulse (default 150)
//	start1=<ms>	min duration of "1" pulse (default 150), DCF77_GLITCH_MS <= end0 <= start1 <= DCF77_PULSE_MAX_MS
//	Unknown arguments (e.g. "fall" of former versions - no longer needed, the edge doesn't matter) are ignored.
// ---------------------------------------------------------------------------
void DCF77_Shutdown_Pin(void) {
	if (GPIO_DCF77 >= 0) HAL_DetachInterrupt(GPIO_DCF77);
}

void DCF77_Init(void) {
	// keywords for flags: index i sets flag bit (1 << i) - same order as OPT_xxx!
	static const char *const keys[] = { "httpstat", "pullup", "noconfirm" };
	int argc = Tokenizer_GetArgsCount();
	int e0 = 150, s1 = 150;

	// arg 0 is the driver name, arg 1 the pin, then options
	GPIO_DCF77 = (argc >= 2) ? Tokenizer_GetPin(1, -1) : -1;
	if (GPIO_DCF77 < 0) {
		addLogAdv(LOG_ERROR, LOG_FEATURE_RAW, "DCF77: no valid pin!");
		return;
	}
	opts = 0;
	for (int i = 2; i < argc; i++) {
		const char *arg = Tokenizer_GetArg(i);
		if (!arg) continue;	// check first - strncmp() with NULL would crash
		for (int k = 0; k < 3; k++) if (!stricmp(arg, keys[k])) opts |= 1 << k;
		if (!strncmp(arg, "end0=", 5)) e0 = atoi(arg + 5);
		if (!strncmp(arg, "start1=", 7)) s1 = atoi(arg + 7);
	}
	// one check for all limits (in int, before storing in uint8_t - "300" would become 44)
	if (e0 < DCF77_GLITCH_MS || e0 > s1 || s1 > DCF77_PULSE_MAX_MS) e0 = s1 = 150;
	end0 = e0;
	start1 = s1;
	addLogAdv(LOG_INFO, LOG_FEATURE_RAW, "DCF77: pin %i, end0=%i start1=%i opts=%u", GPIO_DCF77, e0, s1, opts);

	// reset receiver: ignore old edges in buffer, wait for next minute mark,
	// first frame after (re)start needs confirmation again
	edge_tail = edge_head;
	have_prev = have_pend = rx_synced = frame_ready = false;
	last_epoch = 0;

	if (opts & OPT_PULLUP) HAL_PIN_Setup_Input_Pullup(GPIO_DCF77);
	else HAL_PIN_Setup_Input_Pulldown(GPIO_DCF77);
#if IRQ_raise_and_fall
	// supports "CHANGE" (e.g. WM_GPIO_IRQ_TRIG_DOUBLE_EDGE)
	HAL_AttachInterrupt(GPIO_DCF77, INTERRUPT_CHANGE, DCF77_ISR_Common);
#else
	// only one edge - QuickTick will toggle it after every interrupt
	HAL_AttachInterrupt(GPIO_DCF77, act_IRQ, DCF77_ISR_Common);
#endif
}

void DCF77_Stop(void) {
	DCF77_Shutdown_Pin();
	GPIO_DCF77 = -1;
	frame_ready = false;
}

#endif // ENABLE_DRIVER_DCF77

