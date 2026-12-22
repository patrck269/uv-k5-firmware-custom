/* Chat5R RF layer: BK4819/BK4829 FFSK 1200/1800 packet mode (shared by both forks).
 * Register sequence after kamilsss655/uv-k5-firmware-custom app/messenger.c (Apache-2.0).
 * SPDX-License-Identifier: Apache-2.0 */
#ifdef ENABLE_CHAT5R

#include "app/chat5r_platform.h"

#define W(r, v) BK4819_WriteRegister((BK4819_REGISTER_t)(r), (uint16_t)(v))
#define R(r) BK4819_ReadRegister((BK4819_REGISTER_t)(r))

#define IRQ_RX_SYNC   (1u << 1)
#define IRQ_ALMOST_FULL (1u << 12)
#define IRQ_RX_FINISHED (1u << 13)
#define IRQ_TX_FINISHED (1u << 15)

#define REG59_TX 0x00F8u        /* 16-byte preamble, 4-byte sync */
/* REG_58 and the RX value of REG_59 come from chat5r_platform.h (C5R_REG58, C5R_REG59_RX):
 * measured per chip, spec/phy-measurements.md. */
#define RX_IDLE_LIMIT_MS 200
#ifdef ENABLE_C5R_PROBE
#define PROBE_BYTES 32
#endif

#ifdef ENABLE_C5R_STATS
static uint16_t st_sync, st_full, st_frames, st_rearm;
#endif
/* TX deviation, REG_40<11:0> (not linear: 950 = 1.1 kHz, 1150 = 1.9 kHz, 1300 = 2.8 kHz peak,
 * same on BK4819 and BK4829). The BK4829 FFSK receiver loses the sync at 2.8 kHz; the BK4819
 * decodes 1.1-2.8 kHz (spec/phy-measurements.md). */
#ifndef C5R_TX_DEV
#define C5R_TX_DEV 1150u
#endif
#ifdef ENABLE_C5R_STATS
static uint16_t reg59_rx = C5R_REG59_RX;    /* "!REG 59 vvvv" changes it */
static uint16_t reg58 = C5R_REG58;          /* "!REG 58 vvvv" changes it */
static uint16_t tx_dev = C5R_TX_DEV;        /* "!REG 40 vvvv" changes it */
#else
#define reg59_rx C5R_REG59_RX
#define reg58 C5R_REG58
#define tx_dev C5R_TX_DEV
#endif
/* The chip syncs on 1A CF (REG_59 bit 3 clear on RX); FC 1D arrives as the first two data
 * bytes and is checked here with up to 2 bit errors (spec section 1). */
#define SYNC_TAIL 0xFC1Du
#define RX_OFS 2u
/* Shared clock (spec 4.1), measured on air: spec/phy-measurements.md.
 * RX: chip interrupts are polled every 10 ms. The sync interrupt (after 1A CF) and then one
 * FIFO-almost-full every 8 bytes (exactly 160/3 ms apart on the sender's clock) each bound
 * the sync instant to (previous poll, this poll] minus k x 160/3 ms; intersecting them
 * narrows it to about 3 ms (a vernier: 160/3 is not a multiple of 10). Reference instant =
 * that sync instant + C5R_RX_REF_MS.
 * TX: from the FIFO load below to the reference instant = C5R_PRE_SYNC_MS + C5R_TX_LAT_MS. */
#ifndef C5R_RX_REF_MS
#define C5R_RX_REF_MS 13
#endif
#ifndef C5R_TX_LAT_MS
#define C5R_TX_LAT_MS 9
#endif
static uint8_t rxbuf[RX_OFS + C5R_MAX_FRAME + 6];
static uint16_t rxn, rxneed, rx_idle_ms;
static uint32_t rx_base, last_poll;     /* poll that saw the sync; the poll before this one */
static int32_t rx_lo, rx_hi;            /* sync instant - rx_base, in 1/3 ms */
static uint8_t rx_k;                    /* almost-full events since the sync */
#ifdef ENABLE_C5R_PROBE
static uint16_t rx_gap;                 /* longest poll interval during this reception, ms */
static uint16_t clk_back;               /* c5r_port_ms() reads below the previous one */
static uint8_t rx_rej;                  /* almost-full events left out of the vernier */
#ifdef C5R_TEMP_SAMPLE
static uint32_t temp_raw;               /* last MCU temperature sample (platform format) */
#endif
static char *put_u32(char *p, uint32_t v);
#endif
/* Repeater mode (spec 4.2): busy = received audio in the last 1 s, not carrier. Audio =
 * squelch open (REG_0C bit 1) and REG_6F read as audio by C5R_AF_ACTIVE (platform header:
 * the BK4829 and BK4819 move it in opposite directions). The hold bridges the gaps in CW IDs
 * and speech (measured: a 12 wpm ID reads clear between letters). */
#define AF_HOLD 100                     /* 10 ms ticks: 1 s */
static uint8_t af_hold;                 /* 10 ms ticks of audio activity left */
static bool armed, rx_active, muted;
#ifdef ENABLE_C5R_PROBE
static bool probe_printed;
#endif

static void fsk_common(void)
{
    W(0x70, 0x00E0);            /* TONE2 enabled, gain 96 (FSK) */
    W(0x72, 0x3065);            /* FFSK 1200 baud: 1200.0 on both chips (SDR-measured) */
    W(0x58, reg58);
    W(0x5A, 0x1ACF);            /* sync 1A CF FC 1D */
    W(0x5B, 0xFC1D);
    W(0x5C, 0x5625);            /* chip CRC off */
    W(0x5E, (64u << 3) | 4u);   /* TX almost-empty 64 words, RX almost-full 4 words */
}

static void unmute(void)
{
    if (muted && gEnableSpeaker)
        AUDIO_AudioPathOn();
    muted = false;
}

static void rx_restart(void)
{
    rx_active = false;
    rxn = rxneed = 0;
    unmute();
    W(0x59, 0x4000u | reg59_rx);    /* clear RX FIFO */
    W(0x59, 0x1000u | reg59_rx);    /* enable RX */
}

uint16_t C5R_RF_Arm(void)
{
    /* repeater mode when the channel transmits on another frequency (spec 4.2) */
    c5r_rpt_auto = 1;
    if (c5r_rpt != (gTxVfo->pTX->Frequency != gTxVfo->pRX->Frequency))
        c5r_link_set_rpt(!c5r_rpt);
    fsk_common();
    W(0x5D, (uint16_t)((RX_OFS + C5R_MAX_FRAME + 6u - 1u) << 8));
    armed = true;
    rx_restart();
    return IRQ_RX_SYNC | IRQ_ALMOST_FULL | IRQ_RX_FINISHED | IRQ_TX_FINISHED;
}

void C5R_RF_Disarm(void)
{
    armed = false;
    rx_active = false;
    unmute();
    W(0x59, 0);
    W(0x58, 0);
    W(0x70, 0);
}

bool C5R_RF_Receiving(void)
{
    return rx_active;
}

#ifdef ENABLE_C5R_PROBE
/* "!PRX <hex>": the first raw bytes after a sync, before any decoding */
static void probe_print(uint16_t n)
{
    static const char hx[] = "0123456789ABCDEF";
    char line[8 + PROBE_BYTES * 2];
    uint8_t i, k = 5;
    if (probe_printed || !n)
        return;
    if (n > PROBE_BYTES)
        n = PROBE_BYTES;
    memcpy(line, "!PRX ", 5);
    for (i = 0; i < n; i++) {
        line[k++] = hx[rxbuf[i] >> 4];
        line[k++] = hx[rxbuf[i] & 15];
    }
    line[k++] = '\r';
    line[k++] = '\n';
    C5R_HOST_WRITE(line, k);
    probe_printed = true;
}
#endif

static void rx_process(void)
{
#ifdef ENABLE_C5R_PROBE
    if (rxn >= PROBE_BYTES)
        probe_print(rxn);
#endif
    if (!rxneed && rxn >= RX_OFS + C5R_HDR_SPAN) {
        c5r_hdr_t h;
        uint8_t hb[C5R_HDR_BYTES], errs = 0;
        uint16_t x = (uint16_t)(((rxbuf[0] << 8) | rxbuf[1]) ^ SYNC_TAIL);
        while (x) {
            x &= (uint16_t)(x - 1u);
            errs++;
        }
        if (errs > 2 || c5r_parse_header(rxbuf + RX_OFS, &h, hb)) {
            rx_restart();
            return;
        }
        rxneed = (uint16_t)(RX_OFS + c5r_frame_len(h.len));
    }
    if (rxneed && rxn >= rxneed) {
        uint16_t n = (uint16_t)(rxneed - RX_OFS);
#ifdef ENABLE_C5R_STATS
        st_frames++;
#endif
        rx_restart();
        /* middle of the interval; unsigned division only (Cortex-M0 size) */
        c5r_rx_ref_ms = rx_base + (uint32_t)(rx_lo + rx_hi + 60000) / 6u - 10000u + C5R_RX_REF_MS;
#ifdef ENABLE_C5R_PROBE
        {   /* "!VRN lo+30000 hi+30000 k gap back" (1/3 ms, events, ms, count) */
            char line[64] = "!VRN ";
            char *p = line + 5;
            p = put_u32(p, (uint32_t)(rx_lo + 30000)); *p++ = ' ';
            p = put_u32(p, (uint32_t)(rx_hi + 30000)); *p++ = ' ';
            p = put_u32(p, rx_k); *p++ = ' ';
            p = put_u32(p, rx_gap); *p++ = ' ';
            p = put_u32(p, clk_back); *p++ = ' ';
            p = put_u32(p, rx_rej);
#ifdef C5R_TEMP_SAMPLE
            *p++ = ' ';
            p = put_u32(p, temp_raw);
#endif
            *p++ = '\r'; *p++ = '\n';
            C5R_HOST_WRITE(line, (uint16_t)(p - line));
        }
#endif
        c5r_link_on_frame(rxbuf + RX_OFS, n);
    }
}

void C5R_RF_OnInterrupt(uint16_t irq)
{
    const uint32_t now = c5r_port_ms();
    if (!armed)
        return;
    if (irq & IRQ_RX_SYNC) {
        rx_base = now;
        rx_lo = (int32_t)(last_poll - now) * 3;
        rx_hi = 0;
        rx_k = 0;
#ifdef ENABLE_C5R_PROBE
        rx_gap = 0;
        rx_rej = 0;
#endif
#ifdef ENABLE_C5R_STATS
        st_sync++;
#endif
        rx_active = true;
        rxn = rxneed = 0;
        rx_idle_ms = 0;
#ifdef ENABLE_C5R_PROBE
        probe_printed = false;
#endif
        if (gEnableSpeaker && !muted) {
            AUDIO_AudioPathOff();
            muted = true;
        }
    }
#ifdef ENABLE_C5R_STATS
    if (irq & IRQ_ALMOST_FULL)
        st_full++;
#endif
    if ((irq & IRQ_ALMOST_FULL) && rx_active) {
        uint8_t i;
        const int32_t k = ++rx_k * 160;
        const int32_t lo = (int32_t)(last_poll - rx_base) * 3 - k, hi = (int32_t)(now - rx_base) * 3 - k;
        /* An event whose interval misses the intersection so far was timed against the wrong
         * FIFO period (measured: a whole 160/3 ms, which emptied the intersection and put
         * the stamp about 27 ms early); the sync interrupt's interval comes first and is
         * always right, so leave such an event out. */
        if (lo <= rx_hi && hi >= rx_lo) {
            if (lo > rx_lo)
                rx_lo = lo;
            if (hi < rx_hi)
                rx_hi = hi;
        }
#ifdef ENABLE_C5R_PROBE
        else
            rx_rej++;
#endif
        for (i = 0; i < 4; i++) {
            const uint16_t w = R(0x5F);
            if (rxn + 2u <= sizeof(rxbuf)) {
                rxbuf[rxn++] = (uint8_t)w;          /* low byte first */
                rxbuf[rxn++] = (uint8_t)(w >> 8);
            }
        }
        rx_idle_ms = 0;
        rx_process();
    }
}

/* Called every 10 ms: abandon a reception that stopped delivering words, and every 100 ms
 * restore the FSK receiver if other code clobbered it (beeps and tones end with REG_70=0,
 * which turns TONE2 and with it the FFSK modem off). */
void C5R_RF_Tick10ms(void)
{
    static uint8_t check;
#ifdef ENABLE_C5R_PROBE
    {
        const uint32_t p = c5r_port_ms();
        if (rx_active && p - last_poll > rx_gap)
            rx_gap = (uint16_t)(p - last_poll);
    }
#ifdef C5R_TEMP_SAMPLE
    {
        static uint8_t tsec;
        if (++tsec >= 100 && !rx_active && gCurrentFunction != FUNCTION_TRANSMIT) {
            tsec = 0;
            temp_raw = C5R_TEMP_SAMPLE();
        }
    }
#endif
#ifdef C5R_PLATFORM_TICK
    C5R_PLATFORM_TICK(temp_raw);
#endif
#endif
    last_poll = c5r_port_ms();      /* runs right after the interrupt poll of this time slice */
#ifdef ENABLE_C5R_AFMON
    {   /* diagnostic: "!AF 0C 64 65 67 6F hold" (hex) every 100 ms */
        static uint8_t mon;
        if (++mon >= 10) {
            static const uint8_t regs[5] = {0x0C, 0x64, 0x65, 0x67, 0x6F};
            static const char hx[] = "0123456789ABCDEF";
            char line[3 + 5 * 5 + 3 + 2];
            char *p = line;
            uint8_t i, n;
            mon = 0;
            *p++ = '!'; *p++ = 'A'; *p++ = 'F';
            for (i = 0; i < 5; i++) {
                const uint16_t x = R(regs[i]);
                *p++ = ' ';
                for (n = 0; n < 4; n++)
                    *p++ = hx[(x >> (12 - 4 * n)) & 15];
            }
            *p++ = ' ';
            *p++ = hx[(af_hold >> 4) & 15];
            *p++ = hx[af_hold & 15];
            *p++ = '\r'; *p++ = '\n';
            C5R_HOST_WRITE(line, (uint16_t)(p - line));
        }
    }
#endif
    if ((R(0x0C) & 2u) && C5R_AF_ACTIVE(R(0x6F)))
        af_hold = AF_HOLD;
    else if (af_hold)
        af_hold--;
    if (armed && !rx_active && ++check >= 10) {
        const uint16_t want = IRQ_RX_SYNC | IRQ_ALMOST_FULL | IRQ_RX_FINISHED | IRQ_TX_FINISHED;
        check = 0;
        if (gCurrentFunction != FUNCTION_TRANSMIT && gCurrentFunction != FUNCTION_POWER_SAVE &&
            (R(0x70) != 0x00E0 || R(0x58) != reg58 || (R(0x3F) & want) != want)) {
#ifdef ENABLE_C5R_STATS
            st_rearm++;
#endif
            W(0x3F, R(0x3F) | C5R_RF_Arm());
        }
    }
    if (rx_active && (rx_idle_ms += 10) >= RX_IDLE_LIMIT_MS) {
#ifdef ENABLE_C5R_PROBE
        probe_print(rxn);
#endif
        rx_restart();
    }
}

static char *put_u32(char *p, uint32_t v);

/* Key the transmitter on the current VFO and send `len` bytes after sync.
 * Returns false when TX is not allowed (TX lock, battery, busy RX lock, ...). */
static bool tx_raw(const uint8_t *data, uint16_t len)
{
    uint16_t i, timeout, css, dev, filt;
    uint32_t ref;

    if (gCurrentFunction == FUNCTION_TRANSMIT || len == 0 || len > C5R_MAX_FRAME + 6u)
        return false;
    RADIO_PrepareTX();
    if (gCurrentFunction != FUNCTION_TRANSMIT)
        return false;

    W(0x30, R(0x30) & ~(1u << 2));          /* mic ADC off: data only */
    css = R(0x51);
    if (!c5r_rpt)
        W(0x51, 0);                         /* no CTCSS/DCS during data, except to open a repeater */
    dev = R(0x40);
    W(0x40, (dev & 0xF000u) | tx_dev);
    filt = R(0x2B);
    W(0x2B, (1u << 2) | (1u << 0));         /* TX: no 300 Hz HPF, no pre-emphasis */

    SYSTEM_DelayMs(c5r_txd_ms);             /* carrier lead-in */

    fsk_common();
    W(0x3F, IRQ_TX_FINISHED);
    W(0x5D, (uint16_t)((len - 1u) << 8));
    W(0x59, 0x8000u | REG59_TX);            /* clear TX FIFO */
    W(0x59, REG59_TX);
    /* a TIME frame gets its timestamp now: the rest up to the sync end is fixed */
    ref = c5r_port_ms() + C5R_PRE_SYNC_MS + C5R_TX_LAT_MS;
    c5r_link_tx_stamp(ref);
    /* Load whole word pairs: after an odd number of words the BK4829 TX FIFO stays half a
     * pair off and the next transmission starts with a stray word (F8 00, the REG_59 value).
     * REG_5D still limits the transmission to len bytes. Reads data[len] when len is odd:
     * callers' buffers have one byte of slack. */
    for (i = 0; i < len; i += 2)
        W(0x5F, (uint16_t)(data[i] | (data[i + 1] << 8)));
    if (i & 2u)
        W(0x5F, 0);
    W(0x02, 0);
    W(0x59, 0x0800u | REG59_TX);            /* start */

    timeout = (uint16_t)(((len + 20u) * 7u + 200u) / 5u);
    while (timeout--) {
        SYSTEM_DelayMs(5);
        if (R(0x0C) & 1u) {
            W(0x02, 0);
            if (R(0x02) & IRQ_TX_FINISHED)
                break;
        }
    }
    SYSTEM_DelayMs(20);

    W(0x59, 0);
    W(0x58, 0);
    W(0x70, 0);
    W(0x40, dev);
    W(0x2B, filt);
    W(0x51, css);

    RADIO_SetupRegisters(false);            /* PA off, back to RX, re-arms Chat5R */
    FUNCTION_Select(FUNCTION_FOREGROUND);
    gUpdateStatus = true;
    gUpdateDisplay = true;
#ifdef ENABLE_C5R_PROBE
    {   /* "!TXREF <shared ms>": this transmission's end of sync, for clock calibration */
        char line[24] = "!TXREF ";
        char *p = put_u32(line + 7, c5r_clock_at(ref));
        *p++ = '\r';
        *p++ = '\n';
        C5R_HOST_WRITE(line, (uint16_t)(p - line));
    }
#else
    (void)ref;
#endif
    return true;
}

void c5r_port_tx(const uint8_t *frame, uint16_t len)
{
    if (!tx_raw(frame, len))
        C5R_BEEP_ERR();
    c5r_link_tx_done();
}

uint8_t c5r_port_channel_busy(void)
{
    /* via a repeater, its silent hang carrier counts as clear (spec 4.2) */
    return (c5r_rpt ? af_hold != 0 : g_SquelchLost) || rx_active || gCurrentFunction == FUNCTION_TRANSMIT;
}

/* 10 ms SysTick count plus the elapsed part of the current tick */
uint32_t c5r_port_ms(void)
{
    uint32_t t, v;
    do {
        t = SCHEDULER_GetTick10ms();
        v = SysTick->VAL;
    } while (t != SCHEDULER_GetTick10ms());
#ifdef ENABLE_C5R_PROBE
    {
        static uint32_t prev;
        const uint32_t ms = t * 10u + (SysTick->LOAD - v) / ((SysTick->LOAD + 1u) / 10u);
        if ((int32_t)(ms - prev) < 0)
            clk_back++;
        prev = ms;
        return ms;
    }
#else
    return t * 10u + (SysTick->LOAD - v) / ((SysTick->LOAD + 1u) / 10u);
#endif
}

uint16_t c5r_port_rand(void)
{
    static uint32_t s = 0x2545F491u;
    s ^= R(0x67) | ((uint32_t)R(0x63) << 9);   /* RSSI and glitch noise */
    s = s * 1103515245u + 12345u;
    return (uint16_t)(s >> 16);
}

#ifdef ENABLE_C5R_STATS
static int8_t hexval(char c)
{
    if (c >= '0' && c <= '9') return (int8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
    return -1;
}
#endif

static const char *parse_u32(const char *s, uint32_t *v)
{
    *v = 0;
    if (*s < '0' || *s > '9')
        return 0;
    while (*s >= '0' && *s <= '9')
        *v = *v * 10u + (uint32_t)(*s++ - '0');
    return s;
}

static char *put_u32(char *p, uint32_t v)
{
    char t[10];
    uint8_t n = 0;
    do {
        t[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (n)
        *p++ = t[--n];
    return p;
}

/* TX tone of a repeater channel: "-", CTCSS "88.5" (Hz), or DCS "D023N"/"D023I" (octal).
 * Returns the code type, or -1. */
static int8_t parse_tone(const char *a, uint8_t *code)
{
    uint32_t v = 0, i;
    if (a[0] == '-' && !a[1])
        return CODE_TYPE_OFF;
    if (*a == 'D') {
        for (i = 1; i <= 3; i++) {
            if (a[i] < '0' || a[i] > '7')
                return -1;
            v = v * 8u + (uint32_t)(a[i] - '0');
        }
        if ((a[4] != 'N' && a[4] != 'I') || a[5])
            return -1;
        for (i = 0; i < 104; i++)
            if (C5R_DCS(i) == v) {
                *code = (uint8_t)i;
                return a[4] == 'N' ? CODE_TYPE_DIGITAL : CODE_TYPE_REVERSE_DIGITAL;
            }
        return -1;
    }
    a = parse_u32(a, &v);       /* tenths: "88.5" -> 885, "100" -> 1000 */
    if (!a)
        return -1;
    v *= 10u;
    if (*a == '.' && a[1] >= '0' && a[1] <= '9' && !a[2])
        v += (uint32_t)(a[1] - '0');
    else if (*a)
        return -1;
    for (i = 0; i < 50; i++)
        if (CTCSS_Options[i] == v) {
            *code = (uint8_t)i;
            return CODE_TYPE_CONTINUOUS_TONE;
        }
    return -1;
}

/* "!RADIO" reports "<rxHz> <txHz> <W|N> <power> <squelch> C<rx code type>/<tx code type> DW<dual watch>";
 * "!RADIO <Hz> <W|N> <power 1-7> <squelch 0-9> [RPT <txHz> <tone>] [SAVE]"
 * tunes it: FM, dual watch off, no CTCSS/DCS on receive; simplex, or with RPT a repeater
 * channel transmitting on txHz with that tone (parse_tone). SAVE also writes it to EEPROM. */
static void radio_cmd(const char *a)
{
    VFO_Info_t *v;
    char line[64], *p = line;
    if (*a) {
        uint32_t hz, txhz, pwr, sql;
        uint8_t code = 0;
        int8_t type = CODE_TYPE_OFF;
        char bw;
        a = parse_u32(a, &hz);
        if (!a || *a++ != ' ' || (*a != 'W' && *a != 'N'))
            goto bad;
        bw = *a++;
        if (*a++ != ' ' || !(a = parse_u32(a, &pwr)) || *a++ != ' ' || !(a = parse_u32(a, &sql)))
            goto bad;
        txhz = hz;
        if (!strncmp(a, " RPT ", 5)) {
            char tone[8];
            uint8_t n = 0;
            if (!(a = parse_u32(a + 5, &txhz)) || *a++ != ' ')
                goto bad;
            while (*a && *a != ' ' && n < sizeof tone - 1)
                tone[n++] = *a++;
            tone[n] = 0;
            if ((type = parse_tone(tone, &code)) < 0 || TX_freq_check(txhz / 10u))
                goto bad;
        }
        if (pwr < OUTPUT_POWER_LOW1 || pwr > OUTPUT_POWER_HIGH || sql > 9 || RX_freq_check(hz / 10u) ||
            (*a && strcmp(a, " SAVE")))
            goto bad;
        gEeprom.DUAL_WATCH = DUAL_WATCH_OFF;
        gEeprom.CROSS_BAND_RX_TX = CROSS_BAND_OFF;
        gEeprom.RX_VFO = gEeprom.TX_VFO;
        RADIO_SelectVfos();
        v = gTxVfo;
        v->freq_config_RX.Frequency = hz / 10u;
        v->freq_config_TX.Frequency = txhz / 10u;
        v->freq_config_RX.CodeType = CODE_TYPE_OFF;
        v->freq_config_TX.CodeType = (uint8_t)type;
        v->freq_config_TX.Code = code;
        v->pRX = &v->freq_config_RX;
        v->pTX = &v->freq_config_TX;
        v->FrequencyReverse = false;
        /* the split as an offset too: channel reloads recompute TX from RX + offset */
        v->TX_OFFSET_FREQUENCY = txhz > hz ? (txhz - hz) / 10u : (hz - txhz) / 10u;
        v->TX_OFFSET_FREQUENCY_DIRECTION = txhz == hz ? TX_OFFSET_FREQUENCY_DIRECTION_OFF :
            txhz > hz ? TX_OFFSET_FREQUENCY_DIRECTION_ADD : TX_OFFSET_FREQUENCY_DIRECTION_SUB;
        v->Modulation = MODULATION_FM;
        v->CHANNEL_BANDWIDTH = bw == 'W' ? BK4819_FILTER_BW_WIDE : BK4819_FILTER_BW_NARROW;
        v->OUTPUT_POWER = (uint8_t)pwr;
        v->Band = FREQUENCY_GetBand(v->pRX->Frequency);
        gEeprom.SQUELCH_LEVEL = (uint8_t)sql;
        RADIO_ConfigureSquelchAndOutputPower(v);
        RADIO_SetupRegisters(true);
        if (*a) {
            SETTINGS_SaveChannel(v->CHANNEL_SAVE, gEeprom.TX_VFO, v, 1);
            SETTINGS_SaveSettings();
        }
        gUpdateDisplay = true;
        gUpdateStatus = true;
    }
    v = gTxVfo;
    memcpy(p, "!RADIO ", 7);
    p = put_u32(p + 7, v->pRX->Frequency * 10u);
    *p++ = ' ';
    p = put_u32(p, v->pTX->Frequency * 10u);
    *p++ = ' ';
    *p++ = v->CHANNEL_BANDWIDTH == BK4819_FILTER_BW_WIDE ? 'W' : 'N';
    *p++ = ' ';
    p = put_u32(p, v->OUTPUT_POWER);
    *p++ = ' ';
    p = put_u32(p, gEeprom.SQUELCH_LEVEL);
    memcpy(p, " C", 2);
    p = put_u32(p + 2, v->pRX->CodeType);
    *p++ = '/';
    p = put_u32(p, v->pTX->CodeType);
    memcpy(p, " DW", 3);
    p = put_u32(p + 3, gEeprom.DUAL_WATCH);
    *p++ = '\r';
    *p++ = '\n';
    C5R_HOST_WRITE(line, (uint16_t)(p - line));
    return;
bad:
    C5R_HOST_WRITE("!ERR BADCMD\r\n", 13);
}

#ifdef ENABLE_C5R_STATS
/* "!STAT": RX counters (sync, almost-full, frames, watchdog re-arms), function,
 * then FSK-related registers 02 0C 3F 58 59 5A 5B 5C 5D 5E 70 72 in hex. */
static void stat_cmd(void)
{
    static const uint8_t regs[] = {0x02, 0x0C, 0x3F, 0x58, 0x59, 0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x70, 0x72};
    static const char hx[] = "0123456789ABCDEF";
    char line[120], *p = line;
    uint8_t i, k;
    memcpy(p, "!STAT ", 6);
    p = put_u32(p + 6, st_sync);
    *p++ = ' ';
    p = put_u32(p, st_full);
    *p++ = ' ';
    p = put_u32(p, st_frames);
    *p++ = ' ';
    p = put_u32(p, st_rearm);
    *p++ = ' ';
    p = put_u32(p, gCurrentFunction);
    for (i = 0; i < sizeof regs; i++) {
        const uint16_t v = R(regs[i]);
        *p++ = ' ';
        for (k = 0; k < 4; k++)
            *p++ = hx[(v >> (12 - 4 * k)) & 15];
    }
    *p++ = '\r';
    *p++ = '\n';
    C5R_HOST_WRITE(line, (uint16_t)(p - line));
}
#endif

uint8_t c5r_port_line_cmd(const char *cmd, const char *args)
{
    if (!strcmp(cmd, "RADIO")) {
        radio_cmd(args);
        return 1;
    }
#ifdef ENABLE_C5R_STATS
    if (!strcmp(cmd, "STAT")) {
        stat_cmd();
        return 1;
    }
    if (!strcmp(cmd, "REG")) {      /* "!REG rr" reads, "!REG rr vvvv" writes (hex) */
        uint32_t r = 0, v = 0;
        int8_t d;
        uint8_t n = 0;
        while (*args && *args != ' ' && (d = hexval(*args++)) >= 0)
            r = (r << 4) | (uint32_t)d;
        if (*args == ' ') {
            args++;
            while (*args && (d = hexval(*args++)) >= 0) {
                v = (v << 4) | (uint32_t)d;
                n++;
            }
            if (n && r == 0x59) {
                reg59_rx = (uint16_t)(v & ~0xD800u);   /* keep config bits; enable/clear are ours */
                rx_restart();
            } else if (n && r == 0x40) {
                tx_dev = (uint16_t)(v & 0x0FFFu);
            } else if (n && r == 0x58) {
                reg58 = (uint16_t)v;
                W(0x58, reg58);
                rx_restart();
            } else if (n) {
                W(r, v);
            }
        }
        {
            static const char hx[] = "0123456789ABCDEF";
            char line[16] = "!REG rr vvvv\r\n";
            const uint16_t x = R(r);
            line[5] = hx[(r >> 4) & 15];
            line[6] = hx[r & 15];
            for (n = 0; n < 4; n++)
                line[8 + n] = hx[(x >> (12 - 4 * n)) & 15];
            C5R_HOST_WRITE(line, 14);
        }
        return 1;
    }
#endif
#ifdef ENABLE_C5R_PROBE
    if (!strcmp(cmd, "PTX")) {
        static uint8_t buf[C5R_MAX_FRAME + 6 + 1];
        uint16_t n = 0;
        while (args[0] && args[1] && n < sizeof buf - 1u) {
            int8_t a = hexval(args[0]), b = hexval(args[1]);
            if (a < 0 || b < 0)
                break;
            buf[n++] = (uint8_t)((a << 4) | b);
            args += 2;
        }
        {
            const char *r = tx_raw(buf, n) ? "!OK\r\n" : "!ERR TX\r\n";
            C5R_HOST_WRITE(r, (uint16_t)strlen(r));
        }
        return 1;
    }
#endif
    return 0;
}

#endif
