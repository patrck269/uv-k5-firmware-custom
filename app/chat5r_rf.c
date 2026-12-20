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
static uint8_t rxbuf[RX_OFS + C5R_MAX_FRAME + 6];
static uint16_t rxn, rxneed, rx_idle_ms;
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
        c5r_link_on_frame(rxbuf + RX_OFS, n);
    }
}

void C5R_RF_OnInterrupt(uint16_t irq)
{
    if (!armed)
        return;
    if (irq & IRQ_RX_SYNC) {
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

/* Key the transmitter on the current VFO and send `len` bytes after sync.
 * Returns false when TX is not allowed (TX lock, battery, busy RX lock, ...). */
static bool tx_raw(const uint8_t *data, uint16_t len)
{
    uint16_t i, timeout, css, dev, filt;

    if (gCurrentFunction == FUNCTION_TRANSMIT || len == 0 || len > C5R_MAX_FRAME + 6u)
        return false;
    RADIO_PrepareTX();
    if (gCurrentFunction != FUNCTION_TRANSMIT)
        return false;

    W(0x30, R(0x30) & ~(1u << 2));          /* mic ADC off: data only */
    css = R(0x51);
    W(0x51, 0);                             /* no CTCSS/DCS during data */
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
    return g_SquelchLost || rx_active || gCurrentFunction == FUNCTION_TRANSMIT;
}

uint16_t c5r_port_rand(void)
{
    static uint32_t s = 0x2545F491u;
    s ^= R(0x67) | ((uint32_t)R(0x63) << 9);   /* RSSI and glitch noise */
    s = s * 1103515245u + 12345u;
    return (uint16_t)(s >> 16);
}

#ifdef ENABLE_C5R_PROBE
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

/* "!RADIO" reports "<rxHz> <txHz> <W|N> <power> <squelch> C<rx code type>/<tx code type> DW<dual watch>";
 * "!RADIO <Hz> <W|N> <power 1-7> <squelch 0-9> [SAVE]"
 * tunes it: simplex, FM, no CTCSS/DCS, dual watch off. SAVE also writes it to EEPROM. */
static void radio_cmd(const char *a)
{
    VFO_Info_t *v;
    char line[64], *p = line;
    if (*a) {
        uint32_t hz, pwr, sql;
        char bw;
        a = parse_u32(a, &hz);
        if (!a || *a++ != ' ' || (*a != 'W' && *a != 'N'))
            goto bad;
        bw = *a++;
        if (*a++ != ' ' || !(a = parse_u32(a, &pwr)) || *a++ != ' ' || !(a = parse_u32(a, &sql)))
            goto bad;
        if (pwr < OUTPUT_POWER_LOW1 || pwr > OUTPUT_POWER_HIGH || sql > 9 || RX_freq_check(hz / 10u) ||
            (*a && strcmp(a, " SAVE")))
            goto bad;
        gEeprom.DUAL_WATCH = DUAL_WATCH_OFF;
        gEeprom.CROSS_BAND_RX_TX = CROSS_BAND_OFF;
        gEeprom.RX_VFO = gEeprom.TX_VFO;
        RADIO_SelectVfos();
        v = gTxVfo;
        v->freq_config_RX.Frequency = v->freq_config_TX.Frequency = hz / 10u;
        v->freq_config_RX.CodeType = v->freq_config_TX.CodeType = CODE_TYPE_OFF;
        v->pRX = &v->freq_config_RX;
        v->pTX = &v->freq_config_TX;
        v->FrequencyReverse = false;
        v->TX_OFFSET_FREQUENCY = 0;
        v->TX_OFFSET_FREQUENCY_DIRECTION = 0;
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
