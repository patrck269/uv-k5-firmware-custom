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

#define REG59_RX 0x0008u        /* 4-byte sync, no preamble count (RX) */
#define REG59_TX 0x00F8u        /* 16-byte preamble, 4-byte sync */
#define RX_IDLE_LIMIT_MS 200
#ifdef ENABLE_C5R_PROBE
#define PROBE_BYTES 32
#endif

static uint8_t rxbuf[C5R_MAX_FRAME];
static uint16_t rxn, rxneed, rx_idle_ms;
static bool armed, rx_active, muted;
#ifdef ENABLE_C5R_PROBE
static bool probe_printed;
#endif

static void fsk_common(void)
{
    W(0x70, 0x00E0);            /* TONE2 enabled, gain 96 (FSK) */
    W(0x72, 0x3065);            /* FFSK 1200 baud */
    W(0x58, 0x3F03);            /* TX FFSK1200/1800, RX FFSK1200/1800, RX gain 3, BW FFSK, enable */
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
    W(0x59, 0x4000u | REG59_RX);    /* clear RX FIFO */
    W(0x59, 0x1000u | REG59_RX);    /* enable RX */
}

uint16_t C5R_RF_Arm(void)
{
    fsk_common();
    W(0x5D, (uint16_t)((C5R_MAX_FRAME - 1u) << 8));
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
    if (!rxneed && rxn >= C5R_HDR_SPAN) {
        c5r_hdr_t h;
        uint8_t hb[12];
        if (c5r_parse_header(rxbuf, &h, hb)) {
            rx_restart();
            return;
        }
        rxneed = c5r_frame_len(h.len);
    }
    if (rxneed && rxn >= rxneed) {
        uint16_t n = rxneed;
        rx_restart();
        c5r_link_on_frame(rxbuf, n);
    }
}

void C5R_RF_OnInterrupt(uint16_t irq)
{
    if (!armed)
        return;
    if (irq & IRQ_RX_SYNC) {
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

/* Called every 10 ms: abandon a reception that stopped delivering words. */
void C5R_RF_Tick10ms(void)
{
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

    if (gCurrentFunction == FUNCTION_TRANSMIT || len == 0 || len > C5R_MAX_FRAME)
        return false;
    RADIO_PrepareTX();
    if (gCurrentFunction != FUNCTION_TRANSMIT)
        return false;

    W(0x30, R(0x30) & ~(1u << 2));          /* mic ADC off: data only */
    css = R(0x51);
    W(0x51, 0);                             /* no CTCSS/DCS during data */
    dev = R(0x40);
    W(0x40, (dev & 0xF000u) | (gCurrentVfo->CHANNEL_BANDWIDTH == BK4819_FILTER_BW_WIDE ? 1300u : 1200u));
    filt = R(0x2B);
    W(0x2B, (1u << 2) | (1u << 0));         /* TX: no 300 Hz HPF, no pre-emphasis */

    SYSTEM_DelayMs(c5r_txd_ms);             /* carrier lead-in */

    fsk_common();
    W(0x3F, IRQ_TX_FINISHED);
    W(0x5D, (uint16_t)((len - 1u) << 8));
    W(0x59, 0x8000u | REG59_TX);            /* clear TX FIFO */
    W(0x59, REG59_TX);
    for (i = 0; i < len; i += 2)
        W(0x5F, (uint16_t)(data[i] | ((i + 1u < len ? data[i + 1] : 0u) << 8)));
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

uint8_t c5r_port_line_cmd(const char *cmd, const char *args)
{
#ifdef ENABLE_C5R_PROBE
    if (!strcmp(cmd, "PTX")) {
        static uint8_t buf[C5R_MAX_FRAME];
        uint16_t n = 0;
        while (args[0] && args[1] && n < sizeof buf) {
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
#else
    (void)cmd;
    (void)args;
#endif
    return 0;
}

#endif
