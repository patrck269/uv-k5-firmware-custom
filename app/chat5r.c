/* Chat5R messenger: inbox, multi-tap text entry, link-layer callbacks (shared by both forks).
 * Key handling after kamilsss655/uv-k5-firmware-custom app/messenger.c (Apache-2.0).
 * SPDX-License-Identifier: Apache-2.0 */
#ifdef ENABLE_CHAT5R

#include "app/chat5r_platform.h"

#ifndef C5R_CALL
#define C5R_CALL "N0CALL"
#endif
#ifndef C5R_SSID
#define C5R_SSID 0
#endif

#define MULTITAP_MS 1000

C5R_Msg_t gC5R_Inbox[C5R_INBOX];
uint8_t gC5R_InboxCount;
uint8_t gC5R_InboxHead;
char gC5R_Input[101];
uint8_t gC5R_InputLen;
uint8_t gC5R_Mode;
uint8_t gC5R_Scroll;
uint8_t gC5R_UiStatus;
uint32_t gC5R_PeerCall;
uint8_t gC5R_PeerSsid;

static bool inited;
static uint8_t last_key = 0xFF, tap;
static uint16_t tap_ms;

/* key 0..9; the last character of each entry is the digit itself */
static const char *const MULTITAP[10] = {
    " 0", ".,?!-/:'1", "abc2", "def3", "ghi4", "jkl5", "mno6", "pqrs7", "tuv8", "wxyz9",
};

static void init(void)
{
    inited = true;
    c5r_link_init(c5r_call_enc(C5R_CALL, 0), C5R_SSID);
}

static C5R_Msg_t *inbox_add(uint32_t call, uint8_t ssid, uint8_t dir, uint8_t id, const char *text)
{
    C5R_Msg_t *m;
    if (gC5R_InboxCount < C5R_INBOX) {
        m = &gC5R_Inbox[(gC5R_InboxHead + gC5R_InboxCount++) % C5R_INBOX];
    } else {
        m = &gC5R_Inbox[gC5R_InboxHead];
        gC5R_InboxHead = (uint8_t)((gC5R_InboxHead + 1) % C5R_INBOX);
    }
    m->call = call;
    m->ssid = ssid;
    m->dir = dir;
    m->id = id;
    strncpy(m->text, text, sizeof m->text - 1);
    m->text[sizeof m->text - 1] = 0;
    gC5R_Scroll = 0;
    return m;
}

void C5R_Open(void)
{
    gRequestDisplayScreen = DISPLAY_CHAT5R;
}

void C5R_Tick10ms(void)
{
    if (!inited)
        init();
    if (tap_ms < MULTITAP_MS)
        tap_ms += 10;
    C5R_RF_Tick10ms();
    c5r_link_tick(10);
}

/* ---- link-layer callbacks ---- */

void c5r_port_on_msg(const c5r_hdr_t *h, const char *text)
{
    const bool cq = h->dst == C5R_CALL_CQ;
    inbox_add(h->src, h->src_ssid, C5R_DIR_IN, h->id, text);
    if (!cq) {                          /* reply goes to whoever wrote to us */
        gC5R_PeerCall = h->src;
        gC5R_PeerSsid = h->src_ssid;
    }
    c5r_line_msg(h, text);
#ifndef ENABLE_C5R_PROBE
    C5R_BEEP_MSG();     /* probe builds stay quiet: test traffic is constant */
#endif
    if (gScreenToDisplay == DISPLAY_MAIN && gCurrentFunction != FUNCTION_TRANSMIT && !FUNCTION_IsRx())
        gRequestDisplayScreen = DISPLAY_CHAT5R;
    if (gScreenToDisplay == DISPLAY_CHAT5R)
        gUpdateDisplay = true;
}

void c5r_port_on_status(uint8_t st, uint8_t id, uint32_t call, uint8_t ssid)
{
    gC5R_UiStatus = st == C5R_ST_ACK || st == C5R_ST_PONG ? C5R_UI_ACK
                  : st == C5R_ST_SENT ? C5R_UI_SENT
                  : st == C5R_ST_FAIL_BUSY ? C5R_UI_BUSY : C5R_UI_FAIL;
    c5r_line_status(st, id, call, ssid);
    if (gC5R_UiStatus >= C5R_UI_FAIL)
        C5R_BEEP_ERR();
    if (gScreenToDisplay == DISPLAY_CHAT5R)
        gUpdateDisplay = true;
}

void c5r_port_host_write(const char *s, uint16_t n)
{
    C5R_HOST_WRITE(s, n);
}

void c5r_port_config_changed(void)
{
    if (gScreenToDisplay == DISPLAY_CHAT5R)
        gUpdateDisplay = true;
}

/* ---- keypad ---- */

static void send_input(void)
{
    int r;
    uint32_t dst = gC5R_PeerCall ? gC5R_PeerCall : C5R_CALL_CQ;
    if (!gC5R_InputLen) {
        C5R_BEEP_ERR();
        return;
    }
    r = c5r_link_send(dst, gC5R_PeerSsid, gC5R_Input);
    if (r < 0) {
        gC5R_UiStatus = C5R_UI_FAIL;
        C5R_BEEP_ERR();
        return;
    }
    inbox_add(dst, gC5R_PeerSsid, C5R_DIR_OUT, (uint8_t)r, gC5R_Input);
    gC5R_UiStatus = C5R_UI_SENDING;
    gC5R_InputLen = 0;
    gC5R_Input[0] = 0;
    last_key = 0xFF;
}

static void type_key(uint8_t k)
{
    const char *set = MULTITAP[k];
    const uint8_t nset = (uint8_t)strlen(set);
    char c;

    if (gC5R_Mode == 2) {
        tap = (uint8_t)(nset - 1);       /* digits only */
    } else if (k == last_key && tap_ms < MULTITAP_MS && gC5R_InputLen) {
        tap = (uint8_t)((tap + 1) % nset);
        gC5R_InputLen--;                 /* replace the previous character */
    } else {
        tap = 0;
    }
    if (gC5R_InputLen >= C5R_MAX_TEXT) {
        C5R_BEEP_ERR();
        return;
    }
    c = set[tap];
    if (gC5R_Mode == 0 && c >= 'a' && c <= 'z')
        c = (char)(c - 32);
    gC5R_Input[gC5R_InputLen++] = c;
    gC5R_Input[gC5R_InputLen] = 0;
    last_key = k;
    tap_ms = 0;
}

void C5R_ProcessKeys(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld)
{
    if (Key == KEY_PTT) {               /* voice still works from this screen */
        GENERIC_Key_PTT(bKeyPressed);
        return;
    }
    if (bKeyPressed)                    /* act on release, like the messenger this is based on */
        return;

    if (bKeyHeld) {                     /* released after a long press */
        if (Key == KEY_F) {
            gC5R_InputLen = 0;
            gC5R_Input[0] = 0;
        } else if (Key == KEY_EXIT) {
            gC5R_PeerCall = 0;          /* back to CQ */
        }
        gUpdateDisplay = true;
        return;
    }

    switch (Key) {
    case KEY_0 ... KEY_9:
        type_key((uint8_t)(Key - KEY_0));
        break;
    case KEY_STAR:
        gC5R_Mode = (uint8_t)((gC5R_Mode + 1) % 3);
        last_key = 0xFF;
        break;
    case KEY_F:
        if (gC5R_InputLen)
            gC5R_Input[--gC5R_InputLen] = 0;
        last_key = 0xFF;
        break;
    case KEY_MENU:
        send_input();
        break;
    case KEY_UP:
        gC5R_Scroll++;                  /* clamped by the screen */
        break;
    case KEY_DOWN:
        if (gC5R_Scroll)
            gC5R_Scroll--;
        break;
    case KEY_EXIT:
        gRequestDisplayScreen = DISPLAY_MAIN;
        return;
    default:
        C5R_BEEP_ERR();
        return;
    }
    gUpdateDisplay = true;
}

#endif
