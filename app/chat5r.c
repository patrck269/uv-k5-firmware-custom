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
c5r_call_t gC5R_PeerCall;
uint8_t gC5R_PeerSsid;
char gC5R_Pending;

static bool inited, show_pending;
static uint8_t last_key = 0xFF, tap;
static uint16_t tap_ms;

/* key 0..9; the last character of each entry is the digit itself */
static const char *const MULTITAP[10] = {
    " 0", ".,?!-/:'1", "abc2", "def3", "ghi4", "jkl5", "mno6", "pqrs7", "tuv8", "wxyz9",
};

static void init(void)
{
    c5r_call_t me;
    inited = true;
    c5r_call_enc(C5R_CALL, &me);
    c5r_link_init(me, C5R_SSID);
}

static C5R_Msg_t *inbox_add(c5r_call_t call, uint8_t ssid, uint8_t dir, uint8_t id, const char *text)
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
    m->min = c5r_tod_min();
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
    static uint16_t shown_min;
    uint16_t min;
    if (!inited)
        init();
    min = c5r_tod_min();
    if (gScreenToDisplay == DISPLAY_CHAT5R && min != shown_min) {
        shown_min = min;                /* the clock in the header */
        gUpdateDisplay = true;
    }
    if (tap_ms < MULTITAP_MS)
        tap_ms += 10;
    if (gC5R_Pending && (tap_ms >= MULTITAP_MS || last_key == 0xFF)) {
        gC5R_Pending = 0;               /* letter accepted: drop the large preview */
        if (gScreenToDisplay == DISPLAY_CHAT5R)
            gUpdateDisplay = true;
    }
    /* A new message opens the chat screen once the radio is idle on the main screen: the
     * frame completes while the sender's carrier is still up, so it can't switch right away.
     * In a menu it waits until the user is back on the main screen. */
    if (show_pending) {
        if (gScreenToDisplay == DISPLAY_CHAT5R)
            show_pending = false;
        else if (gScreenToDisplay == DISPLAY_MAIN && gCurrentFunction != FUNCTION_TRANSMIT &&
                 !FUNCTION_IsRx()) {
            GUI_SelectNextDisplay(DISPLAY_CHAT5R);  /* gRequestDisplayScreen is only acted on after a key */
            show_pending = false;
        }
    }
    C5R_RF_Tick10ms();
    c5r_link_tick(10);
}

/* ---- link-layer callbacks ---- */

void c5r_port_on_msg(const c5r_hdr_t *h, const char *text)
{
    const bool cq = c5r_call_eq(h->dst, C5R_CALL_CQ);
    inbox_add(h->src, h->src_ssid, C5R_DIR_IN, h->id, text);
    if (!cq) {                          /* reply goes to whoever wrote to us */
        gC5R_PeerCall = h->src;
        gC5R_PeerSsid = h->src_ssid;
    }
    c5r_line_msg(h, text);
#ifndef ENABLE_C5R_PROBE
    C5R_BEEP_MSG();     /* probe builds stay quiet: test traffic is constant */
#endif
    if (gScreenToDisplay == DISPLAY_CHAT5R)
        gUpdateDisplay = true;
    else
        show_pending = true;
}

void c5r_port_on_status(uint8_t st, uint8_t id, c5r_call_t call, uint8_t ssid)
{
    /* indexed by C5R_ST_*: ACK, SENT, PONG, FAIL_NOACK, FAIL_BUSY */
    static const uint8_t UI[6] = {
        C5R_UI_FAIL, C5R_UI_ACK, C5R_UI_SENT, C5R_UI_ACK, C5R_UI_FAIL, C5R_UI_BUSY
    };
    gC5R_UiStatus = UI[st];
    c5r_line_status(st, id, call, ssid);
    if (st == C5R_ST_PONG)              /* one line per answer, so a CQ ping lists everyone */
        inbox_add(call, ssid, C5R_DIR_IN, id, "(pong)");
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
    c5r_call_t dst = gC5R_PeerCall.hi ? gC5R_PeerCall : C5R_CALL_CQ;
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

/* hold *: ping the current conversation; CQ asks every station on the channel to answer */
static void send_ping(void)
{
    const c5r_call_t dst = gC5R_PeerCall.hi ? gC5R_PeerCall : C5R_CALL_CQ;
    const int r = c5r_link_ping(dst, gC5R_PeerSsid);
    if (r < 0) {
        gC5R_UiStatus = C5R_UI_FAIL;
        C5R_BEEP_ERR();
        return;
    }
    inbox_add(dst, gC5R_PeerCall.hi ? gC5R_PeerSsid : 0, C5R_DIR_OUT, (uint8_t)r, "(ping)");
    gC5R_UiStatus = C5R_UI_SENDING;
}

/* hold MENU: the typed line ("CALL-ssid" or "CQ") becomes the destination */
static void set_peer_from_input(void)
{
    c5r_call_t call;
    uint8_t ssid, used;
    if (c5r_addr_parse(gC5R_Input, &call, &ssid, &used) || gC5R_Input[used]) {
        C5R_BEEP_ERR();
        return;
    }
    if (c5r_call_eq(call, C5R_CALL_CQ))
        call.hi = 0;
    gC5R_PeerCall = call;
    gC5R_PeerSsid = ssid;
    gC5R_InputLen = 0;
    gC5R_Input[0] = 0;
    last_key = 0xFF;
    gC5R_Pending = 0;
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
        last_key = 0xFF;                 /* nothing typed: a hold must not replace the last char */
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
    /* the 3x5 font barely tells M from N (one pixel), so show the cycling letter large */
    gC5R_Pending = gC5R_Mode == 2 ? 0 : c;
}

void C5R_ProcessKeys(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld)
{
    if (Key == KEY_PTT) {               /* voice still works from this screen */
        GENERIC_Key_PTT(bKeyPressed);
        return;
    }
    /* Keys act on press, like a phone keypad: acting on release made every tap wait for the
     * finger to come up. Long press (400 ms, then repeats for UP/DOWN) arrives as pressed+held;
     * the release that follows it is ignored. EXIT acts on a short release so a long press
     * can mean something else. */
    if (bKeyHeld) {
        if (!bKeyPressed)
            return;
        switch (Key) {
        case KEY_0 ... KEY_9:           /* hold: the digit itself, in any mode */
            if (Key - KEY_0 != last_key || !gC5R_InputLen)
                return;
            {
                const char *set = MULTITAP[Key - KEY_0];
                gC5R_Input[gC5R_InputLen - 1] = set[strlen(set) - 1];
            }
            last_key = 0xFF;            /* next press of this key starts a new character */
            gC5R_Pending = 0;
            break;
        case KEY_F:                     /* hold: clear the whole line */
            gC5R_InputLen = 0;
            gC5R_Input[0] = 0;
            last_key = 0xFF;
            break;
        case KEY_EXIT:                  /* hold: back to CQ */
            gC5R_PeerCall.hi = 0;
            break;
        case KEY_MENU:                  /* hold: typed callsign becomes the destination */
            set_peer_from_input();
            break;
        case KEY_STAR:                  /* hold: ping the current conversation */
            send_ping();
            break;
        case KEY_UP:
            gC5R_Scroll++;
            break;
        case KEY_DOWN:
            if (gC5R_Scroll)
                gC5R_Scroll--;
            break;
        default:
            return;
        }
        gUpdateDisplay = true;
        return;
    }
    if (!bKeyPressed) {
        if (Key == KEY_EXIT)
            gRequestDisplayScreen = DISPLAY_MAIN;
        if (Key == KEY_MENU) {          /* short release sends; a hold sets the destination */
            send_input();
            gUpdateDisplay = true;
        }
        if (Key == KEY_STAR) {          /* short release switches mode; a hold pings */
            gC5R_Mode = (uint8_t)((gC5R_Mode + 1) % 3);
            last_key = 0xFF;
            gUpdateDisplay = true;
        }
        return;
    }

    switch (Key) {
    case KEY_0 ... KEY_9:
        type_key((uint8_t)(Key - KEY_0));
        break;
    case KEY_F:
        if (gC5R_InputLen)
            gC5R_Input[--gC5R_InputLen] = 0;
        last_key = 0xFF;
        break;
    case KEY_UP:
        gC5R_Scroll++;                  /* clamped by the screen */
        break;
    case KEY_DOWN:
        if (gC5R_Scroll)
            gC5R_Scroll--;
        break;
    case KEY_STAR:                      /* act on release or hold, see above */
    case KEY_MENU:
    case KEY_EXIT:
        return;
    default:
        C5R_BEEP_ERR();
        return;
    }
    gUpdateDisplay = true;
}

#endif
