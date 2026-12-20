/* Chat5R messenger screen (shared by both forks). 3x5 font: 32 columns, 7-pixel rows.
 * SPDX-License-Identifier: Apache-2.0 */
#ifdef ENABLE_CHAT5R

#include "app/chat5r_platform.h"

#define COLS 32
#define ROWS 5
#define ROW_Y0 9
#define ROW_H 7

static const char *const STATUS_TEXT[] = { "", "TX..", "ACK", "SENT", "FAIL", "BUSY" };

/* "CALL-s:text" for received, ">CALL-s:text" (or ">CQ:text") for sent. Returns length. */
static uint8_t compose(const C5R_Msg_t *m, char *out)
{
    uint8_t n = 0;
    if (m->dir == C5R_DIR_OUT)
        out[n++] = '>';
    if (c5r_call_eq(m->call, C5R_CALL_CQ)) {
        out[n++] = 'C';
        out[n++] = 'Q';
    } else {
        n = (uint8_t)(n + c5r_addr_fmt(m->call, m->ssid, out + n));
    }
    out[n++] = ':';
    strcpy(out + n, m->text);
    return (uint8_t)(n + strlen(m->text));
}

void UI_DisplayChat5R(void)
{
    char line[COLS + 2];
    char full[1 + C5R_ADDR_MAX + 1 + 101];   /* ">NAME-ssid:" + text */
    uint8_t i, n, total = 0, first, row = 0, r;

    memset(gFrameBuffer, 0, sizeof(gFrameBuffer));

    /* header: own address > peer, status */
    n = c5r_addr_fmt(c5r_my_call, c5r_my_ssid, line);
    line[n++] = '>';
    if (gC5R_PeerCall.hi) {
        n = (uint8_t)(n + c5r_addr_fmt(gC5R_PeerCall, gC5R_PeerSsid, line + n));
    } else {
        line[n++] = 'C';
        line[n++] = 'Q';
    }
    line[n] = 0;
    GUI_DisplaySmallest(line, 0, 1, false, true);
    GUI_DisplaySmallest(STATUS_TEXT[gC5R_UiStatus], 108, 1, false, true);
    UI_DrawLineBuffer(gFrameBuffer, 0, 7, 127, 7, true);

    /* message rows, newest at the bottom, scrolled back by gC5R_Scroll */
    for (i = 0; i < gC5R_InboxCount; i++)
        total = (uint8_t)(total + (compose(&gC5R_Inbox[(gC5R_InboxHead + i) % C5R_INBOX], full) + COLS - 1) / COLS);
    if (total <= ROWS)
        gC5R_Scroll = 0;
    else if (gC5R_Scroll > total - ROWS)
        gC5R_Scroll = (uint8_t)(total - ROWS);
    first = total > ROWS ? (uint8_t)(total - ROWS - gC5R_Scroll) : 0;

    for (i = 0; i < gC5R_InboxCount && row < first + ROWS; i++) {
        const uint8_t len = compose(&gC5R_Inbox[(gC5R_InboxHead + i) % C5R_INBOX], full);
        for (r = 0; r * COLS < len; r++, row++) {
            if (row < first || row >= first + ROWS)
                continue;
            memcpy(line, full + r * COLS, COLS);
            line[COLS] = 0;
            GUI_DisplaySmallest(line, 0, (uint8_t)(ROW_Y0 + (row - first) * ROW_H), false, true);
        }
    }

    /* input: mode, then the tail of the text and a cursor (30 columns), and at the right end
     * the letter still cycling on multi-tap in the 8-pixel font */
    UI_DrawLineBuffer(gFrameBuffer, 0, 45, 127, 45, true);
    line[0] = gC5R_Mode == 0 ? 'A' : gC5R_Mode == 1 ? 'a' : '1';
    line[1] = '>';
    n = gC5R_InputLen > COLS - 5 ? (uint8_t)(gC5R_InputLen - (COLS - 5)) : 0;
    strcpy(line + 2, gC5R_Input + n);
    i = (uint8_t)strlen(line);
    line[i++] = '_';
    line[i] = 0;
    GUI_DisplaySmallest(line, 0, 48, false, true);
    if (gC5R_Pending) {
        line[0] = gC5R_Pending;
        line[1] = 0;
        UI_PrintStringSmallNormal(line, 121, 0, 6);
    }

    ST7565_BlitFullScreen();
}

#endif
