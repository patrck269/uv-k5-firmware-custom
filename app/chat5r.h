/* Chat5R messenger glue for F4HWN firmware (shared by the UV-K5 V1 and UV-K1 forks).
 * SPDX-License-Identifier: Apache-2.0 */
#ifndef APP_CHAT5R_H
#define APP_CHAT5R_H

#ifdef ENABLE_CHAT5R

#include <stdbool.h>
#include <stdint.h>
#include "driver/keyboard.h"
#include "c5r.h"

/* RF layer (app/chat5r_rf.c) */
uint16_t C5R_RF_Arm(void);              /* from RADIO_SetupRegisters: returns REG_3F bits to add */
void C5R_RF_Disarm(void);               /* from FUNCTION_Transmit (voice TX) */
void C5R_RF_OnInterrupt(uint16_t irq);  /* from CheckRadioInterrupts with the REG_02 bits */
bool C5R_RF_Receiving(void);
void C5R_RF_Tick10ms(void);             /* from C5R_Tick10ms: reception timeout */

/* Messenger (app/chat5r.c) */
void C5R_Tick10ms(void);                /* from APP_TimeSlice10ms */
void C5R_ProcessKeys(KEY_Code_t Key, bool bKeyPressed, bool bKeyHeld);
void C5R_Open(void);                    /* F then MENU on the main screen */

/* Screen (ui/chat5r.c) */
void UI_DisplayChat5R(void);

/* State shared between app/chat5r.c and ui/chat5r.c */
#define C5R_INBOX 8
enum { C5R_DIR_IN = 0, C5R_DIR_OUT = 1 };
enum { C5R_UI_IDLE = 0, C5R_UI_SENDING, C5R_UI_ACK, C5R_UI_SENT, C5R_UI_FAIL, C5R_UI_BUSY };

typedef struct {
    c5r_call_t call;      /* peer (sender for IN, destination for OUT; CQ for broadcast) */
    uint8_t ssid, dir, id;
    uint16_t min;         /* minute of the day it arrived or was sent, or C5R_TOD_NONE */
    char text[101];
} C5R_Msg_t;

extern C5R_Msg_t gC5R_Inbox[C5R_INBOX];
extern uint8_t gC5R_InboxCount;        /* messages stored, <= C5R_INBOX */
extern uint8_t gC5R_InboxHead;         /* index of the oldest message */
extern char gC5R_Input[101];
extern uint8_t gC5R_InputLen;
extern uint8_t gC5R_Mode;              /* 0 upper, 1 lower, 2 digits */
extern uint8_t gC5R_Scroll;            /* rows scrolled back from the newest */
extern uint8_t gC5R_UiStatus;
extern c5r_call_t gC5R_PeerCall;       /* .hi == 0: CQ */
extern uint8_t gC5R_PeerSsid;
extern char gC5R_Pending;              /* letter still cycling on multi-tap, shown large; 0 = none */

#endif
#endif
