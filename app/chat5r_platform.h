/* Chat5R: UV-K5 V1 (F4HWN v4.3) platform bindings. The other Chat5R sources are identical
 * in both forks; everything that differs lives here. SPDX-License-Identifier: Apache-2.0 */
#ifndef APP_CHAT5R_PLATFORM_H
#define APP_CHAT5R_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "c5r.h"
#include "app/chat5r.h"
#include "app/generic.h"
#include "audio.h"
#include "driver/bk4819.h"
#include "driver/bk4819-regs.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "driver/uart.h"
#include "frequencies.h"
#include "functions.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"
#include "ui/helper.h"
#include "ui/ui.h"

/* BK4819 FFSK registers: TX FFSK1200/1800, RX FFSK1200/1800, RX gain 3, BW FFSK, enable;
 * RX REG_59 = 4-byte sync only. 50/50 on air with these. */
#define C5R_REG58 0x3F03u
#define C5R_REG59_RX 0x0008u

#define C5R_HOST_WRITE(s, n) UART_Send((s), (n))
#define C5R_BEEP_MSG() AUDIO_PlayBeep(BEEP_880HZ_60MS_DOUBLE_BEEP)
#define C5R_BEEP_ERR() AUDIO_PlayBeep(BEEP_500HZ_60MS_DOUBLE_BEEP_OPTIONAL)

#endif
