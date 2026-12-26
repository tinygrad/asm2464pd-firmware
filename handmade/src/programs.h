/*
 * programs.h — programs of the host: 0xF4 loads one, 0xF5 runs it.
 *
 * void f(__xdata uint8_t *args), built with --stack-auto --xstack.  crt0.s has what they link with.
 * CODE from 0x4000 is theirs, and XDATA 0x1000-0x5FFF: 0x5C00-0x5CFF is their external stack.
 */
#ifndef PROGRAMS_H
#define PROGRAMS_H

#include "types.h"

__sfr __at(0x87) PCON;
__sfr __at(0xA0) P2;    /* the page of MOVX @Ri */

#define PCON_CODE_WRITE 0x10  /* a MOVX write goes to CODE RAM */

static volatile uint8_t run_req;

/* the data of the request goes to addr */
static void load_data(uint16_t addr, uint8_t pcon) {
  uint16_t n = ((uint16_t)REG_USB_SETUP_WLEN_H << 8) | REG_USB_SETUP_WLEN_L;
  uint16_t i;
  for (i = 0; i < n; i++) {
    uint8_t val = DESC_BUF[i];
    PCON |= pcon;
    XDATA_REG8(addr + i) = val;
    PCON &= (uint8_t)~PCON_CODE_WRITE;
  }
}

/* the request completes when the program returns */
static void run_program(void) {
  uint16_t addr = ((uint16_t)REG_USB_SETUP_WVAL_H << 8) | REG_USB_SETUP_WVAL_L;
  uint16_t args = ((uint16_t)REG_USB_SETUP_WIDX_H << 8) | REG_USB_SETUP_WIDX_L;
  run_req = 0;
  P2 = 0x5C;
  ((void (*)(uint16_t))addr)(args);
  IE &= (uint8_t)~IE_EA;
  REG_USB_DMA_TRIGGER = USB_DMA_STATUS_COMPLETE;
  usb_send_zlp();
  IE |= IE_EA;
}

#endif /* PROGRAMS_H */
