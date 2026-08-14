// Hardware interface to the STM32F303 full-speed USB controller.
//
// STM32F303xB/C uses the classic USB device peripheral with 512 bytes
// dedicated packet memory, accessed as 16-bit PMA words.
//
// The USB interrupt shares its vector with CAN RX0:
//     USB_LP_CAN_RX0_IRQn
//
// STM32F303xB/C USB_DM/USB_DP are PA11/PA12 with USB alternate function 14.
// These devices require the external 1.5 kOhm D+ pull-up specified by ST.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h>
#include "board/armcm_boot.h"
#include "board/armcm_timer.h"
#include "board/gpio.h"
#include "board/io.h"
#include "board/irq.h"
#include "board/misc.h"
#include "board/usb_cdc.h"
#include "board/usb_cdc_ep.h"
#include "command.h"
#include "internal.h"
#include "sched.h"

// STM32F303xB/C (category 2, this chip) uses the "1 x 16 bits/word"
// PMA access scheme - the SAME scheme as the classic STM32F103: each
// valid 16-bit PMA word occupies its own 32-bit-aligned slot, with the
// upper 16 bits of that slot unused/reserved. The real stride between
// consecutive PMA words is therefore 4 bytes, not 2.
//
// This differs from STM32F302xE/STM32F303xE (category 3/4 parts),
// which use a different, tightly-packed "2 x 16 bits/word" scheme with
// a 2-byte stride. Using the wrong scheme here means every BTABLE
// entry, buffer address, and packet byte gets written to (and read
// from) the wrong physical PMA location - every USB transaction ends
// up sending/receiving corrupted data, which the host silently drops
// (bad CRC) rather than reporting as an active protocol error.
//
// Using a 32-bit type for epmword_t naturally gives the correct 4-byte
// element stride for every EPM[] access, BTABLE field write, and
// packet copy loop in this file, while still allowing plain scalar
// reads/writes of the (only meaningful) lower 16 bits.
typedef volatile uint32_t epmword_t;
#define WSIZE 2

#define USBx_IRQn USB_LP_CAN_RX0_IRQn

#ifndef USB_EP_DTOG_TX_Pos
#define USB_EP_DTOG_TX_Pos 6
#define USB_EP_DTOG_RX_Pos 14
#endif

#define EPM ((epmword_t*)USB_PMAADDR)
#define EPM_EP_DESC(ep, bufnum) (&EPM[((ep) * 2 + (bufnum)) * 2])

// Explicit PMA buffer layout (compact/logical byte offsets - the same
// units stored in the BTABLE's ADDR_TX/ADDR_RX fields). The BTABLE
// itself is 4 endpoints x 4 words x 2 compact bytes/word = 32 bytes.
// Buffers are sized to what each endpoint actually needs (rather than
// a uniform worst-case 64+2-byte slot for all 8 possible buffers),
// which matters here: a uniform slot size was overflowing the F303's
// 512-byte PMA by 48 bytes, silently wrapping the last buffer (bulk IN
// double-buffer slot 1) back over the start of PMA - corrupting the
// BTABLE and EP0's buffers as soon as bulk transfers began. Every
// offset below is 8-byte aligned per ST's recommendation and the total
// (328 bytes) leaves comfortable headroom under the 512-byte limit.
#define EPM_BTABLE_SIZE 32
#define OFF_EP0_TX    (EPM_BTABLE_SIZE)                  // 32, 16 bytes
#define OFF_EP0_RX    (OFF_EP0_TX + 16)                  // 48, 16 bytes
#define OFF_ACM_TX    (OFF_EP0_RX + 16)                  // 64, 8 bytes
#define OFF_BULKOUT0  (OFF_ACM_TX + 8)                   // 72, 64 bytes
#define OFF_BULKOUT1  (OFF_BULKOUT0 + 64)                // 136, 64 bytes
#define OFF_BULKIN0   (OFF_BULKOUT1 + 64)                // 200, 64 bytes
#define OFF_BULKIN1   (OFF_BULKIN0 + 64)                 // 264, 64 bytes
                                                          // ends at 328

#define BUFTX 0
#define BUFRX 1

// Map an (endpoint, buffer-number) pair to its compact PMA byte offset.
static uint32_t
epm_buf_offset(int ep, int bufnum)
{
    if (ep == 0)
        return bufnum == BUFTX ? OFF_EP0_TX : OFF_EP0_RX;
    if (ep == USB_CDC_EP_ACM)
        return OFF_ACM_TX; // ACM RX is never enabled; safe to share
    if (ep == USB_CDC_EP_BULK_OUT)
        return bufnum == 0 ? OFF_BULKOUT0 : OFF_BULKOUT1;
    return bufnum == 0 ? OFF_BULKIN0 : OFF_BULKIN1; // USB_CDC_EP_BULK_IN
}

// Convert a compact PMA byte offset to the raw epmword_t* used to
// actually access that data (see the epmword_t comment above for why
// this needs a WSIZE division rather than a 1:1 mapping).
#define EPM_BUF_PTR(compact_off) (&EPM[(compact_off) / WSIZE])

static void
epm_ep_desc_setup(int ep, int bufnum, int rx_size)
{
    uint32_t addr = epm_buf_offset(ep, bufnum);
    uint32_t count_rx = (rx_size == 0 ? 0
                         : rx_size <= 30
                         ? DIV_ROUND_UP(rx_size, 2) << 10
                         : ((DIV_ROUND_UP(rx_size, 32) - 1) << 10) | 0x8000);
    epmword_t *desc = EPM_EP_DESC(ep, bufnum);
    desc[0] = addr;
    desc[1] = count_rx;
}

static uint32_t
epm_get_ep_count_rx(int ep, int bufnum)
{
    epmword_t *desc = EPM_EP_DESC(ep, bufnum);
    return desc[1] & 0x3ff;
}

static void
epm_set_ep_count_tx(int ep, int bufnum, uint32_t count)
{
    epmword_t *desc = EPM_EP_DESC(ep, bufnum);
    desc[1] = count;
}

static void
btable_configure(void)
{
    epm_ep_desc_setup(0, BUFTX, 0);
    epm_ep_desc_setup(0, BUFRX, USB_CDC_EP0_SIZE);
    epm_ep_desc_setup(USB_CDC_EP_ACM, BUFTX, 0);
    epm_ep_desc_setup(USB_CDC_EP_ACM, BUFRX, 0);
    epm_ep_desc_setup(USB_CDC_EP_BULK_OUT, 0, USB_CDC_EP_BULK_OUT_SIZE);
    epm_ep_desc_setup(USB_CDC_EP_BULK_OUT, 1, USB_CDC_EP_BULK_OUT_SIZE);
    epm_ep_desc_setup(USB_CDC_EP_BULK_IN, 0, 0);
    epm_ep_desc_setup(USB_CDC_EP_BULK_IN, 1, 0);
}

static uint32_t
btable_read_packet(int ep, int bufnum, uint8_t *dest, int max_len)
{
    epmword_t *src = EPM_BUF_PTR(epm_buf_offset(ep, bufnum));
    uint32_t count = epm_get_ep_count_rx(ep, bufnum);
    if (count > max_len)
        count = max_len;

    for (uint32_t i = 0; i < count / 2; i++) {
        uint32_t d = *src++;
        *dest++ = d;
        *dest++ = d >> 8;
    }
    if (count & 1)
        *dest++ = *src;

    return count;
}

static void
btable_write_packet(int ep, int bufnum, const uint8_t *src, int count)
{
    epmword_t *dest = EPM_BUF_PTR(epm_buf_offset(ep, bufnum));

    for (int i = 0; i < count / 2; i++) {
        uint32_t d = *src++;
        d |= (uint32_t)*src++ << 8;
        *dest++ = d;
    }
    if (count & 1)
        *dest = *src;

    epm_set_ep_count_tx(ep, bufnum, count);
}

#define USB_EPR ((volatile uint32_t *)USB_BASE)
#define EPR_TBITS (USB_EP_DTOG_RX | USB_EPRX_STAT \
                   | USB_EP_DTOG_TX | USB_EPTX_STAT)
#define EPR_RWBITS (USB_EPADDR_FIELD | USB_EP_KIND | USB_EP_TYPE_MASK)
#define EPR_RWCBITS (USB_EP_CTR_RX | USB_EP_CTR_TX)

static uint32_t
calc_epr_bits(uint32_t epr, uint32_t mask, uint32_t value)
{
    uint32_t tmask = mask & EPR_TBITS, tvalue = value & tmask;
    uint32_t rwmask = mask & EPR_RWBITS, rwbits = value & rwmask;
    uint32_t cbits = EPR_RWCBITS & ~mask;
    return (((epr & (EPR_RWBITS | tmask)) ^ tvalue) & ~rwmask)
           | rwbits | cbits;
}

static int
epr_is_dbuf_blocking(uint32_t epr)
{
    return !(((epr >> (USB_EP_DTOG_RX_Pos - USB_EP_DTOG_TX_Pos)) ^ epr)
             & USB_EP_DTOG_TX);
}

static uint32_t bulk_out_pop_count, bulk_out_push_flag;

int_fast8_t
usb_read_bulk_out(void *data, uint_fast8_t max_len)
{
    if (readl(&bulk_out_push_flag))
        return -1;

    uint32_t ep = USB_CDC_EP_BULK_OUT;
    int bufnum = bulk_out_pop_count & 1;
    bulk_out_pop_count++;

    uint32_t count = btable_read_packet(ep, bufnum, data, max_len);
    writel(&bulk_out_push_flag, USB_EP_DTOG_TX);

    // Reading EPR and later writing calc_epr_bits(epr, ...) back is only
    // correct if 'epr' still reflects the register's current contents at
    // write time - the STAT_RX/STAT_TX bits auto-transition in hardware
    // after every completed transaction, and the ISR can also touch this
    // same endpoint. Without interrupts disabled across the read+write,
    // a transaction completing in that window makes the write XOR
    // against a stale snapshot, landing STAT bits in an unintended state
    // (this was producing spurious STALLs on the bulk endpoints).
    irqstatus_t flag = irq_save();
    uint32_t epr = USB_EPR[ep];
    if (epr_is_dbuf_blocking(epr) && readl(&bulk_out_push_flag)) {
        writel(&bulk_out_push_flag, 0);
        USB_EPR[ep] = calc_epr_bits(epr, 0, 0) | USB_EP_DTOG_TX;
    }
    irq_restore(flag);
    return count;
}

static uint32_t bulk_in_push_pos, bulk_in_pop_flag;
#define BI_START 2

static int_fast8_t
usb_send_bulk_in_double_buffer(void *data, uint_fast8_t len)
{
    if (readl(&bulk_in_pop_flag))
        return -1;

    uint32_t ep = USB_CDC_EP_BULK_IN;
    uint32_t bipp = bulk_in_push_pos, bufnum = bipp & 1;
    bulk_in_push_pos = bipp ^ 1;

    btable_write_packet(ep, bufnum, data, len);
    writel(&bulk_in_pop_flag, USB_EP_DTOG_RX);

    // Same race as usb_read_bulk_out() above: close the window between
    // reading EPR and writing calc_epr_bits(epr, ...) back so hardware
    // can't auto-transition STAT_TX underneath us mid-calculation.
    irqstatus_t flag = irq_save();
    uint32_t epr = USB_EPR[ep];
    if (epr_is_dbuf_blocking(epr) && readl(&bulk_in_pop_flag)) {
        writel(&bulk_in_pop_flag, 0);
        if (unlikely(bipp & BI_START)) {
            if (bipp == (BI_START | 1)) {
                bulk_in_push_pos = 0;
                writel(&bulk_in_pop_flag, USB_EP_KIND);
                USB_EPR[ep] = calc_epr_bits(epr, USB_EPTX_STAT,
                                             USB_EP_TX_VALID);
            }
        } else {
            USB_EPR[ep] = calc_epr_bits(epr, 0, 0) | USB_EP_DTOG_RX;
        }
    }
    irq_restore(flag);
    return len;
}

int_fast8_t
usb_send_bulk_in(void *data, uint_fast8_t len)
{
    if (CONFIG_STM32_USB_DOUBLE_BUFFER_TX)
        return usb_send_bulk_in_double_buffer(data, len);

    uint32_t ep = USB_CDC_EP_BULK_IN;
    irqstatus_t flag = irq_save();
    uint32_t epr = USB_EPR[ep];
    if ((epr & USB_EPTX_STAT) != USB_EP_TX_NAK) {
        irq_restore(flag);
        return -1;
    }

    btable_write_packet(ep, BUFTX, data, len);
    USB_EPR[ep] = calc_epr_bits(epr, USB_EPTX_STAT, USB_EP_TX_VALID);
    irq_restore(flag);
    return len;
}

int_fast8_t
usb_read_ep0(void *data, uint_fast8_t max_len)
{
    uint32_t ep = 0;
    irqstatus_t flag = irq_save();
    uint32_t epr = USB_EPR[ep];
    if ((epr & USB_EPRX_STAT) != USB_EP_RX_NAK) {
        irq_restore(flag);
        return -1;
    }

    uint32_t count = btable_read_packet(ep, BUFRX, data, max_len);
    USB_EPR[ep] = calc_epr_bits(epr, USB_EPRX_STAT | USB_EPTX_STAT,
                                USB_EP_RX_VALID | USB_EP_TX_NAK);
    irq_restore(flag);
    return count;
}

int_fast8_t
usb_read_ep0_setup(void *data, uint_fast8_t max_len)
{
    return usb_read_ep0(data, max_len);
}

int_fast8_t
usb_send_ep0(const void *data, uint_fast8_t len)
{
    uint32_t ep = 0;
    irqstatus_t flag = irq_save();
    uint32_t epr = USB_EPR[ep];
    if ((epr & USB_EPRX_STAT) != USB_EP_RX_VALID) {
        irq_restore(flag);
        return -2;
    }
    if ((epr & USB_EPTX_STAT) != USB_EP_TX_NAK) {
        irq_restore(flag);
        return -1;
    }

    btable_write_packet(ep, BUFTX, data, len);
    USB_EPR[ep] = calc_epr_bits(epr, USB_EPTX_STAT, USB_EP_TX_VALID);
    irq_restore(flag);
    return len;
}

void
usb_stall_ep0(void)
{
    uint32_t ep = 0;
    irqstatus_t flag = irq_save();
    uint32_t epr = USB_EPR[ep];
    USB_EPR[ep] = calc_epr_bits(epr, USB_EPRX_STAT | USB_EPTX_STAT,
                                USB_EP_RX_STALL | USB_EP_TX_STALL);
    irq_restore(flag);
}

static uint8_t set_address;

void
usb_set_address(uint_fast8_t addr)
{
    writeb(&set_address, addr | USB_DADDR_EF);
    usb_send_ep0(NULL, 0);
}

void
usb_set_configure(void)
{
    uint32_t ep = USB_CDC_EP_BULK_OUT;
    bulk_out_pop_count = 0;
    irqstatus_t flag = irq_save();
    USB_EPR[ep] = calc_epr_bits(USB_EPR[ep], USB_EPRX_STAT,
                                USB_EP_RX_VALID);
    irq_restore(flag);

    if (CONFIG_STM32_USB_DOUBLE_BUFFER_TX) {
        bulk_in_push_pos = BI_START;
        writel(&bulk_in_pop_flag, 0);
    }
}

// Free-running count of how many times usb_reset() has actually run
// (i.e. USB_ISTR_RESET events since boot), for correlating against
// DADDR - if this keeps climbing well after initial enumeration, the
// host is issuing repeated bus resets, which unconditionally zeroes
// DADDR back to the default address every time (see below), silently
// desyncing the device from whatever address the host thinks it's
// still using.
static volatile uint32_t usb_reset_count;

uint32_t
usb_get_reset_count(void)
{
    return usb_reset_count;
}

// Defined in stm32f3.c
void ld5_mark_usb_init_done(void);
void ld10_pulse_usb_reset(void);

static void
usb_reset(void)
{
    usb_reset_count++;
    ld10_pulse_usb_reset();

    // The STAT_RX/STAT_TX/DTOG_RX/DTOG_TX bits in EPnR are toggle-on-
    // write-1 bits, not plain read/write bits (RM0316 32.5.3). A raw
    // "USB_EPR[ep] = <value>" only produces <value> when the register
    // currently reads 0 - true right after USB->CNTR FRES, but NOT true
    // on every USB_ISTR_RESET (the host can re-issue a bus reset many
    // times during enumeration, and the previous session's toggle state
    // is still sitting in the register). Route every endpoint write
    // through calc_epr_bits() so the final STAT/DTOG state is forced
    // deterministically regardless of what was there before.
    uint32_t ep = 0;
    USB_EPR[ep] = calc_epr_bits(USB_EPR[ep], EPR_RWBITS | EPR_TBITS,
                                USB_EP_CONTROL | USB_EP_RX_VALID
                                | USB_EP_TX_NAK);

    ep = USB_CDC_EP_ACM;
    USB_EPR[ep] = calc_epr_bits(USB_EPR[ep], EPR_RWBITS | EPR_TBITS,
                                USB_CDC_EP_ACM | USB_EP_INTERRUPT
                                | USB_EP_RX_NAK | USB_EP_TX_NAK);

    ep = USB_CDC_EP_BULK_OUT;
    USB_EPR[ep] = calc_epr_bits(USB_EPR[ep], EPR_RWBITS | EPR_TBITS,
                                USB_CDC_EP_BULK_OUT | USB_EP_BULK
                                | USB_EP_KIND | USB_EP_RX_NAK
                                | USB_EP_DTOG_TX);
    bulk_out_push_flag = USB_EP_DTOG_TX;

    ep = USB_CDC_EP_BULK_IN;
    uint32_t bi_epr_flags = USB_CDC_EP_BULK_IN | USB_EP_BULK | USB_EP_TX_NAK;
    if (CONFIG_STM32_USB_DOUBLE_BUFFER_TX) {
        bi_epr_flags |= USB_EP_KIND;
        bulk_in_pop_flag = USB_EP_DTOG_RX;
    }
    USB_EPR[ep] = calc_epr_bits(USB_EPR[ep], EPR_RWBITS | EPR_TBITS,
                                bi_epr_flags);

    USB->CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM;
    USB->DADDR = USB_DADDR_EF;
}

// Free-running counter of USB_IRQHandler entries, for diagnosing
// whether an interrupt storm (rather than a genuine hang) is
// responsible for scheduler stalls. Read via usb_get_irq_count().
static volatile uint32_t usb_irq_count;

uint32_t
usb_get_irq_count(void)
{
    return usb_irq_count;
}

// Console-queryable diagnostic: reports live usb_irq_count and
// usb_reset_count over the normal command/response channel, so these
// can be checked from Klippy/the console without any debugger at all
// - useful given how unreliable SWD attach has been on this setup.
// Query with (from the Klipper console, or via klippy's SEND_ / DEBUG
// mechanisms): "debug_usb_stats"
void
command_debug_usb_stats(uint32_t *args)
{
    sendf("usb_stats_response irq_count=%u reset_count=%u",
          usb_irq_count, usb_get_reset_count());
}
DECL_COMMAND_FLAGS(command_debug_usb_stats, HF_IN_SHUTDOWN,
                    "debug_usb_stats");

// Automatic periodic version of the same report - fires every 2s on
// its own, independent of any console query, so this data shows up in
// klippy.log during a completely normal run (klippy holding the USB
// link is fine; this doesn't need a second connection to anything).
static uint32_t usb_stats_auto_next;

void
usb_stats_auto_task(void)
{
    uint32_t now = timer_read_time();
    if (timer_is_before(now, usb_stats_auto_next))
        return;
    usb_stats_auto_next = now + timer_from_us(2000000);
    sendf("usb_stats_response irq_count=%u reset_count=%u",
          usb_irq_count, usb_get_reset_count());
}
DECL_TASK(usb_stats_auto_task);

void USB_IRQHandler(void)
{
    usb_irq_count++;
    uint32_t istr = USB->ISTR;

    if (istr & USB_ISTR_CTR) {
        uint32_t ep = istr & USB_ISTR_EP_ID;
        uint32_t epr = USB_EPR[ep];

        if (ep == USB_CDC_EP_BULK_OUT) {
            USB_EPR[ep] = calc_epr_bits(
                epr, USB_EP_CTR_RX | USB_EP_CTR_TX, 0)
                | bulk_out_push_flag;
            bulk_out_push_flag = 0;
            usb_notify_bulk_out();
        } else if (ep == USB_CDC_EP_BULK_IN) {
            uint32_t ne = calc_epr_bits(
                epr, USB_EP_CTR_RX | USB_EP_CTR_TX, 0);
            if (CONFIG_STM32_USB_DOUBLE_BUFFER_TX) {
                ne |= bulk_in_pop_flag;
                bulk_in_pop_flag = 0;
            }
            USB_EPR[ep] = ne;
            usb_notify_bulk_in();
        } else if (ep == 0) {
            USB_EPR[ep] = calc_epr_bits(
                epr, USB_EP_CTR_RX | USB_EP_CTR_TX, 0);
            usb_notify_ep0();
            if (epr & USB_EP_CTR_TX && set_address) {
                USB->DADDR = set_address;
                set_address = 0;
            }
        }
    }

    if (istr & USB_ISTR_RESET) {
        USB->ISTR = (uint16_t)~USB_ISTR_RESET;
        usb_reset();
    }
}

// CAN shares this vector with USB on STM32F303.
#if CONFIG_CANSERIAL || CONFIG_USBCANBUS
extern void CAN_IRQHandler(void);
#endif

void
USB_CAN_RX0_IRQHandler(void)
{
    USB_IRQHandler();
#if CONFIG_CANSERIAL || CONFIG_USBCANBUS
    CAN_IRQHandler();
#endif
}

DECL_CONSTANT_STR("RESERVE_PINS_USB", "PA11,PA12");

void
usb_init(void)
{
    // On a soft reset (NVIC_SystemReset, e.g. Klipper's own "RESTART"/
    // command_reset - what Mainsail's "Restart Firmware" sends), VBUS
    // never drops and this board's D+ pull-up is a fixed external
    // 1.5kOhm resistor with no software control (no BCDR on F303xB/C -
    // see the note below). That means the host never sees an actual
    // disconnect across a soft reset: it keeps trying to talk to the
    // device at its previous USB address, while the freshly-rebooted
    // MCU is sitting at address 0 waiting for a new enumeration that
    // never gets initiated. Neither side is wrong, they're just no
    // longer in the same session - and it looks exactly like a hang
    // ("Serial connection closed" retries forever) despite the MCU
    // being fully alive.
    //
    // Force a brief, genuine disconnect by driving D+ (PA12) low as a
    // plain GPIO output before switching it to USB alternate-function
    // mode. This mimics a real unplug for long enough that the host
    // notices and re-enumerates, exactly as it would after a physical
    // cable reconnect.
    struct gpio_out dp_force_low = gpio_out_setup(GPIO('A', 12), 0);
    udelay(5000);
    gpio_out_write(dp_force_low, 0); // already 0, but explicit

    // STM32F303xB/C uses AF14 for USB on PA11/PA12.
    gpio_peripheral(GPIO('A', 11), GPIO_FUNCTION(14), 0);
    gpio_peripheral(GPIO('A', 12), GPIO_FUNCTION(14), 0);

    // Enable the USB peripheral clock. The clock tree configured in
    // stm32f3.c supplies the required 48 MHz USB clock from PLL directly.
    enable_pclock(USB_BASE);

    // Configure the F303 USB PMA buffer table before enabling the device.
    btable_configure();

    // F303xB/C uses the external 1.5 kOhm D+ pull-up. Do not write BCDR:
    // this register is not part of the F303xB/C USB implementation.

    // Power up the USB transceiver. On reset, CNTR defaults to
    // FRES=1/PDWN=1 (forced reset, powered down). Writing FRES alone
    // clears PDWN and powers the transceiver back on while keeping the
    // device in reset. The transceiver then needs the tSTARTUP settling
    // time (a few microseconds per the reference manual) before FRES is
    // cleared; skipping this delay is a well known cause of USB devices
    // that never enumerate on this peripheral. CubeMX/HAL's USB_DevInit()
    // performs this same power-up-then-wait sequence internally.
    USB->CNTR = USB_CNTR_FRES;
    udelay(5);

    // Now take the device out of reset and clear any stale interrupt
    // status before unmasking the reset interrupt.
    USB->CNTR = 0;
    USB->ISTR = 0;
    USB->DADDR = 0;
    USB->CNTR = USB_CNTR_RESETM;

    // Shared USB/CAN RX0 interrupt.
    armcm_enable_irq(USB_CAN_RX0_IRQHandler, USBx_IRQn, 1);

    // LD5 (PE10): defined in stm32f3.c, lit here to mark that
    // usb_init() itself completed without hanging.
    ld5_mark_usb_init_done();
}
DECL_INIT(usb_init);
