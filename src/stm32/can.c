// Serial over CAN emulation for STM32F303 boards.
//
// STM32F303VC uses the classic bxCAN peripheral.
// CAN1 is connected through AF9 on the supported pin pairs.
//
// Copyright (C) 2019-2025 Klipper contributors
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h>
#include "autoconf.h"
#include "board/irq.h"
#include "command.h"
#include "generic/armcm_boot.h"
#include "generic/canbus.h"
#include "generic/canserial.h"
#include "internal.h"
#include "sched.h"

#if CONFIG_STM32_CANBUS_PA11_PA12
  DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PA11,PA12");
  #define GPIO_Rx GPIO('A', 11)
  #define GPIO_Tx GPIO('A', 12)
#elif CONFIG_STM32_CANBUS_PB8_PB9
  DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PB8,PB9");
  #define GPIO_Rx GPIO('B', 8)
  #define GPIO_Tx GPIO('B', 9)
#elif CONFIG_STM32_CANBUS_PD0_PD1
  DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PD0,PD1");
  #define GPIO_Rx GPIO('D', 0)
  #define GPIO_Tx GPIO('D', 1)
#else
  #error "No STM32F303 CAN pin pair selected"
#endif

#define SOC_CAN CAN
#define FILTER_CAN CAN

// STM32F303 interrupt lines are shared with USB.
#define CAN_TX_IRQn   USB_HP_CAN_TX_IRQn
#define CAN_RX0_IRQn  USB_LP_CAN_RX0_IRQn
#define CAN_RX1_IRQn  CAN_RX1_IRQn
#define CAN_SCE_IRQn  CAN_SCE_IRQn

// STM32F303 CAN alternate function is AF9.
#define CAN_FUNCTION GPIO_FUNCTION(9)

static struct {
    uint32_t rx_error, tx_error;
} CAN_Errors;

static inline const uint32_t
make_btr(uint32_t sjw, uint32_t time_seg1, uint32_t time_seg2, uint32_t brp)
{
    return (((uint32_t)(sjw - 1)) << CAN_BTR_SJW_Pos
            | ((uint32_t)(time_seg1 - 1)) << CAN_BTR_TS1_Pos
            | ((uint32_t)(time_seg2 - 1)) << CAN_BTR_TS2_Pos
            | ((uint32_t)(brp - 1)) << CAN_BTR_BRP_Pos);
}

static inline const uint32_t
compute_btr(uint32_t pclock, uint32_t bitrate)
{
    uint32_t bit_clocks = pclock / bitrate;
    uint32_t sjw = 2;
    uint32_t qs;
    for (qs = 18; qs > 9; qs--) {
        if (bit_clocks % qs == 0)
            break;
    }
    uint32_t brp = bit_clocks / qs;
    uint32_t time_seg2 = qs / 8;
    uint32_t time_seg1 = qs - (1 + time_seg2);
    return make_btr(sjw, time_seg1, time_seg2, brp);
}

int
canhw_send(struct canbus_msg *msg)
{
    uint32_t tsr = SOC_CAN->TSR;
    if (!(tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2))) {
        irq_disable();
        SOC_CAN->IER |= CAN_IER_TMEIE;
        irq_enable();
        return -1;
    }

    int mbox = 2;
    if (tsr & CAN_TSR_TME0)
        mbox = 0;
    else if (tsr & CAN_TSR_TME1)
        mbox = 1;

    CAN_TxMailBox_TypeDef *mb = &SOC_CAN->sTxMailBox[mbox];
    mb->TDTR = (mb->TDTR & 0xfffffff0) | (msg->dlc & 0x0f);
    mb->TDLR = msg->data32[0];
    mb->TDHR = msg->data32[1];

    uint32_t tir;
    if (msg->id & CANMSG_ID_EFF)
        tir = ((msg->id & 0x1fffffff) << CAN_TI0R_EXID_Pos) | CAN_TI0R_IDE;
    else
        tir = (msg->id & 0x7ff) << CAN_TI0R_STID_Pos;
    tir |= msg->id & CANMSG_ID_RTR ? CAN_TI0R_RTR : 0;
    mb->TIR = tir | CAN_TI0R_TXRQ;
    return CANMSG_DATA_LEN(msg);
}

void
canhw_set_filter(uint32_t id)
{
    CAN_TypeDef *fcan = FILTER_CAN;

    uint32_t fmr = fcan->FMR;
    fcan->FMR = fmr | CAN_FMR_FINIT;
    fcan->FA1R = 0;

    if (CONFIG_CANBUS_FILTER) {
        uint32_t mask = CAN_TI0R_STID | CAN_TI0R_IDE | CAN_TI0R_RTR;
        fcan->sFilterRegister[0].FR1 =
            CANBUS_ID_ADMIN << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[0].FR2 = mask;
        fcan->sFilterRegister[1].FR1 =
            (id + 1) << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[1].FR2 = mask;
        fcan->sFilterRegister[2].FR1 =
            id << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[2].FR2 = mask;
    } else {
        fcan->sFilterRegister[0].FR1 = 0;
        fcan->sFilterRegister[0].FR2 = 0;
        id = 0;
    }

    fcan->FS1R = (1 << 0) | (1 << 1) | (1 << 2);
    fcan->FA1R = (1 << 0) | (id ? (1 << 1) | (1 << 2) : 0);
    fcan->FMR = fmr & ~CAN_FMR_FINIT;
}

void
canhw_get_status(struct canbus_status *status)
{
    irqstatus_t flag = irq_save();
    uint32_t esr = SOC_CAN->ESR;
    uint32_t rx_error = CAN_Errors.rx_error;
    uint32_t tx_error = CAN_Errors.tx_error;
    irq_restore(flag);

    status->rx_error = rx_error;
    status->tx_error = tx_error;

    if (esr & CAN_ESR_BOFF)
        status->bus_state = CANBUS_STATE_OFF;
    else if (esr & CAN_ESR_EPVF)
        status->bus_state = CANBUS_STATE_PASSIVE;
    else if (esr & CAN_ESR_EWGF)
        status->bus_state = CANBUS_STATE_WARN;
    else
        status->bus_state = 0;
}

// This is deliberately public: USB_LP_CAN_RX0_IRQn is shared by USB and CAN
// on STM32F303. usbfs.c calls this routine from the combined IRQ handler.
void
CAN_IRQHandler(void)
{
    if (SOC_CAN->RF0R & CAN_RF0R_FMP0) {
        CAN_FIFOMailBox_TypeDef *mb = &SOC_CAN->sFIFOMailBox[0];
        uint32_t rir = mb->RIR;
        struct canbus_msg msg;

        if (rir & CAN_RI0R_IDE)
            msg.id = ((rir >> CAN_RI0R_EXID_Pos) & 0x1fffffff)
                     | CANMSG_ID_EFF;
        else
            msg.id = (rir >> CAN_RI0R_STID_Pos) & 0x7ff;

        msg.id |= rir & CAN_RI0R_RTR ? CANMSG_ID_RTR : 0;
        msg.dlc = mb->RDTR & CAN_RDT0R_DLC;
        msg.data32[0] = mb->RDLR;
        msg.data32[1] = mb->RDHR;
        SOC_CAN->RF0R = CAN_RF0R_RFOM0;
        canbus_process_data(&msg);
    }

    uint32_t ier = SOC_CAN->IER;
    if (ier & CAN_IER_TMEIE
        && SOC_CAN->TSR & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)) {
        SOC_CAN->IER = ier & ~CAN_IER_TMEIE;
        canbus_notify_tx();
    }

    uint32_t msr = SOC_CAN->MSR;
    if (msr & CAN_MSR_ERRI) {
        uint32_t esr = SOC_CAN->ESR;
        uint32_t lec = (esr & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
        if (lec && lec != 7) {
            SOC_CAN->ESR = 7 << CAN_ESR_LEC_Pos;
            if (lec >= 3 && lec <= 5)
                CAN_Errors.tx_error++;
            else
                CAN_Errors.rx_error++;
        }
        SOC_CAN->MSR = CAN_MSR_ERRI;
    }
}

void
can_init(void)
{
    enable_pclock((uint32_t)SOC_CAN);

    gpio_peripheral(GPIO_Rx, CAN_FUNCTION, 1);
    gpio_peripheral(GPIO_Tx, CAN_FUNCTION, 0);

    uint32_t pclock = get_pclock_frequency((uint32_t)SOC_CAN);
    uint32_t btr = compute_btr(pclock, CONFIG_CANBUS_FREQUENCY);

    SOC_CAN->MCR = CAN_MCR_INRQ;
    while (!(SOC_CAN->MSR & CAN_MSR_INAK))
        ;

    SOC_CAN->BTR = btr;
    SOC_CAN->MCR = CAN_MCR_TXFP | CAN_MCR_ABOM;

    while (SOC_CAN->MSR & CAN_MSR_INAK)
        ;

    canhw_set_filter(0);

    // TX, RX1 and SCE have dedicated interrupt vectors on F303.
    armcm_enable_irq(CAN_IRQHandler, CAN_TX_IRQn, 0);
    armcm_enable_irq(CAN_IRQHandler, CAN_RX1_IRQn, 0);
    armcm_enable_irq(CAN_IRQHandler, CAN_SCE_IRQn, 0);

    // RX0 is USB_LP_CAN_RX0_IRQn. If USB is enabled, usbfs.c owns that
    // vector and dispatches to both USB_IRQHandler and CAN_IRQHandler.
#if !(CONFIG_USBSERIAL || CONFIG_USBCANBUS)
    armcm_enable_irq(CAN_IRQHandler, CAN_RX0_IRQn, 0);
#endif

    SOC_CAN->IER = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_LECIE;
}
DECL_INIT(can_init);
