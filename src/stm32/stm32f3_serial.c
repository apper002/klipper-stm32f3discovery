// USART driver for STM32F303 (new USART register layout).
#include "autoconf.h"
#include "board/armcm_boot.h"
#include "board/serial_irq.h"
#include "command.h"
#include "internal.h"
#include "sched.h"

#if CONFIG_STM32_SERIAL_USART1
#define GPIO_RX GPIO('A',10)
#define GPIO_TX GPIO('A',9)
#define USARTX USART1
#define USARTX_IRQn USART1_IRQn
#define USART_AF 7
DECL_CONSTANT_STR("RESERVE_PINS_serial", "PA10,PA9");
#elif CONFIG_STM32_SERIAL_USART2
#define GPIO_RX GPIO('A',3)
#define GPIO_TX GPIO('A',2)
#define USARTX USART2
#define USARTX_IRQn USART2_IRQn
#define USART_AF 7
DECL_CONSTANT_STR("RESERVE_PINS_serial", "PA3,PA2");
#elif CONFIG_STM32_SERIAL_USART3
#define GPIO_RX GPIO('B',11)
#define GPIO_TX GPIO('B',10)
#define USARTX USART3
#define USARTX_IRQn USART3_IRQn
#define USART_AF 7
DECL_CONSTANT_STR("RESERVE_PINS_serial", "PB11,PB10");
#endif

#define CR1_FLAGS (USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE)

void USARTX_IRQHandler(void)
{
    uint32_t isr = USARTX->ISR;
    if (isr & (USART_ISR_RXNE | USART_ISR_ORE)) {
        if (isr & USART_ISR_ORE)
            USARTX->ICR = USART_ICR_ORECF;
        serial_rx_byte(USARTX->RDR);
    }
    if ((isr & USART_ISR_TXE) && (USARTX->CR1 & USART_CR1_TXEIE)) {
        uint8_t data;
        if (serial_get_tx_byte(&data))
            USARTX->CR1 = CR1_FLAGS;
        else
            USARTX->TDR = data;
    }
}

void serial_enable_tx_irq(void)
{
    USARTX->CR1 = CR1_FLAGS | USART_CR1_TXEIE;
}

void serial_init(void)
{
    enable_pclock((uint32_t)USARTX);
    uint32_t pclk = get_pclock_frequency((uint32_t)USARTX);
    USARTX->BRR = DIV_ROUND_CLOSEST(pclk, CONFIG_SERIAL_BAUD);
    USARTX->CR1 = CR1_FLAGS;
    armcm_enable_irq(USARTX_IRQHandler, USARTX_IRQn, 0);
    gpio_peripheral(GPIO_RX, GPIO_FUNCTION(USART_AF), 1);
    gpio_peripheral(GPIO_TX, GPIO_FUNCTION(USART_AF), 0);
}
DECL_INIT(serial_init);
