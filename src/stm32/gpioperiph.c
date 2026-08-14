// GPIO alternate-function setup for STM32F2/F3/F4-style GPIO blocks.
#include "internal.h"

void
gpio_peripheral(uint32_t gpio, uint32_t mode, int pullup)
{
    GPIO_TypeDef *regs = digital_regs[GPIO2PORT(gpio)];
    gpio_clock_enable(regs);

    uint32_t mode_bits = mode & 0xf;
    uint32_t func = (mode >> 4) & 0xf;
    uint32_t od = (mode >> 8) & 1;
    uint32_t hs = (mode >> 9) & 1;
    uint32_t pup = pullup > 0 ? 1 : (pullup < 0 ? 2 : 0);
    uint32_t pos = gpio % 16;
    uint32_t af_reg = pos / 8;
    uint32_t af_shift = (pos % 8) * 4;
    uint32_t m_shift = pos * 2;
    uint32_t m_msk = 0x03u << m_shift;

    regs->AFR[af_reg] = (regs->AFR[af_reg] & ~(0x0fu << af_shift))
                       | (func << af_shift);
    regs->MODER = (regs->MODER & ~m_msk) | (mode_bits << m_shift);
    regs->PUPDR = (regs->PUPDR & ~m_msk) | (pup << m_shift);
    regs->OTYPER = (regs->OTYPER & ~(1u << pos)) | (od << pos);
    regs->OSPEEDR = (regs->OSPEEDR & ~m_msk) | ((hs ? 3 : 2) << m_shift);
}
