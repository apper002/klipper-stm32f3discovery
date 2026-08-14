// ADC driver for STM32F303xC.
#include "board/irq.h"
#include "board/misc.h"
#include "command.h"
#include "compiler.h"
#include "generic/armcm_timer.h"
#include "gpio.h"
#include "internal.h"
#include "sched.h"

DECL_CONSTANT("ADC_MAX", 4095);
#define ADC_TEMPERATURE_PIN 0xfe
DECL_ENUMERATION("pin", "ADC_TEMPERATURE", ADC_TEMPERATURE_PIN);

struct f3_adc_pin { uint8_t pin; ADC_TypeDef *adc; uint8_t chan; };

static const struct f3_adc_pin adc_pins[] = {
    { GPIO('A',0), ADC1, 1 }, { GPIO('A',1), ADC1, 2 },
    { GPIO('A',2), ADC1, 3 }, { GPIO('A',3), ADC1, 4 },
    { GPIO('C',0), ADC1, 6 }, { GPIO('C',1), ADC1, 7 },
    { GPIO('C',2), ADC1, 8 }, { GPIO('C',3), ADC1, 9 },
    { GPIO('A',4), ADC2, 1 }, { GPIO('A',5), ADC2, 2 },
    { GPIO('A',6), ADC2, 3 }, { GPIO('A',7), ADC2, 4 },
    { GPIO('C',4), ADC2, 5 }, { GPIO('C',5), ADC2, 11 },
    { GPIO('B',0), ADC3, 12 }, { GPIO('B',1), ADC3, 1 },
    { GPIO('B',2), ADC2, 12 },
};

static void
adc_enable(ADC_TypeDef *adc)
{
    uint32_t base = (uint32_t)adc;
    if (!is_enabled_pclock(base)) {
        enable_pclock(base);
        // ADC regulator startup. The F303 ADC requires calibration after
        // the ADC is disabled.
        adc->CR &= ~ADC_CR_ADEN;
        adc->CR |= ADC_CR_ADCAL;
        while (adc->CR & ADC_CR_ADCAL)
            ;
        // 12-bit, right aligned, software trigger, one conversion.
        adc->CFGR = 0;
        // Long sample time on all channels; robust for thermistor dividers.
        adc->SMPR1 = 7 | (7 << 3) | (7 << 6) | (7 << 9)
                   | (7 << 12) | (7 << 15) | (7 << 18) | (7 << 21)
                   | (7 << 24);
        adc->SMPR2 = 7 | (7 << 3) | (7 << 6) | (7 << 9)
                   | (7 << 12) | (7 << 15) | (7 << 18) | (7 << 21)
                   | (7 << 24) | (7 << 27);
        adc->CR |= ADC_CR_ADEN;
        while (!(adc->ISR & ADC_ISR_ADRDY))
            ;
    }
}

struct gpio_adc
gpio_adc_setup(uint32_t pin)
{
    for (uint32_t i = 0; i < ARRAY_SIZE(adc_pins); i++) {
        if (adc_pins[i].pin == pin) {
            const struct f3_adc_pin *p = &adc_pins[i];
            adc_enable(p->adc);
            gpio_peripheral(pin, GPIO_ANALOG, 0);
            return (struct gpio_adc){ .adc=p->adc, .chan=p->chan };
        }
    }
    shutdown("Not a valid STM32F303 ADC pin");
}

uint32_t
gpio_adc_sample(struct gpio_adc g)
{
    ADC_TypeDef *adc = g.adc;
    if (adc->ISR & ADC_ISR_EOC)
        return 0;
    // SQR1 SQ1[4:0], sequence length = 1.
    adc->SQR1 = ((uint32_t)g.chan << ADC_SQR1_SQ1_Pos);
    adc->ISR = ADC_ISR_EOC;
    adc->CR |= ADC_CR_ADSTART;
    return timer_from_us(10);
}

uint16_t
gpio_adc_read(struct gpio_adc g)
{
    ADC_TypeDef *adc = g.adc;
    return (uint16_t)adc->DR;
}

void
gpio_adc_cancel_sample(struct gpio_adc g)
{
    irqstatus_t flag = irq_save();
    ADC_TypeDef *adc = (ADC_TypeDef *)g.adc;
    if (adc->ISR & ADC_ISR_EOC)
        (void)adc->DR;
    irq_restore(flag);
}
