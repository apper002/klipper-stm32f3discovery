// STM32F303 clock, GPIO, startup and bootloader support for Klipper.
// Target: STM32F303VC / STM32F303xC (Cortex-M4).
// Clock configuration matches the working CubeMX project:
//   HSE BYPASS = 8 MHz
//   PLL = HSE x 6 = 48 MHz
//   SYSCLK = 48 MHz
//   AHB = /1
//   APB1 = /2 = 24 MHz
//   APB2 = /1 = 48 MHz
//   USB = PLL = 48 MHz

#include "autoconf.h"
#include "board/armcm_boot.h"
#include "board/irq.h"
#include "board/misc.h"
#include "command.h"
#include "internal.h"
#include "gpio.h"
#include "sched.h"

#define FREQ_APB1 (CONFIG_CLOCK_FREQ / 2)
#define FREQ_APB2 CONFIG_CLOCK_FREQ

struct cline
lookup_clock_line(uint32_t periph_base)
{
    // STM32F3 has AHB1 (DMA/CRC), AHB2 (GPIO), and AHB3 (ADC).
    if (periph_base >= AHB3PERIPH_BASE) {
        uint32_t bit = (periph_base == ADC1_BASE || periph_base == ADC2_BASE)
            ? RCC_AHBENR_ADC12EN : RCC_AHBENR_ADC34EN;
        return (struct cline){.en=&RCC->AHBENR, .rst=&RCC->AHBRSTR, .bit=bit};
    }
    if (periph_base >= AHB2PERIPH_BASE) {
        uint32_t port = (periph_base - GPIOA_BASE) / 0x400;
        return (struct cline){.en=&RCC->AHBENR, .rst=&RCC->AHBRSTR,
                              .bit=1u << (17 + port)};
    }
    if (periph_base >= AHB1PERIPH_BASE) {
        uint32_t bit = 1u << ((periph_base - AHB1PERIPH_BASE) / 0x400);
        return (struct cline){.en=&RCC->AHBENR, .rst=&RCC->AHBRSTR, .bit=bit};
    }
    if (periph_base >= APB2PERIPH_BASE) {
        uint32_t bit = 1u << ((periph_base - APB2PERIPH_BASE) / 0x400);
        return (struct cline){.en=&RCC->APB2ENR, .rst=&RCC->APB2RSTR, .bit=bit};
    }
    uint32_t bit = 1u << ((periph_base - APB1PERIPH_BASE) / 0x400);
    return (struct cline){.en=&RCC->APB1ENR, .rst=&RCC->APB1RSTR, .bit=bit};
}

uint32_t
get_pclock_frequency(uint32_t periph_base)
{
    // CubeMX configuration: APB1 = 24 MHz, APB2 = 48 MHz.
    if (periph_base >= APB2PERIPH_BASE)
        return FREQ_APB2;
    return FREQ_APB1;
}

void
gpio_clock_enable(GPIO_TypeDef *regs)
{
    uint32_t base = (uint32_t)regs;
    if (base >= GPIOA_BASE && base <= GPIOF_BASE) {
        uint32_t port = (base - GPIOA_BASE) / 0x400;
        RCC->AHBENR |= 1u << (17 + port);
    } else {
        uint32_t rcc_pos = (base - GPIOA_BASE) / 0x400;
        RCC->AHBENR |= 1u << rcc_pos;
    }
    RCC->AHBENR;
}

#if !CONFIG_STM32_CLOCK_REF_INTERNAL
DECL_CONSTANT_STR("RESERVE_PINS_crystal", "PF0,PF1");
#endif

// STM32F3Discovery has 8 user LEDs (LD3-LD10) arranged in a compass
// ring on PE8-PE15, all active-high. Confirmed mapping (UM1570):
//   LD3=PE9(N,red)   LD4=PE8(NW,blue)  LD5=PE10(NE,orange) LD6=PE15(W,green)
//   LD7=PE11(E,green) LD8=PE14(SW,orange) LD9=PE12(SE,blue) LD10=PE13(S,red)
//
// All 8 are pressed into service as a boot-progress bar plus dedicated
// runtime diagnostics, so a hang/reset can be visually placed without a
// debugger - which has been unreliable all session:
//   LD4  - lit the instant clock_setup() starts (proves code is running
//          at all, before HSE/PLL are even touched)
//   LD3  - lit once HSE+PLL successfully lock, at the end of
//          clock_setup()
//   LD5  - lit at the end of usb_init() (set in usbfs.c)
//   LD7  - lit on the first task the scheduler ever runs (proves every
//          DECL_INIT completed and sched_main()'s run loop was reached)
//   LD9  - normal 1Hz heartbeat while the scheduler is alive and healthy
//   LD8  - takes over LD9's slot with a 3-quick-blinks-then-pause
//          pattern if the *previous* reset was caused by IWDG firing
//   LD6  - fast ~33Hz strobe, live, for as long as the USB IRQ rate
//          looks abnormal (see usb_irq_watch_task)
//   LD10 - brief pulse each time usb_reset() actually runs (set in
//          usbfs.c) - lets repeated/unexpected bus resets be seen
//          directly rather than inferred
static struct gpio_out ld3, ld4, ld5, ld6, ld7, ld8, ld9, ld10;
static uint32_t ld9_next;
static uint8_t ld_was_iwdg_reset, ld_pattern_step;

void
ld_boot_progress_init(void)
{
    uint32_t csr = RCC->CSR;
    ld_was_iwdg_reset = !!(csr & RCC_CSR_IWDGRSTF);
    RCC->CSR |= RCC_CSR_RMVF; // clear reset-cause flags for next boot

    ld3 = gpio_out_setup(GPIO('E', 9), 0);
    ld4 = gpio_out_setup(GPIO('E', 8), 0);
    ld5 = gpio_out_setup(GPIO('E', 10), 0);
    ld6 = gpio_out_setup(GPIO('E', 15), 0);
    ld7 = gpio_out_setup(GPIO('E', 11), 0);
    ld8 = gpio_out_setup(GPIO('E', 14), 0);
    ld9 = gpio_out_setup(GPIO('E', 12), 0);
    ld10 = gpio_out_setup(GPIO('E', 13), 0);
    ld9_next = timer_read_time() + timer_from_us(500000);
}
DECL_INIT(ld_boot_progress_init);

void
ld9_heartbeat_task(void)
{
    uint32_t now = timer_read_time();
    if (timer_is_before(now, ld9_next))
        return;

    if (!ld_was_iwdg_reset) {
        gpio_out_toggle(ld9);
        ld9_next += timer_from_us(500000);
        return;
    }

    // 6-step pattern on LD8: on,off,on,off,on,off(long) - 3 quick
    // blinks then a long pause, repeating.
    gpio_out_toggle(ld8);
    uint32_t interval = (ld_pattern_step == 5) ? 1000000 : 100000;
    ld9_next += timer_from_us(interval);
    ld_pattern_step = (ld_pattern_step + 1) % 6;
}
DECL_TASK(ld9_heartbeat_task);

// LD7: lit once on the very first task invocation, proving the
// scheduler's run loop was actually reached after every DECL_INIT.
static uint8_t ld7_scheduler_reached;

void
ld7_scheduler_marker_task(void)
{
    if (ld7_scheduler_reached)
        return;
    gpio_out_write(ld7, 1);
    ld7_scheduler_reached = 1;
}
DECL_TASK(ld7_scheduler_marker_task);

// Live USB IRQ-rate diagnostic on LD6: samples usb_get_irq_count()
// every ~100ms and strobes LD6 in real time if the rate looks
// abnormal (a genuine CDC ACM session should never need anywhere near
// this many USB interrupts/sec). This has to be observed live - a
// watchdog reset wipes the counter along with everything else in RAM,
// so checking it after the fact doesn't work.
uint32_t usb_get_irq_count(void);
#define USB_IRQ_STORM_THRESHOLD 500 // interrupts per 100ms sample

static uint32_t usb_irq_sample_next, usb_irq_last_count;
static uint8_t usb_irq_storm_active;

void
usb_irq_watch_task(void)
{
    uint32_t now = timer_read_time();
    if (timer_is_before(now, usb_irq_sample_next))
        goto check_strobe;

    uint32_t count = usb_get_irq_count();
    uint32_t delta = count - usb_irq_last_count;
    usb_irq_last_count = count;
    usb_irq_storm_active = (delta > USB_IRQ_STORM_THRESHOLD);
    usb_irq_sample_next += timer_from_us(100000);

check_strobe:
    if (!usb_irq_storm_active) {
        gpio_out_write(ld6, 0);
        return;
    }
    static uint32_t strobe_next;
    if (timer_is_before(now, strobe_next))
        return;
    gpio_out_toggle(ld6);
    strobe_next = now + timer_from_us(30000); // ~33 Hz strobe
}
DECL_TASK(usb_irq_watch_task);

// LD5: lit at the end of usb_init() in usbfs.c.
void
ld5_mark_usb_init_done(void)
{
    gpio_out_write(ld5, 1);
}

// LD10: toggled each time usb_reset() actually runs, set from usbfs.c.
// Toggling (not just turning on) means repeated/unexpected resets show
// up as visible flicker, not just a one-time latch after the first.
void
ld10_pulse_usb_reset(void)
{
    gpio_out_toggle(ld10);
}

// Working CubeMX clock:
//   8 MHz HSE BYPASS -> PLL x6 -> 48 MHz SYSCLK
//   APB1 = 24 MHz, APB2 = 48 MHz
//   USBPRE = 1, so USB clock = PLL / 1 = 48 MHz.
static void
clock_setup(void)
{
    // LD4 (PE8): lit the instant execution reaches here, before HSE or
    // PLL are touched - proves the CPU is running at all. GPIOE's AHB
    // clock doesn't depend on HSE/PLL (still running off the default
    // HSI clock at this point), so this is safe to do this early.
    // Self-contained (not using the shared ld4 global, which isn't set
    // up until DECL_INIT runs, well after clock_setup() returns).
    gpio_out_setup(GPIO('E', 8), 1);

    // Klipper's scheduler executes WFI (sleep) whenever idle - which is
    // often, by design. STM32's SWD debug port loses its clock during
    // Sleep/Stop/Standby unless explicitly told to stay alive, which is
    // why a debugger can attach fine right at reset but then lose sync
    // as soon as the firmware starts idling normally. This has nothing
    // to do with USB - it's purely a debug-visibility fix.
    DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP | DBGMCU_CR_DBG_STOP
                  | DBGMCU_CR_DBG_STANDBY;

    uint32_t cfgr = 0;

    // The known-good board configuration uses the external 8 MHz HSE
    // supplied in bypass mode. Set BYPASS before enabling HSE.
    RCC->CR |= RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY))
        ;

    // HSE / 1 -> PLL x6 = 48 MHz.
    cfgr |= RCC_CFGR_PLLSRC_HSE_PREDIV;
    cfgr |= (6 - 2) << RCC_CFGR_PLLMUL_Pos;

    // AHB = 48 MHz, APB1 = 24 MHz, APB2 = 48 MHz.
    cfgr |= RCC_CFGR_PPRE1_DIV2;
    cfgr |= RCC_CFGR_PPRE2_DIV1;

    // 48 MHz PLL is used directly for the USB 48 MHz clock.
    cfgr |= RCC_CFGR_USBPRE;

    RCC->CFGR = cfgr;

    // STM32F303 at 48 MHz uses one Flash wait state.
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_1;

    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY))
        ;

    RCC->CFGR = cfgr | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL)
        ;

    // LD3 (PE9): lit once HSE+PLL have successfully locked and SYSCLK
    // has switched over - proves the clock tree came up correctly.
    gpio_out_setup(GPIO('E', 9), 1);
}

// Jump to the STM32F303 system-memory USB DFU bootloader.
static void
jump_system_dfu(void)
{
    typedef void (*entry_fn)(void);
    const uint32_t addr = 0x1fffd800;
    uint32_t sp = *(uint32_t *)addr;
    uint32_t pc = *(uint32_t *)(addr + 4);

    irq_disable();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    RCC->CR = 0x00000083;      // HSI on, HSE/PLL off
    RCC->CFGR = 0;
    RCC->CIR = 0;
    SCB->VTOR = addr;
    __set_MSP(sp);
    ((entry_fn)pc)();
    for (;;)
        ;
}

void
bootloader_request(void)
{
    // F303 ROM bootloader supports USB DFU. Boot0 must be configured so
    // that the system-memory bootloader is reachable on the board.
    jump_system_dfu();
}

// armcm_boot.c calls this after ResetHandler.
void
armcm_main(void)
{
    SystemInit();
    SCB->VTOR = (uint32_t)VectorTable;

    // Reset peripheral clocks. This also prevents a bootloader from leaving
    // an enabled peripheral in an unexpected state.
    RCC->AHBENR = 0x00010000;  // SRAM interface; GPIO clocks start disabled.
    RCC->APB1ENR = 0;
    RCC->APB2ENR = 0;

    clock_setup();
    sched_main();
}
