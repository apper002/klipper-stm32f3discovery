Klipper port for stm32f3discovery with stm32f303vc with some help of AI.

Original:

[![Klipper](docs/img/klipper-logo-small.png)](https://www.klipper3d.org/)

https://www.klipper3d.org/

The Klipper firmware controls 3d-Printers. It combines the power of a
general purpose computer with one or more micro-controllers. See the
[features document](https://www.klipper3d.org/Features.html) for more
information on why you should use the Klipper software.

Start by [installing Klipper software](https://www.klipper3d.org/Installation.html).

Klipper software is Free Software. See the [license](COPYING) or read
the [documentation](https://www.klipper3d.org/Overview.html). We
depend on the generous support from our
[sponsors](https://www.klipper3d.org/Sponsors.html).

> ⚠️ **!! BE AWARE !!**
>
> **Connecting any stuff (whatever you have, yes, also you...) directly without any protection will KILL your board!**
>
> **You have been warned. Use at your own risk!!**

!!BE AWARE: connecting any stuff (whatever you have, yes also you...) directly 
without any protection will KILL your board, You have been warned, use at your own risk!!

Klipper port for stm32f3discovery with stm32f303vc with some help of AI.

8 LEDs now in use, as a boot progress bar plus dedicated runtime indicators:**

| LEDPinMeaning |      |                                                                                                                         |
| ------------- | ---- | ----------------------------------------------------------------------------------------------------------------------- |
| **LD4**       | PE8  | Lit the instant code starts running (before HSE/PLL touched)                                                            |
| **LD3**       | PE9  | Lit once HSE+PLL successfully lock                                                                                      |
| **LD5**       | PE10 | Lit once `usb_init()` completes                                                                                         |
| **LD7**       | PE11 | Lit on the scheduler's very first task — proves every `DECL_INIT` finished and the run loop was reached                 |
| **LD9**       | PE12 | Normal 1Hz heartbeat while alive and healthy                                                                            |
| **LD8**       | PE14 | Takes over from LD9 with the 3-blinks-then-pause pattern if the last reset was `IWDG`                                   |
| **LD6**       | PE15 | Live \~33Hz strobe for as long as the USB IRQ rate looks abnormal                                                       |
| **LD10**      | PE13 | Toggles (flickers) each time `usb_reset()` actually fires — repeated resets are now directly visible, not just inferred |
