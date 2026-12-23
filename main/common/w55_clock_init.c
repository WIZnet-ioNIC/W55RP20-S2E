/*
    Copyright (c) 2020 Raspberry Pi (Trading) Ltd.

    SPDX-License-Identifier: BSD-3-Clause
*/

/*
    Clock initialisation of every image (Boot, App, App_linker, SPI_Mode_Master).

    The body is the Pico SDK 2.2.0 implementation
    (src/rp2_common/pico_runtime_init/runtime_init_clocks.c, BSD-3-Clause,
    notice above) plus the watchdog guard that
    patches/001_pico-sdk_watchdog.patch used to add to the SDK source. The
    patch file is not needed, the SDK is used as installed (modified or not):
    - PICO_RUNTIME_NO_INIT_CLOCKS=1 removes the SDK's own runtime_init_clocks()
     (all of the SDK file, also a local modification of it), so this is the
     only definition. A target that does not link this file fails to link
     instead of silently using the SDK version.
    - The SDK still registers runtime_init_clocks() at PICO_RUNTIME_INIT_CLOCKS
     (runtime_init.c), so it runs once, before main(), at the same point of
     the start-up sequence as before. It cannot be called from main(): the
     SDK takes the peripherals out of reset right after this step, which
     needs the clocks.
    - The XOSC start-up delay of 64 ms (the other half of the patch,
     PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64, a global compile definition) is
     set by start_xosc() below, not by the SDK's xosc_init(): the SDK's xosc.c
     (modified or not) cannot change it.
    - The SDK version is checked below, at compile time.
*/

// First, so that another SDK version stops here and not at a missing header.
// The body below is the SDK 2.2.0 implementation: another SDK version needs a new copy of it.
#include "pico/version.h"
#if (PICO_SDK_VERSION_MAJOR != 2) || (PICO_SDK_VERSION_MINOR != 2) || (PICO_SDK_VERSION_REVISION != 0)
#error "Pico SDK 2.2.0 is required: runtime_init_clocks() below is the SDK 2.2.0 implementation"
#endif
// Also not a pre-release of 2.2.0 ("2.2.0-<id>"), which has the same numbers
_Static_assert(sizeof(PICO_SDK_VERSION_STRING) == sizeof("2.2.0"), "Pico SDK 2.2.0 (release) is required");

#include "pico/runtime_init.h"

#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "hardware/ticks.h"
#include "hardware/timer.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "hardware/xosc.h"
#if PICO_RP2040
#include "hardware/regs/rtc.h"
#endif

#if !PICO_RUNTIME_NO_INIT_CLOCKS
#error "PICO_RUNTIME_NO_INIT_CLOCKS must be 1: the SDK copy of runtime_init_clocks() must not be built"
#endif

#if PICO_RUNTIME_SKIP_INIT_CLOCKS
#error "PICO_RUNTIME_SKIP_INIT_CLOCKS must be 0: runtime_init_clocks() must stay registered"
#endif

#if PICO_XOSC_STARTUP_DELAY_MULTIPLIER != 64
#error "PICO_XOSC_STARTUP_DELAY_MULTIPLIER must be 64 (former patches/001_pico-sdk_watchdog.patch)"
#endif

// Watchdog period that guards the clock set-up below (former patch value)
#define CLOCK_INIT_WATCHDOG_MS  500

#if XOSC_HZ < (1 * MHZ) || XOSC_HZ > (50 * MHZ)
#error "XOSC_HZ must be in the range 1,000,000-50,000,000 i.e. 1-50MHz XOSC frequency"
#endif

// XOSC start-up delay in units of 256 XOSC cycles: 1 ms times the multiplier (former patches/001: 64)
#define XOSC_STARTUP_DELAY  ((((XOSC_HZ / KHZ) + 128) / 256) * PICO_XOSC_STARTUP_DELAY_MULTIPLIER)

// The DELAY field in xosc_hw->startup is 14 bits wide
#if XOSC_STARTUP_DELAY >= (1 << 13)
#error "PICO_XOSC_STARTUP_DELAY_MULTIPLIER is too large: XOSC STARTUP.DELAY must be < 8192"
#endif

#if PICO_RP2040
// The RTC clock frequency is 48MHz divided by power of 2 (to ensure an integer
// division ratio will be used in the clocks block).  A divisor of 1024 generates
// an RTC clock tick of 46875Hz.  This frequency is relatively close to the
// customary 32 or 32.768kHz 'slow clock' crystals and provides good timing resolution.
#define RTC_CLOCK_FREQ_HZ       (USB_CLK_HZ / 1024)
#endif

static void start_all_ticks(void) {
    uint32_t cycles = clock_get_hz(clk_ref) / MHZ;
    // Note RP2040 has a single tick generator in the watchdog which serves
    // watchdog, system timer and M0+ SysTick; The tick generator is clocked from clk_ref
    // but is now adapted by the hardware_ticks library for compatibility with RP2350
    // npte: hardware_ticks library now provides an adapter for RP2040

    for (int i = 0; i < (int)TICK_COUNT; ++i) {
        tick_start((tick_gen_num_t)i, cycles);
    }
}

/*
    The SDK 2.2.0 xosc_init() (src/rp2_common/hardware_xosc/xosc.c) with the
    delay above. runtime_init_clocks() is the only caller of xosc_init() in the
    SDK, so the SDK copy is no longer linked.
*/
static void start_xosc(void) {
    // Assumes 1-15 MHz input, checked above.
    xosc_hw->ctrl = XOSC_CTRL_FREQ_RANGE_VALUE_1_15MHZ;

    // Set xosc startup delay
    xosc_hw->startup = XOSC_STARTUP_DELAY;

    // Set the enable bit now that we have set freq range and startup delay
    hw_set_bits(&xosc_hw->ctrl, XOSC_CTRL_ENABLE_VALUE_ENABLE << XOSC_CTRL_ENABLE_LSB);

    // Wait for XOSC to be stable
    while (!(xosc_hw->status & XOSC_STATUS_STABLE_BITS)) {
        tight_loop_contents();
    }
}

void runtime_init_clocks(void) {
    // Note: These need setting *before* the ticks are started
    if (running_on_fpga()) {
        for (uint i = 0; i < CLK_COUNT; i++) {
            clock_set_reported_hz(i, FPGA_CLK_SYS_HZ);
        }
        // clk_ref is 12MHz in both RP2040 and RP2350 FPGA
        clock_set_reported_hz(clk_ref, FPGA_CLK_REF_HZ);
        // RP2040 has an extra clock, the rtc
#if HAS_RP2040_RTC
        clock_set_reported_hz(clk_rtc, RTC_CLOCK_FREQ_HZ);
#endif
    } else {
        // Disable resus that may be enabled from previous software
        clocks_hw->resus.ctrl = 0;

        // Former patches/001, kept as it was: guard the clock set-up with a
        // short watchdog so that a hang (e.g. a slow-starting crystal) resets
        // the chip. It counts only while the watchdog tick is running.
        // The watchdog_reboot() below does not reboot the chip:
        // watchdog_enable() disables the watchdog first and reloads it with
        // CLOCK_INIT_WATCHDOG_MS, so the 1 ms request is cancelled at once.
        // Measured on the board: a soft reset with REASON 0 leaves it at 0.
        if (!watchdog_caused_reboot()) {
            watchdog_reboot(0, 0, 1);
        }
        watchdog_enable(CLOCK_INIT_WATCHDOG_MS, 1);

        // Enable the xosc (former patches/001: 64 ms start-up delay)
        start_xosc();

        // Before we touch PLLs, switch sys and ref cleanly away from their aux sources.
        hw_clear_bits(&clocks_hw->clk[clk_sys].ctrl, CLOCKS_CLK_SYS_CTRL_SRC_BITS);
        while (clocks_hw->clk[clk_sys].selected != 0x1) {
            tight_loop_contents();
        }
        hw_clear_bits(&clocks_hw->clk[clk_ref].ctrl, CLOCKS_CLK_REF_CTRL_SRC_BITS);
        while (clocks_hw->clk[clk_ref].selected != 0x1) {
            tight_loop_contents();
        }

        /// \tag::pll_init[]
        pll_init(pll_sys, PLL_SYS_REFDIV, PLL_SYS_VCO_FREQ_HZ, PLL_SYS_POSTDIV1, PLL_SYS_POSTDIV2);
        pll_init(pll_usb, PLL_USB_REFDIV, PLL_USB_VCO_FREQ_HZ, PLL_USB_POSTDIV1, PLL_USB_POSTDIV2);
        /// \end::pll_init[]

        // Configure clocks

        // RP2040 CLK_REF = XOSC (usually) 12MHz / 1 = 12MHz
        // RP2350 CLK_REF = XOSC (XOSC_MHZ) / N (1,2,4) = 12MHz

        // clk_ref aux select is 0 because:
        //
        // - RP2040: no aux mux on clk_ref, so this field is don't-care.
        //
        // - RP2350: there is an aux mux, but we are selecting one of the
        //   non-aux inputs to the glitchless mux, so the aux select doesn't
        //   matter. The value of 0 here happens to be the sys PLL.

        clock_configure_undivided(clk_ref,
                                  CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC,
                                  0,
                                  XOSC_HZ);

        // This must be done after we've configured CLK_REF to XOSC due to the need to time a delay
#if SYS_CLK_VREG_VOLTAGE_AUTO_ADJUST && defined(SYS_CLK_VREG_VOLTAGE_MIN)
        if (vreg_get_voltage() < SYS_CLK_VREG_VOLTAGE_MIN) {
            vreg_set_voltage(SYS_CLK_VREG_VOLTAGE_MIN);
            // wait for voltage to settle; must use CPU cycles as TIMER is not yet clocked correctly
            busy_wait_at_least_cycles((uint32_t)((SYS_CLK_VREG_VOLTAGE_AUTO_ADJUST_DELAY_US * (uint64_t)XOSC_HZ) / 1000000));
        }
#endif

        /// \tag::configure_clk_sys[]
        // CLK SYS = PLL SYS (usually) 125MHz / 1 = 125MHz
        clock_configure_undivided(clk_sys,
                                  CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                                  CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
                                  SYS_CLK_HZ);
        /// \end::configure_clk_sys[]

        // CLK USB = PLL USB 48MHz / 1 = 48MHz
        clock_configure_undivided(clk_usb,
                                  0, // No GLMUX
                                  CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                  USB_CLK_HZ);

        // CLK ADC = PLL USB 48MHZ / 1 = 48MHz
        clock_configure_undivided(clk_adc,
                                  0, // No GLMUX
                                  CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                  USB_CLK_HZ);

#if HAS_RP2040_RTC
        // CLK RTC = PLL USB 48MHz / 1024 = 46875Hz
#if (USB_CLK_HZ % RTC_CLOCK_FREQ_HZ == 0)
        // this doesn't pull in 64 bit arithmetic
        clock_configure_int_divider(clk_rtc,
                                    0, // No GLMUX
                                    CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                                    USB_CLK_HZ,
                                    USB_CLK_HZ / RTC_CLOCK_FREQ_HZ);

#else
        clock_configure(clk_rtc,
                        0, // No GLMUX
                        CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
                        USB_CLK_HZ,
                        RTC_CLOCK_FREQ_HZ);

#endif
#endif

        // CLK PERI = clk_sys. Used as reference clock for UART and SPI serial.
        clock_configure_undivided(clk_peri,
                                  0,
                                  CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS,
                                  SYS_CLK_HZ);

#if HAS_HSTX
        // CLK_HSTX = clk_sys. Transmit bit clock for the HSTX peripheral.
        clock_configure_undivided(clk_hstx,
                                  0,
                                  CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLK_SYS,
                                  SYS_CLK_HZ);
#endif

        // Former patches/001: the clocks are up, stop the guard watchdog.
        // Boot and App arm their own watchdog later. The watchdog
        // hand-over branch that exists only in this PC's modified SDK copy
        // is intentionally not reproduced.
        watchdog_update();
        watchdog_disable();
    }

    // Finally, all clocks are configured so start the ticks
    // The ticks use clk_ref so now that is configured we can start them
    start_all_ticks();
}
