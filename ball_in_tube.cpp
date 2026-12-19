// Lueftertest: PWM-Steuerung ueber 2N7000 + Drehzahlmessung ueber Tacho
//
// Verdrahtung:
//   GP16 --[100 R]-- Gate 2N7000 (100k Gate->GND), Drain -> Luefter Pin 4 (PWM), Source -> GND
//   GP17 -- Luefter Pin 3 (Tacho), 10k Pull-up nach 3V3 (Pin 36)
//
// Bedienung im seriellen Monitor (Zeichen senden):
//   0..9  -> 0 %..90 %     f -> 100 %     + / - -> +/- 5 %

#include <cstdio>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

constexpr uint FAN_PWM_PIN  = 16;
constexpr uint FAN_TACH_PIN = 17;
constexpr uint32_t PWM_FREQ_HZ = 25000;          // Intel-Spec fuer 4-Pin-Luefter
constexpr uint32_t TACH_MIN_INTERVAL_US = 2000;  // Stoerimpulse ausfiltern (Luefter < 15000 U/min)

static uint slice;
static uint channel;
static uint16_t wrap;

// --- Tacho: Impulse per Interrupt zaehlen ---------------------------------
static volatile uint32_t tach_pulses = 0;
static volatile uint64_t last_pulse_us = 0;

void tach_irq(uint gpio, uint32_t events) {
    uint64_t now = time_us_64();
    if (now - last_pulse_us >= TACH_MIN_INTERVAL_US) {
        ++tach_pulses;
        last_pulse_us = now;
    }
}

// --- PWM ------------------------------------------------------------------
void fan_init() {
    gpio_set_function(FAN_PWM_PIN, GPIO_FUNC_PWM);
    slice   = pwm_gpio_to_slice_num(FAN_PWM_PIN);
    channel = pwm_gpio_to_channel(FAN_PWM_PIN);

    // Teiler 1: 150 MHz / 25 kHz = 6000 Takte pro Periode -> wrap = 5999
    wrap = static_cast<uint16_t>(clock_get_hz(clk_sys) / PWM_FREQ_HZ - 1);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, 1.0f);
    pwm_config_set_wrap(&cfg, wrap);
    // Der 2N7000 invertiert (GPIO high -> Luefter-PWM low), daher Ausgang invertieren
    pwm_config_set_output_polarity(&cfg, channel == PWM_CHAN_A, channel == PWM_CHAN_B);
    pwm_init(slice, &cfg, true);
}

void fan_set_percent(int percent) {
    if (percent < 0)   percent = 0;
    if (percent > 100) percent = 100;
    uint32_t level = (static_cast<uint32_t>(wrap) + 1) * percent / 100;
    pwm_set_chan_level(slice, channel, static_cast<uint16_t>(level));
}

int main() {
    // Luefter zuerst einstellen: bis dahin laeuft er auf 100 % (Gate per Pull-down aus)
    fan_init();
    int duty = 30;
    fan_set_percent(duty);

    stdio_init_all();
    sleep_ms(3000);   // Zeit, um den seriellen Monitor zu oeffnen

    gpio_init(FAN_TACH_PIN);
    gpio_set_dir(FAN_TACH_PIN, GPIO_IN);   // externer 10k Pull-up nach 3V3
    gpio_set_irq_enabled_with_callback(FAN_TACH_PIN, GPIO_IRQ_EDGE_FALL, true, &tach_irq);

    printf("Lueftertest: PWM %lu Hz, wrap %u\n",
           static_cast<unsigned long>(PWM_FREQ_HZ), wrap);
    printf("Tasten: 0..9 = 0..90 %%, f = 100 %%, +/- = +/-5 %%\n");

    absolute_time_t window_start = get_absolute_time();

    while (true) {
        // Eingabe vom seriellen Monitor (nicht blockierend)
        int c = getchar_timeout_us(0);
        if (c != PICO_ERROR_TIMEOUT) {
            if (c >= '0' && c <= '9') duty = (c - '0') * 10;
            else if (c == 'f')        duty = 100;
            else if (c == '+')        duty += 5;
            else if (c == '-')        duty -= 5;
            if (duty < 0)   duty = 0;
            if (duty > 100) duty = 100;
            fan_set_percent(duty);
            printf("-> PWM %d %%\n", duty);
        }

        // Alle 1 s Drehzahl ausgeben (2 Impulse pro Umdrehung)
        int64_t dt_us = absolute_time_diff_us(window_start, get_absolute_time());
        if (dt_us >= 1000000) {
            uint32_t pulses = tach_pulses;
            tach_pulses = 0;
            window_start = get_absolute_time();
            double rpm = pulses / 2.0 * 60.0e6 / static_cast<double>(dt_us);
            printf("PWM %3d %%   %5.0f U/min\n", duty, rpm);
        }

        sleep_ms(10);
    }
}