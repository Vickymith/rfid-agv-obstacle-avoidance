/*
 * RFID-Based AGV with Obstacle Avoidance - ATmega32 firmware (Embedded C, avr-gcc)
 *
 * Clock : external 16 MHz crystal
 * UART  : 9600 8N1, RX interrupt, EM-18 TX -> PD0 (RXD)
 * HC-SR04: TRIG -> PD4, ECHO -> PD6 (ICP1, Timer1 input capture)
 * L293D : IN1..IN4 -> PB0, PB1, PB2, PB4
 *         ENA -> PB3 (OC0, Timer0 fast PWM), ENB -> PD7 (OC2, Timer2 fast PWM)
 *
 * Behaviour (same as the original Arduino sketch):
 *   - Drives forward, stops if an obstacle is closer than OBSTACLE_CM.
 *   - RFID tags give commands: LEFT / RIGHT (timed turn, then forward),
 *     WAIT / STOP (halt until restarted).
 *
 * Build : avr-gcc -mmcu=atmega32 -DF_CPU=16000000UL -Os -Wall -o agv.elf main.c
 *         avr-objcopy -O ihex agv.elf agv.hex
 * NOTE  : set the fuses for an external 16 MHz crystal before flashing
 *         (check with a fuse calculator; wrong fuses can lock the chip).
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <string.h>
#include <stdint.h>

/* ---------- Pin map ---------- */
#define TRIG_PIN        PD4
#define ECHO_PIN        PD6            /* ICP1 */
#define MOTOR_MASK      ((1 << PB0) | (1 << PB1) | (1 << PB2) | (1 << PB4))

/* ---------- Tunables ---------- */
#define OBSTACLE_CM     30
#define PWM_SPEED       200            /* 0..255 duty for both motors */
#define LOOP_MS         60             /* HC-SR04 needs >= 60 ms between pings */
#define TURN_TICKS      15             /* turn length = TURN_TICKS * LOOP_MS */
#define USE_START_BUTTON 0             /* 1: wait for button on PC0 (to GND) */

/* ---------- Commands ---------- */
enum { CMD_NONE = -1, CMD_STOP = 0, CMD_LEFT = 1, CMD_RIGHT = 2, CMD_WAIT = 3 };

typedef struct {
    const char *id;
    int8_t      cmd;
} tag_entry_t;

/* Replace with the IDs of your own tags */
static const tag_entry_t TAGS[] = {
    { "55007FBF8E1B", CMD_LEFT  },
    { "55007FAC9E18", CMD_LEFT  },
    { "55007C13B08A", CMD_RIGHT },
    { "55007B6481CB", CMD_RIGHT },
    { "55007EED7EB8", CMD_WAIT  },
    { "55007E867CD1", CMD_STOP  },
};
#define NUM_TAGS (sizeof(TAGS) / sizeof(TAGS[0]))

/* ---------- UART receive (interrupt driven) ---------- */
static volatile char    rx_buf[13];
static volatile uint8_t rx_idx;
static volatile uint8_t tag_ready;

ISR(USART_RXC_vect)
{
    char c = UDR;
    if (tag_ready) return;                 /* previous tag not consumed yet */
    rx_buf[rx_idx++] = c;
    if (rx_idx == 12) {
        rx_buf[12] = '\0';
        rx_idx = 0;
        tag_ready = 1;
    }
}

static void uart_init(void)
{
    UBRRH = 0;
    UBRRL = (F_CPU / 16 / 9600) - 1;       /* 103 for 16 MHz */
    UCSRB = (1 << RXEN) | (1 << RXCIE);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);   /* 8N1 */
}

/* ---------- Motors ---------- */
static void pwm_init(void)
{
    DDRB |= (1 << PB3);                    /* OC0 */
    DDRD |= (1 << PD7);                    /* OC2 */
    TCCR0 = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | (1 << CS01);
    TCCR2 = (1 << WGM20) | (1 << WGM21) | (1 << COM21) | (1 << CS21);
    OCR0 = PWM_SPEED;
    OCR2 = PWM_SPEED;
}

static void motors_set(uint8_t pattern)
{
    PORTB = (PORTB & ~MOTOR_MASK) | (pattern & MOTOR_MASK);
}

static void motors_stop(void)    { motors_set(0); }
static void motors_forward(void) { motors_set((1 << PB0) | (1 << PB2)); }   /* IN1, IN3 */
static void motors_left(void)    { motors_set((1 << PB0) | (1 << PB4)); }   /* IN1, IN4 */
static void motors_right(void)   { motors_set((1 << PB1) | (1 << PB2)); }   /* IN2, IN3 */

/* ---------- HC-SR04 (Timer1 input capture, 0.5 us per tick) ---------- */
static void ultrasonic_init(void)
{
    DDRD |= (1 << TRIG_PIN);
    DDRD &= ~(1 << ECHO_PIN);
    TCCR1A = 0;
    TCCR1B = (1 << CS11);                  /* clk/8 = 2 MHz */
}

/* Returns distance in cm, or 0xFFFF if no echo (nothing in range). */
static uint16_t ultrasonic_cm(void)
{
    uint16_t start, t1, t2;

    PORTD |= (1 << TRIG_PIN);
    _delay_us(10);
    PORTD &= ~(1 << TRIG_PIN);

    TCCR1B |= (1 << ICES1);                /* capture rising edge */
    TIFR = (1 << ICF1);
    start = TCNT1;
    while (!(TIFR & (1 << ICF1))) {
        if ((uint16_t)(TCNT1 - start) > 40000) return 0xFFFF;   /* 20 ms */
    }
    t1 = ICR1;

    TCCR1B &= ~(1 << ICES1);               /* capture falling edge */
    TIFR = (1 << ICF1);
    start = TCNT1;
    while (!(TIFR & (1 << ICF1))) {
        if ((uint16_t)(TCNT1 - start) > 50000) return 0xFFFF;   /* ~25 ms */
    }
    t2 = ICR1;

    return (uint16_t)(t2 - t1) / 116;      /* 58 us per cm = 116 ticks */
}

/* ---------- Main ---------- */
int main(void)
{
    int8_t  cmd   = CMD_NONE;
    uint8_t timer = 0;
    uint8_t running = !USE_START_BUTTON;
    char    tag[13];

    DDRB |= MOTOR_MASK;
    motors_stop();
#if USE_START_BUTTON
    DDRC &= ~(1 << PC0);
    PORTC |= (1 << PC0);                   /* pull-up, button to GND */
#endif

    pwm_init();
    ultrasonic_init();
    uart_init();
    sei();

    if (running) motors_forward();

    for (;;) {
#if USE_START_BUTTON
        if (!(PINC & (1 << PC0))) {        /* pressed */
            running = 1;
            cmd = CMD_NONE;
            timer = 0;
            motors_forward();
        }
#endif
        if (!running) { _delay_ms(LOOP_MS); continue; }

        uint16_t dist = ultrasonic_cm();

        if (dist < OBSTACLE_CM) {          /* safety first: ignore RFID, stay stopped */
            motors_stop();
            _delay_ms(LOOP_MS);
            continue;
        }

        if (tag_ready) {
            cli();
            memcpy(tag, (const void *)rx_buf, 13);
            tag_ready = 0;
            sei();

            for (uint8_t i = 0; i < NUM_TAGS; i++) {
                if (strcmp(tag, TAGS[i].id) == 0) {
                    cmd = TAGS[i].cmd;
                    switch (cmd) {
                    case CMD_LEFT:  motors_left();  timer = TURN_TICKS; break;
                    case CMD_RIGHT: motors_right(); timer = TURN_TICKS; break;
                    default:        motors_stop();  break;   /* WAIT / STOP */
                    }
                    break;
                }
            }
        }

        if (timer > 0) {
            timer--;
        } else if (cmd != CMD_STOP && cmd != CMD_WAIT) {
            motors_forward();
            cmd = CMD_NONE;
        }

        _delay_ms(LOOP_MS);
    }
}
