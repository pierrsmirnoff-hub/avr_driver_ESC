/*
 * К1946ВМ014 | Стендовая проверка трёхфазного моста | Atmel Studio 7, AVR-GCC
 * Все управляющие выходы активны единицей. Низ X = разрешение X & PD5 & Q.
 * Через 50 мс после сброса начинается зарядка, затем режим 100 Гц, 5 %.
 * До подключения силовой шины проверить выходы и фазировку на стенде.
 */
#ifndef F_CPU
# define F_CPU 8000000UL
#endif
#if F_CPU != 8000000UL && F_CPU != 16000000UL
# error "Use 8 MHz internal RC or 16 MHz external crystal"
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdint.h>

/* Настройки. Значение RC8_CAL индивидуально для каждого МК.
 * Если калибровка 8 МГц известна, определить RC8_CAL в параметрах проекта
 * или добавить здесь #define RC8_CAL с байтом, прочитанным программатором.
 */
#if defined(RC8_CAL) && (F_CPU != 8000000UL || RC8_CAL < 0 || RC8_CAL > 255)
# error "Invalid RC8_CAL or wrong clock"
#endif
#ifndef AB_CODE
# define AB_CODE 5             /* 5 = ABC 101 -> AB, 1 = ABC 001 -> AB */
#endif
#define VREF_MV         2560UL /* Внутренняя опора, заменить измеренным значением */
#define PRE_PULSES      3      /* На каждую фазу, 50 мкс на импульс */
#define BREAK_US        3      /* Пауза при смене ключа, проверить на затворах */
#define DEBOUNCE_MS    20

#define AH _BV(PA7)
#define BH _BV(PA5)
#define CH _BV(PA3)
#define AL _BV(PC2)
#define BL _BV(PC4)
#define CL _BV(PC5)
#define SW2 _BV(PC7)
#define SW3 _BV(PC1)
#define KEYS (SW2 | SW3)
#define LED _BV(PD6)
#define HALL_IRQ (_BV(INT0) | _BV(INT1))
#define PWM_COUNTS (F_CPU / 10000UL)
#define PWM_COMPARE(n) ((uint16_t)((PWM_COUNTS / 20UL) * (n) - 1UL))

#if F_CPU == 8000000UL
# define T2_CLOCK _BV(CS22)                      /* /64  */
# define HALL_CLOCK (_BV(CS22) | _BV(CS21))      /* /256, 32 мкс */
# define HALL_TOP 249                           /* 8 мс */
# define ADC_CLOCK (_BV(ADPS2) | _BV(ADPS1))      /* /64  */
#else
# define T2_CLOCK (_BV(CS22) | _BV(CS20))         /* /128 */
# define HALL_CLOCK (_BV(CS22) | _BV(CS21) | _BV(CS20))
# define HALL_TOP 124                           /* /1024, 8 мс */
# define ADC_CLOCK (_BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0))
#endif

enum { FORCED, HALL, FAULT };
enum { AB, AC, BC, BA, CA, CB, INVALID = 255 };
typedef struct { uint8_t high, low; } Pair;
static const Pair sector[6] = {
    {AH, BL}, {AH, CL}, {BH, CL}, {BH, AL}, {CH, AL}, {CH, BL}
};
/* Индекс = (Hall A << 2) | (Hall B << 1) | Hall C. Датчики 120 эл. град.
 * Обе таблицы служат для стенда. Совпадение с двигателем ещё не проверено.
 *                              000     001 010 011 100 101 110 111       */
#if AB_CODE == 5
static const uint8_t hall_map[8] = {INVALID, CB, BA, CA, AC, AB, BC, INVALID};
#elif AB_CODE == 1
static const uint8_t hall_map[8] = {INVALID, AB, CA, CB, BC, AC, BA, INVALID};
#else
# error "AB_CODE must be 5 or 1"
#endif

static volatile uint8_t mode, step, hall_code;
static uint8_t duty_step;  /* 1 ... 19, умножить на 5 для получения процентов */
static uint8_t led_state;
volatile uint16_t adc1_raw, adc2_raw, bus_mV, control_mV;

static inline void bridge_off(void)
{
    PORTC = KEYS;                   /* Низы запрещены, подтяжки кнопок включены */
    PORTA = 0;
}

/* Вызывается только при запрещённых прерываниях. Оставить общий ключ
 * двух соседних секторов включённым. При AB -> AC верх A не прерывается. */
static inline void drive(uint8_t next)
{
    uint8_t h = sector[next].high;
    uint8_t l = sector[next].low;
    PORTC &= (uint8_t)(KEYS | l);
    PORTA &= h;
    _delay_us(BREAK_US);
    PORTA = h;
    PORTC = (uint8_t)(KEYS | l);
    step = next;
}

static void pwm_start(void)
{
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = PWM_COMPARE(10);       /* 50 % для начального заряда */
    TCCR1B = _BV(WGM13) | _BV(WGM12);
    ICR1 = PWM_COUNTS - 1;
    TCCR1A = _BV(COM1A1) | _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
}

/* У OC1A неинвертирующий Fast PWM. Совпадение соответствует спаду PD5. */
static inline void wait_fall(void)
{
    TIFR = _BV(OCF1A);
    while (!(TIFR & _BV(OCF1A))) { }
}

/* Запись в буфер OCR1A сразу после начала периода, до минимальных 5 мкс.
 * При ожидании в основном цикле прерывания Холла и коммутации разрешены. */
static void pwm_update(uint16_t compare)
{
    for (;;) {
        TIFR = _BV(TOV1);
        while (!(TIFR & _BV(TOV1))) { }
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            if (TCNT1 < PWM_COUNTS / 40u) {
                OCR1A = compare;
                return;
            }
        }
    }
}

static void precharge(void)
{
    static const uint8_t lows[3] = {AL, BL, CL};
    bridge_off();
    _delay_us(BREAK_US);
    pwm_update(PWM_COMPARE(10));
    wait_fall();
    wait_fall();                   /* Установилось 50 %, сейчас PD5 = 0 */
    for (uint8_t p = 0; p < 3; ++p) {
        PORTC = (uint8_t)(KEYS | lows[p]);
        for (uint8_t n = 0; n < PRE_PULSES; ++n) wait_fall();
        PORTC = KEYS;
    }
    /* Ни один верх не включится до снятия разрешений и установки 5 %. */
}

/* Таймер 2 синхронный, частота счёта 125 кГц. Длительности шести тактов
 * в отсчётах = 208+209+208+208+209+208 = 1250, то есть ровно 10 мс. */
static const uint8_t top2[6] = {207, 208, 207, 207, 208, 207};

static void trip(void)
{
    bridge_off();
    GICR = 0;
    TIMSK = 0;
    TCCR2 = 0;
    mode = FAULT;
}

ISR(TIMER2_COMP_vect)
{
    if (mode != FORCED) {
        trip();                    /* Hall: один и тот же верх включён около 8 мс */
        return;
    }
    uint8_t next = (uint8_t)(step + 1);
    if (next == 6) next = 0;
    OCR2 = top2[next];
    drive(next);
}

static inline uint8_t read_hall(void)
{
    uint8_t b = PINB;
    uint8_t d = PIND;
    /* A = PB3 -> бит 2, B = PB2 -> бит 1, C = PD3 -> бит 0. */
    return (uint8_t)(((b >> 1) & 6u) | ((d >> 3) & 1u));
}

static void hall_update(void)
{
    uint8_t code = read_hall();
    uint8_t next = hall_map[code];
    uint8_t changed = (uint8_t)(hall_code ^ code);
    if (next == INVALID ||
        (hall_code != 0 && (changed & (changed - 1u)) != 0)) {
        trip();                    /* 000, 111 или пропуск сектора */
        return;
    }
    if (code == hall_code) return; /* Повторный фронт не продлевает время верха */
    uint8_t new_high = (PORTA != sector[next].high);
    hall_code = code;
    drive(next);
    if (new_high) {
        /* Сторожевой интервал начинается только при смене верхнего ключа.
         * Переход AB -> AC не обнуляет время непрерывного удержания A. */
        TCNT2 = 0;
        TIFR = _BV(OCF2);
    }
}

/* PD2 = A XOR B, PD3 = C. Оба прерывания по обоим фронтам. */
ISR(INT0_vect) { hall_update(); }
ISR(INT1_vect, ISR_ALIASOF(INT0_vect));

/* Вход в режим при запрещённых прерываниях. Заряд при старте и при
 * ручном возврате из ошибки. При обычной смене режимов заряд не повторяем. */
static void enter_mode(uint8_t next_mode, uint8_t charge)
{
    TIMSK = 0;
    GICR = 0;
    TCCR2 = 0;
    bridge_off();
    if (charge) precharge();
    duty_step = 1;
    pwm_update(PWM_COMPARE(1));
    wait_fall();
    wait_fall();
    mode = next_mode;
    hall_code = 0;
    TIFR = _BV(OCF0);
    if (mode == FORCED) {
        TCNT2 = 0;
        OCR2 = top2[0];
        TIFR = _BV(OCF2);
        drive(AB);
        TIMSK = _BV(OCIE2);
        TCCR2 = _BV(WGM21) | T2_CLOCK;
    } else {
        OCR2 = HALL_TOP;
        GIFR = _BV(INTF0) | _BV(INTF1);
        hall_update();             /* Считать текущее положение, не ждать фронт */
        if (mode == HALL) {
            TCCR2 = _BV(WGM21) | HALL_CLOCK;
            TIMSK = _BV(OCIE2);
            GICR = HALL_IRQ;
        }
    }
}

/* Неблокирующее чередование ADC1 и ADC2. Первое измерение после
 * переключения канала/включения опоры отбрасывается. */
#define ADC_REF (_BV(REFS1) | _BV(REFS0))
#define BUS_FS_MV ((VREF_MV * 1051UL + 25UL) / 51UL)
static void adc_service(void)
{
    static uint8_t discard = 1;
    if (ADCSRA & _BV(ADSC)) return;
    uint16_t raw = ADCW;
    if (!discard) {
        if (ADMUX == (ADC_REF | 1)) {
            adc1_raw = raw;
            bus_mV = (uint16_t)((raw * BUS_FS_MV + 512UL) >> 10);
            ADMUX = ADC_REF | 2;
        } else {
            adc2_raw = raw;
            control_mV = (uint16_t)((raw * VREF_MV + 512UL) >> 10);
            ADMUX = ADC_REF | 1;
        }
    }
    discard ^= 1;
    ADCSRA |= _BV(ADSC);
}

typedef struct { uint8_t stable, count; } Button;
static uint8_t pressed(Button *k, uint8_t down)
{
    if (k->stable == down) {
        k->count = 0;
    } else if (++k->count >= DEBOUNCE_MS) {
        k->count = 0;
        k->stable = down;
        return down;
    }
    return 0;
}

static void tick_ms(void)
{
    static Button key2, key3;
    static uint16_t led_ms;
    uint8_t pins = PINC;
    uint8_t change_mode = pressed(&key2, !(pins & SW2));
    uint8_t change_duty = pressed(&key3, !(pins & SW3));
    if (change_mode) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            enter_mode(mode == FORCED ? HALL : FORCED, mode == FAULT);
        }
        led_ms = 0;
    } else if (change_duty && mode != FAULT) {
        if (++duty_step > 19) duty_step = 1;
        pwm_update(PWM_COMPARE(duty_step));
    }
    if (mode == HALL) {
        led_state = LED;
        led_ms = 0;
    } else if (++led_ms >= (mode == FAULT ? 100u : 500u)) {
        led_ms = 0;
        led_state ^= LED;
    }
}

int main(void)
{
    cli();
    TIMSK = 0;
    GICR = 0;
    bridge_off();                 /* Задать уровни до включения выходов */
    PORTD = 0;
    PORTB = 0;
    DDRA = AH | BH | CH;
    DDRC = AL | BL | CL;
    DDRD = _BV(PD5) | LED;
    DDRB = 0;
#ifdef RC8_CAL
    OSCCAL = RC8_CAL;
#endif
    MCUCR = _BV(ISC00) | _BV(ISC10);
    ASSR = 0;                     /* PC7 остаётся кнопкой, T2 синхронный */
    ADMUX = ADC_REF | 1;
    ADCSRA = _BV(ADEN) | ADC_CLOCK | _BV(ADSC);
    _delay_ms(50);                /* Ожидание питания драйверов */
    pwm_start();
    enter_mode(FORCED, 1);
    /* Timer0 CTC, шаг 1 мс. Опрос флага не задерживает коммутацию. */
    TCNT0 = 0;
    OCR0 = (F_CPU / 64000UL) - 1u;
    TIFR = _BV(OCF0);
    TCCR0 = _BV(WGM01) | _BV(CS01) | _BV(CS00);
    sei();
    for (;;) {
        if (TIFR & _BV(OCF0)) {
            TIFR = _BV(OCF0);
            tick_ms();
            adc_service();
        }
        /* Индикацию на том же порту обновляем в паузе PD5. */
        if ((PORTD & LED) != led_state && !(PIND & _BV(PD5)))
            PORTD = led_state;
    }
}
