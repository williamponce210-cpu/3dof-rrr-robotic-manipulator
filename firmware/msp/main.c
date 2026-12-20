#include <msp430.h>

// Pines de control del puente H, PWM y encoder
#define IN1      BIT0  // P1.0
#define IN2      BIT7  // P1.7
#define PWM_OUT  BIT6  // P1.6 (TA0.1)
#define ENC_A    BIT3  // P1.3

// Etapas de la prueba de velocidad y cambio de giro
enum {
    FASE_50_RPM = 0,
    FASE_ESPERA_1,
    FASE_100_RPM,
    FASE_ESPERA_2
};

// Tiempos en ms
#define T_PID_MS      100
#define T_GIRO_MS     5000
#define T_MUERTO_MS   1000

// Pulsos por vuelta en el eje de salida del reductor
#define PPR_SALIDA    300.0f

volatile long pulsos_enc = 0;
volatile unsigned long ms_ticks = 0;

unsigned long t_ultimo_pid = 0;
unsigned long t_inicio_fase = 0;
unsigned char fase = FASE_50_RPM;

// Variables y ganancias del PID discreto
float sp = 50.0f;
float pv = 0.0f;
float pwm_val = 0.0f, pwm_prev = 0.0f;
float err = 0.0f, err_1 = 0.0f, err_2 = 0.0f;

float kp = 1.0f;
float ki = 0.5f;
float kd = 0.0f;
float ts = 0.1f;

void init_reloj(void);
void init_pines(void);
void init_pwm_timer(void);
void init_uart(void);
void init_encoder(void);
unsigned long get_ms(void);
void escribir_pwm(float duty_255);
void cortar_puente(void);
void reset_pid_vars(void);
void uart_char(char c);
void uart_texto(const char *txt);
void uart_entero(long num);
void uart_dec1(float val);

int main(void) {
    WDTCTL = WDTPW | WDTHOLD; // Apagar watchdog

    init_reloj();
    init_pines();
    init_pwm_timer();
    init_uart();
    init_encoder();

    __bis_SR_register(GIE);

    // Sentido inicial hacia adelante
    P1OUT |= IN1;
    P1OUT &= ~IN2;
    t_inicio_fase = get_ms();

    while (1) {
        unsigned long ahora = get_ms();

        switch (fase) {
            case FASE_50_RPM:
                sp = 50.0f;
                if (ahora - t_inicio_fase >= T_GIRO_MS) {
                    cortar_puente();
                    reset_pid_vars();
                    fase = FASE_ESPERA_1;
                    t_inicio_fase = ahora;
                }
                break;

            case FASE_ESPERA_1:
                sp = 0.0f;
                cortar_puente();
                if (ahora - t_inicio_fase >= T_MUERTO_MS) {
                    P1OUT &= ~IN1;
                    P1OUT |= IN2; // Invertir giro
                    fase = FASE_100_RPM;
                    t_inicio_fase = ahora;
                }
                break;

            case FASE_100_RPM:
                sp = 100.0f;
                if (ahora - t_inicio_fase >= T_GIRO_MS) {
                    cortar_puente();
                    reset_pid_vars();
                    fase = FASE_ESPERA_2;
                    t_inicio_fase = ahora;
                }
                break;

            case FASE_ESPERA_2:
                sp = 0.0f;
                cortar_puente();
                if (ahora - t_inicio_fase >= T_MUERTO_MS) {
                    P1OUT |= IN1;
                    P1OUT &= ~IN2; // Volver al sentido inicial
                    fase = FASE_50_RPM;
                    t_inicio_fase = ahora;
                }
                break;
        }

        if (ahora - t_ultimo_pid >= T_PID_MS) {
            t_ultimo_pid = ahora;

            __disable_interrupt();
            long n_pulsos = pulsos_enc;
            pulsos_enc = 0;
            __enable_interrupt();

            if (n_pulsos < 0) n_pulsos = -n_pulsos;

            // Convertir pulsos en 100 ms a RPM y aplicar filtro exponencial
            float rpm_medida = (n_pulsos * 10.0f) * (60.0f / PPR_SALIDA);
            pv = 0.7f * pv + 0.3f * rpm_medida;

            if (fase == FASE_50_RPM || fase == FASE_100_RPM) {
                err = sp - pv;
                pwm_val = pwm_prev
                        + (kp + kd / ts) * err
                        + (-kp + ki * ts - 2.0f * kd / ts) * err_1
                        + (kd / ts) * err_2;

                if (pwm_val > 255.0f) pwm_val = 255.0f;
                if (pwm_val < 0.0f)   pwm_val = 0.0f;

                escribir_pwm(pwm_val);

                pwm_prev = pwm_val;
                err_2 = err_1;
                err_1 = err;
            } else {
                escribir_pwm(0.0f);
            }

            uart_texto("SP:");  uart_dec1(sp);
            uart_texto(",PV:"); uart_dec1(pv);
            uart_texto(",PWM:"); uart_dec1(pwm_val);
            uart_texto("\r\n");
        }
    }
}

void init_reloj(void) {
    if (CALBC1_1MHZ != 0xFF) {
        DCOCTL = 0;
        BCSCTL1 = CALBC1_1MHZ;
        DCOCTL = CALDCO_1MHZ;
    }
}

void init_pines(void) {
    P1DIR |= IN1 | IN2;
    P1OUT &= ~(IN1 | IN2);
}

void init_pwm_timer(void) {
    P1DIR |= PWM_OUT;
    P1SEL |= PWM_OUT;
    P1SEL2 &= ~PWM_OUT;

    TA0CCR0 = 999;     // Base de 1 ms a 1 MHz
    TA0CCTL0 = CCIE;   // Interrupcion para conteo de ms
    TA0CCTL1 = OUTMOD_7;
    TA0CCR1 = 0;
    TA0CTL = TASSEL_2 | MC_1 | TACLR;
}

void init_uart(void) {
    P1SEL |= BIT1 | BIT2;
    P1SEL2 |= BIT1 | BIT2;
    UCA0CTL1 |= UCSWRST;
    UCA0CTL1 |= UCSSEL_2;
    UCA0BR0 = 104;     // 9600 baudios a 1 MHz
    UCA0BR1 = 0;
    UCA0MCTL = UCBRS0;
    UCA0CTL1 &= ~UCSWRST;
}

void init_encoder(void) {
    P1DIR &= ~ENC_A;
    P1REN |= ENC_A;
    P1OUT |= ENC_A;
    P1IES &= ~ENC_A;
    P1IFG &= ~ENC_A;
    P1IE |= ENC_A;
}

unsigned long get_ms(void) {
    unsigned long copia;
    __disable_interrupt();
    copia = ms_ticks;
    __enable_interrupt();
    return copia;
}

void escribir_pwm(float duty_255) {
    if (duty_255 < 0.0f) duty_255 = 0.0f;
    if (duty_255 > 255.0f) duty_255 = 255.0f;
    TA0CCR1 = (unsigned int)((duty_255 * 999.0f) / 255.0f);
}

void cortar_puente(void) {
    P1OUT &= ~(IN1 | IN2);
    TA0CCR1 = 0;
}

void reset_pid_vars(void) {
    pwm_val = 0.0f;
    pwm_prev = 0.0f;
    err = 0.0f;
    err_1 = 0.0f;
    err_2 = 0.0f;
}

void uart_char(char c) {
    while (!(IFG2 & UCA0TXIFG));
    UCA0TXBUF = c;
}

void uart_texto(const char *txt) {
    while (*txt) uart_char(*txt++);
}

void uart_entero(long num) {
    char buf[12];
    int idx = 0;

    if (num == 0) {
        uart_char('0');
        return;
    }
    if (num < 0) {
        uart_char('-');
        num = -num;
    }
    while (num > 0 && idx < 11) {
        buf[idx++] = (char)((num % 10) + '0');
        num /= 10;
    }
    while (idx > 0) {
        uart_char(buf[--idx]);
    }
}

void uart_dec1(float val) {
    if (val < 0.0f) {
        uart_char('-');
        val = -val;
    }
    long escalado = (long)(val * 10.0f + 0.5f);
    uart_entero(escalado / 10);
    uart_char('.');
    uart_entero(escalado % 10);
}

#pragma vector = TIMER0_A0_VECTOR
__interrupt void Timer0_A0_ISR(void) {
    ms_ticks++;
}

#pragma vector = PORT1_VECTOR
__interrupt void Port_1_ISR(void) {
    if (P1IFG & ENC_A) {
        pulsos_enc++;
        P1IFG &= ~ENC_A;
    }
}
