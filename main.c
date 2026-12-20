// Robot RRR - TM4C123GH6PM (EK-TM4C123GXL)
// M1: PB0=HA, PB1=HB, PB4=LA/M0PWM2, PB5=LB/M0PWM3
// M2: PE1=HA, PE2=HB, PE4=LA/M0PWM4, PE5=LB/M0PWM5
// M3: PC6=HA, PC7=HB, PC4=LA/M0PWM6, PC5=LB/M0PWM7
// Encoders cuadratura x4: M1(PA2,PA5), M2(PA3,PA6), M3(PA4,PA7)
// UART0: PA0=RX, PA1=TX, 115200 8N1

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

// Registros de sistema y nucleo
#define SYSCTL_RCC_R          (*((volatile uint32_t *)0x400FE060U))
#define SYSCTL_RCGCGPIO_R     (*((volatile uint32_t *)0x400FE608U))
#define SYSCTL_RCGCUART_R     (*((volatile uint32_t *)0x400FE618U))
#define SYSCTL_RCGCPWM_R      (*((volatile uint32_t *)0x400FE640U))
#define SYSCTL_PRGPIO_R       (*((volatile uint32_t *)0x400FEA08U))
#define SYSCTL_PRUART_R       (*((volatile uint32_t *)0x400FEA18U))
#define SYSCTL_PRPWM_R        (*((volatile uint32_t *)0x400FEA40U))

#define NVIC_ST_CTRL_R        (*((volatile uint32_t *)0xE000E010U))
#define NVIC_ST_RELOAD_R      (*((volatile uint32_t *)0xE000E014U))
#define NVIC_ST_CURRENT_R     (*((volatile uint32_t *)0xE000E018U))
#define NVIC_EN0_R            (*((volatile uint32_t *)0xE000E100U))
#define NVIC_VTABLE_R         (*((volatile uint32_t *)0xE000ED08U))
#define NVIC_CPAC_R           (*((volatile uint32_t *)0xE000ED88U))

// Registros GPIO Puerto A (UART0 + Encoders)
#define GPIO_PORTA_DATA_R     (*((volatile uint32_t *)0x400043FCU))
#define GPIO_PORTA_DIR_R      (*((volatile uint32_t *)0x40004400U))
#define GPIO_PORTA_IS_R       (*((volatile uint32_t *)0x40004404U))
#define GPIO_PORTA_IBE_R      (*((volatile uint32_t *)0x40004408U))
#define GPIO_PORTA_IEV_R      (*((volatile uint32_t *)0x4000440CU))
#define GPIO_PORTA_IM_R       (*((volatile uint32_t *)0x40004410U))
#define GPIO_PORTA_MIS_R      (*((volatile uint32_t *)0x40004418U))
#define GPIO_PORTA_ICR_R      (*((volatile uint32_t *)0x4000441CU))
#define GPIO_PORTA_AFSEL_R    (*((volatile uint32_t *)0x40004420U))
#define GPIO_PORTA_PUR_R      (*((volatile uint32_t *)0x40004510U))
#define GPIO_PORTA_PDR_R      (*((volatile uint32_t *)0x40004514U))
#define GPIO_PORTA_DEN_R      (*((volatile uint32_t *)0x4000451CU))
#define GPIO_PORTA_AMSEL_R    (*((volatile uint32_t *)0x40004528U))
#define GPIO_PORTA_PCTL_R     (*((volatile uint32_t *)0x4000452CU))

// Registros GPIO Puerto B (Motor 1)
#define GPIO_PORTB_DATA_R     (*((volatile uint32_t *)0x400053FCU))
#define GPIO_PORTB_DIR_R      (*((volatile uint32_t *)0x40005400U))
#define GPIO_PORTB_AFSEL_R    (*((volatile uint32_t *)0x40005420U))
#define GPIO_PORTB_DEN_R      (*((volatile uint32_t *)0x4000551CU))
#define GPIO_PORTB_AMSEL_R    (*((volatile uint32_t *)0x40005528U))
#define GPIO_PORTB_PCTL_R     (*((volatile uint32_t *)0x4000552CU))

// Registros GPIO Puerto C (Motor 3)
#define GPIO_PORTC_DATA_R     (*((volatile uint32_t *)0x400063FCU))
#define GPIO_PORTC_DIR_R      (*((volatile uint32_t *)0x40006400U))
#define GPIO_PORTC_AFSEL_R    (*((volatile uint32_t *)0x40006420U))
#define GPIO_PORTC_DEN_R      (*((volatile uint32_t *)0x4000651CU))
#define GPIO_PORTC_AMSEL_R    (*((volatile uint32_t *)0x40006528U))
#define GPIO_PORTC_PCTL_R     (*((volatile uint32_t *)0x4000652CU))

// Registros GPIO Puerto E (Motor 2)
#define GPIO_PORTE_DATA_R     (*((volatile uint32_t *)0x400243FCU))
#define GPIO_PORTE_DIR_R      (*((volatile uint32_t *)0x40024400U))
#define GPIO_PORTE_AFSEL_R    (*((volatile uint32_t *)0x40024420U))
#define GPIO_PORTE_DEN_R      (*((volatile uint32_t *)0x4002451CU))
#define GPIO_PORTE_AMSEL_R    (*((volatile uint32_t *)0x40024528U))
#define GPIO_PORTE_PCTL_R     (*((volatile uint32_t *)0x4002452CU))

// Registros GPIO Puerto F (LEDs + SW1)
#define GPIO_PORTF_DATA_R     (*((volatile uint32_t *)0x400253FCU))
#define GPIO_PORTF_DIR_R      (*((volatile uint32_t *)0x40025400U))
#define GPIO_PORTF_IS_R       (*((volatile uint32_t *)0x40025404U))
#define GPIO_PORTF_IBE_R      (*((volatile uint32_t *)0x40025408U))
#define GPIO_PORTF_IEV_R      (*((volatile uint32_t *)0x4002540CU))
#define GPIO_PORTF_IM_R       (*((volatile uint32_t *)0x40025410U))
#define GPIO_PORTF_MIS_R      (*((volatile uint32_t *)0x40025418U))
#define GPIO_PORTF_ICR_R      (*((volatile uint32_t *)0x4002541CU))
#define GPIO_PORTF_AFSEL_R    (*((volatile uint32_t *)0x40025420U))
#define GPIO_PORTF_PUR_R      (*((volatile uint32_t *)0x40025510U))
#define GPIO_PORTF_DEN_R      (*((volatile uint32_t *)0x4002551CU))
#define GPIO_PORTF_AMSEL_R    (*((volatile uint32_t *)0x40025528U))

// Registros Modulo PWM0
#define PWM0_ENABLE_R         (*((volatile uint32_t *)0x40028008U))
#define PWM0_1_CTL_R          (*((volatile uint32_t *)0x40028080U))
#define PWM0_1_LOAD_R         (*((volatile uint32_t *)0x40028090U))
#define PWM0_1_CMPA_R         (*((volatile uint32_t *)0x40028098U))
#define PWM0_1_CMPB_R         (*((volatile uint32_t *)0x4002809CU))
#define PWM0_1_GENA_R         (*((volatile uint32_t *)0x400280A0U))
#define PWM0_1_GENB_R         (*((volatile uint32_t *)0x400280A4U))
#define PWM0_2_CTL_R          (*((volatile uint32_t *)0x400280C0U))
#define PWM0_2_LOAD_R         (*((volatile uint32_t *)0x400280D0U))
#define PWM0_2_CMPA_R         (*((volatile uint32_t *)0x400280D8U))
#define PWM0_2_CMPB_R         (*((volatile uint32_t *)0x400280DCU))
#define PWM0_2_GENA_R         (*((volatile uint32_t *)0x400280E0U))
#define PWM0_2_GENB_R         (*((volatile uint32_t *)0x400280E4U))
#define PWM0_3_CTL_R          (*((volatile uint32_t *)0x40028100U))
#define PWM0_3_LOAD_R         (*((volatile uint32_t *)0x40028110U))
#define PWM0_3_CMPA_R         (*((volatile uint32_t *)0x40028118U))
#define PWM0_3_CMPB_R         (*((volatile uint32_t *)0x4002811CU))
#define PWM0_3_GENA_R         (*((volatile uint32_t *)0x40028120U))
#define PWM0_3_GENB_R         (*((volatile uint32_t *)0x40028124U))

// Registros UART0
#define UART0_DR_R            (*((volatile uint32_t *)0x4000C000U))
#define UART0_FR_R            (*((volatile uint32_t *)0x4000C018U))
#define UART0_IBRD_R          (*((volatile uint32_t *)0x4000C024U))
#define UART0_FBRD_R          (*((volatile uint32_t *)0x4000C028U))
#define UART0_LCRH_R          (*((volatile uint32_t *)0x4000C02CU))
#define UART0_CTL_R           (*((volatile uint32_t *)0x4000C030U))
#define UART0_IFLS_R          (*((volatile uint32_t *)0x4000C034U))
#define UART0_IM_R            (*((volatile uint32_t *)0x4000C038U))
#define UART0_MIS_R           (*((volatile uint32_t *)0x4000C040U))
#define UART0_ICR_R           (*((volatile uint32_t *)0x4000C044U))

// Pines de potencia
#define M1_HA_BIT   (1U << 0)  // PB0
#define M1_HB_BIT   (1U << 1)  // PB1
#define M1_LA_BIT   (1U << 4)  // PB4 = M0PWM2
#define M1_LB_BIT   (1U << 5)  // PB5 = M0PWM3

#define M2_HA_BIT   (1U << 1)  // PE1
#define M2_HB_BIT   (1U << 2)  // PE2
#define M2_LA_BIT   (1U << 4)  // PE4 = M0PWM4
#define M2_LB_BIT   (1U << 5)  // PE5 = M0PWM5

#define M3_HA_BIT   (1U << 6)  // PC6
#define M3_HB_BIT   (1U << 7)  // PC7
#define M3_LA_BIT   (1U << 4)  // PC4 = M0PWM6
#define M3_LB_BIT   (1U << 5)  // PC5 = M0PWM7

// Pines de encoders en cuadratura (Puerto A)
#define M1_A_BIT    (1U << 2)  // PA2
#define M1_B_BIT    (1U << 5)  // PA5
#define M2_A_BIT    (1U << 3)  // PA3
#define M2_B_BIT    (1U << 6)  // PA6
#define M3_A_BIT    (1U << 4)  // PA4
#define M3_B_BIT    (1U << 7)  // PA7
#define ENC_MASK    (M1_A_BIT | M1_B_BIT | M2_A_BIT | M2_B_BIT | M3_A_BIT | M3_B_BIT)

// Signo de conteo de cada encoder (cambiar a 1 si ya invertiste cables en J2)
#define M1_ENC_SIGN  (-1)
#define M2_ENC_SIGN  ( 1)
#define M3_ENC_SIGN  ( 1)

// LEDs y boton SW1 de la LaunchPad
#define LED_ROJO    (1U << 1)  // PF1
#define LED_AZUL    (1U << 2)  // PF2
#define LED_VERDE   (1U << 3)  // PF3
#define BTN_SW1     (1U << 4)  // PF4 (activo en bajo)

// Parametros de control
#define PWM_PERIOD             1600U  // 16 MHz / 1600 = 10 kHz
#define PID_PERIOD_MS          20U
#define TELEMETRY_PERIOD_MS    100U
#define REVERSAL_DEADTIME_MS   150U
#define JOG_TIMEOUT_MS         450U
#define Q_TOLERANCE_DEG        2.0f
#define RUNAWAY_MARGIN_DEG     15.0f  // Paro automatico si se pasa 15 grados de un tope

// Poner en 1U solo cuando Python envie heartbeat "K\n" cada < 1.5 s
#define ENABLE_HOST_WATCHDOG   0U

// Cuadratura x4: 495 pulsos/rev en eje de salida * 4 / 360 = 5.5 cuentas/grado
#define COUNTS_PER_DEGREE      5.5f

#define Q1_MIN   (-90.0f)
#define Q1_MAX   ( 90.0f)
#define Q2_MIN   (-45.0f)
#define Q2_MAX   ( 90.0f)
#define Q3_MIN   (-90.0f)
#define Q3_MAX   ( 90.0f)

#define RX_SIZE       80U
#define TX_SIZE       220U
#define NUM_VECTORES  155U

// Modos
#define MODE_STOP   0U
#define MODE_FREE   1U
#define MODE_HELIX  2U
#define MODE_HOME   3U
#define MODE_JOG    4U

// Estados de conmutacion
#define BRIDGE_OFF       0U
#define BRIDGE_FORWARD   1U
#define BRIDGE_REVERSE   2U
#define BRIDGE_WAIT      3U

// Trayectoria articular en grados (q1, q2, q3)
#define HELIX_POINTS 17U
static const float helix_q[HELIX_POINTS][3] = {
    {  0.0f,  -9.0f, -39.5f },
    {  3.9f,  -1.9f, -61.8f },
    {  0.0f,   2.8f, -79.6f },
    { -3.9f,   4.4f, -67.9f },
    {  0.0f,   4.4f, -54.6f },
    {  3.9f,  10.5f, -71.9f },
    {  0.0f,  15.2f, -87.0f },
    { -3.9f,  16.3f, -73.8f },
    {  0.0f,  15.8f, -59.0f },
    {  3.9f,  21.8f, -73.7f },
    {  0.0f,  27.0f, -86.9f },
    { -3.9f,  26.9f, -71.8f },
    {  0.0f,  24.9f, -54.5f },
    {  3.9f,  31.4f, -67.8f },
    {  0.0f,  37.3f, -79.4f },
    { -3.9f,  35.2f, -61.6f },
    {  0.0f,  30.6f, -39.1f }
};

typedef struct {
    volatile uint32_t *data;
    volatile uint32_t *afsel;
    uint32_t ha, hb, la, lb;
    uint32_t pwm_la_enable, pwm_lb_enable;
    volatile uint32_t *cmp_la;
    volatile uint32_t *cmp_lb;
} HBridgeHW;

static const HBridgeHW bridge[3] = {
    { &GPIO_PORTB_DATA_R, &GPIO_PORTB_AFSEL_R,
      M1_HA_BIT, M1_HB_BIT, M1_LA_BIT, M1_LB_BIT,
      (1U << 2), (1U << 3), &PWM0_1_CMPA_R, &PWM0_1_CMPB_R },
    { &GPIO_PORTE_DATA_R, &GPIO_PORTE_AFSEL_R,
      M2_HA_BIT, M2_HB_BIT, M2_LA_BIT, M2_LB_BIT,
      (1U << 4), (1U << 5), &PWM0_2_CMPA_R, &PWM0_2_CMPB_R },
    { &GPIO_PORTC_DATA_R, &GPIO_PORTC_AFSEL_R,
      M3_HA_BIT, M3_HB_BIT, M3_LA_BIT, M3_LB_BIT,
      (1U << 6), (1U << 7), &PWM0_3_CMPA_R, &PWM0_3_CMPB_R }
};

typedef struct {
    volatile int32_t counts;
    volatile uint8_t previous_state;
    float sp, pv, error, e1, e2;
    float output, output_prev;
    float kp, ki, kd;
    float qmin, qmax;
    uint8_t bridge_state;
    uint8_t desired_bridge_state;
    uint32_t wait_start_ms;
} Motor;

static Motor motor[3];
static uint32_t ram_vtable_buf[NUM_VECTORES + 256U];

static volatile uint32_t g_ms = 0U;
static volatile uint8_t pid_tick = 0U;
static volatile uint8_t telemetry_tick = 0U;
static volatile uint8_t button_event = 0U;

static volatile char rx_buffer[RX_SIZE];
static volatile uint32_t rx_index = 0U;
static volatile uint8_t command_ready = 0U;

static volatile char tx_buffer[TX_SIZE];
static volatile uint32_t tx_len = 0U;
static volatile uint32_t tx_idx = 0U;
static volatile uint8_t tx_busy = 0U;

static volatile uint8_t system_enabled = 0U;
static volatile uint8_t home_done = 0U;
static volatile uint8_t mode = MODE_STOP;
static uint8_t helix_index = 0U;

static uint8_t jog_motor = 0U;
static int8_t jog_direction = 0;
static float jog_speed = 15.0f;
static uint32_t jog_last_command_ms = 0U;

static volatile uint32_t last_button_ms = 0U;
static uint32_t last_host_ms = 0U;

// Cuadratura x4: estado = (A << 1) | B
static const int8_t quad_table[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

void SysTickIntHandler(void);
void GPIOPortAIntHandler(void);
void GPIOPortFIntHandler(void);
void UART0IntHandler(void);

static void irq_disable(void) { __asm("    cpsid i"); }
static void irq_enable(void)  { __asm("    cpsie i"); }

static uint32_t millis_now(void) { return g_ms; }

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void enable_fpu(void) {
    NVIC_CPAC_R |= 0x00F00000U;
    __asm("    dsb");
    __asm("    isb");
}

// Reubica tabla de vectores en RAM y registra las 4 ISRs sin editar startup_ccs.c
static void register_ram_vectors(void) {
    uint32_t i;
    const uint32_t *flash_vt = (const uint32_t *)(uintptr_t)NVIC_VTABLE_R;
    uint32_t ram_addr = ((uint32_t)(uintptr_t)ram_vtable_buf + 1023U) & ~1023U;
    uint32_t *ram_vt = (uint32_t *)(uintptr_t)ram_addr;

    for (i = 0U; i < NUM_VECTORES; ++i) {
        ram_vt[i] = flash_vt[i];
    }

    ram_vt[15] = ((uint32_t)(uintptr_t)SysTickIntHandler)   | 1U;
    ram_vt[16] = ((uint32_t)(uintptr_t)GPIOPortAIntHandler) | 1U;
    ram_vt[21] = ((uint32_t)(uintptr_t)UART0IntHandler)     | 1U;
    ram_vt[46] = ((uint32_t)(uintptr_t)GPIOPortFIntHandler) | 1U;

    __asm("    dsb");
    NVIC_VTABLE_R = ram_addr;
    __asm("    dsb");
    __asm("    isb");
}

static void append_char(volatile char *dst, uint32_t *idx, char c) {
    if (*idx < TX_SIZE - 1U) {
        dst[(*idx)++] = c;
    }
}

static void append_int(volatile char *dst, uint32_t *idx, int32_t value) {
    char tmp[16];
    uint32_t n = 0U, i;
    int32_t v = value;
    if (v < 0) {
        append_char(dst, idx, '-');
        v = -v;
    }
    if (v == 0) {
        append_char(dst, idx, '0');
        return;
    }
    while (v > 0 && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (v % 10));
        v /= 10;
    }
    for (i = n; i > 0U; --i) append_char(dst, idx, tmp[i - 1U]);
}

static void append_float1(volatile char *dst, uint32_t *idx, float value) {
    int32_t scaled;
    if (value < 0.0f) {
        append_char(dst, idx, '-');
        value = -value;
    }
    scaled = (int32_t)(value * 10.0f + 0.5f);
    append_int(dst, idx, scaled / 10);
    append_char(dst, idx, '.');
    append_char(dst, idx, (char)('0' + (scaled % 10)));
}

static void bridge_off(uint8_t id) {
    const HBridgeHW *h = &bridge[id];
    PWM0_ENABLE_R &= ~(h->pwm_la_enable | h->pwm_lb_enable);
    *h->afsel &= ~(h->la | h->lb);
    *h->data &= ~(h->ha | h->hb | h->la | h->lb);
}

// Sentido positivo: HA=1 y PWM en LB; sentido negativo: HB=1 y PWM en LA
static void bridge_apply(uint8_t id, uint8_t direction, float pwm_abs) {
    const HBridgeHW *h = &bridge[id];
    uint32_t duty;

    if (pwm_abs < 1.0f || direction == BRIDGE_OFF) {
        bridge_off(id);
        return;
    }
    pwm_abs = clampf(pwm_abs, 0.0f, 255.0f);
    duty = (uint32_t)(pwm_abs * (float)(PWM_PERIOD - 2U) / 255.0f);
    if (duty < 1U) duty = 1U;

    if (direction == BRIDGE_FORWARD) {
        PWM0_ENABLE_R &= ~h->pwm_la_enable;
        *h->afsel &= ~h->la;
        *h->data &= ~(h->hb | h->la);
        *h->cmp_lb = duty;
        *h->afsel |= h->lb;
        PWM0_ENABLE_R |= h->pwm_lb_enable;
        *h->data |= h->ha;
    } else {
        PWM0_ENABLE_R &= ~h->pwm_lb_enable;
        *h->afsel &= ~h->lb;
        *h->data &= ~(h->ha | h->lb);
        *h->cmp_la = duty;
        *h->afsel |= h->la;
        PWM0_ENABLE_R |= h->pwm_la_enable;
        *h->data |= h->hb;
    }
}

static void configure_pwm_and_bridges(void) {
    uint32_t mb = M1_HA_BIT | M1_HB_BIT | M1_LA_BIT | M1_LB_BIT;
    uint32_t me = M2_HA_BIT | M2_HB_BIT | M2_LA_BIT | M2_LB_BIT;
    uint32_t mc = M3_HA_BIT | M3_HB_BIT | M3_LA_BIT | M3_LB_BIT;

    SYSCTL_RCGCGPIO_R |= (1U << 1) | (1U << 2) | (1U << 4);
    SYSCTL_RCGCPWM_R  |= 1U;
    while ((SYSCTL_PRGPIO_R & ((1U << 1) | (1U << 2) | (1U << 4))) !=
           ((1U << 1) | (1U << 2) | (1U << 4))) { }
    while ((SYSCTL_PRPWM_R & 1U) == 0U) { }

    // Reloj PWM directo a 16 MHz
    SYSCTL_RCC_R &= ~(1U << 20);
    PWM0_ENABLE_R = 0U;

    // PB0/PB1 GPIO; PB4/PB5 M0PWM2/M0PWM3
    GPIO_PORTB_AMSEL_R &= ~mb;
    GPIO_PORTB_AFSEL_R &= ~mb;
    GPIO_PORTB_DATA_R  &= ~mb;
    GPIO_PORTB_DIR_R   |=  mb;
    GPIO_PORTB_DEN_R   |=  mb;
    GPIO_PORTB_PCTL_R   = (GPIO_PORTB_PCTL_R & ~0x00FF00FFU) | 0x00440000U;

    // PE1/PE2 GPIO; PE4/PE5 M0PWM4/M0PWM5
    GPIO_PORTE_AMSEL_R &= ~me;
    GPIO_PORTE_AFSEL_R &= ~me;
    GPIO_PORTE_DATA_R  &= ~me;
    GPIO_PORTE_DIR_R   |=  me;
    GPIO_PORTE_DEN_R   |=  me;
    GPIO_PORTE_PCTL_R   = (GPIO_PORTE_PCTL_R & ~0x00FF0FF0U) | 0x00440000U;

    // PC4/PC5 M0PWM6/M0PWM7; PC6/PC7 GPIO (sin tocar PC0-PC3 JTAG)
    GPIO_PORTC_AMSEL_R &= ~mc;
    GPIO_PORTC_AFSEL_R &= ~mc;
    GPIO_PORTC_DATA_R  &= ~mc;
    GPIO_PORTC_DIR_R   |=  mc;
    GPIO_PORTC_DEN_R   |=  mc;
    GPIO_PORTC_PCTL_R   = (GPIO_PORTC_PCTL_R & ~0xFFFF0000U) | 0x00440000U;

    // Generadores 1..3 a 10 kHz en conteo descendente
    PWM0_1_CTL_R  = 0U;
    PWM0_1_LOAD_R = PWM_PERIOD - 1U;
    PWM0_1_GENA_R = 0x000000C8U;
    PWM0_1_GENB_R = 0x00000C08U;
    PWM0_1_CMPA_R = 0U;
    PWM0_1_CMPB_R = 0U;
    PWM0_1_CTL_R  = 1U;

    PWM0_2_CTL_R  = 0U;
    PWM0_2_LOAD_R = PWM_PERIOD - 1U;
    PWM0_2_GENA_R = 0x000000C8U;
    PWM0_2_GENB_R = 0x00000C08U;
    PWM0_2_CMPA_R = 0U;
    PWM0_2_CMPB_R = 0U;
    PWM0_2_CTL_R  = 1U;

    PWM0_3_CTL_R  = 0U;
    PWM0_3_LOAD_R = PWM_PERIOD - 1U;
    PWM0_3_GENA_R = 0x000000C8U;
    PWM0_3_GENB_R = 0x00000C08U;
    PWM0_3_CMPA_R = 0U;
    PWM0_3_CMPB_R = 0U;
    PWM0_3_CTL_R  = 1U;
}

static uint8_t read_encoder_state(uint32_t port_value, uint32_t a_bit, uint32_t b_bit) {
    uint8_t a = (port_value & a_bit) ? 1U : 0U;
    uint8_t b = (port_value & b_bit) ? 1U : 0U;
    return (uint8_t)((a << 1) | b);
}

static void configure_encoders(void) {
    uint32_t v;
    SYSCTL_RCGCGPIO_R |= 1U;
    while ((SYSCTL_PRGPIO_R & 1U) == 0U) { }

    GPIO_PORTA_AMSEL_R &= ~ENC_MASK;
    GPIO_PORTA_DIR_R   &= ~ENC_MASK;
    GPIO_PORTA_AFSEL_R &= ~ENC_MASK;
    GPIO_PORTA_PCTL_R  &= ~0xFFFFFF00U;
    GPIO_PORTA_PDR_R   &= ~ENC_MASK;
    GPIO_PORTA_PUR_R   |=  ENC_MASK; // Pull-up interno para encoders Hall
    GPIO_PORTA_DEN_R   |=  ENC_MASK;

    v = GPIO_PORTA_DATA_R;
    motor[0].previous_state = read_encoder_state(v, M1_A_BIT, M1_B_BIT);
    motor[1].previous_state = read_encoder_state(v, M2_A_BIT, M2_B_BIT);
    motor[2].previous_state = read_encoder_state(v, M3_A_BIT, M3_B_BIT);

    GPIO_PORTA_IS_R  &= ~ENC_MASK;
    GPIO_PORTA_IBE_R |=  ENC_MASK; // Ambos flancos en A y B
    GPIO_PORTA_ICR_R  =  ENC_MASK;
    GPIO_PORTA_IM_R  |=  ENC_MASK;
    NVIC_EN0_R       |=  (1U << 0);
}

static void configure_uart0(void) {
    SYSCTL_RCGCUART_R |= 1U;
    SYSCTL_RCGCGPIO_R |= 1U;
    while ((SYSCTL_PRUART_R & 1U) == 0U) { }
    while ((SYSCTL_PRGPIO_R & 1U) == 0U) { }

    UART0_CTL_R  &= ~1U;
    UART0_IBRD_R  = 8U;    // 16 MHz / (16 * 115200) = 8.6805
    UART0_FBRD_R  = 44U;   // 0.6805 * 64 + 0.5 = 44
    UART0_LCRH_R  = 0x70U; // 8N1 con FIFO habilitada
    UART0_IFLS_R  = 0x00U; // Umbral FIFO TX y RX en 1/8 (2 bytes)
    UART0_ICR_R   = 0x7FFU;
    UART0_IM_R    = (1U << 4) | (1U << 6); // RXIM + RTIM
    UART0_CTL_R   = 0x301U;

    GPIO_PORTA_AMSEL_R &= ~0x03U;
    GPIO_PORTA_AFSEL_R |=  0x03U;
    GPIO_PORTA_DEN_R   |=  0x03U;
    GPIO_PORTA_PCTL_R   = (GPIO_PORTA_PCTL_R & ~0xFFU) | 0x11U;
    NVIC_EN0_R         |= (1U << 5);
}

static void configure_port_f(void) {
    SYSCTL_RCGCGPIO_R |= (1U << 5);
    while ((SYSCTL_PRGPIO_R & (1U << 5)) == 0U) { }

    GPIO_PORTF_AMSEL_R &= ~(LED_ROJO | LED_AZUL | LED_VERDE | BTN_SW1);
    GPIO_PORTF_DIR_R   |=  (LED_ROJO | LED_AZUL | LED_VERDE);
    GPIO_PORTF_DIR_R   &= ~BTN_SW1;
    GPIO_PORTF_AFSEL_R &= ~(LED_ROJO | LED_AZUL | LED_VERDE | BTN_SW1);
    GPIO_PORTF_PUR_R   |=  BTN_SW1;
    GPIO_PORTF_DEN_R   |=  (LED_ROJO | LED_AZUL | LED_VERDE | BTN_SW1);

    GPIO_PORTF_IS_R    &= ~BTN_SW1;
    GPIO_PORTF_IBE_R   &= ~BTN_SW1;
    GPIO_PORTF_IEV_R   &= ~BTN_SW1; // Flanco de bajada en SW1
    GPIO_PORTF_ICR_R    =  BTN_SW1;
    GPIO_PORTF_IM_R    |=  BTN_SW1;
    NVIC_EN0_R         |=  (1U << 30);
}

static void configure_systick(void) {
    NVIC_ST_CTRL_R    = 0U;
    NVIC_ST_RELOAD_R  = 16000U - 1U; // 1 ms exacto a 16 MHz
    NVIC_ST_CURRENT_R = 0U;
    NVIC_ST_CTRL_R    = 0x07U;
}

static void init_motors(void) {
    uint8_t i;
    for (i = 0U; i < 3U; ++i) {
        motor[i].counts = 0;
        motor[i].sp = 0.0f;
        motor[i].pv = 0.0f;
        motor[i].error = 0.0f;
        motor[i].e1 = 0.0f;
        motor[i].e2 = 0.0f;
        motor[i].output = 0.0f;
        motor[i].output_prev = 0.0f;
        motor[i].bridge_state = BRIDGE_OFF;
        motor[i].desired_bridge_state = BRIDGE_OFF;
        motor[i].wait_start_ms = 0U;
    }

    motor[0].kp = 1.0f; motor[0].ki = 0.20f; motor[0].kd = 0.02f;
    motor[0].qmin = Q1_MIN; motor[0].qmax = Q1_MAX;

    motor[1].kp = 1.8f; motor[1].ki = 1.00f; motor[1].kd = 0.05f;
    motor[1].qmin = Q2_MIN; motor[1].qmax = Q2_MAX;

    motor[2].kp = 0.8f; motor[2].ki = 0.25f; motor[2].kd = 0.02f;
    motor[2].qmin = Q3_MIN; motor[2].qmax = Q3_MAX;
}

static void reset_pid(void) {
    uint8_t i;
    for (i = 0U; i < 3U; ++i) {
        motor[i].output = 0.0f;
        motor[i].output_prev = 0.0f;
        motor[i].error = 0.0f;
        motor[i].e1 = 0.0f;
        motor[i].e2 = 0.0f;
    }
}

static void stop_all_motors(void) {
    uint8_t i;
    for (i = 0U; i < 3U; ++i) {
        bridge_off(i);
        motor[i].bridge_state = BRIDGE_OFF;
        motor[i].desired_bridge_state = BRIDGE_OFF;
    }
    reset_pid();
}

static void update_leds(void) {
    GPIO_PORTF_DATA_R &= ~(LED_ROJO | LED_AZUL | LED_VERDE);
    if (!system_enabled) GPIO_PORTF_DATA_R |= LED_ROJO;
    else if (mode == MODE_STOP) GPIO_PORTF_DATA_R |= LED_AZUL;
    else GPIO_PORTF_DATA_R |= LED_VERDE;
}

static void emergency_stop(void) {
    system_enabled = 0U;
    home_done = 0U;
    mode = MODE_STOP;
    jog_motor = 0U;
    jog_direction = 0;
    stop_all_motors();
    update_leds();
}

static void start_home(void) {
    uint8_t i;
    if (!system_enabled) return;
    mode = MODE_HOME;
    home_done = 0U;
    jog_motor = 0U;
    reset_pid();
    for (i = 0U; i < 3U; ++i) motor[i].sp = 0.0f;
    update_leds();
}

static void read_positions(void) {
    uint8_t i;
    for (i = 0U; i < 3U; ++i) {
        int32_t c;
        irq_disable();
        c = motor[i].counts;
        irq_enable();
        motor[i].pv = (float)c / COUNTS_PER_DEGREE;
    }
}

static void pid_update(Motor *m) {
    float e, u;
    m->sp = clampf(m->sp, m->qmin, m->qmax);
    e = m->sp - m->pv;
    m->error = e;

    u = m->output_prev
      + (m->kp + m->kd / 0.02f) * e
      + (-m->kp + m->ki * 0.02f - 2.0f * m->kd / 0.02f) * m->e1
      + (m->kd / 0.02f) * m->e2;

    u = clampf(u, -255.0f, 255.0f);
    m->output = u;
    m->output_prev = u;
    m->e2 = m->e1;
    m->e1 = e;
}

static uint8_t all_at_target(void) {
    uint8_t i;
    for (i = 0U; i < 3U; ++i) {
        if ((motor[i].sp - motor[i].pv) > Q_TOLERANCE_DEG ||
            (motor[i].pv - motor[i].sp) > Q_TOLERANCE_DEG) {
            return 0U;
        }
    }
    return 1U;
}

static void update_bridge(Motor *m, uint32_t now) {
    uint8_t wanted;
    float magnitude;
    uint8_t id = (uint8_t)(m - motor);

    if (m->output > 5.0f) {
        wanted = BRIDGE_FORWARD;
        magnitude = m->output;
    } else if (m->output < -5.0f) {
        wanted = BRIDGE_REVERSE;
        magnitude = -m->output;
    } else {
        wanted = BRIDGE_OFF;
        magnitude = 0.0f;
    }

    // Limites activos: bloquea avance mas alla del tope, permite regresar
    if ((wanted == BRIDGE_FORWARD && m->pv >= m->qmax) ||
        (wanted == BRIDGE_REVERSE && m->pv <= m->qmin)) {
        wanted = BRIDGE_OFF;
        magnitude = 0.0f;
    }

    switch (m->bridge_state) {
    case BRIDGE_OFF:
        bridge_off(id);
        if (wanted != BRIDGE_OFF) m->bridge_state = wanted;
        break;

    case BRIDGE_FORWARD:
        if (wanted == BRIDGE_REVERSE) {
            bridge_off(id);
            m->bridge_state = BRIDGE_WAIT;
            m->desired_bridge_state = BRIDGE_REVERSE;
            m->wait_start_ms = now;
        } else if (wanted == BRIDGE_OFF) {
            bridge_off(id);
            m->bridge_state = BRIDGE_OFF;
        } else {
            bridge_apply(id, BRIDGE_FORWARD, magnitude);
        }
        break;

    case BRIDGE_REVERSE:
        if (wanted == BRIDGE_FORWARD) {
            bridge_off(id);
            m->bridge_state = BRIDGE_WAIT;
            m->desired_bridge_state = BRIDGE_FORWARD;
            m->wait_start_ms = now;
        } else if (wanted == BRIDGE_OFF) {
            bridge_off(id);
            m->bridge_state = BRIDGE_OFF;
        } else {
            bridge_apply(id, BRIDGE_REVERSE, magnitude);
        }
        break;

    case BRIDGE_WAIT:
        bridge_off(id);
        m->output_prev = 0.0f;
        if ((now - m->wait_start_ms) >= REVERSAL_DEADTIME_MS) {
            m->bridge_state = m->desired_bridge_state;
        }
        break;

    default:
        bridge_off(id);
        m->bridge_state = BRIDGE_OFF;
        break;
    }
}

static void parse_command(char *cmd) {
    char *p;
    int id, direction;
    float a, b, c, speed;
    uint8_t i;

    last_host_ms = millis_now();

    if (cmd[0] == 'K' && cmd[1] == '\0') {
        return;
    }
    if (strncmp(cmd, "M,S", 3U) == 0) {
        emergency_stop();
        return;
    }
    if (strncmp(cmd, "M,E", 3U) == 0) {
        system_enabled = 1U;
        home_done = 0U;
        mode = MODE_STOP;
        jog_motor = 0U;
        stop_all_motors();
        update_leds();
        return;
    }
    if (strncmp(cmd, "M,R", 3U) == 0) {
        start_home();
        return;
    }
    if (strncmp(cmd, "M,H", 3U) == 0) {
        if (system_enabled && home_done) {
            mode = MODE_HELIX;
            helix_index = 0U;
            reset_pid();
            update_leds();
        }
        return;
    }
    if (strncmp(cmd, "M,F", 3U) == 0) {
        if (system_enabled && home_done) {
            mode = MODE_FREE;
            jog_motor = 0U;
            for (i = 0U; i < 3U; ++i) {
                motor[i].sp = clampf(motor[i].pv, motor[i].qmin, motor[i].qmax);
            }
            reset_pid();
            update_leds();
        }
        return;
    }

    if (cmd[0] == 'G' && cmd[1] == ',') {
        if (!system_enabled || !home_done || mode != MODE_FREE) return;
        p = &cmd[2];
        a = (float)strtod(p, &p);
        if (*p == ',') ++p;
        b = (float)strtod(p, &p);
        if (*p == ',') ++p;
        c = (float)strtod(p, &p);
        motor[0].sp = clampf(a, motor[0].qmin, motor[0].qmax);
        motor[1].sp = clampf(b, motor[1].qmin, motor[1].qmax);
        motor[2].sp = clampf(c, motor[2].qmin, motor[2].qmax);
        return;
    }

    // J,motor,direccion,velocidad (motor=1..3, dir=-1/+1)
    if (cmd[0] == 'J' && cmd[1] == ',') {
        p = &cmd[2];
        id = (int)strtol(p, &p, 10);
        if (*p == ',') ++p;
        direction = (int)strtol(p, &p, 10);
        if (*p == ',') ++p;
        speed = (float)strtod(p, &p);

        if (id == 0) {
            jog_motor = 0U;
            jog_direction = 0;
            if (mode == MODE_JOG) {
                mode = MODE_FREE;
                for (i = 0U; i < 3U; ++i) {
                    motor[i].sp = clampf(motor[i].pv, motor[i].qmin, motor[i].qmax);
                }
                reset_pid();
                update_leds();
            }
            return;
        }

        if (!system_enabled || !home_done || (id < 1) || (id > 3)) return;
        if (direction != -1 && direction != 1) return;
        jog_motor = (uint8_t)id;
        jog_direction = (int8_t)direction;
        jog_speed = clampf(speed, 1.0f, 45.0f);
        jog_last_command_ms = millis_now();
        mode = MODE_JOG;
        update_leds();
        return;
    }
}

static void update_mode_logic(void) {
    uint8_t i;

    if (!system_enabled || mode == MODE_STOP) return;

    if (mode == MODE_HOME) {
        for (i = 0U; i < 3U; ++i) motor[i].sp = 0.0f;
        if (all_at_target()) {
            home_done = 1U;
            mode = MODE_STOP;
            stop_all_motors();
            update_leds();
        }
        return;
    }

    if (mode == MODE_HELIX) {
        for (i = 0U; i < 3U; ++i) {
            motor[i].sp = clampf(helix_q[helix_index][i],
                                 motor[i].qmin, motor[i].qmax);
        }
        if (all_at_target()) {
            helix_index++;
            if (helix_index >= HELIX_POINTS) {
                helix_index = 0U;
                reset_pid();
                mode = MODE_HOME;
            }
        }
        return;
    }

    if (mode == MODE_JOG) {
        uint32_t now = millis_now();
        if ((now - jog_last_command_ms) > JOG_TIMEOUT_MS) {
            jog_motor = 0U;
            jog_direction = 0;
            mode = MODE_FREE;
            for (i = 0U; i < 3U; ++i) {
                motor[i].sp = clampf(motor[i].pv, motor[i].qmin, motor[i].qmax);
            }
            reset_pid();
            update_leds();
            return;
        }
        if (jog_motor >= 1U && jog_motor <= 3U) {
            uint8_t k = (uint8_t)(jog_motor - 1U);
            motor[k].sp += (float)jog_direction * jog_speed * 0.02f;
            motor[k].sp = clampf(motor[k].sp, motor[k].qmin, motor[k].qmax);
        }
    }
}

// Envio no bloqueante por FIFO e interrupcion TX
static void start_telemetry_tx(void) {
    uint32_t idx = 0U;
    uint8_t i;

    if (tx_busy) return;

    for (i = 0U; i < 3U; ++i) {
        append_float1(tx_buffer, &idx, motor[i].pv);     append_char(tx_buffer, &idx, ',');
        append_float1(tx_buffer, &idx, motor[i].sp);     append_char(tx_buffer, &idx, ',');
        append_float1(tx_buffer, &idx, motor[i].error);  append_char(tx_buffer, &idx, ',');
        append_float1(tx_buffer, &idx, motor[i].output); append_char(tx_buffer, &idx, ',');
    }
    append_int(tx_buffer, &idx, system_enabled ? 1 : 0); append_char(tx_buffer, &idx, ',');
    append_int(tx_buffer, &idx, home_done ? 1 : 0);      append_char(tx_buffer, &idx, ',');
    append_int(tx_buffer, &idx, (int32_t)mode);
    append_char(tx_buffer, &idx, '\r');
    append_char(tx_buffer, &idx, '\n');

    tx_len = idx;
    tx_idx = 0U;
    tx_busy = 1U;

    while (tx_idx < tx_len && (UART0_FR_R & (1U << 5)) == 0U) {
        UART0_DR_R = (uint32_t)tx_buffer[tx_idx++];
    }

    if (tx_idx < tx_len) {
        UART0_ICR_R = (1U << 5);
        UART0_IM_R |= (1U << 5);
    } else {
        tx_busy = 0U;
    }
}

int main(void) {
    uint8_t i;

    irq_disable();

    enable_fpu();
    register_ram_vectors();
    SYSCTL_RCC_R &= ~(1U << 22); // Reloj interno 16 MHz sin divisor

    configure_pwm_and_bridges();
    configure_encoders();
    configure_uart0();
    configure_port_f();
    configure_systick();
    init_motors();

    for (i = 0U; i < 3U; ++i) bridge_off(i);
    update_leds();
    last_host_ms = millis_now();

    irq_enable();

    while (1) {
        uint32_t now = millis_now();

#if ENABLE_HOST_WATCHDOG
        if (system_enabled && mode != MODE_STOP &&
            (now - last_host_ms) > 1500U) {
            emergency_stop();
        }
#endif

        if (button_event) {
            button_event = 0U;
            emergency_stop();
        }

        if (command_ready) {
            char local[RX_SIZE];
            uint32_t j;
            irq_disable();
            for (j = 0U; j < RX_SIZE; ++j) {
                local[j] = (char)rx_buffer[j];
                if (local[j] == '\0') break;
            }
            rx_index = 0U;
            command_ready = 0U;
            irq_enable();
            parse_command(local);
        }

        if (pid_tick) {
            pid_tick = 0U;
            read_positions();

            // Paro automatico anti-fuga si algun eje excede sus topes
            if (system_enabled && mode != MODE_STOP) {
                for (i = 0U; i < 3U; ++i) {
                    if (motor[i].pv < (motor[i].qmin - RUNAWAY_MARGIN_DEG) ||
                        motor[i].pv > (motor[i].qmax + RUNAWAY_MARGIN_DEG)) {
                        emergency_stop();
                        break;
                    }
                }
            }

            update_mode_logic();

            if (system_enabled && mode != MODE_STOP) {
                for (i = 0U; i < 3U; ++i) pid_update(&motor[i]);
            } else {
                for (i = 0U; i < 3U; ++i) {
                    motor[i].output = 0.0f;
                    motor[i].error = 0.0f;
                }
            }
        }

        if (system_enabled && mode != MODE_STOP) {
            for (i = 0U; i < 3U; ++i) update_bridge(&motor[i], now);
        } else {
            for (i = 0U; i < 3U; ++i) bridge_off(i);
        }

        if (telemetry_tick) {
            telemetry_tick = 0U;
            start_telemetry_tx();
        }
    }
}

void SysTickIntHandler(void) {
    static uint8_t pid_cnt = 0U;
    static uint8_t tel_cnt = 0U;

    g_ms++;

    pid_cnt++;
    if (pid_cnt >= PID_PERIOD_MS) {
        pid_cnt = 0U;
        pid_tick = 1U;
    }

    tel_cnt++;
    if (tel_cnt >= TELEMETRY_PERIOD_MS) {
        tel_cnt = 0U;
        telemetry_tick = 1U;
    }
}

void GPIOPortAIntHandler(void) {
    uint32_t status = GPIO_PORTA_MIS_R & ENC_MASK;
    uint32_t pins = GPIO_PORTA_DATA_R;
    uint8_t new_state;
    int8_t delta;

    GPIO_PORTA_ICR_R = status;

    if (status & (M1_A_BIT | M1_B_BIT)) {
        new_state = read_encoder_state(pins, M1_A_BIT, M1_B_BIT);
        delta = quad_table[(motor[0].previous_state << 2) | new_state];
        motor[0].counts += (int32_t)delta * M1_ENC_SIGN;
        motor[0].previous_state = new_state;
    }
    if (status & (M2_A_BIT | M2_B_BIT)) {
        new_state = read_encoder_state(pins, M2_A_BIT, M2_B_BIT);
        delta = quad_table[(motor[1].previous_state << 2) | new_state];
        motor[1].counts += (int32_t)delta * M2_ENC_SIGN;
        motor[1].previous_state = new_state;
    }
    if (status & (M3_A_BIT | M3_B_BIT)) {
        new_state = read_encoder_state(pins, M3_A_BIT, M3_B_BIT);
        delta = quad_table[(motor[2].previous_state << 2) | new_state];
        motor[2].counts += (int32_t)delta * M3_ENC_SIGN;
        motor[2].previous_state = new_state;
    }
}

void GPIOPortFIntHandler(void) {
    uint32_t status = GPIO_PORTF_MIS_R & BTN_SW1;
    uint32_t now = g_ms;

    GPIO_PORTF_ICR_R = status;

    if (status & BTN_SW1) {
        if ((now - last_button_ms) > 250U) {
            last_button_ms = now;
            PWM0_ENABLE_R = 0U;
            GPIO_PORTB_AFSEL_R &= ~(M1_LA_BIT | M1_LB_BIT);
            GPIO_PORTB_DATA_R  &= ~(M1_HA_BIT | M1_HB_BIT | M1_LA_BIT | M1_LB_BIT);
            GPIO_PORTE_AFSEL_R &= ~(M2_LA_BIT | M2_LB_BIT);
            GPIO_PORTE_DATA_R  &= ~(M2_HA_BIT | M2_HB_BIT | M2_LA_BIT | M2_LB_BIT);
            GPIO_PORTC_AFSEL_R &= ~(M3_LA_BIT | M3_LB_BIT);
            GPIO_PORTC_DATA_R  &= ~(M3_HA_BIT | M3_HB_BIT | M3_LA_BIT | M3_LB_BIT);
            GPIO_PORTF_DATA_R   = (GPIO_PORTF_DATA_R & ~(LED_AZUL | LED_VERDE)) | LED_ROJO;
            system_enabled = 0U;
            home_done = 0U;
            mode = MODE_STOP;
            button_event = 1U;
        }
    }
}

void UART0IntHandler(void) {
    uint32_t status = UART0_MIS_R;

    if (status & ((1U << 4) | (1U << 6))) {
        UART0_ICR_R = (1U << 4) | (1U << 6);
        while ((UART0_FR_R & (1U << 4)) == 0U) {
            char c = (char)(UART0_DR_R & 0xFFU);
            if (command_ready) continue;

            if (c == '\r' || c == '\n') {
                if (rx_index > 0U) {
                    rx_buffer[rx_index] = '\0';
                    command_ready = 1U;
                }
            } else if (rx_index < RX_SIZE - 1U) {
                rx_buffer[rx_index++] = c;
            } else {
                rx_index = 0U;
            }
        }
    }

    if (status & (1U << 5)) {
        UART0_ICR_R = (1U << 5);
        while (tx_idx < tx_len && (UART0_FR_R & (1U << 5)) == 0U) {
            UART0_DR_R = (uint32_t)tx_buffer[tx_idx++];
        }
        if (tx_idx >= tx_len) {
            UART0_IM_R &= ~(1U << 5);
            tx_busy = 0U;
        }
    }
}
