/*
 * ADXL367 Impact Detection - v59.1 - FIXED ST25 Update
 * Based on your working v58.
 */

#include <msp430.h>
#include <stdint.h>

/* ========== USER CONFIGURATION ========== */
#define ENABLE_UART 0
#define THRESH_ACT_H_VAL    0x07
#define THRESH_ACT_L_VAL    0xD0
#define ACT_COUNT_VAL       0x01
#define PULSE_TIMEOUT_MS    500
#define VCC_MIN_BOOT        683  /* 2.0V */
/* ======================================== */

#define ADXL_ADDR  0x1D
#define ST25_ADDR  0x53
#define ST25_MEM_ADDR  0x53

#define REG_DEVID_AD        0x00
#define REG_XDATA_L         0x08
#define REG_STATUS          0x0B
#define REG_FIFO_ENTRIES_L  0x0C
#define REG_XDATA_H         0x0E
#define REG_SOFT_RESET      0x1F
#define REG_THRESH_ACT_H    0x20
#define REG_THRESH_ACT_L    0x21
#define REG_ACT_COUNT       0x22
#define REG_ACT_INACT_CTL   0x27
#define REG_INTMAP1_LOWER   0x2A
#define REG_FILTER_CTL      0x2C
#define REG_POWER_CTL       0x2D
#define REG_TIMER_CTL       0x39

typedef enum {
    STATE_IDLE = 0,
    STATE_WRITE = 1,
    STATE_MONITOR = 2,
    STATE_CLEAR = 3,
    STATE_ERROR_MODE = 4
} system_state_t;

volatile system_state_t state = STATE_IDLE;
volatile uint16_t timeout = 0;

#pragma NOINIT(activity_count)
volatile uint16_t activity_count;
#pragma NOINIT(peak_x_g)
volatile uint8_t peak_x_g;
#pragma NOINIT(peak_y_g)
volatile uint8_t peak_y_g;
#pragma NOINIT(peak_z_g)
volatile uint8_t peak_z_g;
#pragma NOINIT(drop_count)
volatile uint16_t drop_count;
#pragma NOINIT(error_mode_active)
volatile uint8_t error_mode_active;

volatile uint8_t activity_flag = 0;
volatile uint8_t rtc_flag = 0;

static void delay_ms(uint16_t ms) {
    while (ms--) __delay_cycles(8000);
}

/* ========== VCC MEASUREMENT ========== */
static uint16_t MeasureVCC(void) {
    ADCCTL0 |= ADCON;
    ADCCTL1 = ADCSHP;
    ADCCTL2 = ADCRES;
    ADCMCTL0 = ADCINCH_11;
    delay_ms(1);
    ADCCTL0 |= ADCENC | ADCSC;
    while (ADCCTL1 & ADCBUSY);
    uint16_t result = ADCMEM0;
    ADCCTL0 &= ~(ADCENC | ADCON);
    return result;
}

/* ========== UART (v58 style) ========== */
#if ENABLE_UART
static void uart_init_impl(void) {
    UCA0CTLW0 |= UCSWRST;
    UCA0CTLW0 = UCSWRST | UCSSEL__SMCLK;
    UCA0BRW = 6;
    UCA0MCTLW = 0x2081;
    P1SEL0 |= BIT6 | BIT7;
    UCA0CTLW0 &= ~UCSWRST;
}
static void uart_putc_impl(char c) {
    while (!(UCA0IFG & UCTXIFG));
    UCA0TXBUF = c;
}
static void uart_puts_impl(const char *s) {
    while (*s) uart_putc_impl(*s++);
}
#define uart_init()     uart_init_impl()
#define uart_putc(c)    uart_putc_impl(c)
#define uart_puts(s)    uart_puts_impl(s)
#else
static void uart_init_impl(void) {
    UCA0CTLW0 |= UCSWRST;
    P1SEL0 &= ~(BIT6 | BIT7);
    P1DIR |= BIT6 | BIT7;
    P1OUT &= ~(BIT6 | BIT7);
}
#define uart_init()     uart_init_impl()
#define uart_putc(c)    ((void)0)
#define uart_puts(s)    ((void)0)
#endif

/* ========== I2C (v58 style) ========== */
static void I2C_Master_Init(void) {
    UCB0CTLW0 |= UCSWRST;
    UCB0CTLW0 = UCSWRST | UCMST | UCMODE_3 | UCSSEL__SMCLK;
    UCB0BRW = 10;
    P1SEL0 |= BIT2 | BIT3;
    UCB0CTLW0 &= ~UCSWRST;
}

static void I2C_Disable(void) {
    UCB0CTLW0 |= UCSWRST;
    UCB0IE = 0;
}

static uint8_t I2C_Write(uint8_t addr, uint8_t reg, uint8_t val) {
    uint16_t t;
    UCB0I2CSA = addr;
    UCB0IFG &= ~(UCNACKIFG | UCALIFG);
    UCB0CTLW0 |= UCTR | UCTXSTT;
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG | UCALIFG)) && --t);
    if (!t || (UCB0IFG & (UCNACKIFG | UCALIFG))) { UCB0CTLW0 |= UCTXSTP; return 1; }
    UCB0TXBUF = reg;
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
    if (!t || (UCB0IFG & UCNACKIFG)) { UCB0CTLW0 |= UCTXSTP; return 1; }
    UCB0TXBUF = val;
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
    if (!t || (UCB0IFG & UCNACKIFG)) { UCB0CTLW0 |= UCTXSTP; return 1; }
    UCB0CTLW0 |= UCTXSTP;
    t = 2000; while ((UCB0CTLW0 & UCTXSTP) && --t);
    return 0;
}

static uint8_t I2C_Read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
    uint16_t t; uint8_t i;
    UCB0I2CSA = addr;
    UCB0IFG &= ~(UCNACKIFG | UCALIFG);
    UCB0CTLW0 |= UCTR | UCTXSTT;
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG | UCALIFG)) && --t);
    if (!t || (UCB0IFG & (UCNACKIFG | UCALIFG))) { UCB0CTLW0 |= UCTXSTP; return 1; }
    UCB0TXBUF = reg;
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
    if (!t || (UCB0IFG & UCNACKIFG)) { UCB0CTLW0 |= UCTXSTP; return 1; }
    UCB0CTLW0 &= ~UCTR;
    UCB0CTLW0 |= UCTXSTT;
    t = 2000; while ((UCB0CTLW0 & UCTXSTT) && --t);
    if (!t) return 1;
    for (i = 0; i < len; i++) {
        if (i == len - 1) UCB0CTLW0 |= UCTXSTP;
        t = 2000; while (!(UCB0IFG & UCRXIFG0) && --t);
        if (!t) return 1;
        buf[i] = UCB0RXBUF;
    }
    return 0;
}

/* ========== ST25 (v58 style) ========== */
static uint8_t I2C_Write_Mem(uint8_t addr, uint16_t memAddr, const uint8_t *data, uint8_t len) {
    uint16_t t; uint8_t i;
    UCB0I2CSA = addr;
    UCB0IFG &= ~(UCNACKIFG | UCALIFG);
    UCB0CTLW0 |= UCTR | UCTXSTT;
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
    if (!t || (UCB0IFG & UCNACKIFG)) { UCB0CTLW0 |= UCTXSTP; return 1; }
    UCB0TXBUF = (uint8_t)(memAddr >> 8);
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
    UCB0TXBUF = (uint8_t)(memAddr & 0xFF);
    for (i = 0; i < len; i++) {
        t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
        UCB0TXBUF = data[i];
    }
    t = 2000; while (!(UCB0IFG & (UCTXIFG0 | UCNACKIFG)) && --t);
    UCB0CTLW0 |= UCTXSTP;
    t = 2000; while ((UCB0CTLW0 & UCTXSTP) && --t);
    return 0;
}

static uint8_t ST25_WriteImpactNDEF(void) {
    char text[20]; uint8_t idx = 0; uint8_t temp;
    text[idx++] = 'X'; text[idx++] = ':';
    temp = peak_x_g; if (temp >= 10) { text[idx++] = '0' + (temp / 10); temp %= 10; } text[idx++] = '0' + temp;
    text[idx++] = ' '; text[idx++] = 'Y'; text[idx++] = ':';
    temp = peak_y_g; if (temp >= 10) { text[idx++] = '0' + (temp / 10); temp %= 10; } text[idx++] = '0' + temp;
    text[idx++] = ' '; text[idx++] = 'Z'; text[idx++] = ':';
    temp = peak_z_g; if (temp >= 10) { text[idx++] = '0' + (temp / 10); temp %= 10; } text[idx++] = '0' + temp;
    text[idx++] = ' '; text[idx++] = 'D'; text[idx++] = ':';
    temp = (uint8_t)(drop_count % 100); if (temp >= 10) { text[idx++] = '0' + (temp / 10); temp %= 10; } text[idx++] = '0' + temp;
    
    uint8_t text_len = idx;
    uint8_t cc[4] = {0xE1, 0x40, 0x40, 0x00};
    I2C_Write_Mem(ST25_MEM_ADDR, 0x0000, cc, 4);
    delay_ms(10);
    
    uint8_t ndef[24]; idx = 0;
    ndef[idx++] = 0x03; ndef[idx++] = (uint8_t)(3 + text_len); ndef[idx++] = 0xD0; ndef[idx++] = 0x00; ndef[idx++] = text_len;
    { uint8_t i; for (i = 0; i < text_len; i++) ndef[idx++] = (uint8_t)text[i]; }
    ndef[idx++] = 0xFE;
    
    if (I2C_Write_Mem(ST25_MEM_ADDR, 0x0004, ndef, idx) != 0) return 1;
    return 0;
}

/* ========== ADXL (v58 style) ========== */
static void ClearInterrupt(void) {
    uint8_t dummy;
    I2C_Read(ADXL_ADDR, REG_STATUS, &dummy, 1);
    I2C_Read(ADXL_ADDR, REG_FIFO_ENTRIES_L, &dummy, 1);
    I2C_Read(ADXL_ADDR, REG_XDATA_H, &dummy, 1);
}

static uint8_t ConfigureADXL367(void) {
    I2C_Write(ADXL_ADDR, REG_SOFT_RESET, 0x52);
    delay_ms(50);
    I2C_Write(ADXL_ADDR, REG_TIMER_CTL, 0xC0);
    I2C_Write(ADXL_ADDR, REG_THRESH_ACT_H, THRESH_ACT_H_VAL);
    I2C_Write(ADXL_ADDR, REG_THRESH_ACT_L, THRESH_ACT_L_VAL);
    I2C_Write(ADXL_ADDR, REG_ACT_COUNT, ACT_COUNT_VAL);
    I2C_Write(ADXL_ADDR, REG_ACT_INACT_CTL, 0x03);
    I2C_Write(ADXL_ADDR, REG_INTMAP1_LOWER, 0x90);
    I2C_Write(ADXL_ADDR, REG_POWER_CTL, 0x0A);
    return 0;
}

static void RestoreActivityDetection(void) {
    I2C_Master_Init();
    ConfigureADXL367();
    ClearInterrupt();
    I2C_Disable();
    P1IFG &= ~(BIT4 | BIT5);
    P1IE |= BIT4 | BIT5;
}

/* ========== MAIN & LOGIC ========== */
int main(void) {
    WDTCTL = WDTPW | WDTHOLD;
    PM5CTL0 &= ~LOCKLPM5;
    
    P1DIR |= BIT0 | BIT1; P1OUT &= ~(BIT0 | BIT1);
    P2DIR = 0xFF; P2OUT = 0x00;
    
    /* Disable SVS for power */
    PMMCTL0_H = PMMPW_H; PMMCTL0_L &= ~SVSHE; PMMCTL0_H = 0;

    uart_init();
    
    /* Sanitize FRAM */
    if (activity_count > 10000) activity_count = 0;
    if (drop_count > 10000) drop_count = 0;
    if (peak_x_g == 0xFF) peak_x_g = 0;
    if (peak_y_g == 0xFF) peak_y_g = 0;
    if (peak_z_g == 0xFF) peak_z_g = 0;
    if (error_mode_active == 0xFF) error_mode_active = 0;

    /* VCC Check - Don't block, just log */
    uint16_t vcc = MeasureVCC();
    if (vcc < VCC_MIN_BOOT) uart_puts("LOW\r\n");

    /* ADXL Init */
    P1OUT |= BIT1; delay_ms(200);
    I2C_Master_Init();
    ConfigureADXL367();
    I2C_Disable();

    /* GPIO Interrupts */
    P1DIR &= ~(BIT4 | BIT5);
    P1REN |= BIT4 | BIT5;
    P1OUT |= BIT4 | BIT5;
    P1IES |= BIT4;  /* ADXL: Falling */
    P1IES &= ~BIT5; /* ST25: Rising */
    P1IFG = 0;
    P1IE |= BIT4 | BIT5;

    /* RTC for Error Mode */
    RTCCTL = RTCSS__VLOCLK | RTCSR | RTCPS__1024;
    RTCMOD = 586; /* ~60s */

    if (error_mode_active) {
        state = STATE_ERROR_MODE;
        RTCCTL |= RTCIE;
    }

    while (1) {
        if (activity_flag) {
            activity_flag = 0;
            activity_count++; drop_count++;
            I2C_Master_Init();
            uint8_t data[6];
            if (I2C_Read(ADXL_ADDR, REG_XDATA_L, data, 6) == 0) {
                int16_t x = (int16_t)((data[1] << 8) | data[0]) >> 2;
                int16_t y = (int16_t)((data[3] << 8) | data[2]) >> 2;
                int16_t z = (int16_t)((data[5] << 8) | data[4]) >> 2;
                x = (x < 0) ? -x : x; y = (y < 0) ? -y : y; z = (z < 0) ? -z : z;
                if ((uint8_t)(x/1000) > peak_x_g) peak_x_g = (uint8_t)(x/1000);
                if ((uint8_t)(y/1000) > peak_y_g) peak_y_g = (uint8_t)(y/1000);
                if ((uint8_t)(z/1000) > peak_z_g) peak_z_g = (uint8_t)(z/1000);
            }
            ClearInterrupt();
            I2C_Disable();
            error_mode_active = 1;
            if (state == STATE_IDLE) { state = STATE_ERROR_MODE; RTCCTL |= RTCIE; }
        }

        if (rtc_flag) {
            rtc_flag = 0;
            P2OUT |= BIT0; delay_ms(10); P2OUT &= ~BIT0;
        }

        switch (state) {
            case STATE_IDLE: __bis_SR_register(LPM4_bits | GIE); break;
            case STATE_ERROR_MODE: __bis_SR_register(LPM3_bits | GIE); break;
            case STATE_WRITE:
                P1OUT |= BIT0; delay_ms(200);
                I2C_Master_Init();
                ST25_WriteImpactNDEF();
                P1OUT &= ~BIT0;
                RestoreActivityDetection();
                state = STATE_MONITOR; timeout = 0;
                break;
            case STATE_MONITOR:
                MonitorPulses();
                if (timeout >= PULSE_TIMEOUT_MS) state = STATE_CLEAR;
                delay_ms(1);
                break;
            case STATE_CLEAR:
                RTCCTL &= ~RTCIE; error_mode_active = 0;
                ClearCounter();
                state = STATE_IDLE;
                break;
        }
    }
}

#pragma vector=PORT1_VECTOR
__interrupt void Port1_ISR(void) {
    switch (__even_in_range(P1IV, P1IV_P1IFG7)) {
        case P1IV_P1IFG4: activity_flag = 1; __bic_SR_register_on_exit(LPM4_bits | LPM3_bits); break;
        case P1IV_P1IFG5: 
            if (state == STATE_IDLE || state == STATE_ERROR_MODE) {
                state = STATE_WRITE; P1IE &= ~BIT5;
                __bic_SR_register_on_exit(LPM4_bits | LPM3_bits);
            }
            P1IFG &= ~BIT5; break;
    }
}

#pragma vector=RTC_VECTOR
__interrupt void RTC_ISR(void) {
    if (RTCIV == RTCIV_RTCIF) { rtc_flag = 1; __bic_SR_register_on_exit(LPM3_bits); }
}