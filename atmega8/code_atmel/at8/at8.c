#define F_CPU 8000000UL
#define PWM_Top 7999
#define PPR 11
#define GEAR_RATIO 362

#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdio.h>

/* ================= GLOBAL ================= */
char buffer[20];

volatile uint16_t adc_value = 0;
volatile uint16_t encoder_count = 0;
volatile uint8_t t0_ovf = 0;
volatile uint16_t rpm_display = 0;
volatile uint16_t out_rpm_display = 0;
/* ============== BUTTON =================== */
volatile uint8_t btn_debounce_counter = 0;
volatile uint8_t btn_last_state = 0xFF;
volatile uint8_t btn_stable_state = 0xFF;

#define DEBOUNCE_TIME 3   // ~50ms

#define BTN_FOR PC3
#define BTN_BAC PC4
#define BTN_STO PC5
#define BTN_MASK ((1<<BTN_FOR)|(1<<BTN_BAC)|(1<<BTN_STO))

/* ============== MOTOR ==================== */
#define IN1 PC0
#define IN2 PC1

typedef enum {
	MOTOR_STOP,
	MOTOR_FORWARD,
	MOTOR_BACKWARD
} MotorState;

volatile MotorState motor_state = MOTOR_STOP;

/* ============== LCD ====================== */
#define LCD_RS PD0
#define LCD_EN PD1
#define LCD_D4 PD4
#define LCD_D5 PD5
#define LCD_D6 PD6
#define LCD_D7 PD7

/* ============== PWM ====================== */
void PWM_Init(void) {
	TCCR1A = (1<<COM1A1) | (1<<WGM11);
	TCCR1B = (1<<WGM13) | (1<<WGM12) | (1<<CS10);
	ICR1 = PWM_Top;
	OCR1A = 0;
}

/* ============== MOTOR CTRL =============== */
void Motor_Control(void) {
	if (motor_state == MOTOR_FORWARD) {
		PORTC |= (1<<IN1);
		PORTC &= ~(1<<IN2);
	}
	else if (motor_state == MOTOR_BACKWARD) {
		PORTC |= (1<<IN2);
		PORTC &= ~(1<<IN1);
	}
	else {
		PORTC &= ~((1<<IN1)|(1<<IN2));
		OCR1A = 0;
	}
}

/* ============== ADC ====================== */
void ADC_Init(void) {
	ADMUX = (1<<REFS0) | (1<<MUX1);     // ADC2
	ADCSRA = (1<<ADEN)|(1<<ADIE)|(1<<ADPS2)|(1<<ADPS1)|(1<<ADPS0); // /128
	ADCSRA |= (1<<ADSC);
}

ISR(ADC_vect) {
	adc_value = ADC;
	ADCSRA |= (1<<ADSC);
}

/* ============== LCD ====================== */
void LCD_Send4(uint8_t data) {
	PORTD = (PORTD & 0x0F) | (data & 0xF0);
	PORTD |= (1<<LCD_EN);
	_delay_us(1);
	PORTD &= ~(1<<LCD_EN);
	_delay_us(100);
}

void LCD_Command(uint8_t cmd) {
	PORTD &= ~(1<<LCD_RS);
	LCD_Send4(cmd);
	LCD_Send4(cmd<<4);
	_delay_ms(2);
}

void LCD_Char(char c) {
	PORTD |= (1<<LCD_RS);
	LCD_Send4(c);
	LCD_Send4(c<<4);
	_delay_ms(1);
}

void LCD_Init(void) {
	_delay_ms(20);
	LCD_Command(0x33);
	LCD_Command(0x32);
	LCD_Command(0x28);
	LCD_Command(0x0C);
	LCD_Command(0x06);
	LCD_Command(0x01);
}

void LCD_String(char *s) {
	while (*s) LCD_Char(*s++);
}

void LCD_Goto(uint8_t r, uint8_t c) {
uint8_t row[] = {0x80, 0xC0};
LCD_Command(row[r] + c);
}

/* ============== BUTTON PROCESS =========== */
void Process_Buttons(void) {
	static uint8_t last = 0xFF;

	if (btn_stable_state != last) {
		if (!(btn_stable_state & (1<<BTN_STO)))
		motor_state = MOTOR_STOP;
		else if (!(btn_stable_state & (1<<BTN_FOR)))
		motor_state = MOTOR_FORWARD;
		else if (!(btn_stable_state & (1<<BTN_BAC)))
		motor_state = MOTOR_BACKWARD;

		last = btn_stable_state;
	}
}

/* ============== TIMER2 DEBOUNCE =========== */
ISR(TIMER2_OVF_vect) {
	static uint8_t cnt = 0;

	cnt++;
	if (cnt >= 4) {   // ~16ms
		cnt = 0;
		uint8_t now = PINC & BTN_MASK;

		if (now != btn_last_state) {
			btn_last_state = now;
			btn_debounce_counter = 0;
		}
		else if (++btn_debounce_counter >= DEBOUNCE_TIME) {
			btn_stable_state = now;
		}
	}
}
/* ============== ENCODER ================== */
ISR(INT0_vect) {
	encoder_count++;
}
/* ============== RPM ====================== */
ISR(TIMER0_OVF_vect) {
	t0_ovf++;
	if (t0_ovf >= 12) {  // 12 x 32.768ms ? 393ms
		// RPM calculation: (encoder_count / 0.393s * 60) / (PPR * GEAR_RATIO)
		// Formula: encoder_count * 153 / (PPR * GEAR_RATIO)
		uint16_t current_rpm = (uint32_t)encoder_count * 153 / PPR;

		// Low-pass filter: 70% old + 30% new
		rpm_display = (rpm_display * 7 + current_rpm * 3) / 10;
		out_rpm_display=rpm_display/GEAR_RATIO;
		encoder_count = 0;
		t0_ovf = 0;
	}
}
/* ================= MAIN ================== */
int main(void) {

	DDRD = 0xF3;
	PORTD |= (1<<PD2);

	DDRB |= (1<<PB1);

	DDRC = (1<<PC0)|(1<<PC1);
	PORTC |= (1<<BTN_FOR)|(1<<BTN_BAC)|(1<<BTN_STO);

	btn_last_state = PINC & BTN_MASK;
	btn_stable_state = btn_last_state;

	GICR |= (1<<INT0);
	MCUCR |= (1<<ISC01);

	TCCR0 = (1<<CS02)|(1<<CS00);
	TIMSK |= (1<<TOIE0);

	TCCR2 = (1<<CS22)|(1<<CS21);   // prescaler 256
	TIMSK |= (1<<TOIE2);

	PWM_Init();
	ADC_Init();
	LCD_Init();
	sei();

	LCD_Goto(0,0); LCD_String("Motor");
	LCD_Goto(1,0); LCD_String("Ready");
	_delay_ms(1000);
	LCD_Command(0x01);

	while (1) {
		Process_Buttons();
		Motor_Control();

		if (motor_state != MOTOR_STOP)
		OCR1A = (uint32_t)adc_value * PWM_Top / 1023;

		uint8_t pwm_p = (uint32_t)OCR1A * 100 / PWM_Top;
		const char *s = (motor_state==MOTOR_FORWARD)?"CW":
		(motor_state==MOTOR_BACKWARD)?"CCW":"STOP";

		LCD_Goto(0,0);
		sprintf(buffer,"PWM:%3d%% %-4s",pwm_p,s);
		LCD_String(buffer);

		LCD_Goto(1,0);
		sprintf(buffer,"RPM:%4u OUT:%2u",rpm_display,out_rpm_display);
		LCD_String(buffer);

		_delay_ms(50);
	}
}