#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>
#include <math.h>
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <avr/interrupt.h>

#include "usart.h"
#include "bit.h"

#define PWM_PIN PB2
#define anti PD4 //anti-clockwise direction for motor
#define clockwise PD5 //clockwise direction for motor
#define ADC_PIN PC0 //measures temperature
#define button1 PD2 //turns on and off motor
#define button2 PD3 //changes direction of motor
#define ACPos PD6 //Analog comparitor negative input
#define ACNeg PD7 //Analog comparitor negative input

//global variables
bool flag = 1;
bool flag2 = 1;
unsigned int prescaler = 64; //prescaler of timer 1, used to measure duty cycle
volatile float t1;
volatile float tLow;
volatile float t2;
volatile float tHigh;
volatile unsigned long numOV = 0; //generates delay for lcd update

//used to reduce frequency of lcd updates by create a delay between each update, prevent lcd errors
ISR(TIMER2_OVF_vect) {
  numOV++;
}

//used to measure the duty cycle to be displayed to the user
ISR(TIMER1_CAPT_vect) {
  if (!bitRead(TCCR1B, ICES1)) {
    t1 = ICR1;
    bitInverse(TCCR1B, ICES1);

    tLow = (t1 + OCR1A - t2) / (16e6 / prescaler) * 1.0e3;
  }
  else {
    t2 =ICR1;
    bitInverse(TCCR1B, ICES1);

    tHigh = (t2 - t1) / (16e6 / prescaler) * 1.0e3;
  }
}

//changes flag1 to turn on and off motor
ISR(INT0_vect) {
  bitClear(EIMSK, INT0);
  if (flag) {
    flag = 0;
    OCR1B = 0;
    usart_tx_string("Fan Off");
    usart_transmit('\n');
  }
  else {
    flag = 1;
    usart_tx_string("Fan On");
    usart_transmit('\n');
  }  
}

//changes flag2 to determine motor direction
ISR(INT1_vect) {
  bitClear(EIMSK, INT1);
  if (flag2) {
    flag2 = 0;
    usart_tx_string("Spinning Anti-Clockwise");
    usart_transmit('\n');
  }
  else {
    flag2 = 1;
    usart_tx_string("Spinning Clockwise");
    usart_transmit('\n');
  }
}

//Function declarations
void adcInit();
float adcRun();
bool buttonDebounce(int button, volatile bool *button_status, bool *button_status_old);
void PWMSetup();
void acicInit();
void lcdPrint(LiquidCrystal lcd, float dutyCyclePercent, int tempC);

int main (void) {
  LiquidCrystal lcd(A5, 8, 9, 11, 12, 13);
  lcd.begin(16, 2);
  sei();
  bitSet(TIMSK2, TOIE2); //enable interupt for lcd delay
  bitSet(TCCR2B, CS20); //no prescaler for timer 2 lcd delay
  PWMSetup();
  usart_init(103);
  acicInit();
  adcInit();
  bitSet(PORTD, button1);
  bitSet(PORTD, button2);

  bool wasPressed = false;
  bool button1StatusOld = 1;
  bool button1Status;
  bool button2StatusOld = 1;
  bool button2Status;
  float tempC = 0;
  OCR1B = 0; //set motor speed
  float dutyCycle = 0;
  
  TCNT2 = 0;
  while (1) {
    wasPressed = buttonDebounce(button1, &button1Status, &button1StatusOld);
    //if button 1 was pressed turns on and off the motor
    if (wasPressed)
      bitSet(EIMSK, INT0);
    _delay_ms(10); //delay required to ensure interrupt is able to finish

    wasPressed = buttonDebounce(button2, &button2Status, &button2StatusOld);
    //if button 2 was pressed changes the direction of the motor
    if (wasPressed)
      bitSet(EIMSK, INT1);
    _delay_ms(10); //delay required to ensure interrupt is able to finish
    
    //changes the direction of the fan depending on flag2
    if (flag2) {
      bitClear(PORTD, anti);
      bitSet(PORTD, clockwise);
    }
    else {
      bitClear(PORTD, clockwise);
      bitSet(PORTD, anti);
    }

    float tempReading = adcRun(); //reads current temperature
    //calculates temperature in celcius
    double tempK = log(10000.0 * ((1023.0 / tempReading - 1)));
    tempK = 1 / (0.001129148 + (0.000234125 + (0.0000000876741 * tempK * tempK)) * tempK);
    tempC = tempK - 273.15;

    //switches motor on or off depending on flag
    if(flag) { 
      //sets motor speed depending on the temperature, faster the higher thev temperature is
      if (tempC <= 20)
        OCR1B = 0;
      else if (tempC > 20 && tempC <= 21)
        OCR1B = 250;
      else if (tempC > 21 && tempC <= 22)
        OCR1B = 350;
      else if (tempC > 22 && tempC <= 23)
        OCR1B = 450;
      else if (tempC > 23 && tempC <= 24)
        OCR1B = 550;
      else if (tempC > 24 && tempC <= 25)
        OCR1B = 650;
      else if (tempC > 25 && tempC <= 26)
        OCR1B = 750;
      else if (tempC > 26 && tempC <= 27)
        OCR1B = 850;
      else if (tempC > 27 && tempC <= 28)
        OCR1B = 950;
      else if (tempC > 28 && tempC <= 29)
        OCR1B = 1050;
      else if (tempC > 29 && tempC <= 30)
        OCR1B = 1150;
      else if (tempC > 30)
        OCR1B = 1250;
    }  
    dutyCycle = tHigh / (tHigh + tLow); //calculates duty cycle using ac+ic
    //limits the number of lcd updates to prevent lcd display errors using timer 2
    if (numOV > 100000) {
      lcdPrint(lcd, dutyCycle * 100, (int)tempC); //prints motor speed and current temperature
      numOV = 0;
      TCNT2 = 0;
    }
  }  
}

//creates PWM Signal
void PWMSetup() {
  bitSet(DDRB, PWM_PIN); //set PWM_PIN as output
  bitSet(DDRD, clockwise);
  bitSet(DDRD, anti);
  //set Timer/Counter in Fast PWM Top Mode
  bitSet(TCCR1A, WGM10);
  bitSet(TCCR1A, WGM11);
  bitSet(TCCR1B, WGM12);
  bitSet(TCCR1B, WGM13);
  //Set Prescaler to 64
  bitSet(TCCR1B, CS11);
  bitSet(TCCR1B, CS10);
  //enable PWM output on OC1B
  bitSet(TCCR1A, COM1B1);
  //set TOP value for 100 Hz PWM frequency
  OCR1A = 1250;
}

void adcInit() {
  // Set ADC prescaler to 128
  ADCSRA |= (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  ADCSRA |= (1 << ADEN);  // Enable ADC
}

//measures the current temperature
float adcRun() {
  ADMUX |= (1 << REFS0); // Set AVCC as reference voltage
  ADMUX &= ~(1 << ADLAR); // Right adjust ADC result
  ADCSRA |= (1 << ADSC);  // Start ADC conversion
  while (ADCSRA & (1 << ADSC)); // Wait for conversion complete
  float tempReading = ADCW;
  return tempReading;
}

//checks if button was pressed
bool buttonDebounce(int button, volatile bool *buttonStatus, bool *buttonStatusOld) {
  *buttonStatus = bitRead(PIND, button);
  bool wasPressed = 0;
  //checks if the button was really pressed by waiting if status remains the same after short delay
  if  (*buttonStatus != *buttonStatusOld) {
    _delay_ms(10);
    *buttonStatus = bitRead(PIND, button);
    if(*buttonStatus != *buttonStatusOld) {
      *buttonStatusOld = *buttonStatus;
      if (*buttonStatus == 0) {
        //reaches here if the button was confirmed to be pressed
        wasPressed = 1;
      }
    }
  }
  return wasPressed;
}

//prints the speed of the motor and the current temperature to the lcd
void lcdPrint(LiquidCrystal lcd, float dutyCyclePercent, int tempC) {
  lcd.setCursor(0,0);
  lcd.print("Speed: ");
  lcd.print((int)dutyCyclePercent);
  lcd.print("%");
  lcd.setCursor(0,1);
  lcd.print("Temperature: ");
  lcd.print(tempC);
  lcd.print("C");
}

//initilises analog compartor and input capture
void acicInit() {
  bitClear(DDRD, ACPos);
  bitClear(DDRD, ACNeg);
  bitSet(ACSR, ACIC); //enables analog comparator input capture
  bitSet(TCCR1B, ICNC1); //input capture noise canceler
  bitSet(TCCR1B, ICES1); //rising edge triggers capture
  bitSet(TIMSK1, ICIE1); //enable capture interrupt
}