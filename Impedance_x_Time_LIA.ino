
/*
Arquivo referente ao código com a calibração já inclusa, podemos chamar de v6.1, calibração feita caso seja digitado C no painel, ao invés de "R"
*/
/*
Impedance Measurement Instrument - Based on VNA with dual AD9833 + Arduino Nano (v6 code)
Creators: Marlio Jose do Couto Bonfim and Marcos Tavares do Amaral Junior
Version 6: Low frequency (LFlim Hz) sampling 'avg' times at each phase to get the result in a single period
*/


//ADC clock frequency registers
//#ifndef cbi
//  #define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
//#endif
//
//#ifndef sbi
//  #define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
//#endif

//#include <EEPROM.h> // eeprom pode ser gasto, gasta 3.3ms por gravação( vai demorar para salvar as configurações)
// tem o total de 512 bytes( versão ATmega168, ATmega328 tem 1024)
#include <SPI.h>
#include <EEPROM.h>

int calibFlag,outraflag = 0;
int calibTempo = 4000;
int timer  = 0; 
//AD9833 parameters
const int SINE = 0x2000;                    // Define AD9833's waveform register value.
const int SQUARE = 0x2028;     //  deveria ser 0x0040?             // define the waveform when we end writing.    
int wavePin = 7;
const int FSYNCa = 10;                       // Standard SPI pins for the AD9833a waveform generator.
const int FSYNCb = 9;                       // Standard SPI pins for the AD9833b waveform generator.

//const int SQUARE2 = 0x2020;   // square/2
//int wave = 0;
//int waveType = TRIANGLE;
//const int TRIANGLE = 0x2002;             // When we update the frequency, we need to


//const long refFreq = 25000000;           // On-board crystal reference frequency
//const int CLK = 13;                         // CLK and DATA pins are shared with the TFT display.
//const int DATA = 11;

//Frequency parameters
float freqi = 1000;                 // Set initial frequency.
float freqf = 1000;               // Set final frequency./////////////////

int npts = 101;   // numero de pontos feitos
double frel = log10(freqf/freqi);
double fincr = pow(10,(frel/npts));
float freq;               // Set frequency equal to initial freqi
const byte LFlim = 20;// limite minimo da frequência
const int HFlim = 19000;// limite máximo da frequência

String inputString = "";
byte IntMode = 1;    //Interruption Mode
byte n = 0;
byte count = 0;
byte i = 0;
byte HFavg = 128; // sample average number /4 for IntMode = 1 (CHANGE) or /2 for IntMode = 2 or 3 (RISING or FALLING) 
byte LFavg = HFavg >> 2;
byte avg = HFavg;
unsigned int S[4]= {0};  //sampling variables 
float Real=0, Imag=0, Zimag = 0, Zreal = 0, Zmag = 0;
int Realaux, Imagaux;
int RealOpen = 15448, ImagOpen = -7; //calibration parameters


int res = 10000; //resistance value for the reference (at this moment we are using just 1kOhm for reference)
int Ts = 1000; //gap time between the measuremet procedures 
float NPTS = 10, NPTSA=0; //Number of points for the measure procedure and Number of points in that moment
unsigned long Ctime = 0; //Current time for an accurated delay
char received; //Char that receives the Serial data

void setup() { 
   //cbi (TIMSK0, TOIE0);
   TIMSK0 = 0;  // Prevent further TIMER 0 interrupts    
   TIMSK2 = 0;  // Prevent further TIMER 2 interrupts
   //disabled to prevent errors during the ADC's data acquistion
   sei();  // Enable global interrupts

   inputString.reserve(10);

   pinMode(6, INPUT);//defines pin 6 as A/D input
   pinMode(7, INPUT);//defines pin 7 as A/D input
   pinMode(9, OUTPUT);//defines pin 9 as output FSYNCb
   pinMode(8, OUTPUT);//defines pin 8 as output for debugging purposes
   digitalWrite(8, 0);
   

   // Initialize SPI MODE2 (CPOL=1, CPHA=0)
  SPI.begin();
  SPISettings settings(16000000, MSBFIRST, SPI_MODE2); //freq=16 MHz;
  SPI.beginTransaction(settings);  
  Serial.begin(115200);  //begins serial port at 1 Mbps
 //ADC settings
  /* change internal ADC clock frequency*******
  sbi: set bit=1; cbi: clear bit=0;
  ADCclock=Mainclock/(16^ADPS2*4^ADPS1*2^ADPS0)
  Default: ADPS2=ADPS1=ADPS0=1 => ADCclock=Mainclock/128=9.8 kHz (for Mainclock=16 MHz)
  ADPS2=1, ADPS1=0, ADPS0=0 => ADCclock=Mainclock/(16*1*1)=76.8 kHz (for Mainclock=16 MHz)
  ADPS2=0, ADPS1=1, ADPS0=1 => ADCclock=Mainclock/(1*4*2)=153.6 kHz (for Mainclock=16 MHz)
  ADPS2=0, ADPS1=1, ADPS0=0 => ADCclock=Mainclock/(1*4*1)=307.2 kHz (for Mainclock=16 MHz)
  */
// enable ADC + ADC Auto Trigger Enable + enable ADC interrupt vector + ADCclock=307.2 kHz
  ADCSRA = (1<<ADEN) + (1<<ADATE) + (1<<ADIE) + 2; 
  ADCSRB = 0b00000010;    //Auto trigger at each external interruption "0" (pin D2)
 //ADMUX = 0b01100111; //set ADref=AVcc,result left justified,  set channel 7
  ADMUX = 0b01000111; //set ADref=AVcc,result right justified,  set channel 7

  int p = 1;
    while(p){
       variableSet();
       if(received == 'r' or received == 'c' ){
          p = 0;
            freq = freqi;
            }
         }

 //External Interruption Setup for AD conversion start
//0 low level of INT0 generates an interrupt request.
//1 Any logical change on INT0 generates an interrupt request. CHANGE: 
//2 falling edge of INT0 generates an interrupt request: FALLING
//3 rising edge of INT0 generates an interrupt request.: RISING

if (freq <= HFlim ){
    IntMode = 1; //Interrupt on edge change
    if (freq < LFlim){
          n = 0; //sample 'avg' times on every interruption
          avg = LFavg;
          //ADCSRA |= 1; //decrease ADC samplig frequency to half of 307.2 kHz
          ADCSRA |= (1<<ADPS2); //decrease ADC samplig frequency to 307.2 kHz/4
          ADCSRA &= ~(1 << ADPS1);
    }
    else
      n = 3; //count 0, 1, 2 and 3; sample once every interruption
}
    
  if (freq > HFlim & n == 3){
    n = 1; //count 0 and 1
    IntMode = 2; //Interrupt on falling edge
    }

     AD9833reset();                                   // Reset AD9833 module after power-up.
  AD9833asetFrequency(freq);                  // Set the frequency output
  AD9833asetWaveform(SINE);                  // Set the Wave output
  AD9833bsetFrequency(freq);                  // Set the frequency output
  AD9833bsetWaveform(SQUARE);                  // Set the Wave output
   
   count = 1;
   i = 0;
   memset(S, 0, sizeof(S)); //clear S[] vector
   AD9833reset(); // Reset AD9833 module 
   attachInterrupt(0, AD_sample, IntMode); //four interruptions per wave period
   ADCSRA |= (1 << ADSC);            //  Start the conversions


 // Read the 2-byte integer value from EEPROM addresses 0 and 1
  //  RealOpen = (EEPROM.read(0) << 8) | EEPROM.read(1); tirado por não considerar os valores Float.

  // Read the 2-byte integer value from EEPROM addresses 2 and 3
//ImagOpen = (EEPROM.read(2) << 8) | EEPROM.read(3);

 int eepromValueReal = readfromEEPROM(0);
  int eepromValueImag =  readfromEEPROM(2);
  
  RealOpen = eepromValueReal / 1.0;
  ImagOpen = eepromValueImag / 1.0;
 
  // Now RealOpen and ImagOpen contain the values stored in EEPROM addresses 0, 1, 2, and 3


 }


//Main Loop

void loop() {
  
Ctime = millis(); //Count current time after this moment
  
 //Serial.println(calibFlag); 
 
if (calibFlag == 1){ // calibFlag representa a flag de calibração, recebe 1 se o star for c ou C;
timer = millis(); //Count current time after this moment
if (timer > calibTempo){// depois de "calibTempo" milisegundos
  Realaux = Real*1;
  Imagaux = Imag*1;

  writetoEEPROM(0,Realaux);
  writetoEEPROM(2,Imagaux);
  
//    EEPROM.write(0, highByte(Realaux));
//    EEPRO.write(1, lowByte(Realaux));
//    EEPROM.write(2, highByte(Imagaux));
//    EEPROM.write(3, lowByte(Imagaux));     
calibFlag = 0;
outraflag = 1;
  }
  
} else if (calibFlag == 0 and  outraflag == 1 ){ 
    int p = 1;
    while(p){
       variableSet();
       if(received == 'r' ){
       p = 0;
       outraflag = 0;
       }
     }
   }
   
if (count >= avg) {
  ADCSRA &= ~(1 << ADIE);  // ADC interrupt Disable
  detachInterrupt(0);
  PORTB &= ~_BV(PB0);
if (n == 0){
  if(NPTSA <= NPTS){
switch (i){
 case 1:  //sample at falling slope of sinus
  Imag = (-long(S[0])>>1);
//  Serial.print(count); //send to serial i 

//    Serial.print(S[0]); //send to serial  ADC sample
//    Serial.print('\t');    //separator character
    memset(S, 0, sizeof(S)); //clear S[] vector
    attachInterrupt(0, AD_sample, IntMode); 
    ADCSRA |= (1 << ADIE); 
  break;
 case 2:  //sample at negative peak of sinus
  Real = (-long(S[0])>>1);

    memset(S, 0, sizeof(S)); //clear S[] vector
    attachInterrupt(0, AD_sample, IntMode); 
    ADCSRA |= (1 << ADIE); 
  break;
 case 3:  //sample at rising slope of sinus
  Imag += (long(S[0])>>1);

    memset(S, 0, sizeof(S)); //clear S[] vector
    attachInterrupt(0, AD_sample, IntMode); 
    ADCSRA |= (1 << ADIE); 
  break;
 case 4:  //sample at positive peak of sinus
  Real += (long(S[0])>>1);
//    Serial.println(S[0]); //send to serial  ADC sample
 if(NPTSA == 0){
    NPTSA++; 
    }
 else{
  Serial.print(freq); //send to serial current frequency 
  Serial.print('\t');    //separator character 
  Serial.print(Real); //send to serial Real part
  Serial.print('\t');
  Serial.print(Imag); //send to serial Imag part
 
 Zreal = (res*(Real*(RealOpen-Real)+Imag*(ImagOpen-Imag)))/(pow((-Real+RealOpen),2)+pow((-Imag + ImagOpen),2));
   if (Imag == 0){
    Zimag = 0;
  }
  else{
    Zimag = (res*(Imag*(RealOpen-Real)-Real*(ImagOpen-Imag)))/(pow((-Real+RealOpen),2)+pow((-Imag + ImagOpen),2));;
    }
  Zmag = sqrt(pow(Zimag,2) + pow(Zreal,2));
  Serial.print(' ');
  Serial.print(abs(Zreal));
  Serial.print(' ');
  Serial.print(Zimag);
  Serial.print(' ');
  Serial.println(Zmag);
   avg = 1;
   memset(S, 0, sizeof(S)); //clear S[] vector
   attachInterrupt(0, AD_sample, IntMode); 
   ADCSRA |= (1 << ADIE); 
   TIMSK0 = 1; //habilia interrupcao no timer1 (millis())
   }
  break;
  case 5:  //end of sinus 
    i = 0;
    freq *= fincr;
     
 if (freq < LFlim){
      avg = LFavg;
  AD9833asetFrequency(freq);//send freq to AD9833
  AD9833bsetFrequency(freq); //send freq to AD9833
  EIFR |= (1 << INTF0); //clear Int0 flag: ESSENTIAL to start each new frequency 
  AD9833reset(); 
  attachInterrupt(0, AD_sample, IntMode);
  memset(S, 0, sizeof(S)); //clear S[] vector
  ADCSRA |= (1 << ADIE); 
 }
  break;
  }
     count = 0;
     while ((Ctime+Ts) > millis()){}  //espera o Ctime necessário para completar o Ctime de amostragem Ts
       NPTSA++;
       TIMSK0 = 0;
  }
   else{ 
    int p = 1;
    while(p){
       variableSet();
       if(received == 'r' or received == 'c'){
       p = 0;
       }
     }
   }
}
if (n == 3){
  if(NPTSA <= NPTS){
    AD9833_sleep();
  Real = (long(S[0]) - long(S[2]))>>1;
  Imag = (long(S[3]) - long(S[1]))>>1;
//  Serial.print(i); //send to serial i 
//  Serial.print('\t');    //separator character
  if(NPTSA == 0){
    NPTSA++; 
    }
  else{
  Serial.print(freq,1); //send to serial current frequency
  Serial.print(' ');    //separator character
  Serial.print(Real); //send to serial Real part
  Serial.print(' ');
  Serial.print(Imag); //send to serial Imag part 

  Zreal =  (res*(Real*(RealOpen-Real)+Imag*(ImagOpen-Imag)))/(pow((-Real+RealOpen),2)+pow((-Imag + ImagOpen),2));
  if (Imag == 0){
    Zimag = 0;
  }
  else{
    Zimag = (res*(Imag*(RealOpen-Real)-Real*(ImagOpen-Imag)))/(pow((-Real+RealOpen),2)+pow((-Imag + ImagOpen),2));
    }
  Zmag = sqrt(pow(Zimag,2) + pow(Zreal,2));
  Serial.print(' ');
  Serial.print(abs(Zreal));
  Serial.print(' ');
  Serial.print(Zimag);
  Serial.print(' ');
  Serial.println(Zmag);
  freq *= fincr;
  i = 0;
  
  //Serial.print(Ctime);
   TIMSK0 = 1; //habilia interrupcao no timer1 (millis())
  while ((Ctime+Ts) > millis()){}  //espera o Ctime necessário para completar o Ctime de amostragem Ts
   NPTSA++;
   TIMSK0 = 0;
    }
  }
  else{ 
    int p = 1;
    while(p){
       variableSet();
       if(received == 'r' or received == 'c'){
       p = 0;
       }
     }
   }

  }
if (n == 1){
    AD9833_sleep();
switch (IntMode){
 case 2:  //Interrupt on falling edge
  Real = (long(S[0]) - long(S[1]))>>2;
  IntMode = 3;   //change to Interrupt on rising edge
  Serial.print(freq,1); //send to serial current frequency
  Serial.print('\t');    //separator character
  Serial.print(Real); //send to serial Real part

  break;

 case 3:   //Interrupt on rising edge
   Imag = (long(S[0]) - long(S[1]))>>2;
   IntMode = 2;   //change to Interrupt on falling edge
   Serial.print('\t');
   Serial.print(Imag); //send to serial Imag part
    Serial.print('\t');
  Serial.print("TESTANDO COD 3");

   Zreal = (res*(Real*(RealOpen-Real)+Imag*(ImagOpen-Imag)))/(pow((-Real+RealOpen),2)+pow((-Imag + ImagOpen),2));
   if (Imag == 0){
    Zimag = 0;
  }
  else{
    Zimag = (res*(Imag*(RealOpen-Real)-Real*(ImagOpen-Imag)))/(pow((-Real+RealOpen),2)+pow((-Imag + ImagOpen),2));;
    }
  Zmag = sqrt(pow(Zimag,2) + pow(Zreal,2));
  Serial.print('\t');
  Serial.print(abs(Zreal));
  Serial.print('\t');
  Serial.print(Zimag);
  Serial.print('\t');
  Serial.println(Zmag);
   freq *= fincr;
   i = 0;
   break;
 }
}

  if (freq > freqf){
    freq = freqi;
    memset(S, 0, sizeof(S)); //clear S[] vector
    i = 0;
    
  if (freq <= HFlim ){
    IntMode = 1; //Interrupt on edge change
    if (freq < LFlim){
       n = 0; //sample 'avg' times on every interruption
       //ADCSRA |= 1; //decrease ADC samplig frequency to half of 307.2 kHz
       ADCSRA |= (1<<ADPS2); //decrease ADC samplig frequency to 307.2 kHz/4
       ADCSRA &= ~(1 << ADPS1);
       avg = LFavg;  
       count = 0;
       i = 0;    
       AD9833asetFrequency(freq);//send freq to AD9833
       AD9833bsetFrequency(freq); //send freq to AD9833
       EIFR |= (1 << INTF0); //clear Int0 flag: ESSENTIAL to start each new frequency 
       AD9833reset(); 
       attachInterrupt(0, AD_sample, IntMode);
       memset(S, 0, sizeof(S)); //clear S[] vector
       ADCSRA |= (1 << ADIE); 
       }
    else {n = 3;}//count 0, 1, 2 and 3; sample once every interruption
    }
    
  if (freq > HFlim & n == 3){
    n = 1; //count 0 and 1
    IntMode = 2; //Interrupt on falling edge
    }
 
 }//end of: if (freq > freqf)
 
   if (freq >= LFlim){ 
    n = 3;
    avg = HFavg; 
    }
  
  if (n > 0){
      //ADCSRA &= ~1; //increase ADC samplig frequency to 307.2 kHz
      ADCSRA |= (1<<ADPS1); //increase ADC samplig frequency to 307.2 kHz
      ADCSRA &= ~(1 << ADPS2);
      i = 0;
      AD9833asetFrequency(freq);//send freq to AD9833
      AD9833bsetFrequency(freq); //send freq to AD9833
      EIFR |= (1 << INTF0); //clear Int0 flag: ESSENTIAL to start each new frequency 
      attachInterrupt(0, AD_sample, IntMode);  
      AD9833reset(); 
      //_delay_us(10);
      count = 0;
      memset(S, 0, sizeof(S)); //clear S[] vector
      ADCSRA |= (1 << ADIE); 
          
} //end of:if (n > 0)
}//end of: if (count >= avg)
//k=0;
} // End of main loop

//Functions

//Interrupt routine called at every external interrupt 0 request to read ADC synchronously with the square wavw from AD9833b
void AD_sample() {
  i += 1;     //i is used in ISR(ADC_vect) to define to which S[] index the sample goes (S[0], S[1], S[2] or S[3])
  if (count >= avg) {
  ADCSRA &= ~(1 << ADIE);  // ADC interrupt Disable: important here to avoid further ADC interrupts after reaching avg number
  ADCSRB = 0b00000010;
  }
  else if (n == 0){
    ADCSRB = 0b00000000;
    ADCSRA |= 0b01000000;
  }
//   Serial.write(42);// ascii 42 = *
  PORTB |= _BV(PB0);
}

//Interrupt routine called each new ADC sample ready
ISR(ADC_vect){
   S[i & n] += ADCL | ADCH<<8; //n depends on Interrupt Mode: n=3 for IntMode=1 (CHANGE); n=1 for IntMode=2 (FALLING) or IntMode=3 (RISING) 
   if((count >= (avg-1)) & (n == 0)){
    ADCSRA &= ~(1 << ADIE);  // ADC interrupt Disable: important here to avoid further ADC interrupts after reaching avg number
    ADCSRB = 0b00000010;
   }
   count += 1;//count is used to count the number of samples to accumulate
//  PORTB ^= _BV(PB0); // it takes 6 us to execute this routine with ADCclock = 307.2 kHz and variables types: S[]=int; count=i=byte 
}

// AD9833 'Reset'

void AD9833reset() {
  WriteRegister(0x100);   // Write '1' to both AD9833 Control register bit D8 for Reset and D7 for sleep
  _delay_us(1);
  WriteRegister(SQUARE);  // Write '0' to AD9833a and AD9833b Control register bit D8 for normal operation
  WriteRegistera(SINE);  // Write '0' to AD9833a Control register to set SINE wave  
}

void AD9833_sleep() {   // Write '1' to both AD9833 D7 for sleep
    WriteRegister(0x180); 
}

// Set the waveform registers in the AD9833a.
void AD9833asetWaveform(int Waveform) {
  WriteRegistera(Waveform);             // Exit & Reset to SINE, SQUARE or TRIANGLE
}

// Set the waveform registers in the AD9833b.
void AD9833bsetWaveform(int Waveform) {
  WriteRegisterb(Waveform);             // Exit & Reset to SINE, SQUARE or TRIANGLE
}

// Set the frequency and waveform registers in the AD9833a (SINE).
void AD9833asetFrequency(float frequency) {
  unsigned long FreqWord = long(frequency * 10.7374);

  int MSB = (int)((FreqWord & 0xFFFC000) >> 14);    //Only lower 14 bits are used for data
  int LSB = (int)(FreqWord & 0x3FFF);
  
  //Set control bits 15 and 14 to 0 and 1, respectively, for frequency register 0
  LSB |= 0x4000;
  MSB |= 0x4000; 
  
  WriteRegistera(0x2100);   
  WriteRegistera(LSB);                  // Write lower 16 bits to AD9833 registers
  WriteRegistera(MSB);                  // Write upper 16 bits to AD9833 registers.
  WriteRegistera(0xC000);               // Phase register=0º
}

// Set the frequency and waveform registers in the AD9833b (SQUARE).
void AD9833bsetFrequency(float frequency) {
  unsigned long FreqWord = 2* long(frequency * 10.7374);
  int LFcor = 1;
if (frequency < LFlim){LFcor = HFavg * 7;} //phase correction for Low Frequency sampling
  int MSB = (int)((FreqWord & 0xFFFC000) >> 14);    //Only lower 14 bits are used for data
  int LSB = (int)(FreqWord & 0x3FFF);
  
  //Set control bits 15 and 14 to 0 and 1, respectively, for frequency register 0
  LSB |= 0x4000;
  MSB |= 0x4000; 
  
  WriteRegisterb(0x2100);   
  WriteRegisterb(LSB);                  // Write lower 16 bits to AD9833 registers
  WriteRegisterb(MSB);                  // Write upper 16 bits to AD9833 registers.
  uint16_t phas_corr = uint16_t(frequency / 256 * LFcor);   //Phase correction for high frequencies
  WriteRegisterb(0xC000 + phas_corr); 
}

void WriteRegister(int dat) { // SPI write to both AD9833
  digitalWrite(FSYNCa, LOW);           // Set FSYNCa low before writing to AD9833 registers
  digitalWrite(FSYNCb, LOW);           // Set FSYNCb low before writing to AD9833 registers
  //_delay_us(1);                        // Give AD9833 time to get ready to receive data.
  
  SPI.transfer16(dat);   

  digitalWrite(FSYNCa, HIGH);          //Write done. Set FSYNC1 high
  digitalWrite(FSYNCb, HIGH);          //Write done. Set FSYNC1 high
}

void WriteRegistera(int dat) { // SPI write to AD9833a (sine wave)
  digitalWrite(FSYNCa, LOW);           // Set FSYNC1 low before writing to AD9833 registers
  //_delay_us(1);               // Give AD9833 time to get ready to receive data.
  SPI.transfer16(dat);   

  digitalWrite(FSYNCa, HIGH);          //Write done. Set FSYNC1 high
}

void WriteRegisterb(int dat) { // SPI write to AD9833b (square wave)
  digitalWrite(FSYNCb, LOW);           // Set FSYNC1 low before writing to AD9833 registers
  //_delay_us(1);               // Give AD9833 time to get ready to receive data.
  SPI.transfer16(dat);    

  digitalWrite(FSYNCb, HIGH);          //Write done. Set FSYNC1 high
}

void variableSet(){
//Serial.println("Insira dados teste; ");

while(!Serial.available()){}
received = Serial.read();

switch (received) {
  case 'f':
  case 'F':
     freqi = Serial.parseInt();
     freqf = freqi;
     freq = freqi;
     freqi = constrain(freqi, 20, 10000);
     if (Serial.read() == '\n' || Serial.read() == '\r') {}
     break;
  case 't':
  case 'T':
    NPTS = Serial.parseInt();
    if (Serial.read() == '\n' || Serial.read() == '\r') {}
     break;
   case 's':
   case 'S':
     Ts = Serial.parseInt();
     if (Serial.read() == '\n' || Serial.read() == '\r') {}
     break;
  case 'r':
  case 'R':
    NPTSA = 0;
    calibFlag = 0;
    if (Serial.read() == '\n' || Serial.read() == '\r') {}
    break;
    
  case 'c':
  case 'C':
    NPTSA = 0;
    calibFlag = 1;
    break;  

}

}


void writetoEEPROM(int adress,int number){
  
  byte byte1 = (number >> 8) & 0xFF;
  byte byte2 = number & 0xFF;
  
  EEPROM.write(adress, byte1);
  EEPROM.write(adress + 1 , byte2);
  
  }

 int readfromEEPROM(int adress){
  byte byte1 = EEPROM.read(adress);
  byte byte2 = EEPROM.read(adress + 1);
  int result = (byte1 << 8 ) | byte2;  // Use | instead of +

  return result;
}
