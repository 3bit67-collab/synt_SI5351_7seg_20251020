//#define ENCODER_DO_NOT_USE_INTERRUPTS
// Atmel328-Nano module -synth generator + dispMAX7219 7 Seg tube + encoder [20200317 - 20251020] PLL. () 
// Last update = 20261227
// New text menu 
#include <Encoder.h>
#include <Wire.h>
#include <Arduino.h>
#include <RWE_si5351.h>
//#include <LedPrint.h>
#include "LedControl.h"
#include <EEPROMex.h>

// v1.17
const long verzia=117;
/*
 pin 12 is connected to the  DataIn 
 pin 11 is connected to the  CLK 
 pin 10 is connected to      LOAD 
 We have only a single MAX72XX.
///
*/
// Pins: DIN = 12, CLK = 13, CS = 11, Number of devices = 1
LedControl lc=LedControl(12,13,11, 1); 


const boolean initEn=0, debugEn=false;
const int button1 = 6; // Enter
const int button2 = 7; // Menu

// PE4302 attenuator module, serial mode
const byte attClkPin  = 5; // CLK
const byte attDataPin = 8; // DATA
const byte attLePin   = 9; // LE (latch)
const byte attenMax   = 63; // 63 * 0.5 dB = 31.5 dB

// Si5351 output level: the chip has only 4 drive currents. Index 0 = strongest.
const enum si5351_drive siDrive[] = {SI5351_DRIVE_8MA, SI5351_DRIVE_6MA, SI5351_DRIVE_4MA, SI5351_DRIVE_2MA};
const byte siDriveMa[] = {8, 6, 4, 2}; // same order, for display
const byte attenSiMax  = 3;
// CLK1 constant level: 4 mA is the closest step to 70 % of the 8 mA amplitude (into 50 ohm)
const enum si5351_drive clk1Drive = SI5351_DRIVE_4MA;

const byte superKrokMax=30; 
const long bands[] = {1000000, 3750000, 7100000, 10000000, 14100000, 21350000, 27555000, 100000000, 145650000, 200000000};
const byte bandIdxMax=9; // 0-8 = {9}
#define timemSeconds 1 //milisecunda
//Konstanty 

int timeX = 1200; // mS waiting time for Go-Home Freq-on-Display
byte superkrok =7, superkrokOrg=7;// tunning speed krok 
byte raster=0; //pocitadlo preladeny krokov enkodera kym inkremetuje freqx +1. (posuperkrok)  
byte mode =4;
byte maxmenu =5;// 0=Freq,1=Step,2=Speed,3=Band,4=Atten S (Si5351),5=Atten P (PE4302)
int buttonState = 0;
byte menu = 0, bandIdx=2;
byte atten=0; // PE4302 attenuation in 0.5 dB steps (0-63 = 0-31.5 dB)
byte attenSi=0; // Si5351 CLK0 level, index to siDrive[] (0 = 8 mA = max output)
//display digits 
byte firstnum=0;
byte secondnum=0;
byte thirdnum=0;
byte fournum=0;
byte fivenum=0;
byte sixnum=0;
byte sevennum=0;
byte eightnum=0;

Si5351 si5351;
Encoder myEnc(2, 3);
//2 - zlta, 3 - cervena

 long lastTrigger, xtimer2, menutimer = 0, resettimer=0, savetimer=0;
 long now = millis();
boolean change=false , nonZeroMenu=false, menuTimerActive=false;
unsigned long  offset=0, rx=0;
long stepx=1000; // nasobitel frekvencie 
const int eeStepAddr=4; // EEPROM address of saved step (frequency is at 0-3)



long freqx =3756000; // default frekvencia
unsigned long lastButtonPress = 0;
const unsigned long debounceDelay = 50;  // 50ms key debounce

struct config_t{ // pre int32 eeprom variables
  int_fast32_t fx;
}configuration;


void setup() {
  pinMode(button1, INPUT);
  pinMode(button2, INPUT);
  pinMode(attClkPin, OUTPUT);
  pinMode(attDataPin, OUTPUT);
  pinMode(attLePin, OUTPUT);
  digitalWrite(attClkPin, LOW);
  digitalWrite(attLePin, LOW);
  sendAtten(atten);
  
     //myLed.setIntensity(1);
  Serial.begin(115200);
  si5351.init(SI5351_CRYSTAL_LOAD_8PF, 0);
  si5351.set_pll(SI5351_PLL_FIXED, SI5351_PLLA);
  si5351.set_freq(100000000ULL, SI5351_PLL_FIXED, SI5351_CLK0);
  si5351.set_freq(100000000ULL, SI5351_PLL_FIXED, SI5351_CLK1);
  sendAttenSi(attenSi);                            // CLK0 regulated
  si5351.drive_strength(SI5351_CLK1, clk1Drive);   // CLK1 constant
  lc.shutdown(0,false);
  /* Set the brightness to a medium values */
  lc.setIntensity(0,1);
  /* and clear the display */
     
  if (initEn==1){ //Need to be EN manualy 
    // Inicializuj ram ak initEn =1 
      while (!eeprom_is_ready());
      EEPROM.writeLong(0,3756000);  
      EEPROM.writeLong(eeStepAddr,stepx);
  }
  
   // citaj poslednu frek            
  freqx=EEPROM.readLong(0);
  loadStep();   // citaj posledny krok
  lc.clearDisplay(0);
  send2disp(verzia); //verzia na display
  lc.setChar (0,1,'.',true); // Changes[/b]
  Serial.print("v");
  Serial.println(verzia);
  //lc.setChar(0, 7, 'u', false);
 lc.setRow(0,7,B00000000);
 lc.setRow(0,6,B00000000);
 lc.setRow(0,5,B00000000);
 lc.setRow(0,4,B00000000);
 lc.setRow(0,3,B00011100);
 //lc.setRow(0,3,B00000000);
 
    thirdnum  = verzia/100%10;
    secondnum = verzia/10%10;
    firstnum  = verzia%10;
   lc.setDigit(0,2,thirdnum,true);
    lc.setDigit(0,1,secondnum,false);
    lc.setDigit(0,0,firstnum,false);
 
  delay(1500);
  send2disp(freqx);
  /*  delay(2000);
  lc.clearDisplay(0);
  lc.setChar(0, 7, 'H', false);
  delay(1000);
  */
  /*
   //inicializuj 10 pozicii eeprom  vychodziu frekvenciu 3.773.000 hz
   for (byte i=1; i<11; i++){
        while (!eeprom_is_ready());
        EEPROM.writeLong(i*4,3773000);       
   }
  */ 
}


// Restore saved step. Only 1, 10, ... 10000000 is valid; an empty or old EEPROM keeps the default.
void loadStep(){
  long saved = EEPROM.readLong(eeStepAddr);
  for (long s=1; s<=10000000; s*=10) {
    if (saved == s) {stepx = saved;}
  }
}

void send2disp( long countnumber){ 
 if(countnumber<100000000){   
    eightnum = ((countnumber/10000000)%10);
    sevennum =   countnumber/1000000%10;
    sixnum =     countnumber/100000%10;
    fivenum =    countnumber/10000%10;
    fournum =    countnumber/1000%10;
    thirdnum =   countnumber/100%10;
    secondnum =  countnumber/10%10;
    firstnum =   countnumber%10;
  }
  else
  {
    eightnum = ((countnumber/100000000)%10);
    sevennum =   countnumber/10000000%10;
    sixnum =     countnumber/1000000%10;
    fivenum =    countnumber/100000%10;
    fournum =    countnumber/10000%10;
    thirdnum =   countnumber/1000%10;
    secondnum =  countnumber/100%10;
    firstnum =   countnumber/10%10;
  }
  
 if(countnumber<100000000){
    lc.setDigit(0,7,eightnum,false);
    lc.setDigit(0,6,sevennum,true);
    lc.setDigit(0,5,sixnum,false);
    lc.setDigit(0,4,fivenum,false);  
    lc.setDigit(0,3,fournum,true);
    lc.setDigit(0,2,thirdnum,false);
    lc.setDigit(0,1,secondnum,false);
    lc.setDigit(0,0,firstnum,false);
    }
    else
    {
    lc.setDigit(0,7,eightnum,false);
    lc.setDigit(0,6,sevennum,false);
    lc.setDigit(0,5,sixnum,true);
    lc.setDigit(0,4,fivenum,false);  
    lc.setDigit(0,3,fournum,false);
    lc.setDigit(0,2,thirdnum,true);
    lc.setDigit(0,1,secondnum,false);
    lc.setDigit(0,0,firstnum,false);    
    if (stepx==1) {stepx=10;}  
    }
    //lc.clearDisplay(0);
    send2PLL(freqx);
}

unsigned long position  = 1; //-999


void send2PLL(long fqx){
si5351.set_freq(fqx*100ULL, 0ULL, SI5351_CLK0);    //set frekvenciu do PLL
  // CLK1 follows CLK0 on its own PLL (PLLB). Written only when the frequency changes,
  // because this runs on every loop pass and extra I2C traffic would slow the tuning.
  static long lastClk1 = 0;
  if (fqx != lastClk1) {
    si5351.set_freq(fqx*100ULL, 0ULL, SI5351_CLK1);
    lastClk1 = fqx;
  }
}

// Send attenuation to PE4302, halfDb = 0-63 in 0.5 dB steps.
// Write only, there is no reply to wait for, so a missing module cannot block the program.
void sendAtten(byte halfDb){
  if (halfDb > attenMax) {halfDb = attenMax;}
  digitalWrite(attLePin, LOW);
  shiftOut(attDataPin, attClkPin, MSBFIRST, halfDb); // PE4302 keeps the last 6 bits
  digitalWrite(attLePin, HIGH);                      // latch new value
  delayMicroseconds(1);
  digitalWrite(attLePin, LOW);
}

// Set Si5351 CLK0 output level, idx = 0-3 (8, 6, 4, 2 mA)
void sendAttenSi(byte idx){
  if (idx > attenSiMax) {idx = attenSiMax;}
  si5351.drive_strength(SI5351_CLK0, siDrive[idx]);
}

// Show PE4302 attenuation in dB, e.g. "APE  31.5"
void dispAtten(byte halfDb){
  byte dB = halfDb/2;
  lc.setChar(0, 7, 'A', false);
  lc.setChar(0, 6, 'P', false);
  lc.setChar(0, 5, 'E', false);
  lc.setRow(0,4,B00000000);
  lc.setRow(0,3,B00000000);
  if (dB > 9) {lc.setDigit(0,2,dB/10,false);}
  else        {lc.setRow(0,2,B00000000);}
  lc.setDigit(0,1,dB%10,true);
  lc.setDigit(0,0,(halfDb%2)*5,false);
}

// Show Si5351 CLK0 drive current in mA, e.g. "ASi    8"
void dispAttenSi(byte idx){
  lc.setChar(0, 7, 'A', false);
  lc.setChar(0, 6, '5', false);  // S
  lc.setRow(0,5,B00010000);      // i
  for (byte i=1; i<5; i++) {lc.setRow(0,i,B00000000);}
  lc.setDigit(0,0,siDriveMa[idx],false);
}

void loop() {

 //Serial.println(now); 
   long newPos = myEnc.read();
     
   if (newPos != position) { // shift posun enkodera  
    raster++;
    // handle what Menu to display based on menu value
      if (menu==0){                // #Ladenie FREKVENCIE. 
         if (raster > superkrok) { //cakaj kym Raster naplni Superkrok 
            if (newPos < position) { 
                if (freqx - stepx >0){
                   
                   freqx-=stepx;
                   if  (freqx>300000000 ){
                        freqx=1;
                        stepx=1000000;
                     }
                } else
                {
                  if (stepx>10){
                    //  stepx/=10;
                  }
                }
            } else
            {
               if (freqx +stepx <300000000){               
                   freqx+=stepx;
               } else 
               {
                  if (stepx<1000000){
                      stepx*=10;
                  }
               }  
            }
           raster=0;
           position=newPos; 
           send2disp(freqx); //  Freq. na display           
         }   

         now = millis();
         // send freq to synth kazdych 10ms                   //set frekvenciu do PLL                          
         if(now - lastTrigger > (timemSeconds*10)) {                
            si5351.set_freq(freqx*100ULL, 0ULL, SI5351_CLK0);    
            lastTrigger=now;    
            change=true;
            xtimer2=now;    

            //DEBUG
            if (raster == superkrok){
             if (debugEn==true){  
               Serial.print("freq         : ");
               Serial.println(freqx);  
            /* Serial.print("raster       : ");
               Serial.println(raster);   
               Serial.print("superkrok    : ");
               Serial.println(superkrok); 
            */ 
                  Serial.print("stepx        : ");
               Serial.println(stepx); 
               Serial.print("New Position : ");
               Serial.println(newPos); 
               Serial.println("===============");                                    
             }
          }//END DEBUG 
         }
      }

      if (menu==1){                                   // nastav #krok 
             if (raster > 30) {               
                if (newPos > position){
                   if (stepx >9){
                       stepx/=10;
                   }
                }
                else{
                   if (stepx <10000000){
                       stepx*=10;
                   }
                }
               raster=0;   
              // menutimer=millis();               
            }            
          
      }
      
      if (menu==2){          // nastav Tuning speed
            if (raster > superkrok) {
               if (newPos < position){
                   if (superkrok >1){superkrok--;}
                } else
                {
                  if (superkrok <superKrokMax){superkrok++;}
                }
              raster=0; 
              // menutimer=millis();                              
            } 
            superkrokOrg=superkrok;
                              
      }

      
      if (menu==3){                                   // Nastav Band
            if (raster > superkrok) {
               if (newPos < position){
                  if (bandIdx >0){bandIdx --;}
                } else
                {
                  if (bandIdx <bandIdxMax){bandIdx++;}
                }
            raster=0;  
            if (debugEn==true){             
               Serial.print("superkrok  :") ;
               Serial.println(superkrok); 
            }
           //  menutimer=millis();     
            }
                         
      }

      if (menu==4){                                   // Nastav Atten S (Si5351 CLK0)
            if (raster > superkrok) {
               if (newPos < position){
                  if (attenSi >0){attenSi--;}
                } else
                {
                  if (attenSi <attenSiMax){attenSi++;}
                }
               raster=0;
               sendAttenSi(attenSi);
            }
      }

      if (menu==5){                                   // Nastav Atten P (PE4302, 0.5 dB krok)
            if (raster > superkrok) {
               if (newPos < position){
                  if (atten >0){atten--;}
                } else
                {
                  if (atten <attenMax){atten++;}
                }
               raster=0;
               sendAtten(atten);
            }
      }

      position=newPos;  
      menutimer=millis();
      //reset to default menu after timeout          
   } // > END # Encoder shift blok <
       
    now = millis();    
   // IDLE TIME timer 1,5 sec =>  Menu = frekvencia  Encoder IDLE time
   if (menuTimerActive==true){
      Serial.println("menuTimerActive = true ");
      if(now - menutimer > (timemSeconds*timeX)) {     
        if (debugEn==true){  
            Serial.print("now : ");
            Serial.println(now); 
            Serial.print("timer : ");
            Serial.println(menutimer); 
            Serial.print("timeX : ");
            Serial.println(timeX); 
            Serial.print("time ms x : ");
            Serial.println(timemSeconds); 
            
            Serial.print("now-timer = ");
            Serial.println(now-menutimer); 
        }

         menutimer=millis(); 
         menu=0;
           lc.clearDisplay(0);
            lc.setRow(0,5,B01000111);     // F
            lc.setRow(0,4,B00000101);     // r
            lc.setChar(0, 3, 'E', false); // E
            lc.setRow(0,2,B01110011);     // q        
            delay(500);
            menuTimerActive=false;      
         //rPos=(int)(freqx/1000);          
         send2disp(freqx); //
         timeX=2000; 
         superkrok=superkrokOrg; 
      }   
   }



                                    //Display hodnoty podla vybrateho menu 
   switch (menu) {       // handle display in nochange state
           case 0: 
              send2disp(freqx);  // frekvencia
              break;
           case 1: 
              send2disp(stepx); // krok
              break;
           case 2: 
             send2disp(superkrok); // rychlost ladenia
              break;
           case 3: 
            freqx=(bands[bandIdx]);
             send2disp(freqx);   // bands ladenia
               if (debugEn==true){  
                  Serial.print("band         : ");
                  Serial.println(freqx);              
               } 
              break;
           case 4: 
              dispAttenSi(attenSi);  // Si5351 CLK0 v mA
              break;
           case 5: 
              dispAtten(atten);  // PE4302 utlm v dB
              break;
   }    

   //Obsluz Tlacidla a timere
                                                         //Button: ENTER
   buttonState = digitalRead(button1);
   if (buttonState == HIGH) {
          menu=0;          
          //now = millis();
          resettimer=now; 
          savetimer=now;
          //send2disp(freqx);           
         delay(100);
         while (digitalRead(button1) == HIGH) {          
           delay(10); // Do nothing, keep checking the button state
           now = millis();

            if(now - resettimer > (timemSeconds*6000)) {  //dlhy RESET drz 6 sekundy                                      
               freqx=3750000; // default frekcencia
               stepx=100; newPos=0; position=0;  
                  lc.clearDisplay(0);         //Reset
                  lc.setRow(0,4,B00000101);     // r
                  lc.setChar(0, 3, 'E', false); // E
                  lc.setChar(0, 2, '5', false); // S
                  lc.setChar(0, 1, 'E', false); // E
                  lc.setRow(0,0,B00001111);     // t  
                 // EEPROM.writeLong(0,freqx);                       
               delay(1000);
               menutimer=now;
            }else 
            {
               if(now - savetimer > (timemSeconds*3000)) {  // RESET hold 3 sekundy                      
               EEPROM.writeLong(0,freqx);                   // SAVE last frequency in init EEPROM
               EEPROM.writeLong(eeStepAddr,stepx);          // SAVE step
                   lc.clearDisplay(0);          //SAvE                
                  lc.setChar(0, 7, '5', false); //S
                  lc.setChar(0, 6, 'A', false); //A
                   lc.setRow(0,5,B00011100);    //v
                  lc.setChar(0, 4, 'E', false); //E
                  savetimer=now; 
                   delay(1000);
                   menutimer=now;
               } else
                 {                                       // kratky Enter < 3s
                   lc.clearDisplay(0);          //Enter
                  lc.setChar(0, 6, 'E', false); // E
                  lc.setRow(0,5,B00010101);     // n  
                  lc.setRow(0,4,B00001111);     // t  
                  lc.setChar(0, 3, 'E', false); // E
                  lc.setRow(0,2,B00000101);     // r
                     if (menu!=0){              
                        menu=0;
                     } 
                  menuTimerActive=false;  
                  superkrok=superkrokOrg;   
                  timeX=2000;                   
                 }   
            } 
         }
            send2disp(freqx);                    
          now = millis();                                               
   } // END Enter Button     

 //                                                        //Button: MENU
   buttonState = digitalRead(button2); 
   if (buttonState == HIGH) {
      menuTimerActive=true; 
      now = millis();
       
    if (millis() - lastButtonPress > debounceDelay){
      menu++;            
      if (menu==2){
         //freqx=1;
         timeX=2000;
         nonZeroMenu=true;
         lc.clearDisplay(0);
         lc.setChar(0, 7, '5', false); //S
         lc.setChar(0, 6, 'P', false); //P
         lc.setChar(0, 5, 'E', false); //E
         lc.setChar(0, 4, 'E', false); //E
         lc.setChar(0, 3, 'd', false); //d
         delay(1000);
      menutimer= millis();    
      }

      if (menu==1){              // Display STEP  
         timeX=2000;
         nonZeroMenu=true;
         lc.clearDisplay(0);
         lc.setChar(0, 3, '5', false); // S
          lc.setRow(0,2,B0001111);     // t
         lc.setChar(0, 1, 'E', false); // E
         lc.setChar(0, 0, 'P', false); // P
         delay(1000);
         menutimer= millis();   
      }      
      send2disp(menu*1000000);            
            
     if (menu==0){                  //Display FREQ  
         if (nonZeroMenu==true){
            lc.clearDisplay(0);
             lc.setRow(0,5,B01000111);    // F
             lc.setRow(0,4,B00000101);    // r
            lc.setChar(0, 3, 'E', false); // E
             lc.setRow(0,2,B01110011);    // q               
            nonZeroMenu=false;
            delay(1000);
            send2disp(freqx); //
         }
      }   

     if (menu==3){                  //Display BAnd  
         if (nonZeroMenu==true){
            superkrokOrg=superkrok;
            lc.clearDisplay(0);
            lc.setChar(0, 5, 'B', false); // B
            lc.setChar(0, 4, 'A', false); // A
             lc.setRow(0,3,B00010101);    // n
            lc.setChar(0, 2, 'd', false); // d
            nonZeroMenu=false;
            delay(1000);
            menutimer= millis();
            freqx=bands[bandIdx]; 
            send2disp(freqx);     
            timeX=3000;  
            superkrok=30;     
         }
      }   

     if (menu==4 || menu==5){       //Display Atten S / Atten P
         superkrok=superkrokOrg;       // Band menu set it to 30
         raster=0;
         lc.clearDisplay(0);
         lc.setChar(0, 7, 'A', false); // A
         lc.setRow(0,6,B00001111);     // t
         lc.setRow(0,5,B00001111);     // t
         lc.setChar(0, 4, 'E', false); // E
         lc.setRow(0,3,B00010101);     // n
         lc.setChar(0, 1, (menu==4) ? '5' : 'P', false); // S or P
         delay(1000);
         menutimer= millis();
         timeX=3000;
      }


      lastButtonPress = millis();
    }    
    if (menu > maxmenu) {menu=0;}  
             
   }  //End Button: MENU
}  
//END 

/* EEPROM MAP
-----------------
0 - 3 = Frequency
-----------------
4 -   = STEP
-----------------
*/