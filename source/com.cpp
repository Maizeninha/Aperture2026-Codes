#include "com.h"

Com::Com(int16_t _nr, int16_t _ns, unsigned long _baudrate, SerialUART* _serial){
    nr = _nr;
    ns = _ns;
    baudrate = _baudrate;
    serial = _serial;
}

Com::~Com(){}

void Com::init(){
    serial->begin(baudrate);
    for(int16_t i=0; i<100; i++)info[i]=0;
}

void Com::send(){
    serial->write(0xFF);
    for(int16_t i=0; i<ns; i++){
        int8_t p1 = msg[i]>>8;
        int8_t p2= msg[i];
        serial->write(p1);
        serial->write(p2);
    }
    serial->flush();
}

void Com::receive(){
    
    if(serial->available()<nr*2+1)return;
    if(serial->read() != 255){
        while(serial->available())serial->read();
        return;
    }
    for(int16_t i=0; i<nr; i++){
        int8_t p1 = serial->read();
        int8_t p2 = serial->read();
        info[i] = p1<<8 | p2;
    }

}

void receive_data(float* speeds){
  if(Serial1.available() < 9)return;
  
  if(Serial1.read() != 255){
    while(Serial1.available())Serial1.read();
    return;
    }
    
    for(uint8_t i = 0 ; i < 4 ; i++){
      int16_t data = 0;
      data = Serial1.read();
      data |= (Serial1.read() << 8);
      speeds[i] = 0.104719755 * (float)data;
      Serial.println(speeds[i]);
    }
}