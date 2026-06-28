#include "i2cmux.h"

i2cmux::i2cmux(TwoWire *_wi){
    wi = _wi;
}
i2cmux::~i2cmux(){
    wi->end();
}
int8_t i2cmux::init(){
    if(initied) return 0;
    wi->beginTransmission(0x70);
    wi->write(0b11111111);
    int8_t error = wi->endTransmission();
    delay(10);

    setPort(0);

    initied = 1;
    return  error;
}
int8_t i2cmux::setPort(uint8_t port){
    if(port == nowPort) return 0;
    //if(port < 0 || port > 7) return;
    wi->beginTransmission(0x70);
    uint8_t data = 0;
    data |= (1 << port);
    wi->write(data);
    int8_t error = wi->endTransmission();
    if(error){
        return error;
    }
    nowPort = port;
    return 0;
}