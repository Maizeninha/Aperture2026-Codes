#ifndef __I2CMUX_H__
#define __I2CMUC_H__

#include "main.h"
#include <Wire.h>

class i2cmux
{
private:
    /* data */
    int16_t nowPort = 0, initied = 0;
    

public:
    TwoWire *wi;
    i2cmux(TwoWire *_wi);
    ~i2cmux();
    int8_t init();
    int8_t setPort(uint8_t port);
};




#endif