#ifndef __COM_H__
#define __COM_H__
#include "main.h"

class Com{
    private:
    int16_t nr, ns;
    unsigned long baudrate;
    SerialUART* serial; 
    
    public:
        int16_t info[100];
        int16_t msg[100];
        Com(int16_t _nr, int16_t _ns, unsigned long _baudrate, SerialUART* _serial);
        ~Com();
        void init();
        void send();
        void receive();
};
    
void receive_data(float* speeds);

#endif