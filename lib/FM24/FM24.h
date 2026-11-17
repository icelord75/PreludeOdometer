#ifndef FM24_H
#define FM24_H

#include <Arduino.h>

#ifndef TWI_FREQ
#define TWI_FREQ 100000L    // 100 KHz (max 400 KHz)
#endif

#define USE_INTERNAL_PULLUP 1

// Bus wait limit (loop iterations, ~25 ms @16MHz). Prevents hang on a stuck/disconnected bus.
#define TWI_TIMEOUT 0xFFFF
#define TWI_STATUS_TIMEOUT 0xFF

// TWI Actions
#define TWI_START           0
#define TWI_RESTART         1
#define TWI_STOP            2
#define TWI_TRANSMIT        3
#define TWI_RECEIVE_ACK     4
#define TWI_RECEIVE_NACK    5

// TWI status codes
#define TW_START_OK       0x08
#define TW_REP_START_OK   0x10
#define TW_MT_SLA_ACK     0x18
#define TW_MT_DATA_ACK    0x28
#define TW_MR_SLA_ACK     0x40
#define TW_MR_DATA_ACK    0x50
#define TW_MR_DATA_NACK   0x58

// Twi init
inline void twi_start(uint32_t twi_freq = TWI_FREQ)
{
#if(USE_INTERNAL_PULLUP)
  // activate internal pullups for twi.
  DDRC  &=  ~ (( 1  <<  4 ) | ( 1  <<  5 )) ;
  PORTC  |=  ( 1  <<  4 ) | ( 1  <<  5 );
#endif

  // set TWI Freq
  TWSR &= ~(_BV(TWPS0) | _BV(TWPS1)); // clear prescaler bits
  TWBR = ((F_CPU / twi_freq) - 16) / 2;
}

// Reset TWI hardware after a bus timeout
inline void twi_recover()
{
  TWCR = 0;
  TWCR = _BV(TWEN);
}

// perform TWI action and wait for TWCR change
// return status code (TWI_STATUS_TIMEOUT on bus timeout)
inline uint8_t twi(uint8_t action)
{
  switch (action)
  {
    case TWI_START:
    case TWI_RESTART:
      TWCR = _BV(TWSTA) | _BV(TWEN) | _BV(TWINT);
      break;
    case TWI_STOP:
      TWCR = _BV(TWSTO) | _BV(TWEN) | _BV(TWINT);
      break;
    case TWI_TRANSMIT:
      TWCR = _BV(TWEN) | _BV(TWINT);
      break;
    case TWI_RECEIVE_ACK:
      TWCR = _BV(TWEN) | _BV(TWINT) | _BV(TWEA);
      break;
    case TWI_RECEIVE_NACK:
      TWCR = _BV(TWEN) | _BV(TWINT);
      break;
  }
  uint16_t t = TWI_TIMEOUT;
  if (action == TWI_STOP) {
    // wait until STOP condition is executed
    while (TWCR & _BV(TWSTO)) {
      if (--t == 0) { twi_recover(); return TWI_STATUS_TIMEOUT; }
    }
    return 0;
  }
  while (!(TWCR & _BV(TWINT))) {
    if (--t == 0) { twi_recover(); return TWI_STATUS_TIMEOUT; }
  }
  return (TWSR & 0xF8);
}

inline bool twi_begin()
{
  uint8_t s = twi(TWI_START);
  return (s == TW_START_OK) || (s == TW_REP_START_OK);
}

// transmit address or data byte via TWI
// return 1 with success, 0 - error
inline bool transmit_byte_I2C(uint8_t data, uint8_t OK_code)
{
  TWDR = data;
  return (OK_code == twi(TWI_TRANSMIT));
}

// read data from TWI
// return 1 with success, 0 - error
inline bool receive_byte_I2C(uint8_t* ptr, bool ack)
{
  bool res_code;
  if (ack) res_code = (TW_MR_DATA_ACK == twi(TWI_RECEIVE_ACK));
  else res_code = (TW_MR_DATA_NACK == twi(TWI_RECEIVE_NACK));
  if (res_code) *ptr = TWDR;
  return res_code;
}


// write data bytes to FRAM
// disk - 0x50-0x57, startAddress - 0x00 - 0xFF, data - data ptr, len - sizeof(data)
// return true on success, false on error
inline bool FM24C_write(uint8_t disk, uint8_t startAddress, const void *data, unsigned int len) {
  const uint8_t* ptr = (const uint8_t*) data;
  bool twi_OK = twi_begin();
  if (twi_OK) twi_OK = transmit_byte_I2C(disk << 1, TW_MT_SLA_ACK);
  if (twi_OK) twi_OK = transmit_byte_I2C(startAddress, TW_MT_DATA_ACK);

  while (twi_OK && len) {
    twi_OK = transmit_byte_I2C(*ptr, TW_MT_DATA_ACK);
    ptr++;
    len--;
  }

  twi(TWI_STOP);
  return twi_OK;
}


// read data bytes from FRAM
// disk - 0x50-0x57, startAddress - 0x00 - 0xFF, data - data ptr, len - sizeof(data)
// return true when all len bytes were read, false on error
inline bool FM24C_read(uint8_t disk, uint8_t startAddress, void *data, unsigned int len) {
  uint8_t *p = (uint8_t*)data;

  bool twi_OK = twi_begin();
  if (twi_OK) twi_OK = transmit_byte_I2C(disk << 1, TW_MT_SLA_ACK);
  if (twi_OK) twi_OK = transmit_byte_I2C(startAddress, TW_MT_DATA_ACK);

  if (twi_OK) {
    twi_OK = twi_begin(); // repeated START
    if (twi_OK) twi_OK = transmit_byte_I2C(((disk << 1) | 1), TW_MR_SLA_ACK);
    for (unsigned int i = 0; twi_OK && i < len; i++, p++) {
      twi_OK = receive_byte_I2C(p, i < (len - 1));
    }
  }
  twi(TWI_STOP);
  return twi_OK;
}

#endif
