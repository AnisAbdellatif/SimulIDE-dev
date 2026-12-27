// I2S test: reads back what it plays. Connect DOUT to DIN.

#include <ESP_I2S.h>

#define BCLK 4
#define WS   5
#if CONFIG_IDF_TARGET_ESP32C3
#define DOUT 6
#define DIN  7
#else
#define DOUT 16
#define DIN  17
#endif

uint8_t tx[1200];
uint8_t silence[256];
uint8_t rx[30000];

bool test( uint32_t rate, i2s_data_bit_width_t bits, i2s_slot_mode_t mode )
{
  I2SClass i2s;
  i2s.setPins( BCLK, WS, DOUT, DIN );
  bool found = false;

  if( i2s.begin( I2S_MODE_STD, rate, bits, mode ) )
  {
    size_t size = 0;
    i2s.write( tx, sizeof(tx) );
    for( int i=0; i<60 && !found; i++ ) // Data comes back after some silence
    {
      i2s.write( silence, sizeof(silence) );
      size += i2s.readBytes( (char*)rx+size, min( (size_t)480, sizeof(rx)-size ) );
      for( size_t pos=0; pos+sizeof(tx) <= size && !found; pos++ )
        found = !memcmp( rx+pos, tx, sizeof(tx) );
    }
    i2s.end();
  }
  Serial.printf("%lu Hz, %d bits, %s: %s\n", rate, bits, mode == I2S_SLOT_MODE_MONO ? "mono" : "stereo", found ? "ok" : "error");
  return found;
}

void setup()
{
  Serial.begin(115200);
  for( size_t i=0; i<sizeof(tx); i++ ) tx[i] = (i*37 + (i>>8)*11) | 1;

  bool ok = test( 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO );
  ok &= test( 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO );
  ok &= test( 44100, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO );
  Serial.println( ok ? "PASS" : "FAIL");
}

void loop() { delay(1000); }
