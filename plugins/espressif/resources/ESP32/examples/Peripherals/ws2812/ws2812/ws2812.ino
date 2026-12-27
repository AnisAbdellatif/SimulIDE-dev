// RMT test: moves red, green and blue along a strip of 3 WS2812.

#if CONFIG_IDF_TARGET_ESP32C3
#define STRIP_PIN 10
#else
#define STRIP_PIN 18
#endif

rmt_data_t strip[3*24]; // More than one RMT memory block

void setLed( int led, uint32_t grb )
{
  for( int bit=0; bit<24; bit++ ) // At 10 MHz: 0.8 + 0.4 us for 1, 0.4 + 0.8 us for 0
  {
    bool one = grb & (0x800000 >> bit);
    rmt_data_t &d = strip[led*24+bit];
    d.level0 = 1; d.duration0 = one ? 8 : 4;
    d.level1 = 0; d.duration1 = one ? 4 : 8;
  }
}

void setup()
{
  Serial.begin(115200);
  if( !rmtInit( STRIP_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000 ) ) Serial.println("FAIL: rmtInit");
}

void loop()
{
  static int step = 0;
  const uint32_t colors[] = { 0x00FF00, 0xFF0000, 0x0000FF }; // Red, green, blue

  for( int led=0; led<3; led++ ) setLed( led, colors[(led+step)%3] );
  bool ok = rmtWrite( STRIP_PIN, strip, 3*24, 100 );
  if( step++ == 0 ) Serial.println( ok ? "PASS" : "FAIL: rmtWrite");
  delay(500);
}
