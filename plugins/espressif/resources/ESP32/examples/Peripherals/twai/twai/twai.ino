// CAN (TWAI) test in "no ack" mode: receives its own frames. Connect GPIO 4 (TX) to 5 (RX).

#include <driver/twai.h>

bool test( uint32_t id, bool extended, bool remote, int length )
{
  twai_message_t tx = {};
  tx.identifier = id;
  tx.extd = extended;
  tx.rtr  = remote;
  tx.self = 1;       // Receive it as well
  tx.data_length_code = length;
  for( int i=0; i<length; i++ ) tx.data[i] = remote ? 0 : id*(i+1);

  twai_message_t rx = {};
  bool ok = twai_transmit( &tx, pdMS_TO_TICKS(100) ) == ESP_OK
         && twai_receive( &rx, pdMS_TO_TICKS(100) ) == ESP_OK
         && rx.identifier == id && rx.extd == extended && rx.rtr == remote
         && rx.data_length_code == length && !memcmp( rx.data, tx.data, 8 );

  Serial.printf("%s %s frame, id 0x%lX: %s\n", extended ? "Extended" : "Standard", remote ? "remote" : "data", id, ok ? "ok" : "error");
  return ok;
}

void setup()
{
  Serial.begin(115200);

  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT( GPIO_NUM_4, GPIO_NUM_5, TWAI_MODE_NO_ACK );
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  ESP_ERROR_CHECK( twai_driver_install( &general, &timing, &filter ) );
  ESP_ERROR_CHECK( twai_start() );

  bool ok = test( 0x123, false, false, 8 );
  ok &= test( 0x18DAF110, true, false, 3 );
  ok &= test( 0x456, false, true, 0 );
  Serial.println( ok ? "PASS" : "FAIL");
}

void loop() { delay(1000); }
