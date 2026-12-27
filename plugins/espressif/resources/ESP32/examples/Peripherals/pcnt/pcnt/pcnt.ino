// Pulse counter test. Connect GPIO 18 to 4 (pulses) and GPIO 16 to 5 (direction).

#include <driver/pulse_cnt.h>

pcnt_unit_handle_t unit;
volatile int reached = 0;

bool IRAM_ATTR onReach( pcnt_unit_handle_t, const pcnt_watch_event_data_t* event, void* )
{
  reached = event->watch_point_value;
  return false;
}

int countPulses( int pulses, bool up )
{
  digitalWrite( 16, up );
  for( int i=0; i<pulses; i++ )
  {
    digitalWrite( 18, HIGH ); delayMicroseconds(100);
    digitalWrite( 18, LOW );  delayMicroseconds(100);
  }
  int count;
  pcnt_unit_get_count( unit, &count );
  return count;
}

void setup()
{
  Serial.begin(115200);
  pinMode( 18, OUTPUT );
  pinMode( 16, OUTPUT );

  pcnt_unit_config_t unitConfig = {};
  unitConfig.high_limit =  100;
  unitConfig.low_limit  = -100;
  ESP_ERROR_CHECK( pcnt_new_unit( &unitConfig, &unit ) );

  pcnt_chan_config_t chanConfig = {};
  chanConfig.edge_gpio_num  = 4;
  chanConfig.level_gpio_num = 5;
  pcnt_channel_handle_t chan;
  ESP_ERROR_CHECK( pcnt_new_channel( unit, &chanConfig, &chan ) );
  pcnt_channel_set_edge_action( chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD );
  pcnt_channel_set_level_action( chan, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE );

  pcnt_event_callbacks_t callbacks = {};
  callbacks.on_reach = onReach;
  pcnt_unit_add_watch_point( unit, 7 );
  pcnt_unit_register_event_callbacks( unit, &callbacks, nullptr );

  pcnt_unit_enable( unit );
  pcnt_unit_clear_count( unit );
  pcnt_unit_start( unit );

  int up   = countPulses( 10, true );
  int down = countPulses( 14, false );
  Serial.printf("Up: %d (10), down: %d (-4), watch point: %d (7)\n", up, down, reached );
  Serial.println( up == 10 && down == -4 && reached == 7 ? "PASS" : "FAIL");
}

void loop() { delay(1000); }
