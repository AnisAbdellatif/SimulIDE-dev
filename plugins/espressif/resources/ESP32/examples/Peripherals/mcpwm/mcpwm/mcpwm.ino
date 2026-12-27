// MCPWM test: servo signal at GPIO 4, measured at GPIO 18. Connect GPIO 4 to 18.

#include <driver/mcpwm_prelude.h>

mcpwm_cmpr_handle_t comparator;

bool waitLevel( int level )
{
  uint32_t start = micros();
  while( digitalRead( 18 ) != level ) if( micros()-start > 50000 ) return false;
  return true;
}

int measurePulse() // Not pulseIn(): it depends on the CPU cycle counter
{
  if( !waitLevel( LOW ) || !waitLevel( HIGH ) ) return 0;
  uint32_t start = micros();
  return waitLevel( LOW ) ? micros()-start : 0;
}

void setup()
{
  Serial.begin(115200);
  pinMode( 18, INPUT );

  mcpwm_timer_config_t timerConfig = {};
  timerConfig.clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timerConfig.resolution_hz = 1000000;   // 1 us
  timerConfig.period_ticks  = 20000;     // 50 Hz
  timerConfig.count_mode    = MCPWM_TIMER_COUNT_MODE_UP;
  mcpwm_timer_handle_t timer;
  ESP_ERROR_CHECK( mcpwm_new_timer( &timerConfig, &timer ) );

  mcpwm_operator_config_t operConfig = {};
  mcpwm_oper_handle_t oper;
  ESP_ERROR_CHECK( mcpwm_new_operator( &operConfig, &oper ) );
  ESP_ERROR_CHECK( mcpwm_operator_connect_timer( oper, timer ) );

  mcpwm_comparator_config_t cmpConfig = {};
  cmpConfig.flags.update_cmp_on_tez = true;
  ESP_ERROR_CHECK( mcpwm_new_comparator( oper, &cmpConfig, &comparator ) );
  mcpwm_comparator_set_compare_value( comparator, 1000 );

  mcpwm_generator_config_t genConfig = {};
  genConfig.gen_gpio_num = 4;
  mcpwm_gen_handle_t gen;
  ESP_ERROR_CHECK( mcpwm_new_generator( oper, &genConfig, &gen ) );
  mcpwm_generator_set_action_on_timer_event( gen,
    MCPWM_GEN_TIMER_EVENT_ACTION( MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH ) );
  mcpwm_generator_set_action_on_compare_event( gen,
    MCPWM_GEN_COMPARE_EVENT_ACTION( MCPWM_TIMER_DIRECTION_UP, comparator, MCPWM_GEN_ACTION_LOW ) );

  ESP_ERROR_CHECK( mcpwm_timer_enable( timer ) );
  ESP_ERROR_CHECK( mcpwm_timer_start_stop( timer, MCPWM_TIMER_START_NO_STOP ) );

  bool ok = true;
  for( int pulse : { 1000, 1500, 2000 } )
  {
    mcpwm_comparator_set_compare_value( comparator, pulse );
    delay(45);                                        // New value used from next period
    int measured = measurePulse();
    Serial.printf("Pulse: %d us (%d)\n", measured, pulse );
    if( abs( measured-pulse ) > pulse/20 ) ok = false; // 5%: micros() is about 1% slow in ESP32-S3
  }
  Serial.println( ok ? "PASS" : "FAIL");
}

void loop() { delay(1000); }
