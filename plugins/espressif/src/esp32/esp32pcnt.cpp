/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include "esp32pcnt.h"
#include "esp32pin.h"

// CONF0: enable events
#define THR_ZERO_EN   (1<<11)
#define THR_H_LIM_EN  (1<<12)
#define THR_L_LIM_EN  (1<<13)
#define THR_THRES0_EN (1<<14)
#define THR_THRES1_EN (1<<15)
#define CONF0_RESET   0x3C10

// STATUS: bit 0 is the sign of the count before reaching 0
#define STATUS_NEG    (1<<0)
#define STATUS_THRES1 (1<<2)
#define STATUS_THRES0 (1<<3)
#define STATUS_L_LIM  (1<<4)
#define STATUS_H_LIM  (1<<5)
#define STATUS_ZERO   (1<<6)

Esp32Pcnt::Esp32Pcnt( QemuDevice* mcu, QString name, bool s3, uint64_t memStart, uint64_t memEnd )
         : QemuModule( mcu, name, 0, nullptr, memStart, memEnd )
         , eElement( name )
{
    m_s3 = s3;
    m_unitN      = s3 ? 4    : 8;
    m_irqSource  = s3 ? 41   : 48; // ETS_PCNT_INTR_SOURCE
    m_cntAddr    = s3 ? 0x30 : 0x60;
    m_intAddr    = s3 ? 0x40 : 0x80; // RAW, ST, ENA, CLR
    m_statusAddr = s3 ? 0x50 : 0x90;
    m_ctrlAddr   = s3 ? 0x60 : 0xB0;

    m_irqLevel = false;
    Esp32Pcnt::reset();
}
Esp32Pcnt::~Esp32Pcnt(){}

void Esp32Pcnt::reset()
{
    m_intRaw = 0;
    m_intEna = 0;
    m_ctrl   = 0;
    m_irqLevel = false;

    for( int i=0; i<m_unitN; ++i )
    {
        m_units[i] = {};
        m_units[i].conf[0] = CONF0_RESET;
        m_ctrl |= 1<<(2*i);            // All units held in reset
    }
}

bool Esp32Pcnt::setInput( int func, uint32_t config, Esp32Pin** pads, int padCount )
{
    int index = -1;
    if( m_s3 ){
        if( func >= 33 && func < 49 ) index = func-33;
    }else{
        if     ( func >= 39 && func < 59 ) index = func-39;    // Units 0-4
        else if( func >= 71 && func < 83 ) index = func-71+20; // Units 5-7
    }
    if( index < 0 ) return false;

    int  sel    = config & 0x3F;
    bool invert = config & (1<<6);
    bool matrix = config & (1<<7); // 0: input from IO_MUX, PCNT has none

    pcntInput input = { nullptr, invert };
    if     ( !matrix )        input.inverted = false;
    else if( sel == 0x38 )    input.inverted = !invert;    // Constant 1
    else if( sel < padCount ) input.pin = pads[sel];       // Else: constant 0

    pcntUnit &unit = m_units[index/4];
    int in = index%4;
    unit.input[in] = input;
    if( in < 2 ) unit.level[in] = inputLevel( input );     // Connecting is not an edge

    if( input.pin ) input.pin->changeCallBack( this, true );
    return true;
}

bool Esp32Pcnt::inputLevel( const pcntInput &input )
{
    return ( input.pin && input.pin->getInpState() ) != input.inverted;
}

void Esp32Pcnt::voltChanged()
{
    for( int i=0; i<m_unitN; ++i )
    {
        pcntUnit &unit = m_units[i];
        for( int ch=0; ch<2; ++ch )
        {
            bool level = inputLevel( unit.input[ch] );
            if( unit.level[ch] == level ) continue;
            unit.level[ch] = level;

            if( (m_ctrl >> 2*i) & 3 ) continue;            // Reset or paused

            int  shift = 16+8*ch;                          // CONF0: NEG_MODE, POS_MODE, HCTRL_MODE, LCTRL_MODE
            bool ctrl  = inputLevel( unit.input[2+ch] );
            int  edgeMode = (unit.conf[0] >> (shift+(level ? 2 : 0))) & 3;
            int  ctrlMode = (unit.conf[0] >> (shift+(ctrl  ? 4 : 6))) & 3;

            int increment = edgeMode == 1 ? 1 : edgeMode == 2 ? -1 : 0;
            if     ( ctrlMode == 1 ) increment = -increment;
            else if( ctrlMode >= 2 ) increment = 0;

            if( increment ) step( i, increment );
        }
    }
}

void Esp32Pcnt::step( int i, int increment )
{
    pcntUnit &unit = m_units[i];
    uint32_t conf0  = unit.conf[0];
    int16_t  thres0 = unit.conf[1];
    int16_t  thres1 = unit.conf[1] >> 16;
    int16_t  hLimit = unit.conf[2];
    int16_t  lLimit = unit.conf[2] >> 16;

    uint32_t events = 0;
    unit.count += increment;

    if( hLimit > 0 && unit.count == hLimit )
    {
        unit.count = 0;
        if( conf0 & THR_H_LIM_EN ) events = STATUS_H_LIM;
    }
    else if( lLimit < 0 && unit.count == lLimit )
    {
        unit.count = 0;
        if( conf0 & THR_L_LIM_EN ) events = STATUS_L_LIM;
    }else{
        if( (conf0 & THR_THRES0_EN) && unit.count == thres0 ) events |= STATUS_THRES0;
        if( (conf0 & THR_THRES1_EN) && unit.count == thres1 ) events |= STATUS_THRES1;
        if( (conf0 & THR_ZERO_EN)   && unit.count == 0 )      events |= STATUS_ZERO;
    }
    if( !events ) return;

    unit.status = events | (increment > 0 ? STATUS_NEG : 0);
    m_intRaw |= 1<<i;
    updateIrq();
}

void Esp32Pcnt::updateIrq()
{
    bool level = m_intRaw & m_intEna;
    if( m_irqLevel == level ) return;
    m_irqLevel = level;
    setInterrupt( m_irqSource, level );
}

void Esp32Pcnt::writeRegister()
{
    uint32_t offset = m_eventAddress-m_memStart;
    uint32_t value  = m_eventValue;

    if     ( offset < m_cntAddr )     m_units[offset/12].conf[(offset%12)/4] = value;
    else if( offset == m_intAddr+8 )  m_intEna = value;
    else if( offset == m_intAddr+12 ) m_intRaw &= ~value;
    else if( offset == m_ctrlAddr )
    {
        m_ctrl = value;
        for( int i=0; i<m_unitN; ++i )
            if( value & (1<<(2*i)) ) m_units[i].count = 0;
    }
    updateIrq();
}

void Esp32Pcnt::readRegister()
{
    uint32_t offset = m_eventAddress-m_memStart;
    uint32_t value  = 0;

    if     ( offset < m_cntAddr )            value = m_units[offset/12].conf[(offset%12)/4];
    else if( offset < m_intAddr )            value = (uint16_t)m_units[(offset-m_cntAddr)/4].count;
    else if( offset == m_intAddr )           value = m_intRaw;
    else if( offset == m_intAddr+4 )         value = m_intRaw & m_intEna;
    else if( offset == m_intAddr+8 )         value = m_intEna;
    else if( offset == m_ctrlAddr )          value = m_ctrl;
    else if( offset >= m_statusAddr
          && offset < m_statusAddr+m_unitN*4 ) value = m_units[(offset-m_statusAddr)/4].status;

    m_arena->regData = value;
    m_arena->qemuAction = SIM_READ;
}
