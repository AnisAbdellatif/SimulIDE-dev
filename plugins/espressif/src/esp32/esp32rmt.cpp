/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include "esp32rmt.h"
#include "simulator.h"
#include "iopin.h"

// Bridge registers of each channel, see esp32_rmt.c in Qemu
#define RMT_BRIDGE_STRIDE 0x10
#define RMT_BRIDGE_SYMBOL 0x00 // [0:31] symbol, [32:63] tick in ps
#define RMT_BRIDGE_END    0x04 // Level after the symbols already sent
#define RMT_BRIDGE_STOP   0x08 // Drop the symbols not played yet

Esp32Rmt::Esp32Rmt( QemuDevice* mcu, QString name, int channels, uint64_t memStart, uint64_t memEnd )
        : QemuModule( mcu, name, 0, nullptr, memStart, memEnd )
{
    for( int i=0; i<channels; ++i )
        m_channels.append( new RmtChannel( name+"-Ch"+QString::number(i) ) );
}
Esp32Rmt::~Esp32Rmt(){}

void Esp32Rmt::setDummy( IoPin* pin )
{
    for( RmtChannel* channel : m_channels ) channel->m_pin = pin;
}

void Esp32Rmt::writeRegister()
{
    int offset = m_eventAddress-m_memStart;
    int n = offset/RMT_BRIDGE_STRIDE;
    if( n >= m_channels.size() ) return;
    RmtChannel* channel = m_channels.at( n );

    switch( offset%RMT_BRIDGE_STRIDE ) {
        case RMT_BRIDGE_SYMBOL:{        // Two halves: 15 bits duration, 1 bit level
            uint64_t tick = m_eventValue >> 32;
            for( int shift=0; shift<32; shift+=16 ){
                uint32_t half  = (m_eventValue >> shift) & 0xFFFF;
                uint32_t ticks = half & 0x7FFF;
                if( !ticks ) break;
                channel->addLevel( half >> 15, ticks*tick );
            }
        }break;
        case RMT_BRIDGE_END:  channel->addLevel( m_eventValue, 0 ); break;
        case RMT_BRIDGE_STOP: channel->stop(); break;
    }
}

// -------------------------------------------------

RmtChannel::RmtChannel( QString id )
          : eElement( id )
{
    m_playing = false;
    m_pin = nullptr;
}
RmtChannel::~RmtChannel(){}

void RmtChannel::initialize()
{
    m_levels.clear();
    m_playing = false;
}

void RmtChannel::addLevel( bool level, uint64_t time )
{
    m_levels.enqueue( { level, time } );
    if( !m_playing ) runEvent();
}

void RmtChannel::runEvent()
{
    m_playing = false;
    while( !m_playing && !m_levels.isEmpty() )
    {
        rmtLevel next = m_levels.dequeue();
        if( m_pin ) m_pin->setOutState( next.level );
        if( !next.time ) continue;

        m_playing = true;
        Simulator::self()->addEvent( next.time, this );
    }
}

void RmtChannel::stop()
{
    Simulator::self()->cancelEvents( this );
    m_levels.clear();
    m_playing = false;
}
