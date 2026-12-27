/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include "esp32i2s.h"
#include "simulator.h"
#include "iopin.h"

// Bridge registers, see esp32_i2s.c in Qemu. Receiver is 0x20 above transmitter
#define I2S_BRIDGE_CONF   0x00 // Format: starts
#define I2S_BRIDGE_DATA   0x08 // Two slots, left aligned in 32 bits
#define I2S_BRIDGE_STOP   0x10
#define I2S_BRIDGE_COUNT  0x18 // Frames received and not read
#define I2S_BRIDGE_RX     0x20

#define I2S_MAX_WORDS     65536 // Received and not read

Esp32I2s::Esp32I2s( QemuDevice* mcu, QString name, uint64_t memStart, uint64_t memEnd )
        : QemuModule( mcu, name, 0, nullptr, memStart, memEnd )
{
    m_tx = new I2sChannel( name+"-Tx", true );
    m_rx = new I2sChannel( name+"-Rx", false );
    m_tx->m_receiver = m_rx;
}
Esp32I2s::~Esp32I2s(){}

void Esp32I2s::setDummy( IoPin* pin )
{
    for( I2sChannel* channel : { m_tx, m_rx } )
        channel->m_bckPin = channel->m_wsPin = channel->m_dataPin = pin;
}

void Esp32I2s::writeRegister()
{
    int offset = m_eventAddress-m_memStart;
    I2sChannel* channel = (offset & I2S_BRIDGE_RX) ? m_rx : m_tx;

    switch( offset & ~I2S_BRIDGE_RX ) {
        case I2S_BRIDGE_CONF: channel->start( m_eventValue );    break;
        case I2S_BRIDGE_DATA: channel->addSlots( m_eventValue ); break;
        case I2S_BRIDGE_STOP: channel->stop();                   break;
    }
}

void Esp32I2s::readRegister()
{
    uint64_t value = 0;
    switch( m_eventAddress-m_memStart ) {
        case I2S_BRIDGE_RX+I2S_BRIDGE_COUNT: value = m_rx->frames();    break;
        case I2S_BRIDGE_RX+I2S_BRIDGE_DATA:  value = m_rx->takeSlots(); break;
    }
    m_arena->regData = value;
    m_arena->qemuAction = SIM_READ;
}

// -------------------------------------------------

I2sChannel::I2sChannel( QString id, bool tx )
          : eElement( id )
{
    m_tx = tx;
    m_bckPin = m_wsPin = m_dataPin = nullptr;
    m_receiver = nullptr;
    I2sChannel::initialize();
}
I2sChannel::~I2sChannel(){}

void I2sChannel::initialize()
{
    m_running    = false;
    m_follow     = false;
    m_frameWords = 1;
    m_slots.clear();
}

void I2sChannel::start( uint64_t conf )
{
    stop();

    int slotN    = ((conf >> 37) & 0xF)+1;
    m_bitTime    = conf & 0xFFFFFFFF;
    m_slotBits   = ((conf >> 32) & 0x1F)+1;
    m_frameBits  = slotN*m_slotBits;
    m_frameWords = (slotN+1)/2;
    m_wsWidth    = ((conf >> 41) & 0x7F)+1;
    m_wsFirst    = (conf >> 48) & 1;
    m_shift      = (conf >> 49) & 1;
    m_follow     = !m_tx && ((conf >> 50) & 1);

    m_slots.clear();
    m_frame.fill( 0, m_frameWords*2 );
    m_bit      = 0;
    m_bck      = true;
    m_inFrame  = false;
    m_running  = true;
    m_started  = false;
    m_clocking = !m_tx;

    if( !m_tx && !m_follow ) runEvent();
}

void I2sChannel::stop()
{
    Simulator::self()->cancelEvents( this );
    m_running = false;
}

void I2sChannel::addSlots( uint64_t slotPair )
{
    if( !m_running ) return;
    m_slots.enqueue( slotPair );
    if( m_clocking || !frames() ) return;

    m_clocking = true;
    if( m_started ) runEvent();
    else Simulator::self()->addEvent( m_frameBits*m_bitTime, this ); // One frame late, so next data always arrive in time
    m_started = true;
}

uint64_t I2sChannel::takeSlots()
{
    return m_slots.isEmpty() ? 0 : m_slots.dequeue();
}

void I2sChannel::runEvent()
{
    if( !m_running ) return;

    bool ws  = (m_bit < m_wsWidth) == m_wsFirst;
    int  pos = (m_bit-m_shift+m_frameBits) % m_frameBits; // In frame data

    I2sChannel* receiver = m_tx ? m_receiver : this;
    if( m_tx && !(receiver->m_running && receiver->m_follow) ) receiver = nullptr;

    if( m_bck )     // Falling edge: WS and data change
    {
        if( m_tx && pos == 0 )
        {
            if( !frames() ){ m_clocking = false; return; } // Clock waits for more data
            for( int i=0; i<m_frameWords; ++i )
            {
                uint64_t pair = m_slots.dequeue();
                m_frame[i*2]   = pair;
                m_frame[i*2+1] = pair >> 32;
            }
        }
        m_bck = false;
        setClock( m_bck, ws );
        if( m_tx )
        {
            m_dataPin->setOutState( (m_frame.at( pos/m_slotBits ) >> (31-pos%m_slotBits)) & 1 );
            if( receiver ) receiver->setClock( m_bck, ws );
        }
        Simulator::self()->addEvent( m_bitTime/2, this );
    }
    else            // Rising edge: data are read
    {
        m_bck = true;
        setClock( m_bck, ws );
        if( m_tx && receiver ) receiver->setClock( m_bck, ws );
        if( receiver ) receiver->sample( pos );

        if( ++m_bit == m_frameBits ) m_bit = 0;
        Simulator::self()->addEvent( m_bitTime-m_bitTime/2, this );
    }
}

void I2sChannel::setClock( bool bck, bool ws )
{
    m_wsPin->setOutState( ws );
    m_bckPin->setOutState( bck );
}

void I2sChannel::sample( int pos )
{
    if( pos >= m_frameBits ) return;
    if( pos == 0 )
    {
        m_inFrame = true;
        m_frame.fill( 0 );
    }
    if( !m_inFrame ) return;

    if( m_dataPin->getInpState() ) m_frame[pos/m_slotBits] |= 1u << (31-pos%m_slotBits);

    if( pos < m_frameBits-1 ) return;
    m_inFrame = false;
    if( m_slots.size() >= I2S_MAX_WORDS ) return;
    for( int i=0; i<m_frameWords; ++i )
        m_slots.enqueue( m_frame.at( i*2 ) | (uint64_t)m_frame.at( i*2+1 ) << 32 );
}
