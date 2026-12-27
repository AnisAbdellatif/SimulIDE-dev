/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include "esp32twai.h"
#include "iopin.h"
#include "simulator.h"

// Registers: 8 bits each 4 bytes
#define TWAI_MODE       0x00
#define TWAI_CMD        0x04
#define TWAI_STATUS     0x08
#define TWAI_INT_RAW    0x0C
#define TWAI_INT_ENA    0x10
#define TWAI_BTR0       0x18
#define TWAI_BTR1       0x1C
#define TWAI_ALC        0x2C
#define TWAI_ECC        0x30
#define TWAI_EWL        0x34
#define TWAI_RX_ERR     0x38
#define TWAI_TX_ERR     0x3C
#define TWAI_BUFFER     0x40 // 13 bytes
#define TWAI_RX_COUNT   0x74
#define TWAI_CLKDIV     0x7C

#define MODE_RESET      (1<<0)
#define MODE_LISTEN     (1<<1)
#define MODE_SELF_TEST  (1<<2)
#define MODE_ONE_FILTER (1<<3)

#define CMD_TX          (1<<0)
#define CMD_ABORT       (1<<1)
#define CMD_RELEASE     (1<<2)
#define CMD_CLR_OVERRUN (1<<3)
#define CMD_SELF_RX     (1<<4)

#define ST_RX_BUFFER    (1<<0)
#define ST_OVERRUN      (1<<1)
#define ST_TX_FREE      (1<<2)
#define ST_TX_DONE      (1<<3)
#define ST_RECEIVING    (1<<4)
#define ST_TRANSMITTING (1<<5)
#define ST_WARNING      (1<<6)
#define ST_BUS_OFF      (1<<7)

#define INT_RX          (1<<0)
#define INT_TX          (1<<1)
#define INT_WARNING     (1<<2)
#define INT_OVERRUN     (1<<3)
#define INT_BRP_DIV     (1<<4) // ESP32: not an interrupt, doubles the prescaler
#define INT_PASSIVE     (1<<5)
#define INT_ARB_LOST    (1<<6)
#define INT_BUS_ERROR   (1<<7)

// Frame segments in Error Code Capture
#define SEG_SOF         0x03
#define SEG_ID_28_21    0x02
#define SEG_DATA        0x0A
#define SEG_CRC         0x08
#define SEG_CRC_DELIM   0x18
#define SEG_ACK         0x19
#define SEG_ACK_DELIM   0x1B
#define SEG_EOF         0x1A
#define SEG_ERROR_DELIM 0x17

#define RX_FIFO_BYTES   64

Esp32Twai::Esp32Twai( QemuDevice* mcu, QString name, bool isEsp32, int irqSource, uint32_t* clk, uint64_t memStart, uint64_t memEnd )
         : QemuModule( mcu, name, 0, clk, memStart, memEnd )
         , eElement( name )
{
    m_isEsp32    = isEsp32;
    m_irqSource  = irqSource;
    m_txPin      = nullptr;
    m_rxPin      = nullptr;
    m_dummyPin   = nullptr;
    m_watchedPin = nullptr;
    Esp32Twai::reset();
}
Esp32Twai::~Esp32Twai(){}

void Esp32Twai::setDummy( IoPin* pin )
{
    m_dummyPin = m_txPin = m_rxPin = pin;
}

void Esp32Twai::reset()
{
    m_irqLevel   = false;
    m_watchedPin = nullptr;
    m_txLevel    = true;

    m_mode      = MODE_RESET;
    m_status    = ST_TX_FREE | ST_TX_DONE;
    m_intRaw    = 0;
    m_intEna    = 0;
    m_btr0      = 0;
    m_btr1      = 0;
    m_alc       = 0;
    m_ecc       = 0;
    m_warnLimit = 96;
    m_clkDiv    = 0;
    m_txErrors  = 0;
    m_rxErrors  = 0;
    m_passive   = false;
    for( uint8_t &b : m_filter )   b = 0;
    for( uint8_t &b : m_txBuffer ) b = 0;

    m_sampleTime = 0;
    m_endTime    = 0;
    m_sampleNext = false;

    m_phase        = canOff;
    m_count        = 0;
    m_recoveries   = 0;
    m_txRequest    = false;
    m_selfRx       = false;
    m_singleShot   = false;
    m_transmitting = false;
    m_suspend      = false;
    m_txPos        = 0;

    m_fifoBytes = 0;
    m_rxFifo.clear();
}

void Esp32Twai::connected( bool )
{
    if( m_txPin && m_txPin != m_dummyPin ){
        m_txPin->setPinMode( output );
        m_txPin->setOutState( m_txLevel );
    }
    if( m_watchedPin == m_rxPin ) return;
    if( m_watchedPin ) m_watchedPin->changeCallBack( this, false );
    m_watchedPin = m_rxPin == m_dummyPin ? nullptr : m_rxPin;
    if( m_watchedPin ) m_watchedPin->changeCallBack( this, true );
}

// ---- Bus --------------------------------------------

void Esp32Twai::updateTiming()
{
    uint32_t prescaler = 2*((m_btr0 & (m_isEsp32 ? 0x3F : 0x1FFF))+1);
    if( m_isEsp32 && (m_intEna & INT_BRP_DIV) ) prescaler *= 2;

    uint64_t clock   = *m_frequency ? *m_frequency : 80000000;
    uint64_t quantum = prescaler*1000000000000ULL/clock;
    m_sampleTime = quantum*(1+(m_btr1 & 0xF)+1);
    m_endTime    = quantum*(((m_btr1 >> 4) & 7)+1);
}

void Esp32Twai::voltChanged() // Rx pin
{
    // shortcut: synchronizes only at frame start, resynchronize in every edge when nodes with bad baudrates matter
    if( m_phase != canIdle && m_phase != canIntermission ) return;
    if( !m_watchedPin || m_watchedPin->getInpState() ) return;

    // A pending frame can start at the same time than others: arbitration will decide
    bool transmit = m_txRequest && ( m_phase == canIdle || (m_count >= 2 && !m_suspend) );
    Simulator::self()->cancelEvents( this );
    startFrame( transmit );
    startBit();
}

void Esp32Twai::runEvent()
{
    if( m_phase == canOff ) return;

    if( m_sampleNext )
    {
        m_sampleNext = false;
        sampleBit( m_watchedPin ? m_watchedPin->getInpState() : true );

        if( m_phase == canOff ) return;
        if( m_phase == canIdle )
        {
            if( !m_txRequest ) return;     // Wait for an edge or a transmission
            startFrame( true );
        }
        Simulator::self()->addEvent( m_endTime, this );
    }
    else startBit();
}

void Esp32Twai::startBit()
{
    setTxLevel( nextLevel() );
    m_sampleNext = true;
    Simulator::self()->addEvent( m_sampleTime, this );
}

void Esp32Twai::setTxLevel( bool level )
{
    if( m_txLevel == level ) return;
    m_txLevel = level;
    if( m_txPin && m_txPin != m_dummyPin ) m_txPin->setOutState( level );
}

bool Esp32Twai::nextLevel()
{
    if( m_mode & MODE_LISTEN ) return true;
    if( m_phase == canErrorFlag ) return m_passive;
    if( m_transmitting ) return m_txPos < m_txBits.size() ? m_txBits.at( m_txPos++ ) : true;
    if( m_phase == canAck ) return !m_crcOk;
    return true;
}

void Esp32Twai::sampleBit( bool bit )
{
    switch( m_phase )
    {
        case canOff:
        case canIdle: break;
        case canIntegrating:
            m_count = bit ? m_count+1 : 0;
            if( m_count < 11 ) break;
            m_count = 0;
            if( m_recoveries )
            {
                m_txErrors = --m_recoveries;
                if( m_recoveries == 0 ) m_status &= ~ST_BUS_OFF;
                updateErrors();
                if( m_recoveries ) break;
                raise( INT_WARNING );
            }
            m_phase = canIdle;
            break;
        case canFrame:
            if( m_transmitting && bit != m_txLevel )
            {
                if( !bit && m_txPos <= m_arbitrationEnd ) lostArbitration();
                else{
                    frameError( errBit, m_rxBits.isEmpty() ? SEG_SOF : SEG_DATA );
                    break;
                }
            }
            frameBit( bit );
            break;
        case canCrcDelim:
            if( bit ) m_phase = canAck;
            else      frameError( errForm, SEG_CRC_DELIM );
            break;
        case canAck:
            if( m_transmitting && bit && !(m_mode & MODE_SELF_TEST) ) frameError( errOther, SEG_ACK );
            else                                                      m_phase = canAckDelim;
            break;
        case canAckDelim:
            m_count = 0;
            if     ( !bit )     frameError( errForm, SEG_ACK_DELIM );
            else if( !m_crcOk ) frameError( errOther, SEG_CRC );
            else                m_phase = canEof;
            break;
        case canEof:
            m_count++;
            if( !bit && (m_transmitting || m_count < 7) ) frameError( errForm, SEG_EOF );
            else if( m_count == 7 )                       endFrame();
            break;
        case canIntermission:
            if( ++m_count >= (m_suspend ? 11 : 3) )
            {
                m_suspend = false;
                m_phase   = canIdle;
            }
            break;
        case canErrorFlag:
            if( ++m_count == 6 )
            {
                m_count = 0;
                m_phase = canErrorDelim;
            }
            break;
        case canErrorDelim: // Other nodes could still be sending their flags
            if( bit ) m_count++;
            else if( m_count ){ frameError( errForm, SEG_ERROR_DELIM ); break; }
            if( m_count == 8 ) setIntermission();
            break;
    }
}

void Esp32Twai::startFrame( bool transmit )
{
    m_phase     = canFrame;
    m_run       = 0;
    m_lastBit   = true;
    m_crcOk     = false;
    m_frameSize = 0;
    m_rxBits.clear();

    m_transmitting = transmit;
    if( transmit ) buildFrame();

    m_status &= ~(ST_RECEIVING | ST_TRANSMITTING);
    m_status |= transmit ? ST_TRANSMITTING : ST_RECEIVING;
}

void Esp32Twai::frameBit( bool bit )
{
    if( m_run == 5 )                    // This is a stuff bit
    {
        if( bit == m_lastBit )
        {
            frameError( errStuff, m_rxBits.size() < 9 ? SEG_ID_28_21 : SEG_DATA );
            return;
        }
        m_run = 1;
    }
    else
    {
        m_run = (bit == m_lastBit && !m_rxBits.isEmpty()) ? m_run+1 : 1;
        m_rxBits.append( bit );

        bool extended = m_rxBits.size() > 13 && m_rxBits.at( 13 );
        int  header   = extended ? 39 : 19;
        if( m_rxBits.size() == header )
        {
            int size = 0;
            for( int i=header-4; i<header; ++i ) size = size*2+m_rxBits.at( i );
            bool remote = m_rxBits.at( extended ? 32 : 12 );
            m_frameSize = header+(remote ? 0 : 8*qMin( size, 8 ))+15;
        }
    }
    m_lastBit = bit;

    if( m_frameSize && m_rxBits.size() == m_frameSize && m_run < 5 )
    {
        uint16_t crc = 0;
        for( int i=m_frameSize-15; i<m_frameSize; ++i ) crc = crc*2+m_rxBits.at( i );
        m_crcOk = crc == crc15( m_rxBits, m_frameSize-15 );
        m_phase = canCrcDelim;
    }
}

void Esp32Twai::buildFrame() // Bits to send, from the Tx buffer
{
    uint8_t info   = m_txBuffer[0];
    bool extended  = info & 1<<7;
    bool remote    = info & 1<<6;
    int  dataBytes = remote ? 0 : qMin( info & 0xF, 8 );

    QVector<bool> bits;
    auto add = [&bits]( uint32_t value, int size ){ while( size-- ) bits.append( (value >> size) & 1 ); };

    const uint8_t* data = m_txBuffer+3;
    add( 0, 1 );                                                  // SOF
    if( extended )
    {
        uint32_t id = (m_txBuffer[1]<<21) | (m_txBuffer[2]<<13) | (m_txBuffer[3]<<5) | (m_txBuffer[4]>>3);
        add( id >> 18, 11 );
        add( 3, 2 );                                              // SRR, IDE
        add( id & 0x3FFFF, 18 );
        add( remote, 1 );
        add( 0, 2 );
        data = m_txBuffer+5;
    }else{
        add( (m_txBuffer[1]<<3) | (m_txBuffer[2]>>5), 11 );
        add( remote, 1 );
        add( 0, 2 );                                              // IDE, r0
    }
    int arbitration = extended ? 33 : 13;                         // Up to RTR
    add( info & 0xF, 4 );
    for( int i=0; i<dataBytes; ++i ) add( data[i], 8 );
    add( crc15( bits, bits.size() ), 15 );

    m_txBits.clear();
    int run = 0;
    for( int i=0; i<bits.size(); ++i )
    {
        bool bit = bits.at( i );
        run = i && bit == m_txBits.last() ? run+1 : 1;
        m_txBits.append( bit );
        if( i == arbitration-1 ) m_arbitrationEnd = m_txBits.size();
        if( run == 5 )
        {
            m_txBits.append( !bit );
            run = 1;
        }
    }
    m_txPos = 0;
}

void Esp32Twai::endFrame()
{
    if( m_transmitting )
    {
        if( m_txErrors ) m_txErrors--;
        if( m_selfRx ) receiveFrame();
        m_suspend = m_passive;
        txFinished( true );
    }else{
        if     ( m_rxErrors > 127 ) m_rxErrors = 120;
        else if( m_rxErrors )       m_rxErrors--;
        receiveFrame();
    }
    updateErrors();
    setIntermission();
}

void Esp32Twai::setIntermission()
{
    m_transmitting = false;
    m_status &= ~(ST_RECEIVING | ST_TRANSMITTING);
    m_count = 0;
    m_phase = canIntermission;
}

void Esp32Twai::lostArbitration()
{
    m_transmitting = false;
    m_status = (m_status & ~ST_TRANSMITTING) | ST_RECEIVING;
    m_alc = qMin( m_rxBits.size()-1, 31 );
    raise( INT_ARB_LOST );
    if( m_singleShot ) txFinished( false );
}

void Esp32Twai::frameError( error_t type, uint8_t segment )
{
    m_ecc = (type << 6) | (m_transmitting ? 0 : 1<<5) | segment;

    bool noAck = type == errOther && segment == SEG_ACK;
    if     ( !m_transmitting )       m_rxErrors = qMin( m_rxErrors+1, 255 );
    else if( !(noAck && m_passive) ) m_txErrors += 8;

    bool sent = m_transmitting;
    m_suspend = sent && m_passive;
    m_count   = 0;
    m_phase   = canErrorFlag;
    m_transmitting = false;
    m_status &= ~(ST_RECEIVING | ST_TRANSMITTING);

    raise( INT_BUS_ERROR );
    updateErrors();
    if( sent && m_singleShot && m_phase != canOff ) txFinished( false );
}

void Esp32Twai::txFinished( bool ok )
{
    m_txRequest = false;
    m_status |= ST_TX_FREE;
    if( ok ) m_status |= ST_TX_DONE;
    raise( INT_TX );
}

void Esp32Twai::receiveFrame()
{
    auto get = [this]( int pos, int size ){
        uint32_t value = 0;
        while( size-- ) value = value*2+m_rxBits.at( pos++ );
        return value;
    };
    bool extended = m_rxBits.at( 13 );
    bool remote   = m_rxBits.at( extended ? 32 : 12 );
    int  header   = extended ? 39 : 19;

    QByteArray frame;
    frame.append( char( extended<<7 | remote<<6 | get( header-4, 4 ) ) );
    if( extended )
    {
        uint32_t id = (get( 1, 11 )<<21) | (get( 14, 18 )<<3) | remote<<2;
        for( int shift=24; shift>=0; shift-=8 ) frame.append( char( id >> shift ) );
    }else{
        uint32_t id = (get( 1, 11 )<<5) | remote<<4;
        frame.append( char( id >> 8 ) );
        frame.append( char( id ) );
    }
    for( int pos=header; pos<m_frameSize-15; pos+=8 ) frame.append( char( get( pos, 8 ) ) );

    if( !acceptFrame( frame ) ) return;

    if( m_fifoBytes+frame.size() > RX_FIFO_BYTES )
    {
        m_status |= ST_OVERRUN;
        raise( INT_OVERRUN );
        return;
    }
    m_fifoBytes += frame.size();
    m_rxFifo.enqueue( frame );
    m_status |= ST_RX_BUFFER;
    raise( INT_RX );
}

bool Esp32Twai::acceptFrame( const QByteArray &frame )
{
    bool extended = frame.at( 0 ) & 1<<7;
    int  size     = frame.size();
    auto byte  = [&]( int i ){ return i < size ? (uint8_t)frame.at( i ) : 0; };
    auto match = [this]( int i, uint8_t value, uint8_t used ){
        return ((m_filter[i] ^ value) & ~m_filter[4+i] & used) == 0;
    };

    if( m_mode & MODE_ONE_FILTER )
    {
        if( extended ) return match( 0, byte(1), 0xFF ) && match( 1, byte(2), 0xFF )
                           && match( 2, byte(3), 0xFF ) && match( 3, byte(4), 0xFC );

        return match( 0, byte(1), 0xFF ) && match( 1, byte(2), 0xF0 )
            && match( 2, byte(3), size > 3 ? 0xFF : 0 ) && match( 3, byte(4), size > 4 ? 0xFF : 0 );
    }
    if( extended ) return ( match( 0, byte(1), 0xFF ) && match( 1, byte(2), 0xFF ) )
                       || ( match( 2, byte(1), 0xFF ) && match( 3, byte(2), 0xFF ) );

    uint8_t data = size > 3 ? 0x0F : 0;  // First filter also has first data byte
    return ( match( 0, byte(1), 0xFF ) && match( 1, (byte(2) & 0xF0) | byte(3)>>4, 0xF0 | data ) && match( 3, byte(3) & 0x0F, data ) )
        || ( match( 2, byte(1), 0xFF ) && match( 3, byte(2), 0xF0 ) );
}

uint16_t Esp32Twai::crc15( const QVector<bool> &bits, int size )
{
    uint16_t crc = 0;
    for( int i=0; i<size; ++i )
    {
        bool next = bits.at( i ) != bool( crc & 1<<14 );
        crc = (crc << 1) & 0x7FFF;
        if( next ) crc ^= 0x4599;
    }
    return crc;
}

// ---- Errors and interrupts ---------------------------

void Esp32Twai::updateErrors()
{
    if( m_txErrors > 255 )               // Bus Off
    {
        m_txErrors   = 127;
        m_status    |= ST_BUS_OFF | ST_WARNING;
        m_recoveries = 128;
        writeMode( m_mode | MODE_RESET );
        raise( INT_WARNING );
        return;
    }
    bool passive = m_txErrors > 127 || m_rxErrors > 127;
    if( m_passive != passive )
    {
        m_passive = passive;
        raise( INT_PASSIVE );
    }
    bool warning = m_txErrors >= m_warnLimit || m_rxErrors >= m_warnLimit;
    if( warning != bool( m_status & ST_WARNING ) )
    {
        m_status ^= ST_WARNING;
        raise( INT_WARNING );
    }
}

void Esp32Twai::raise( uint8_t interrupt )
{
    m_intRaw |= interrupt & m_intEna;
    updateIrq();
}

void Esp32Twai::updateIrq()
{
    bool level = m_intRaw;
    if( m_irqLevel == level ) return;
    m_irqLevel = level;
    setInterrupt( m_irqSource, level );
}

// ---- Registers ---------------------------------------

void Esp32Twai::writeMode( uint8_t mode )
{
    bool wasReset = m_mode & MODE_RESET;
    m_mode = mode & 0xF;
    if( wasReset == bool( m_mode & MODE_RESET ) ) return;

    Simulator::self()->cancelEvents( this );
    m_count        = 0;
    m_transmitting = false;
    m_suspend      = false;
    m_txRequest    = false;

    if( m_mode & MODE_RESET )
    {
        m_phase   = canOff;
        m_status &= ~(ST_RX_BUFFER | ST_OVERRUN | ST_RECEIVING | ST_TRANSMITTING);
        m_status |= ST_TX_FREE;
        m_intRaw &= ~INT_RX;
        m_fifoBytes = 0;
        m_rxFifo.clear();
        setTxLevel( true );
        updateIrq();
    }else{
        if( !(m_status & ST_BUS_OFF) ) m_recoveries = 0;
        updateTiming();
        m_phase = canIntegrating;
        startBit();
    }
}

void Esp32Twai::writeCommand( uint8_t command )
{
    if( command & CMD_RELEASE )
    {
        if( !m_rxFifo.isEmpty() ) m_fifoBytes -= m_rxFifo.dequeue().size();
        if( m_rxFifo.isEmpty() )
        {
            m_status &= ~ST_RX_BUFFER;
            m_intRaw &= ~INT_RX;
            updateIrq();
        }
    }
    if( command & CMD_CLR_OVERRUN ) m_status &= ~ST_OVERRUN;

    if( m_phase == canOff ) return;

    if( command & (CMD_TX | CMD_SELF_RX) )
    {
        if( m_txRequest || (m_mode & MODE_LISTEN) ) return;
        m_txRequest  = true;
        m_selfRx     = command & CMD_SELF_RX;
        m_singleShot = command & CMD_ABORT;
        m_status &= ~(ST_TX_FREE | ST_TX_DONE);

        if( m_phase == canIdle )
        {
            Simulator::self()->cancelEvents( this );
            startFrame( true );
            startBit();
        }
    }
    else if( (command & CMD_ABORT) && m_txRequest )
    {
        if( m_transmitting ) m_singleShot = true; // Current attempt is finished
        else                 txFinished( false );
    }
}

void Esp32Twai::writeRegister()
{
    uint32_t offset  = m_eventAddress-m_memStart;
    uint8_t  value   = m_eventValue;
    bool     isReset = m_mode & MODE_RESET;

    if( offset >= TWAI_BUFFER && offset < TWAI_BUFFER+13*4 )
    {
        int i = (offset-TWAI_BUFFER)/4;
        if( !isReset ) m_txBuffer[i] = value;
        else if( i<8 ) m_filter[i]   = value;
        return;
    }
    switch( offset )
    {
        case TWAI_MODE: writeMode( value );    break;
        case TWAI_CMD:  writeCommand( value ); break;
        case TWAI_INT_ENA:
            m_intEna = value;
            if( !m_rxFifo.isEmpty() ) raise( INT_RX );
            break;
        case TWAI_BTR0: if( isReset ) m_btr0 = m_eventValue; break;
        case TWAI_BTR1: if( isReset ) m_btr1 = value;        break;
        case TWAI_EWL:  if( isReset ) m_warnLimit = value;   break;
        case TWAI_RX_ERR:
            if( isReset ){ m_rxErrors = value; updateErrors(); }
            break;
        case TWAI_TX_ERR:
            if( isReset && !(m_status & ST_BUS_OFF) ){ m_txErrors = value; updateErrors(); }
            break;
        case TWAI_CLKDIV: m_clkDiv = value; break;
        default: break;
    }
}

void Esp32Twai::readRegister()
{
    uint32_t offset  = m_eventAddress-m_memStart;
    bool     isReset = m_mode & MODE_RESET;
    uint32_t value   = 0;

    if( offset >= TWAI_BUFFER && offset < TWAI_BUFFER+13*4 )
    {
        int i = (offset-TWAI_BUFFER)/4;
        if( isReset ) value = i<8 ? m_filter[i] : 0;
        else if( !m_rxFifo.isEmpty() && i < m_rxFifo.head().size() ) value = (uint8_t)m_rxFifo.head().at( i );
    }
    else switch( offset )
    {
        case TWAI_MODE:     value = m_mode;   break;
        case TWAI_STATUS:   value = m_status; break;
        case TWAI_INT_RAW:                          // Reading clears all but Rx
            value = m_intRaw;
            m_intRaw &= INT_RX;
            updateIrq();
            break;
        case TWAI_INT_ENA:  value = m_intEna;        break;
        case TWAI_BTR0:     value = m_btr0;          break;
        case TWAI_BTR1:     value = m_btr1;          break;
        case TWAI_ALC:      value = m_alc;           break;
        case TWAI_ECC:      value = m_ecc;           break;
        case TWAI_EWL:      value = m_warnLimit;     break;
        case TWAI_RX_ERR:   value = m_rxErrors;      break;
        case TWAI_TX_ERR:   value = m_txErrors;      break;
        case TWAI_RX_COUNT: value = m_rxFifo.size(); break;
        case TWAI_CLKDIV:   value = m_clkDiv;        break;
        default: break;
    }
    m_arena->regData = value;
    m_arena->qemuAction = SIM_READ;
}
