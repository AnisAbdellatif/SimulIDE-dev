/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 *   License: AGPL-3.0                                                     *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include <QPainter>
#include <QMenu>

#include "mpu6050.h"
#include "itemlibrary.h"
#include "propdialog.h"
#include "iopin.h"
#include "simulator.h"

#include "doubleprop.h"

#define tr(str) simulideTr("MPU6050",str)

enum mpu6050Reg_t{
    REG_SMPLRT_DIV   = 0x19,
    REG_CONFIG       = 0x1A,
    REG_GYRO_CONFIG  = 0x1B,
    REG_ACCEL_CONFIG = 0x1C,
    REG_INT_PIN_CFG  = 0x37,
    REG_INT_ENABLE   = 0x38,
    REG_INT_STATUS   = 0x3A,
    REG_DATA         = 0x3B, // Accelerometer, temperature, gyroscope: 7 x 16 bits, big endian
    REG_DATA_END     = 0x48,
    REG_PATH_RESET   = 0x68,
    REG_PWR_MGMT_1   = 0x6B,
    REG_WHO_AM_I     = 0x75,
};

enum{
    INT_LEVEL    = 0x80, // INT_PIN_CFG: active low
    INT_OPEN     = 0x40, // INT_PIN_CFG: open drain
    LATCH_INT_EN = 0x20, // INT_PIN_CFG: active until cleared (else 50 us pulse)
    INT_RD_CLEAR = 0x10, // INT_PIN_CFG: any read clears INT_STATUS
    DATA_RDY     = 0x01, // INT_ENABLE, INT_STATUS
    DEVICE_RESET = 0x80, // PWR_MGMT_1
    SLEEP        = 0x40, // PWR_MGMT_1
};

Component* MPU6050::construct( QString type, QString id ) { return new MPU6050( type, id ); }

LibraryItem* MPU6050::libraryItem()
{
    return new LibraryItem(
        "MPU6050",
        "Sensors",
        "ic_comp.png",
        "MPU6050",
        MPU6050::construct );
}

MPU6050::MPU6050( QString type, QString id )
       : IoComponent( type, id )
       , TwiModule( id )
       , m_vdd( 0, QPoint( 48,-8 ), id+"-PinVdd", 0, this )
       , m_gnd( 0, QPoint( 48, 8 ), id+"-PinGnd", 0, this )
{
    m_graphical = true;

    m_width  = 10;
    m_height = 5;

    init({           // Inputs:
      "IL01SDA",
      "IL02SCL",
      "IL03AD0",     // I2C address bit 0
      // Outputs:
      "OL04INT",
    });

    m_inpPin[0]->setPinMode( openCo );
    TwiModule::setSdaPin( m_inpPin[0] );

    m_inpPin[1]->setPinMode( openCo );
    TwiModule::setSclPin( m_inpPin[1] );

    m_intPin = m_outPin[0];

    QColor labelColor( 250, 250, 200 );
    for( IoPin* pin : m_inpPin ) pin->setLabelColor( labelColor );
    m_intPin->setLabelColor( labelColor );

    m_vdd.setLabelColor( labelColor );
    m_gnd.setLabelColor( labelColor );
    m_vdd.setLabelText("Vdd");
    m_gnd.setLabelText("Gnd");
    m_vdd.setUnused( true );
    m_gnd.setUnused( true );

    m_font.setFamily("Ubuntu Mono");
    m_font.setPixelSize( 9 );
    m_font.setBold( true );
    setLabelPos(-40,-32 );

    m_cCode = 0x68;

    for( double &v : m_value ) v = 0;
    m_value[ACC_Z] = 1;  // Lying flat
    m_value[TEMP]  = 25;

    addPropGroup( { tr("Main"), {
        new DoubProp<MPU6050>("AccX", tr("Acceleration X"),"_g"
                             , this, &MPU6050::value<ACC_X>, &MPU6050::setValue<ACC_X> ),

        new DoubProp<MPU6050>("AccY", tr("Acceleration Y"),"_g"
                             , this, &MPU6050::value<ACC_Y>, &MPU6050::setValue<ACC_Y> ),

        new DoubProp<MPU6050>("AccZ", tr("Acceleration Z"),"_g"
                             , this, &MPU6050::value<ACC_Z>, &MPU6050::setValue<ACC_Z> ),

        new DoubProp<MPU6050>("GyrX", tr("Rotation X"),"_°/s"
                             , this, &MPU6050::value<GYR_X>, &MPU6050::setValue<GYR_X> ),

        new DoubProp<MPU6050>("GyrY", tr("Rotation Y"),"_°/s"
                             , this, &MPU6050::value<GYR_Y>, &MPU6050::setValue<GYR_Y> ),

        new DoubProp<MPU6050>("GyrZ", tr("Rotation Z"),"_°/s"
                             , this, &MPU6050::value<GYR_Z>, &MPU6050::setValue<GYR_Z> ),

        new DoubProp<MPU6050>("Temp", tr("Temperature"),"°C"
                             , this, &MPU6050::value<TEMP>, &MPU6050::setValue<TEMP> ),
    },0} );
}
MPU6050::~MPU6050(){}

void MPU6050::initialize()
{
    TwiModule::initialize();
    m_regPtr  = 0;
    m_isData  = false;
    m_reading = false;
    resetRegs();
}

void MPU6050::stamp()
{
    TwiModule::setMode( TWI_SLAVE );
    m_inpPin[2]->changeCallBack( this );
    initInt();
}

void MPU6050::resetRegs()
{
    memset( m_regs, 0, sizeof( m_regs ) );
    m_regs[REG_PWR_MGMT_1] = SLEEP;
    m_regs[REG_WHO_AM_I]   = 0x68; // Doesn't depend on AD0
}

void MPU6050::initInt()
{
    m_intPin->setPinMode( output );
    startSampling();
}

void MPU6050::runEvent() // New sample
{
    m_regs[REG_INT_STATUS] |= DATA_RDY;
    setInt( true );
    if( !(m_regs[REG_INT_PIN_CFG] & LATCH_INT_EN) ) // 50 us pulse
        m_intPin->scheduleState( m_regs[REG_INT_PIN_CFG] & INT_LEVEL, 50*1e6 );

    Simulator::self()->addEvent( samplePeriod(), this );
}

uint64_t MPU6050::samplePeriod() // ps
{
    int filter = m_regs[REG_CONFIG] & 7;
    uint64_t gyroPeriod = (filter == 0 || filter == 7) ? 125*1e6 : 1000*1e6; // 8 kHz or 1 kHz
    return gyroPeriod*(1+m_regs[REG_SMPLRT_DIV]);
}

void MPU6050::startSampling() // Samples only needed for the interrupt, data is measured when read
{
    Simulator::self()->cancelEvents( this );

    bool sleep = m_regs[REG_PWR_MGMT_1] & SLEEP;
    if( (m_regs[REG_INT_ENABLE] & DATA_RDY) && !sleep )
        Simulator::self()->addEvent( samplePeriod(), this );
    else
        clearInt();
}

void MPU6050::clearInt()
{
    m_regs[REG_INT_STATUS] = 0;
    setInt( false );
}

void MPU6050::setInt( bool active )
{
    bool activeLow = m_regs[REG_INT_PIN_CFG] & INT_LEVEL;
    Simulator::self()->cancelEvents( m_intPin );
    m_intPin->setOutState( active != activeLow );
}

void MPU6050::voltChanged()
{
    m_address = m_cCode;
    if( m_inpPin[2]->getInpState() ) m_address += 1;

    TwiModule::voltChanged();        // Run I2C Engine
}

void MPU6050::startWrite() { m_isData = m_reading = false; }

void MPU6050::I2Cstop()
{
    m_reading = false;
    TwiModule::I2Cstop();
}

void MPU6050::readByte() // Master writes: register address, values
{
    if( m_isData ){
        writeReg( m_regPtr, m_rxReg );
        m_regPtr = (m_regPtr+1) & 0x7F;
    }
    else m_regPtr = m_rxReg & 0x7F;
    m_isData = true;

    TwiModule::readByte();
}

void MPU6050::writeByte() // Master reads: register address auto-increments
{
    if( !m_reading ) // First byte: measure now, data must not change during a burst
    {
        m_reading = true;
        if( !(m_regs[REG_PWR_MGMT_1] & SLEEP) ) measure();
    }
    m_txReg = m_regs[m_regPtr];

    if( m_regPtr == REG_INT_STATUS || (m_regs[REG_INT_PIN_CFG] & INT_RD_CLEAR) )
    {
        if( m_regs[REG_INT_PIN_CFG] & LATCH_INT_EN ) clearInt();
        else m_regs[REG_INT_STATUS] = 0;             // Pulse ends by itself
    }
    m_regPtr = (m_regPtr+1) & 0x7F;

    TwiModule::writeByte();
}

void MPU6050::writeReg( uint8_t reg, uint8_t value )
{
    if( reg == REG_WHO_AM_I || reg == REG_PATH_RESET ) return;
    if( reg >= REG_INT_STATUS && reg <= REG_DATA_END ) return; // Read only

    if( reg == REG_PWR_MGMT_1 && (value & DEVICE_RESET) ) { resetRegs(); initInt(); return; }

    m_regs[reg] = value;
    switch( reg )
    {
        case REG_SMPLRT_DIV:
        case REG_CONFIG:
        case REG_INT_ENABLE:
        case REG_PWR_MGMT_1: startSampling(); break;
        case REG_INT_PIN_CFG:
            m_intPin->setPinMode( (value & INT_OPEN) ? openCo : output );
            setInt( (value & LATCH_INT_EN) && (m_regs[REG_INT_STATUS] & DATA_RDY) );
            break;
    }
}

void MPU6050::measure()
{
    double accel = 16384 >> ((m_regs[REG_ACCEL_CONFIG]>>3) & 3);       // Counts per g:   +-2, 4, 8, 16 g
    double gyro  = 131.0/(1 << ((m_regs[REG_GYRO_CONFIG]>>3) & 3));    // Counts per °/s: +-250, 500, 1000, 2000 °/s

    uint8_t* reg = &m_regs[REG_DATA];
    for( int i=0; i<VALUES; ++i )
    {
        double v = m_value[i];
        if     ( i <  TEMP ) v *= accel;
        else if( i == TEMP ) v = (v-36.53)*340;
        else                 v *= gyro;

        int raw = qRound( qBound( -32768.0, v, 32767.0 ) );
        *reg++ = raw>>8;
        *reg++ = raw;
    }
}

void MPU6050::contextMenu( QGraphicsSceneContextMenuEvent* event, QMenu* menu )
{
    QAction* openSerMon = menu->addAction( m_theme->icon(":/terminal.svg"),tr("Open I2C Monitor.") );
    QObject::connect( openSerMon, &QAction::triggered, [=](){ slotOpenMon(); } );

    menu->addSeparator();
    Component::contextMenu( event, menu );
}

void MPU6050::slotOpenMon()
{
    openMonitor( idLabel(), 0 );
}

void MPU6050::paint( QPainter* p, const QStyleOptionGraphicsItem* o, QWidget* w )
{
    Component::paint( p, o, w );

    p->setBrush( QColor( 20, 30, 60 ) );
    p->drawRoundedRect( m_area, 1, 1 );

    p->setPen( QColor( 250, 250, 200 ) );
    p->setFont( m_font );
    p->drawText( QRectF(-22,-16, 44, 40 ), Qt::AlignCenter, "MPU6050" );

    Component::paintSelected( p );
}
