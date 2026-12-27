/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 *   License: AGPL-3.0                                                     *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include <QPainter>
#include <QMenu>

#include <functional>
#include <math.h>

#include "bme280.h"
#include "itemlibrary.h"
#include "propdialog.h"
#include "iopin.h"

#include "doubleprop.h"

#define tr(str) simulideTr("BME280",str)

enum bme280Reg_t{
    REG_CALIB_A   = 0x88, // dig_T1 ... dig_P9, reserved, dig_H1
    REG_ID        = 0xD0,
    REG_RESET     = 0xE0,
    REG_CALIB_B   = 0xE1, // dig_H2 ... dig_H6
    REG_CTRL_HUM  = 0xF2,
    REG_CTRL_MEAS = 0xF4,
    REG_CONFIG    = 0xF5,
    REG_DATA      = 0xF7, // Pressure(3), temperature(3), humidity(2)
};

// Calibration values: drivers read them to convert raw data to units.
// Temperature and pressure ones are the example in the BMP280 datasheet.
static const int64_t T1 = 27504, T2 = 26435, T3 = -1000;
static const int64_t P1 = 36477, P2 = -10685, P3 = 3024, P4 = 2855, P5 = 140, P6 = -7, P7 = 15500, P8 = -14600, P9 = 6000;
static const int64_t H1 = 75, H2 = 362, H3 = 0, H4 = 313, H5 = 50, H6 = 30;

// Compensation formulas from the datasheet

static int64_t tFine( int64_t adc )
{
    int64_t d = (adc>>4) - T1;
    return ((((adc>>3) - T1*2)*T2)>>11) + ((((d*d)>>12)*T3)>>14);
}

static double compTemp( int64_t adc ) // °C
{
    return ((tFine( adc )*5 + 128)>>8)/100.0;
}

static double compPress( int64_t adc, int64_t fine ) // Pa
{
    int64_t var1 = fine - 128000;
    int64_t var2 = var1*var1*P6 + var1*P5*(1<<17) + P4*(1LL<<35);
    var1 = ((var1*var1*P3)>>8) + var1*P2*(1<<12);
    var1 = (((1LL<<47) + var1)*P1)>>33;
    if( var1 == 0 ) return 0;

    int64_t p = 1048576 - adc;
    p = ((p*(1LL<<31) - var2)*3125)/var1;
    var1 = (P9*(p>>13)*(p>>13))>>25;
    var2 = (P8*p)>>19;
    return (((p + var1 + var2)>>8) + P7*16)/256.0;
}

static double compHumid( int64_t adc, int64_t fine ) // %
{
    int64_t v = fine - 76800;
    v = ((adc*(1<<14) - H4*(1<<20) - H5*v + 16384)>>15)
      * (((((((v*H6)>>10)*(((v*H3)>>11) + 32768))>>10) + 2097152)*H2 + 8192)>>14);
    v -= ((((v>>15)*(v>>15))>>7)*H1)>>4;
    v = qBound( (int64_t)0, v, (int64_t)419430400 );
    return (v>>12)/1024.0;
}

static int32_t findRaw( int32_t max, double value, std::function<double(int32_t)> comp ) // Raw data giving this value
{
    bool rising = comp( max ) > comp( 0 );
    int32_t low = 0;
    while( low < max )
    {
        int32_t mid = (low+max)/2;
        double v = comp( mid );
        if( rising ? v >= value : v <= value ) max = mid;
        else                                   low = mid+1;
    }
    if( low > 0 && fabs( comp( low-1 )-value ) < fabs( comp( low )-value ) ) low--;
    return low;
}

Component* BME280::construct( QString type, QString id ) { return new BME280( type, id ); }

LibraryItem* BME280::libraryItem()
{
    return new LibraryItem(
        "BME280",
        "Sensors",
        "ic_comp.png",
        "BME280",
        BME280::construct );
}

BME280::BME280( QString type, QString id )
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
      "IL03SDO",     // I2C address bit 0
    });

    m_inpPin[0]->setPinMode( openCo );
    TwiModule::setSdaPin( m_inpPin[0] );

    m_inpPin[1]->setPinMode( openCo );
    TwiModule::setSclPin( m_inpPin[1] );

    QColor labelColor( 250, 250, 200 );
    for( IoPin* pin : m_inpPin ) pin->setLabelColor( labelColor );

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

    m_cCode = 0x76;

    m_temp     = 22.5;
    m_pressure = 1013.25;
    m_humidity = 45;
    reset();

    addPropGroup( { tr("Main"), {
        new DoubProp<BME280>("Temp", tr("Temperature"),"°C"
                            , this, &BME280::temp, &BME280::setTemp ),

        new DoubProp<BME280>("Pressure", tr("Pressure"),"_hPa"
                            , this, &BME280::pressure, &BME280::setPressure ),

        new DoubProp<BME280>("Humi", tr("Humidity"),"_%"
                            , this, &BME280::humidity, &BME280::setHumidity ),
    },0} );
}
BME280::~BME280(){}

void BME280::initialize()
{
    TwiModule::initialize();
    reset();
}

void BME280::stamp()
{
    TwiModule::setMode( TWI_SLAVE );
    m_inpPin[2]->changeCallBack( this );
}

void BME280::reset()
{
    memset( m_regs, 0, sizeof( m_regs ) );
    m_regPtr  = 0;
    m_isData  = false;
    m_reading = false;

    const int64_t calib[] = { T1, T2, T3, P1, P2, P3, P4, P5, P6, P7, P8, P9 };
    uint8_t* reg = &m_regs[REG_CALIB_A];
    for( int64_t c : calib ){
        *reg++ = c & 0xFF;
        *reg++ = (c>>8) & 0xFF;
    }
    m_regs[0xA1] = H1;

    reg = &m_regs[REG_CALIB_B];
    reg[0] = H2 & 0xFF;
    reg[1] = H2>>8;
    reg[2] = H3;
    reg[3] = H4>>4;
    reg[4] = (H4 & 0x0F) | (H5 & 0x0F)<<4;
    reg[5] = H5>>4;
    reg[6] = H6;

    m_regs[REG_ID] = 0x60;
    setData( 0x80000, 0x80000, 0x8000 );
}

void BME280::voltChanged()
{
    m_address = m_cCode;
    if( m_inpPin[2]->getInpState() ) m_address += 1;

    TwiModule::voltChanged();        // Run I2C Engine
}

void BME280::startWrite() { m_isData = m_reading = false; }

void BME280::I2Cstop()
{
    m_reading = false;
    TwiModule::I2Cstop();
}

void BME280::readByte() // Master writes pairs: register address, value
{
    if( m_isData ) writeReg( m_regPtr, m_rxReg );
    else           m_regPtr = m_rxReg;
    m_isData = !m_isData;

    TwiModule::readByte();
}

void BME280::writeByte() // Master reads: register address auto-increments
{
    if( !m_reading ) // First byte: measure now, data must not change during a burst
    {
        m_reading = true;
        bool normalMode = (m_regs[REG_CTRL_MEAS] & 3) == 3;
        if( normalMode && m_regPtr >= REG_DATA && m_regPtr < REG_DATA+8 ) measure();
    }
    m_txReg = m_regs[m_regPtr++];

    TwiModule::writeByte();
}

void BME280::writeReg( uint8_t reg, uint8_t value )
{
    switch( reg )
    {
        case REG_RESET:    if( value == 0xB6 ) reset();       break;
        case REG_CTRL_HUM: m_regs[reg] = value & 0x07;        break;
        case REG_CONFIG:   m_regs[reg] = value & 0xFD;        break;
        case REG_CTRL_MEAS:
        {
            m_regs[reg] = value;
            uint8_t mode = value & 3;
            if( mode == 1 || mode == 2 ) // Forced mode: measure once and go to sleep
            {
                measure();
                m_regs[reg] &= ~3;
            }
        }
    }
}

void BME280::measure()
{
    int32_t temp  = findRaw( 0xFFFFF, m_temp, compTemp );
    int64_t fine  = tFine( temp );
    int32_t press = findRaw( 0xFFFFF, m_pressure*100, [fine]( int32_t r ){ return compPress( r, fine ); } );
    int32_t hum   = findRaw( 0xFFFF, m_humidity, [fine]( int32_t r ){ return compHumid( r, fine ); } );

    uint8_t ctrl = m_regs[REG_CTRL_MEAS]; // Oversampling 0: measurement skipped
    if( !(ctrl & 0xE0) )              temp  = 0x80000;
    if( !(ctrl & 0x1C) )              press = 0x80000;
    if( !(m_regs[REG_CTRL_HUM] & 7) ) hum   = 0x8000;
    setData( temp, press, hum );
}

void BME280::setData( int32_t temp, int32_t press, int32_t hum )
{
    uint8_t* reg = &m_regs[REG_DATA];
    for( int32_t v : { press, temp } ){
        *reg++ = v>>12;
        *reg++ = v>>4;
        *reg++ = v<<4;
    }
    *reg++ = hum>>8;
    *reg   = hum;
}

void BME280::setTemp( double temp )
{
    m_temp = qBound( -40.0, temp, 85.0 );
    update();
}

void BME280::setPressure( double hPa )
{
    m_pressure = qBound( 300.0, hPa, 1100.0 );
    update();
}

void BME280::setHumidity( double humidity )
{
    m_humidity = qBound( 0.0, humidity, 100.0 );
    update();
}

void BME280::contextMenu( QGraphicsSceneContextMenuEvent* event, QMenu* menu )
{
    QAction* openSerMon = menu->addAction( m_theme->icon(":/terminal.svg"),tr("Open I2C Monitor.") );
    QObject::connect( openSerMon, &QAction::triggered, [=](){ slotOpenMon(); } );

    menu->addSeparator();
    Component::contextMenu( event, menu );
}

void BME280::slotOpenMon()
{
    openMonitor( idLabel(), 0 );
}

void BME280::paint( QPainter* p, const QStyleOptionGraphicsItem* o, QWidget* w )
{
    Component::paint( p, o, w );

    p->setBrush( QColor( 50, 30, 80 ) );
    p->drawRoundedRect( m_area, 1, 1 );

    p->setPen( QColor( 250, 250, 200 ) );
    p->setFont( m_font );
    p->drawText( QRectF(-22,-14, 44, 36 ), Qt::AlignCenter
               , QString::number( m_temp, 'f', 1 )+"°C\n"
               + QString::number( m_pressure, 'f', 1 )+"hPa\n"
               + QString::number( m_humidity, 'f', 1 )+"%" );

    Component::paintSelected( p );
}
