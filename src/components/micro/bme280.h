/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 *   License: AGPL-3.0                                                     *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include "twimodule.h"
#include "iocomponent.h"
#include "pin.h"

class LibraryItem;

// Temperature, pressure and humidity sensor, I2C only.
// Measurements take no time: STATUS never shows "measuring".

class BME280 : public IoComponent, public TwiModule
{
    public:
        BME280( QString type, QString id );
        ~BME280();

 static Component* construct( QString type, QString id );
 static LibraryItem* libraryItem();

        double temp() { return m_temp; }
        void setTemp( double temp );

        double pressure() { return m_pressure; }
        void setPressure( double hPa );

        double humidity() { return m_humidity; }
        void setHumidity( double humidity );

        void initialize() override;
        void stamp() override;
        void voltChanged() override;

        void startWrite() override;
        void readByte() override;
        void writeByte() override;
        void I2Cstop() override;

        void paint( QPainter* p, const QStyleOptionGraphicsItem* o, QWidget* w ) override;

    public slots:
        void slotOpenMon();

    protected:
        void contextMenu( QGraphicsSceneContextMenuEvent* event, QMenu* menu ) override;

    private:
        void reset();
        void writeReg( uint8_t reg, uint8_t value );
        void measure();
        void setData( int32_t temp, int32_t press, int32_t hum );

        double m_temp;      // °C
        double m_pressure;  // hPa
        double m_humidity;  // %

        uint8_t m_regs[256];
        uint8_t m_regPtr;
        bool m_isData;      // Next written byte is a register value (not an address)
        bool m_reading;     // In the middle of a burst read

        QFont m_font;

        Pin m_vdd;
        Pin m_gnd;
};
