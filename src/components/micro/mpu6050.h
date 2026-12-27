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

// 3 axis accelerometer and gyroscope with data ready interrupt.
// Not implemented: FIFO, DMP, auxiliary I2C bus, self test and motion detection.

class MPU6050 : public IoComponent, public TwiModule
{
    public:
        MPU6050( QString type, QString id );
        ~MPU6050();

 static Component* construct( QString type, QString id );
 static LibraryItem* libraryItem();

        enum value_t{ ACC_X=0, ACC_Y, ACC_Z, TEMP, GYR_X, GYR_Y, GYR_Z, VALUES }; // In register order

        template<int i> double value() { return m_value[i]; }
        template<int i> void setValue( double v ) { m_value[i] = v; }

        void initialize() override;
        void stamp() override;
        void runEvent() override;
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
        void resetRegs();
        void initInt();
        void writeReg( uint8_t reg, uint8_t value );
        void measure();
        void startSampling();
        void clearInt();
        void setInt( bool active );
        uint64_t samplePeriod();

        double m_value[VALUES]; // g, °C, °/s

        uint8_t m_regs[128];
        uint8_t m_regPtr;
        bool m_isData;          // Next written byte is a register value (not an address)
        bool m_reading;         // In the middle of a burst read

        IoPin* m_intPin;

        QFont m_font;

        Pin m_vdd;
        Pin m_gnd;
};
