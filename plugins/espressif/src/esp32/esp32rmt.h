/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include <QQueue>

#include "qemumodule.h"
#include "e-element.h"

class IoPin;

// Plays the symbols sent by an RMT channel on its pin
class RmtChannel : public eElement
{
        friend class Esp32Rmt;

    public:
        RmtChannel( QString id );
        ~RmtChannel();

        void initialize() override;
        void runEvent() override;

        void addLevel( bool level, uint64_t time );
        void stop();

    private:
        struct rmtLevel{
            bool level;
            uint64_t time;
        };
        QQueue<rmtLevel> m_levels;
        bool   m_playing;
        IoPin* m_pin;
};

// RMT transmitter of ESP32, ESP32-S3 and ESP32-C3.
// Registers, RAM and interrupts are in Qemu, which sends the symbols here.
class Esp32Rmt : public QemuModule
{
    public:
        Esp32Rmt( QemuDevice* mcu, QString name, int channels, uint64_t memStart, uint64_t memEnd );
        ~Esp32Rmt();

        void setDummy( IoPin* pin );
        IoPin** getPinPtr( int n ) { return &m_channels[n]->m_pin; }

    private:
        void writeRegister() override;

        QList<RmtChannel*> m_channels;
};
