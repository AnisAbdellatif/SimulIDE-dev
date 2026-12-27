/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include <QQueue>
#include <QVector>

#include "qemumodule.h"
#include "e-element.h"

class IoPin;

// Transmitter or receiver: generates its clocks and moves the bits of the slots
class I2sChannel : public eElement
{
        friend class Esp32I2s;

    public:
        I2sChannel( QString id, bool tx );
        ~I2sChannel();

        void initialize() override;
        void runEvent() override;

        void start( uint64_t conf );
        void stop();
        void addSlots( uint64_t slotPair );
        uint64_t takeSlots();
        int frames() { return m_slots.size()/m_frameWords; }

    private:
        void setClock( bool bck, bool ws );
        void sample( int pos );

        bool m_tx;
        IoPin* m_bckPin;
        IoPin* m_wsPin;
        IoPin* m_dataPin;
        I2sChannel* m_receiver; // Transmitter: receiver that could use this clock

        // Format
        uint64_t m_bitTime;
        int  m_slotBits;
        int  m_frameBits;
        int  m_frameWords;      // 2 slots in each word
        int  m_wsWidth;
        bool m_wsFirst;         // WS level at frame start
        int  m_shift;           // Data bits after WS
        bool m_follow;          // Receiver: use the clock of the transmitter

        bool m_running;
        bool m_clocking;        // Transmitter: false while there is nothing to send
        bool m_started;
        bool m_bck;
        bool m_inFrame;         // Receiver: got the first bit of the frame
        int  m_bit;             // From frame start in WS
        QVector<uint32_t> m_frame;
        QQueue<uint64_t>  m_slots;
};

// I2S wires of ESP32, ESP32-S3 and ESP32-C3.
// Registers, DMA and interrupts are in Qemu, which sends and asks for the slots here.
class Esp32I2s : public QemuModule
{
    public:
        Esp32I2s( QemuDevice* mcu, QString name, uint64_t memStart, uint64_t memEnd );
        ~Esp32I2s();

        void setDummy( IoPin* pin );
        IoPin** getTxBckPinPtr() { return &m_tx->m_bckPin; }
        IoPin** getTxWsPinPtr()  { return &m_tx->m_wsPin; }
        IoPin** getDoutPinPtr()  { return &m_tx->m_dataPin; }
        IoPin** getRxBckPinPtr() { return &m_rx->m_bckPin; }
        IoPin** getRxWsPinPtr()  { return &m_rx->m_wsPin; }
        IoPin** getDinPinPtr()   { return &m_rx->m_dataPin; }

    private:
        void writeRegister() override;
        void readRegister() override;

        I2sChannel* m_tx;
        I2sChannel* m_rx;
};
