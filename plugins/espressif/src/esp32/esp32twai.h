/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include <QQueue>
#include <QByteArray>
#include <QVector>

#include "qemumodule.h"
#include "e-element.h"

class IoPin;

// CAN 2.0B controller of the ESP32 family (SJA1000 in PeliCAN mode), bit by bit in its Tx and Rx pins.
// Bits are true for recessive and false for dominant.
class Esp32Twai : public QemuModule, public eElement
{
    public:
        Esp32Twai( QemuDevice* mcu, QString name, bool isEsp32, int irqSource, uint32_t* clk, uint64_t memStart, uint64_t memEnd );
        ~Esp32Twai();

        void reset() override;
        void connected( bool c ) override;

        void runEvent() override;
        void voltChanged() override;

        void setDummy( IoPin* pin );
        IoPin** getTxPinPtr() { return &m_txPin; }
        IoPin** getRxPinPtr() { return &m_rxPin; }

    private:
        enum phase_t{
            canOff=0,       // Reset mode
            canIntegrating, // Waiting for 11 recessive bits, 128 times to recover from Bus Off
            canIdle,
            canFrame,       // From SOF to CRC: the bits with stuffing
            canCrcDelim,
            canAck,
            canAckDelim,
            canEof,
            canIntermission,
            canErrorFlag,
            canErrorDelim
        };
        enum error_t{ errBit=0, errForm, errStuff, errOther };

        void writeRegister() override;
        void readRegister() override;

        void writeMode( uint8_t mode );
        void writeCommand( uint8_t command );

        void updateTiming();
        void startBit();
        void sampleBit( bool bit );
        bool nextLevel();
        void setTxLevel( bool level );

        void startFrame( bool transmit );
        void frameBit( bool bit );
        void buildFrame();
        void endFrame();
        void setIntermission();
        void lostArbitration();
        void frameError( error_t type, uint8_t segment );
        void txFinished( bool ok );

        void receiveFrame();
        bool acceptFrame( const QByteArray &frame );

        void updateErrors();
        void raise( uint8_t interrupt );
        void updateIrq();

        static uint16_t crc15( const QVector<bool> &bits, int size );

        bool m_isEsp32;
        int  m_irqSource;
        bool m_irqLevel;

        IoPin* m_txPin;
        IoPin* m_rxPin;
        IoPin* m_watchedPin;
        IoPin* m_dummyPin;
        bool   m_txLevel;

        // Registers
        uint8_t  m_mode;
        uint8_t  m_status;
        uint8_t  m_intRaw;
        uint8_t  m_intEna;
        uint32_t m_btr0;
        uint8_t  m_btr1;
        uint8_t  m_alc;
        uint8_t  m_ecc;
        uint8_t  m_warnLimit;
        uint8_t  m_clkDiv;
        uint8_t  m_filter[8];   // 4 codes, 4 masks
        uint8_t  m_txBuffer[13];
        int      m_txErrors;
        int      m_rxErrors;
        bool     m_passive;

        // Bit timing
        uint64_t m_sampleTime;  // ps from bit start to sample point
        uint64_t m_endTime;     // ps from sample point to next bit
        bool     m_sampleNext;

        // Bus state
        phase_t m_phase;
        int     m_count;        // Bits in this phase
        int     m_recoveries;   // Bus Off: sequences of 11 recessive bits left

        // Transmission
        bool m_txRequest;
        bool m_selfRx;
        bool m_singleShot;
        bool m_transmitting;    // We are the transmitter of the current frame
        bool m_suspend;         // Error passive transmitter: wait 8 bits more
        int  m_txPos;
        int  m_arbitrationEnd;
        QVector<bool> m_txBits;

        // Reception
        QVector<bool> m_rxBits; // Without stuff bits
        int  m_frameSize;       // 0: not known yet
        int  m_run;             // Consecutive equal bits
        bool m_lastBit;
        bool m_crcOk;

        int m_fifoBytes;
        QQueue<QByteArray> m_rxFifo;
};
