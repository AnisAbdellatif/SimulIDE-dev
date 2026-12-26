/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include "qemumodule.h"
#include "e-element.h"

class Esp32Pin;

// Pulse counter of ESP32 (8 units) and ESP32-S3 (4 units).
// Not implemented: glitch filter, every edge counts.
class Esp32Pcnt : public QemuModule, public eElement
{
    public:
        Esp32Pcnt( QemuDevice* mcu, QString name, bool s3, uint64_t memStart, uint64_t memEnd );
        ~Esp32Pcnt();

        void reset() override;
        void voltChanged() override;

        // GPIO matrix: select the pin of an input signal. False if the signal is not from PCNT
        bool setInput( int func, uint32_t config, Esp32Pin** pads, int padCount );

    private:
        struct pcntInput{
            Esp32Pin* pin; // nullptr: constant level
            bool inverted; // Or level if constant
        };
        struct pcntUnit{
            uint32_t conf[3];
            uint32_t status;
            int16_t  count;
            pcntInput input[4]; // SIG_CH0, SIG_CH1, CTRL_CH0, CTRL_CH1
            bool     level[2];  // Last level of SIG_CH0, SIG_CH1
        };

        void writeRegister() override;
        void readRegister() override;

        bool inputLevel( const pcntInput &input );
        void step( int unit, int increment );
        void updateIrq();

        bool m_s3;
        int  m_unitN;
        int  m_irqSource;

        uint32_t m_cntAddr; // Offsets of registers after the configuration of units
        uint32_t m_intAddr;
        uint32_t m_statusAddr;
        uint32_t m_ctrlAddr;

        uint32_t m_intRaw;
        uint32_t m_intEna;
        uint32_t m_ctrl;
        bool     m_irqLevel;

        pcntUnit m_units[8];
};
