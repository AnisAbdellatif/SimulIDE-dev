/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include "qemumodule.h"
#include "e-element.h"

class IoPin;
class Esp32Mcpwm;

class McpwmTimer : public eElement
{
        friend class Esp32Mcpwm;

    public:
        McpwmTimer( QString id, Esp32Mcpwm* mcpwm, int n );
        ~McpwmTimer();

        void runEvent() override;

    private:
        enum stopMode_t { stopNever=0, stopAtZero, stopAtPeriod };

        void reset();
        void sync();       // Update m_count to current time
        void schedule();   // Next event: 0, period or a comparator
        uint64_t tickPs();

        Esp32Mcpwm* m_mcpwm;
        int m_number;

        bool m_running;
        bool m_down;       // Counting direction
        uint8_t m_mode;    // 0: freeze, 1: up, 2: down, 3: up-down
        uint8_t m_prescaler;
        stopMode_t m_stop;

        uint32_t m_period;
        uint32_t m_count;
        uint64_t m_countTime; // Time when timer reached m_count
};

// Motor control PWM of ESP32 and ESP32-S3: 3 timers and 3 operators with 2 outputs each.
// Not implemented: synchronization, dead time, carrier, faults and capture.
class Esp32Mcpwm : public QemuModule
{
        friend class McpwmTimer;

    public:
        Esp32Mcpwm( QemuDevice* mcu, QString name, int irqSource, uint64_t memStart, uint64_t memEnd );
        ~Esp32Mcpwm();

        void reset() override;
        void connected( bool c ) override;

        void setDummy( IoPin* pin );
        IoPin** getPinPtr( int n ) { return &m_operators[n/2].out[n%2].pin; } // 0A, 0B, 1A, 1B, 2A, 2B

    private:
        struct mcpwmOutput{
            IoPin*   pin;
            bool     level;
            uint8_t  force;   // Continuous force. 1: low, 2: high
            uint32_t actions; // Active GEN_A, GEN_B register
        };
        struct mcpwmOperator{
            uint32_t compare[2]; // Active comparators A, B
            bool     compPending[2];
            bool     actPending[2];
            bool     forcePending;
            mcpwmOutput out[2];
        };

        void writeRegister() override;
        void readRegister() override;

        void writeTimer( int n, uint32_t offset, uint32_t value );
        void writeOperator( int n, uint32_t offset, uint32_t value );

        bool isConnected( int oper, int timer );
        bool updateEnabled( int oper );
        void loadOperator( int n, uint8_t event ); // Load registers updated by this event
        void loadPeriod( int n );
        void timerEvents( int n, bool isZero, bool isPeriod );
        void doAction( mcpwmOutput &out, int action );
        void setForce( int oper );

        void syncTimers();
        void scheduleTimers();
        void updateIrq();

        uint32_t &reg( uint32_t offset ) { return m_regs[offset/4]; }

        int  m_irqSource;
        bool m_irqLevel;

        uint32_t m_regs[0x128/4];

        McpwmTimer*   m_timers[3];
        mcpwmOperator m_operators[3];
};
