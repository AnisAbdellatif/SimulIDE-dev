/***************************************************************************
 *   Copyright (C) 2026 by Anis Abdellatif                                 *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include "esp32mcpwm.h"
#include "iopin.h"
#include "simulator.h"

#define CLK_CFG       0x000
#define TIMER_BASE    0x004 // 3 timers, 0x10 each
#define TIMER_SIZE    0x10
#define TIMER_CFG0    0x00
#define TIMER_CFG1    0x04
#define TIMER_STATUS  0x0C
#define TIMERSEL      0x038
#define OPER_BASE     0x03C // 3 operators, 0x38 each
#define OPER_SIZE     0x38
#define OPER_CMP_CFG  0x00
#define OPER_CMP_A    0x04
#define OPER_CMP_B    0x08
#define OPER_GEN_CFG  0x0C
#define OPER_FORCE    0x10
#define OPER_GEN_A    0x14
#define OPER_GEN_B    0x18
#define OPER_DT_CFG   0x1C
#define OPER_FH_STATUS 0x34
#define UPDATE_CFG    0x10C
#define INT_ENA       0x110
#define INT_RAW       0x114
#define INT_ST        0x118
#define INT_CLR       0x11C
#define VERSION       0x124
#define REGS_END      0x128

// Methods to update the active registers. 0: immediately
#define UPDATE_ZERO   (1<<0)
#define UPDATE_PERIOD (1<<1)

// Actions in GEN_A, GEN_B: 2 bits each. 1: low, 2: high, 3: toggle
#define ACT_ZERO      0  // Counting up. +12 when counting down
#define ACT_PERIOD    2
#define ACT_CMP_A     4
#define ACT_CMP_B     6
#define ACT_DOWN      12

#define PS_PER_CLOCK  6250 // 160 MHz

McpwmTimer::McpwmTimer( QString id, Esp32Mcpwm* mcpwm, int n )
          : eElement( id )
{
    m_mcpwm  = mcpwm;
    m_number = n;
    reset();
}
McpwmTimer::~McpwmTimer(){}

void McpwmTimer::reset()
{
    m_running   = false;
    m_down      = false;
    m_mode      = 0;
    m_prescaler = 0;
    m_stop      = stopNever;
    m_period    = 255;
    m_count     = 0;
    m_countTime = 0;
}

uint64_t McpwmTimer::tickPs()
{
    uint64_t groupPrescaler = (m_mcpwm->reg( CLK_CFG ) & 0xFF)+1;
    return groupPrescaler*(m_prescaler+1)*PS_PER_CLOCK;
}

void McpwmTimer::sync()
{
    if( !m_running ) return;

    uint64_t ticks = (Simulator::self()->circTime()-m_countTime)/tickPs();

    // An event at this same time could be still pending: it will do the last tick
    if( eventTime && m_countTime+ticks*tickPs() >= eventTime ) ticks--;

    m_countTime += ticks*tickPs();
    if( m_down ) m_count -= ticks;
    else         m_count += ticks;
}

void McpwmTimer::schedule()
{
    Simulator::self()->cancelEvents( this );
    if( !m_running ) return;

    uint32_t ticks;
    if( m_down ) ticks = m_count ? m_count : 1;                              // To 0, or from 0 to period
    else         ticks = m_count < m_period ? m_period-m_count : 1;          // To period, or from period to 0

    for( int i=0; i<3; ++i )
    {
        if( !m_mcpwm->isConnected( i, m_number ) ) continue;
        for( uint32_t compare : m_mcpwm->m_operators[i].compare )
        {
            if( compare > m_period ) continue;
            if( m_down ){ if( compare < m_count ) ticks = qMin( ticks, m_count-compare ); }
            else        { if( compare > m_count ) ticks = qMin( ticks, compare-m_count ); }
        }
    }
    Simulator::self()->addEventAt( m_countTime+ticks*tickPs(), this );
}

void McpwmTimer::runEvent()
{
    uint64_t now = Simulator::self()->circTime();
    uint32_t ticks = (now-m_countTime)/tickPs();
    m_countTime = now;

    if( m_down ) m_count = m_count ? m_count-ticks : m_period;
    else         m_count = m_count < m_period ? m_count+ticks : 0;

    bool isZero   = m_count == 0;
    bool isPeriod = m_count == m_period;

    if( (isZero && m_stop == stopAtZero) || (isPeriod && m_stop == stopAtPeriod) )
    {
        m_running = false;
        m_mcpwm->reg( INT_RAW ) |= 1<<m_number;
        m_mcpwm->updateIrq();
        return;
    }
    if( m_mode == 3 )                       // Up-down
    {
        if     ( isZero )   m_down = false;
        else if( isPeriod ) m_down = true;
    }
    m_mcpwm->timerEvents( m_number, isZero, isPeriod );
    schedule();
}

// -------------------------------------------------

Esp32Mcpwm::Esp32Mcpwm( QemuDevice* mcu, QString name, int irqSource, uint64_t memStart, uint64_t memEnd )
          : QemuModule( mcu, name, 0, nullptr, memStart, memEnd )
{
    m_irqSource = irqSource;

    for( int i=0; i<3; ++i )
    {
        m_timers[i] = new McpwmTimer( name+"-Timer"+QString::number(i), this, i );
        for( mcpwmOutput &out : m_operators[i].out ) out.pin = nullptr;
    }
    Esp32Mcpwm::reset();
}
Esp32Mcpwm::~Esp32Mcpwm()
{
    for( McpwmTimer* timer : m_timers ) delete timer;
}

void Esp32Mcpwm::setDummy( IoPin* pin )
{
    for( int i=0; i<6; ++i ) *getPinPtr( i ) = pin;
}

void Esp32Mcpwm::reset()
{
    m_irqLevel = false;
    for( uint32_t &r : m_regs ) r = 0;

    for( int i=0; i<3; ++i )
    {
        m_timers[i]->reset();
        reg( TIMER_BASE+i*TIMER_SIZE+TIMER_CFG0 ) = 255<<8;

        mcpwmOperator &oper = m_operators[i];
        for( int j=0; j<2; ++j )
        {
            oper.compare[j]     = 0;
            oper.compPending[j] = false;
            oper.actPending[j]  = false;
            oper.out[j] = { oper.out[j].pin, false, 0, 0 };
        }
        oper.forcePending = false;
        reg( OPER_BASE+i*OPER_SIZE+OPER_FORCE )  = 1<<5;
        reg( OPER_BASE+i*OPER_SIZE+OPER_DT_CFG ) = (1<<15) | (1<<16);
    }
    reg( UPDATE_CFG ) = 0x55;
    reg( VERSION )    = 0x02107230;
}

void Esp32Mcpwm::connected( bool c )
{
    if( !c ) return;
    for( mcpwmOperator &oper : m_operators )
        for( mcpwmOutput &out : oper.out )
            if( out.pin ) out.pin->setOutState( out.level );
}

bool Esp32Mcpwm::isConnected( int oper, int timer )
{
    return ((m_regs[TIMERSEL/4] >> 2*oper) & 3) == (uint32_t)timer;
}

bool Esp32Mcpwm::updateEnabled( int oper )
{
    uint32_t mask = 1 | 1<<(2+2*oper);
    return (reg( UPDATE_CFG ) & mask) == mask;
}

void Esp32Mcpwm::doAction( mcpwmOutput &out, int action )
{
    if( action == 0 || out.force == 1 || out.force == 2 ) return;
    bool level = action == 3 ? !out.level : action == 2;
    if( out.level == level ) return;
    out.level = level;
    if( out.pin ) out.pin->setOutState( level );
}

void Esp32Mcpwm::timerEvents( int n, bool isZero, bool isPeriod )
{
    McpwmTimer* timer = m_timers[n];

    if( isZero && (reg( TIMER_BASE+n*TIMER_SIZE+TIMER_CFG0 ) >> 24 & UPDATE_ZERO) && (reg( UPDATE_CFG ) & 1) )
        loadPeriod( n );

    int down = timer->m_down ? ACT_DOWN : 0;

    for( int i=0; i<3; ++i )
    {
        if( !isConnected( i, n ) ) continue;
        mcpwmOperator &oper = m_operators[i];

        if( isZero )   loadOperator( i, UPDATE_ZERO );
        if( isPeriod ) loadOperator( i, UPDATE_PERIOD );

        bool isA = oper.compare[0] == timer->m_count;
        bool isB = oper.compare[1] == timer->m_count;

        if( isA ) reg( INT_RAW ) |= 1<<(15+i);
        if( isB ) reg( INT_RAW ) |= 1<<(18+i);

        for( mcpwmOutput &out : oper.out )
        {
            auto action = [&]( bool event, int shift ){ if( event ) doAction( out, (out.actions >> (shift+down)) & 3 ); };

            // Lower priority first: the last one stays
            action( timer->m_down ? isPeriod : isZero, timer->m_down ? ACT_PERIOD : ACT_ZERO );
            action( isA, ACT_CMP_A );
            action( isB, ACT_CMP_B );
            action( timer->m_down ? isZero : isPeriod, timer->m_down ? ACT_ZERO : ACT_PERIOD );
        }
    }
    if( isZero )   reg( INT_RAW ) |= 1<<(3+n);
    if( isPeriod ) reg( INT_RAW ) |= 1<<(6+n);
    updateIrq();
}

void Esp32Mcpwm::loadPeriod( int n )
{
    m_timers[n]->m_period = (reg( TIMER_BASE+n*TIMER_SIZE+TIMER_CFG0 ) >> 8) & 0xFFFF;
}

void Esp32Mcpwm::loadOperator( int n, uint8_t event ) // event = 0: load registers with immediate update
{
    if( !updateEnabled( n ) ) return;

    mcpwmOperator &oper = m_operators[n];
    uint32_t base = OPER_BASE+n*OPER_SIZE;
    uint32_t &cmpCfg = reg( base+OPER_CMP_CFG );

    auto update = [event]( uint32_t method ){ return event ? (method & event) != 0 : method == 0; };

    for( int i=0; i<2; ++i )
    {
        if( oper.compPending[i] && update( (cmpCfg >> 4*i) & 0b1111 ) )
        {
            oper.compPending[i] = false;
            oper.compare[i] = reg( base+OPER_CMP_A+4*i );
            cmpCfg &= ~(1<<(8+i));                      // Shadow register empty
        }
        if( oper.actPending[i] && update( reg( base+OPER_GEN_CFG ) & 0b1111 ) )
        {
            oper.actPending[i] = false;
            oper.out[i].actions = reg( base+OPER_GEN_A+4*i );
        }
    }
    if( oper.forcePending && update( reg( base+OPER_FORCE ) & 0b111111 ) ) setForce( n );
}

void Esp32Mcpwm::setForce( int n )
{
    mcpwmOperator &oper = m_operators[n];
    oper.forcePending = false;
    for( int i=0; i<2; ++i )
    {
        uint8_t force = (reg( OPER_BASE+n*OPER_SIZE+OPER_FORCE ) >> (6+2*i)) & 3;
        oper.out[i].force = 0;
        if( force == 1 || force == 2 ) doAction( oper.out[i], force );
        oper.out[i].force = force;
    }
}

void Esp32Mcpwm::syncTimers()     { for( McpwmTimer* timer : m_timers ) timer->sync(); }
void Esp32Mcpwm::scheduleTimers() { for( McpwmTimer* timer : m_timers ) timer->schedule(); }

void Esp32Mcpwm::updateIrq()
{
    bool level = reg( INT_RAW ) & reg( INT_ENA );
    if( m_irqLevel == level ) return;
    m_irqLevel = level;
    setInterrupt( m_irqSource, level );
}

void Esp32Mcpwm::writeRegister()
{
    uint32_t offset = m_eventAddress-m_memStart;
    uint32_t value  = m_eventValue;
    if( offset >= REGS_END ) return;

    if( offset == INT_ENA )      { reg( INT_ENA ) = value;   updateIrq(); return; }
    if( offset == INT_CLR )      { reg( INT_RAW ) &= ~value; updateIrq(); return; }
    if( offset == INT_RAW || offset == INT_ST ) return;

    syncTimers();

    if( offset >= TIMER_BASE && offset < TIMER_BASE+3*TIMER_SIZE )
        writeTimer( (offset-TIMER_BASE)/TIMER_SIZE, (offset-TIMER_BASE)%TIMER_SIZE, value );
    else if( offset >= OPER_BASE && offset < OPER_BASE+3*OPER_SIZE )
        writeOperator( (offset-OPER_BASE)/OPER_SIZE, (offset-OPER_BASE)%OPER_SIZE, value );
    else
    {
        uint32_t changed = reg( offset ) ^ value;
        reg( offset ) = value;

        if( offset == UPDATE_CFG )      // Forced updates: when the bit is toggled
        {
            for( int i=0; i<3; ++i )
            {
                bool global = changed & (1<<1);
                if( global ) loadPeriod( i );
                if( global || (changed & (1<<(3+2*i))) )
                {
                    uint32_t base = OPER_BASE+i*OPER_SIZE;
                    for( int j=0; j<2; ++j )
                    {
                        m_operators[i].compare[j]     = reg( base+OPER_CMP_A+4*j );
                        m_operators[i].compPending[j] = false;
                        m_operators[i].out[j].actions = reg( base+OPER_GEN_A+4*j );
                        m_operators[i].actPending[j]  = false;
                    }
                    reg( base+OPER_CMP_CFG ) &= 0xFF;
                    setForce( i );
                }
            }
        }
    }
    scheduleTimers();
}

void Esp32Mcpwm::writeTimer( int n, uint32_t offset, uint32_t value )
{
    McpwmTimer* timer = m_timers[n];
    if( offset == TIMER_STATUS ) return;

    reg( TIMER_BASE+n*TIMER_SIZE+offset ) = value;

    if( offset == TIMER_CFG0 )
    {
        if( !timer->m_running ) timer->m_prescaler = value; // Active at start
        if( ((value >> 24) & 3) == 0 && (reg( UPDATE_CFG ) & 1) ) loadPeriod( n );
    }
    else if( offset == TIMER_CFG1 )
    {
        uint8_t command = value & 7;
        timer->m_mode = (value >> 3) & 3;

        if     ( timer->m_mode == 0 ) timer->m_running = false;
        else if( timer->m_mode == 1 ) timer->m_down = false;
        else if( timer->m_mode == 2 ) timer->m_down = true;

        if( timer->m_mode && command < 5 )
        {
            // 0: stop at 0, 1: stop at period, 2: start, 3: start and stop at 0, 4: start and stop at period
            timer->m_stop = command == 2 ? McpwmTimer::stopNever
                          : (command == 0 || command == 3) ? McpwmTimer::stopAtZero : McpwmTimer::stopAtPeriod;

            if( command >= 2 && !timer->m_running )
            {
                timer->m_running   = true;
                timer->m_countTime = Simulator::self()->circTime();

                if( timer->m_count == 0 )       // Starting is also a zero event, without interrupt
                {
                    uint32_t raw = reg( INT_RAW );
                    timerEvents( n, true, false );
                    reg( INT_RAW ) = raw;
                    updateIrq();
                }
            }
        }
    }
}

void Esp32Mcpwm::writeOperator( int n, uint32_t offset, uint32_t value )
{
    mcpwmOperator &oper = m_operators[n];
    uint32_t base = OPER_BASE+n*OPER_SIZE;
    uint32_t &r = reg( base+offset );

    switch( offset ) {
        case OPER_FH_STATUS: return;
        case OPER_CMP_CFG:
            r = (value & 0xFF) | (r & 0x300 & ~value); // Shadow full bits: write 1 to clear
            break;
        case OPER_CMP_A:
        case OPER_CMP_B:{
            int i = (offset-OPER_CMP_A)/4;
            r = value & 0xFFFF;
            oper.compPending[i] = true;
            reg( base+OPER_CMP_CFG ) |= 1<<(8+i);
        }break;
        case OPER_GEN_A:
        case OPER_GEN_B:
            r = value;
            oper.actPending[(offset-OPER_GEN_A)/4] = true;
            break;
        case OPER_FORCE:{
            uint32_t changed = r ^ value;
            r = value;
            if( changed & 0x3C0 ) oper.forcePending = true;
            for( int i=0; i<2; ++i )                   // Non continuous force: when the bit is toggled
                if( changed & (1<<(10+3*i)) )
                {
                    int action = (value >> (11+3*i)) & 3;
                    if( action < 3 ) doAction( oper.out[i], action );
                }
        }break;
        default: r = value;
    }
    loadOperator( n, 0 );
}

void Esp32Mcpwm::readRegister()
{
    uint32_t offset = m_eventAddress-m_memStart;
    uint32_t value  = 0;

    if( offset < REGS_END ) value = reg( offset );

    if     ( offset == INT_ST )  value = reg( INT_RAW ) & reg( INT_ENA );
    else if( offset == INT_CLR ) value = 0;
    else if( offset >= TIMER_BASE && offset < TIMER_BASE+3*TIMER_SIZE
         && (offset-TIMER_BASE)%TIMER_SIZE == TIMER_STATUS )
    {
        McpwmTimer* timer = m_timers[(offset-TIMER_BASE)/TIMER_SIZE];
        timer->sync();
        value = timer->m_count | (timer->m_down ? 1<<16 : 0);
    }
    m_arena->regData = value;
    m_arena->qemuAction = SIM_READ;
}
