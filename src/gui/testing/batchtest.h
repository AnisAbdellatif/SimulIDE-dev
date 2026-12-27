/***************************************************************************
 *   Copyright (C) 2024 by Santiago González                               *
 *                                                                         *
 *   License: AGPL-3.0                                                     *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#pragma once

#include <QDir>
#include <QElapsedTimer>

class Component;

class BatchTest
{
    public:
        static void doBatchTest( QString folder );

        static void setTimeout( int seconds ) { m_timeout = seconds; } // For each Circuit, 0: no timeout
        static void setReport( QString file ) { m_reportFile = file; } // JUnit xml file
        static void setExitWhenDone( bool e ) { m_exitWhenDone = e; }  // Exit code 0: all passed, 1: some failed, 2: nothing tested

        static bool isRunning() { return m_running; }
        static void addTestUnit( Component* c );
        static void testCompleted( Component* c, bool ok );

        static void checkFinished();

    private:
        static void prepareTest( QDir dir );
        static void runNextCircuit();
        static void circuitFailed( QString reason );
        static void finish();
        static bool saveReport();

        struct result_t{ QString file; QString failure; bool skipped; double seconds; };

        static bool m_running;

        static bool m_exitWhenDone;
        static int  m_timeout;

        static QString m_reportFile;
        static QString m_currentFile;
        static QString m_failure;       // Why the current Circuit failed
        static QElapsedTimer m_time;    // Time running current Circuit
        static QList<result_t> m_results;

        static QStringList m_failedTests;
        static QStringList m_circFiles;
        static QList<Component*> m_testUnits;
};
