/***************************************************************************
 *   Copyright (C) 2024 by Santiago González                               *
 *                                                                         *
 *   License: AGPL-3.0                                                     *
 *                                                                         *
 ***( see copyright.txt file at root folder )*******************************/

#include <QCoreApplication>
#include <QTimer>
#include <QXmlStreamWriter>
#include <QDebug>

#include "batchtest.h"
#include "component.h"
#include "circuitwidget.h"
#include "simulator.h"

bool BatchTest::m_running = false;
bool BatchTest::m_exitWhenDone = false;
int  BatchTest::m_timeout = 0;
QString BatchTest::m_reportFile;
QString BatchTest::m_currentFile;
QString BatchTest::m_failure;
QElapsedTimer BatchTest::m_time;
QList<BatchTest::result_t> BatchTest::m_results;
QStringList BatchTest::m_failedTests;
QStringList BatchTest::m_circFiles;
QList<Component*> BatchTest::m_testUnits;

void BatchTest::doBatchTest( QString folder )
{
    QDir dir = QDir(folder);
    if( !dir.exists() )
    {
        qDebug() <<"Folder doesn't exist:" << Qt::endl << folder;
        if( m_exitWhenDone ) QCoreApplication::exit( 2 );
        return;
    }
    m_results.clear();
    m_failedTests.clear();
    m_circFiles.clear();

    prepareTest( dir );

    m_running = true;
    runNextCircuit();
}

void BatchTest::prepareTest( QDir baseDir )
{
    QStringList circList = baseDir.entryList( {"*.sim2","*.sim1"}, QDir::Files );

    for( QString file : circList )
        m_circFiles.append( baseDir.absoluteFilePath( file ) );

    QStringList dirList = baseDir.entryList( {"*"}, QDir::Dirs );
    for( QString dir : dirList )
    {
        if( dir == "." || dir == "..") continue;
        if( !baseDir.cd( dir ) ) continue;

        prepareTest( baseDir );
        baseDir.cd("..");
    }
}

void BatchTest::runNextCircuit()
{
    CircuitWidget::self()->powerCircOff();

    if( m_circFiles.isEmpty() )  // All tests completed
    {
        finish();
        return;
    }
    m_currentFile = m_circFiles.takeFirst();

    qDebug() << "Testing" << m_currentFile;
    CircuitWidget::self()->loadCirc( m_currentFile );

    m_testUnits.clear();
    m_failure.clear();
    m_time.start();
    m_running = true;
    CircuitWidget::self()->powerCircOn();   // Test units in this Circuit are added here

    if( m_testUnits.isEmpty() )
    {
        qDebug() << "No tests in this Circuit";
        m_running = false;
        m_results.append( { m_currentFile, "", true, 0 } );
    }
    QTimer::singleShot( 100, BatchTest::checkFinished );
}

void BatchTest::finish()
{
    m_running = false;

    int tested = 0;
    for( const result_t &r : m_results ) if( !r.skipped ) tested++;

    int exitCode = 0;
    if( !m_failedTests.isEmpty() )
    {
        qDebug() << m_failedTests.size() << "Tests failed:";
        for( QString file : m_failedTests ) qDebug() << file;
        exitCode = 1;
    }
    else if( tested ) qDebug() << "All tests passed";
    else{
        qDebug() << "No tests found";
        exitCode = 2;
    }
    if( !m_reportFile.isEmpty() && !saveReport() && !exitCode ) exitCode = 2;

    if( m_exitWhenDone )
    {
        CircuitWidget::self()->newCircuit(); // Components must be deleted before the Simulator
        QCoreApplication::exit( exitCode );
    }
}

bool BatchTest::saveReport()
{
    QFile file( m_reportFile );
    if( !file.open( QIODevice::WriteOnly | QIODevice::Text ) )
    {
        qDebug() << "Error: can't write report:" << m_reportFile << file.errorString();
        return false;
    }
    int skipped = 0;
    for( const result_t &r : m_results ) if( r.skipped ) skipped++;

    QXmlStreamWriter xml( &file );
    xml.setAutoFormatting( true );
    xml.writeStartDocument();
    xml.writeStartElement("testsuite");
    xml.writeAttribute("name", "SimulIDE");
    xml.writeAttribute("tests", QString::number( m_results.size() ) );
    xml.writeAttribute("failures", QString::number( m_failedTests.size() ) );
    xml.writeAttribute("skipped", QString::number( skipped ) );

    for( const result_t &r : m_results )
    {
        xml.writeStartElement("testcase");
        xml.writeAttribute("name", r.file );
        xml.writeAttribute("time", QString::number( r.seconds, 'f', 3 ) );
        if( r.skipped ) xml.writeEmptyElement("skipped");
        else if( !r.failure.isEmpty() )
        {
            xml.writeEmptyElement("failure");
            xml.writeAttribute("message", r.failure );
        }
        xml.writeEndElement();
    }
    xml.writeEndElement();
    xml.writeEndDocument();
    return !xml.hasError();
}

void BatchTest::circuitFailed( QString reason )
{
    if( m_failure.isEmpty() ) m_failure = reason;
    if( !m_failedTests.contains( m_currentFile ) ) m_failedTests.append( m_currentFile );
}

void BatchTest::checkFinished()
{
    if( m_running )
    {
        if( !Simulator::self()->isRunning() ) // Simulation stopped by an error: tests will never finish
        {
            circuitFailed("Simulation stopped by an error");
            m_running = false;
        }
        else if( m_timeout && m_time.elapsed() > m_timeout*1000LL )
        {
            qDebug() << "Error: Test timeout";
            circuitFailed( QString("Not finished after %1 seconds").arg( m_timeout ) );
            m_running = false;
        }
    }
    if( m_running ){
        QTimer::singleShot( 100, BatchTest::checkFinished );
        return;
    }
    if( m_results.isEmpty() || m_results.last().file != m_currentFile ) // Not already added as skipped
        m_results.append( { m_currentFile, m_failure, false, m_time.elapsed()/1000.0 } );

    BatchTest::runNextCircuit();
}

void BatchTest::addTestUnit( Component* c )
{
    if( !m_testUnits.contains( c ) ) m_testUnits.append( c );
}

void BatchTest::testCompleted( Component* c, bool ok ) // A test unit completed (could be more in this Circuit)
{
    m_testUnits.removeAll( c );

    if( !ok ) circuitFailed("Test failed");

    if( m_testUnits.isEmpty() ) m_running = false; // All test units in this Circuit finished
}

