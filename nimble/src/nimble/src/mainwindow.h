#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include "ventanaemergente1.h"
#include "ventanaemergente2.h"
#include "ventanaemergente3.h"
#include "articulaciones.h"

#include <QWidget>
#include <QCheckBox>
#include <QSerialPort>
#include <QSerialPortInfo>
#include <QTimer>
#include <QByteArray>


QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

    int caderaizquierda_act = 0;
    int caderaderecha_act = 0;
    int rodilladerecha_act = 0;
    int rodillaizquierda_act = 0;
    int tobilloderecho_act  = 0;
    int tobilloizquierdo_act = 0;
    bool stop_gc;
    bool stop_ct;
    bool stop_ai;
    bool first_time_td;
    int fuerza;
    int foce_gain1 = 10000;
    int foce_gain2 = 10000;
    int foce_gain3 = 1000;
    int foce_gain4 = 1000;
    int foce_gain5 = 10000;
    int foce_gain6 = 10000;
    int foce_gain7 = 1000;
    int foce_gain8 = 1000;
    int setpoint1 = 0;
    int setpoint2 = 0;
    int setpoint3 = 0;
    int setpoint4 = 0;
    int setpoint5 = 0;
    int setpoint6 = 0;
    int setpoint7 = 0;
    int setpoint8 = 0;
    bool calibrating = 0;




private slots:

    void on_caderaizquierda_stateChanged(int arg1);

    void on_caderaderecha_stateChanged(int arg1);

    void on_rodilladerecha_stateChanged(int arg1);

    void on_rodillaizquierda_stateChanged(int arg1);

    void on_tobilloderecho_stateChanged(int arg1);

    void on_tobilloizquierdo_stateChanged(int arg1);

    void on_Reset_clicked(bool checked);

    void on_radioButton_clicked(bool checked);

    void on_radioButton_2_clicked(bool checked);

    void on_radioButton_3_clicked(bool checked);

    void on_actionCadera_izquierda_triggered();

    void on_actionRodilla_izquierda_triggered();

    void on_actionTobillo_izquierdo_triggered();

    void on_actioncadera_derecha_triggered();


    void on_actionRodilla_derecha_triggered();

    void on_actionTobillo_derecho_triggered();


    void on_Piernaizquierda_stateChanged(int arg1);

    void on_Piernaderecha_stateChanged(int arg1);

    void on_Allbody_stateChanged(int arg1);

    void on_Sensor8_valueChanged(int value);

    void on_Sensor7_valueChanged(int value);

    void on_Sensor6_valueChanged(int value);

    void on_Sensor5_valueChanged(int value);

    void on_Sensor4_valueChanged(int value);

    void on_Sensor3_valueChanged(int value);

    void on_Sensor2_valueChanged(int value);

    void on_Sensor1_valueChanged(int value);

    void on_pushButton_released();

    void on_Caderaderecha_gain_valueChanged(int value);

    void on_Rodilladerecha_gain_valueChanged(int value);

    void on_Caderaizquierda_gain_valueChanged(int value);

    void on_Rodillaizquierda_gain_valueChanged(int value);

private:
    Ui::MainWindow *ui;

    QVector<double> fuerzas;
    QVector<double> maxFuerzas;

    ventanaemergente1 Cadera_izquierda_ai;
    ventanaemergente1 Rodilla_izquierda_ai;
    ventanaemergente1 Tobillo_izquierdo_ai;
    ventanaemergente1 Cadera_derecha_ai;
    ventanaemergente1 Tobillo_derecho_ai;
    ventanaemergente1 Rodilla_derecha_ai;
    ventanaemergente3 Cadera_izquierda_gc;
    ventanaemergente3 Rodilla_izquierda_gc;
    ventanaemergente3 Tobillo_izquierdo_gc;
    ventanaemergente3 Cadera_derecha_gc;
    ventanaemergente3 Tobillo_derecho_gc;
    ventanaemergente3 Rodilla_derecha_gc;
    ventanaemergente2 Cadera_izquierda_ct;
    ventanaemergente2 Rodilla_izquierda_ct;
    ventanaemergente2 Tobillo_izquierdo_ct;
    ventanaemergente2 Cadera_derecha_ct;
    ventanaemergente2 Tobillo_derecho_ct;
    ventanaemergente2 Rodilla_derecha_ct;

    QSerialPort *serialPort;
    QTimer *timer;
    QByteArray buffer;
    bool isSynchronized = false;

    QVector<double> processSerialData(const QByteArray &u);
    void processSerialDataFromSerialPort();


    /*Articulaciones Caderaderecha = Articulaciones(0);
    Articulaciones Caderaizquierda = Articulaciones(0);
    Articulaciones Rodilladerecha = Articulaciones(0);
    Articulaciones Rodillaizquierda = Articulaciones(0);
    Articulaciones Tobilloderecho = Articulaciones(0);
    Articulaciones Tobilloizquierdo = Articulaciones(0);*/


};
#endif // MAINWINDOW_H
