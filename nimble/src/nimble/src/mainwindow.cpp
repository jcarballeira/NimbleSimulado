#include "mainwindow.h"
#include "./ui_mainwindow.h"
#include "articulaciones.h"
#include "sensores.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>
#include "ventanaemergente1.h"
#include "ventanaemergente2.h"
#include "ventanaemergente3.h"
#include <QWidget>
#include <QCheckBox>
#include <QSerialPort>
#include <QSerialPortInfo>
#include <QDebug>
#include <QTimer>
#include <QByteArray>



using namespace std;

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
{

    ui->setupUi(this);


    Cadera_izquierda_ai.setModal(true);
    Rodilla_izquierda_ai.setModal(true);
    Tobillo_izquierdo_ai.setModal(true);
    Cadera_derecha_ai.setModal(true);
    Rodilla_derecha_ai.setModal(true);
    Tobillo_derecho_ai.setModal(true);
    Cadera_izquierda_gc.setModal(true);
    Rodilla_izquierda_gc.setModal(true);
    Tobillo_izquierdo_gc.setModal(true);
    Cadera_derecha_gc.setModal(true);
    Rodilla_derecha_gc.setModal(true);
    Tobillo_derecho_gc.setModal(true);
    Cadera_izquierda_ct.setModal(true);
    Rodilla_izquierda_ct.setModal(true);
    Tobillo_izquierdo_ct.setModal(true);
    Cadera_derecha_ct.setModal(true);
    Rodilla_derecha_ct.setModal(true);
    Tobillo_derecho_ct.setModal(true);

    connect(ui->Allbody, &QCheckBox::stateChanged, this, &MainWindow::on_Allbody_stateChanged);

    serialPort = new QSerialPort(this);

    // Configura el puerto serie (ajustar estos parámetros según las necesidades)
    serialPort->setPortName("/dev/ttyACM0"); // Nombre del puerto
    serialPort->setBaudRate(QSerialPort::Baud115200); // Velocidad en baudios
    serialPort->setDataBits(QSerialPort::Data8);    // Número de bits de datos
    serialPort->setParity(QSerialPort::NoParity);   // Paridad
    serialPort->setStopBits(QSerialPort::OneStop);  // Bits de parada
    serialPort->setFlowControl(QSerialPort::NoFlowControl); // Control de flujo

    // Abre el puerto en modo de lectura
    if (!serialPort->open(QIODevice::ReadOnly)) {
        //qDebug() << "No se pudo abrir el puerto serie";
        qCritical() << "No se pudo abrir el puerto serie:" << serialPort->errorString();
    } else {
        // Conectar la señal readyRead al slot handleSerialData
        qDebug() << "Puerto serie abierto exitosamente";
        timer = new QTimer(this);
        connect(serialPort, &QSerialPort::readyRead, this, &MainWindow::processSerialDataFromSerialPort);
        timer->start(10);
    }

    maxFuerzas.fill(0.0, 8);
}

MainWindow::~MainWindow()
{
    if (serialPort->isOpen()) {
        serialPort->close();
    }
    delete ui;
}

//MainWindow Controles;

Articulaciones Caderaderecha(0);
Articulaciones Caderaizquierda(0);
Articulaciones Rodilladerecha(0);
Articulaciones Rodillaizquierda(0);
Articulaciones Tobilloderecho(0);
Articulaciones Tobilloizquierdo(0);

// Definición de los sensores con sus parámetros específicos

sensores sensor1(-7.2393, -1.0780, 3.0031);

sensores sensor2(-9.6822, -1.1503, 3.1632);

sensores sensor3(-2.5502, -0.2270, 4.1099);

sensores sensor4(-3.4693, -0.8512, 3.1765);

sensores sensor5(-10.0507, -0.9311, 3.3717);

sensores sensor6(-15.6831, -1.2307, 3.1761);

sensores sensor7(-4.7723, -1.0562, 3.1813);

sensores sensor8(-2.5502, -0.2270, 4.1099);

double entrada1;
double entrada2;
double entrada3;
double entrada4;
double entrada5;
double entrada6;
double entrada7;
double entrada8;
double setpoint = 0;


QVector<double> MainWindow::processSerialData(const QByteArray &u) {
    QVector<double> result;

    if (u.size() < 20) {
        qDebug() << "Error: Se esperaban 21 bytes, pero se recibieron" << u.size();
        return result;
    }

    // Convierte cada grupo de 5 bytes en un número
    for (int i = 0; i < 8; ++i) {
        int startIndex = i * 6;
        QByteArray subArray = u.mid(startIndex, 6); // Extrae 5 bytes

        // Convierte los bytes a una cadena y luego a un número
        QString subString(subArray);
        double value = subString.toDouble()*3.3/4095;

        result.append(value);
    }

    return result;
}

//QByteArray buffer;

void MainWindow::processSerialDataFromSerialPort() {
    buffer.append(serialPort->readAll());

    if (!isSynchronized) {
            // Busca el primer terminador para sincronizar
            int terminatorIndex = buffer.indexOf('\n'); // 21 es el terminador

            if (terminatorIndex != -1) {
                // Si encuetra un terminador, elimina todo lo anterior
                buffer.remove(0, terminatorIndex + 1);
                isSynchronized = true;  // Sincronizado
            } else {
                // Si no encuentra el terminador, sigue acumulando datos hasta sincronizar
                buffer.clear();  // Limpiar el buffer ya que no está sincronizado
            }
        }

        if (isSynchronized) {
            int terminatorIndex = buffer.indexOf('\n');

            while (terminatorIndex != -1) {
                // Extrae el paquete completo incluyendo el terminador
                QByteArray data = buffer.left(terminatorIndex + 1);

                // Elimina el paquete del búfer
                buffer.remove(0, terminatorIndex + 1);

                // Procesa los datos sin el terminador
                QVector<double> processedData = processSerialData(data.left(terminatorIndex));

                // Asegurar que fuerzas tenga el tamaño correcto
                fuerzas.clear();

                // Calcular fuerzas a partir de processedData
                if (processedData.size() >= 8) {

                    fuerzas.append(sensor1.calcularFuerza(processedData[0]));
                    fuerzas.append(sensor2.calcularFuerza(processedData[1]));
                    fuerzas.append(sensor3.calcularFuerza(processedData[2]));
                    fuerzas.append(sensor4.calcularFuerza(processedData[3]));
                    fuerzas.append(sensor5.calcularFuerza(processedData[4]));
                    fuerzas.append(sensor6.calcularFuerza(processedData[5]));
                    fuerzas.append(sensor7.calcularFuerza(processedData[6]));
                    fuerzas.append(sensor8.calcularFuerza(processedData[7]));

                    if (calibrating) {
                        for (int i = 0; i < fuerzas.size(); ++i) {
                            if (fuerzas[i] > maxFuerzas[i]) {
                                maxFuerzas[i] = fuerzas[i];
                            }
                        }
                    }


                } else {

                    qDebug() << "Error: processedData no tiene suficientes valores.";

                }

                if (fuerzas[0] < setpoint) {
                    entrada1 = 0;
                }
                else {
                    entrada1 = (fuerzas[0] - setpoint1)*Rodillaizquierda.forcegain;
                }

                if (fuerzas[1] < setpoint2) {
                    entrada2 = 0;
                }
                else {
                    entrada2 = (fuerzas[1] - setpoint2)*Rodillaizquierda.forcegain;
                }

                if (fuerzas[2] < setpoint3) {
                    entrada3 = 0;
                }
                else {
                    entrada3 = (fuerzas[2] - setpoint3)*Caderaizquierda.forcegain;
                }

                if (fuerzas[3] < setpoint4) {
                    entrada4 = 0;
                }
                else {
                    entrada4 = (fuerzas[3] - setpoint4)*Caderaizquierda.forcegain;
                }

                if (fuerzas[4] < setpoint5) {
                    entrada5 = 0;
                }
                else {
                    entrada5 = (fuerzas[4] - setpoint5)*Rodilladerecha.forcegain;
                }

                if (fuerzas[5] < setpoint6) {
                    entrada6 = 0;
                }
                else {
                    entrada6 = (fuerzas[5] - setpoint6)*Rodilladerecha.forcegain;
                }

                if (fuerzas[6] < setpoint7) {
                    entrada7 = 0;
                }
                else {
                    entrada7 = (fuerzas[6] - setpoint7)*Caderaderecha.forcegain;
                }

                if (fuerzas[7] < setpoint8) {
                    entrada8 = 0;
                }
                else {
                    entrada8 = (fuerzas[7] - setpoint8)*Caderaderecha.forcegain;
                }

                //qDebug() << "Fuerzas calculadas:" << fuerzas;


                // Busca el siguiente terminador
                terminatorIndex = buffer.indexOf('\n');
            }
        }
}


void MainWindow::on_Allbody_stateChanged(int arg1)
{
    if (arg1 == Qt::Checked) {
        // Si checkBoxPrincipal está marcado, habilita checkBoxDependiente y marca su estado

        ui->Piernaizquierda->setChecked(true);
        ui->Piernaderecha->setChecked(true);

    } else {
        // Si checkBoxPrincipal no está marcado, deshabilita checkBoxDependiente y desmarca su estado

        ui->Piernaizquierda->setChecked(false);
        ui->Piernaderecha->setChecked(false);

    }

}

void MainWindow::on_Piernaizquierda_stateChanged(int arg1)
{
    if (arg1 == Qt::Checked) {
        // Si checkBoxPrincipal está marcado, habilita checkBoxDependiente y marca su estado

        ui->caderaizquierda->setChecked(true);
        ui->rodillaizquierda->setChecked(true);
        ui->tobilloizquierdo->setChecked(true);

    } else {
        // Si checkBoxPrincipal no está marcado, deshabilita checkBoxDependiente y desmarca su estado

        ui->caderaizquierda->setChecked(false);
        ui->rodillaizquierda->setChecked(false);
        ui->tobilloizquierdo->setChecked(false);

    }
}


void MainWindow::on_Piernaderecha_stateChanged(int arg1)
{
    if (arg1 == Qt::Checked) {
        // Si checkBoxPrincipal está marcado, habilita checkBoxDependiente y marca su estado

        ui->caderaderecha->setChecked(true);
        ui->rodilladerecha->setChecked(true);
        ui->tobilloderecho->setChecked(true);
    } else {
        // Si checkBoxPrincipal no está marcado, deshabilita checkBoxDependiente y desmarca su estado

        ui->caderaderecha->setChecked(false);
        ui->rodilladerecha->setChecked(false);
        ui->tobilloderecho->setChecked(false);

    }
}


void MainWindow::on_caderaizquierda_stateChanged(int arg1)
{
    if (arg1 == 2){

        caderaizquierda_act = 1;
    } else {
        caderaizquierda_act = 0;
    }
}


void MainWindow::on_caderaderecha_stateChanged(int arg1)
{
    if (arg1 == 2){

        caderaderecha_act = 1;
    } else {
        caderaderecha_act = 0;
    }
}


void MainWindow::on_rodilladerecha_stateChanged(int arg1)
{
    if (arg1 == 2){

        rodilladerecha_act = 1;
    } else {
        rodilladerecha_act = 0;
    }
}


void MainWindow::on_rodillaizquierda_stateChanged(int arg1)
{
    if (arg1 == 2){

        rodillaizquierda_act = 1;
    } else {
        rodillaizquierda_act = 0;
    }
}


void MainWindow::on_tobilloderecho_stateChanged(int arg1)
{
    if (arg1 == 2){

        tobilloderecho_act = 1;
    } else {
        tobilloderecho_act = 0;
    }
}


void MainWindow::on_tobilloizquierdo_stateChanged(int arg1)
{
    if (arg1 == 2){

        tobilloizquierdo_act = 1;
    } else {
        tobilloizquierdo_act = 0;
    }
}



void MainWindow::on_Reset_clicked(bool checked)
{
    stop_gc = true;
    stop_ai = true;
    stop_ct = true;
    if (checked == 1) {
        Caderaderecha.nextposition = Caderaderecha.position;
        Caderaizquierda.nextposition = Caderaizquierda.position;
        Rodilladerecha.nextposition = Rodilladerecha.position;
        Rodillaizquierda.nextposition = Rodillaizquierda.position;
        Tobilloderecho.nextposition = Tobilloderecho.position;
        Tobilloizquierdo.nextposition = Tobilloizquierdo.position;
    }
}


void MainWindow::on_radioButton_clicked(bool checked)
{
    stop_gc = false;
    stop_ai = true;
    stop_ct = true;

    if (checked == 1) {
        // Crear un hilo para ejecutar el bucle
        std::thread([this]() {
            while (stop_gc == false) { // Loop infinito, se detendrá cuando el botón de radio se desactive
                //qDebug() << "Compensador de gravedad";
                // Coloca aquí el código que deseas ejecutar en cada iteración del bucle
                //Caderaderecha.mass_damper(Caderaderecha.damper_gc,20,Caderaderecha.ganancia_gc,Caderaderecha.position,0,caderaderecha_act);
                //Caderaizquierda.mass_damper(Caderaizquierda.damper_gc,20,Caderaizquierda.ganancia_gc,Caderaizquierda.position,0,caderaizquierda_act);
                double entrada1 = fuerzas[4]*foce_gain5;
                double entrada2 = Rodilladerecha.integrator(entrada1, Rodilladerecha.ganancia_int);
                double entrada3 = fuerzas[6]*foce_gain7;
                double entrada4 = Rodilladerecha.integrator(entrada3, Rodilladerecha.ganancia_int);
                Rodilladerecha.mass_damper(Rodilladerecha.damper_gc, entrada2, entrada4, Rodilladerecha.ganancia_gc,Rodilladerecha.position,0,rodilladerecha_act);
                //Rodillaizquierda.mass_damper(Rodillaizquierda.damper_gc,20,Rodillaizquierda.ganancia_gc,Rodillaizquierda.position,0,rodillaizquierda_act);
                //Tobilloderecho.mass_damper(Tobilloderecho.damper_gc,20,Tobilloderecho.ganancia_gc,Tobilloderecho.position,0,tobilloderecho_act);
                //Tobilloizquierdo.mass_damper(Tobilloizquierdo.damper_gc,20,Tobilloizquierdo.ganancia_gc,Tobilloizquierdo.position,0,tobilloizquierdo_act);
                //qDebug() << Rodilladerecha.damper_gc;
                //qDebug() << Rodilladerecha.ganancia_gc;
                //qDebug() << Rodilladerecha.position;
                //qDebug() << fuerza;
                //qDebug() << rodilladerecha_act;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }).detach(); // Desconectar el hilo del hilo principal
        /*Caderaderecha.mass_damper(Caderaderecha.damper_gc,20,Caderaderecha.ganancia_gc,Caderaderecha.position,0,caderaderecha_act);
        Caderaizquierda.mass_damper(Caderaizquierda.damper_gc,20,Caderaizquierda.ganancia_gc,Caderaizquierda.position,0,caderaizquierda_act);
        Rodilladerecha.mass_damper(Rodilladerecha.damper_gc,20,Rodilladerecha.ganancia_gc,Rodilladerecha.position,0,rodilladerecha_act);
        Rodillaizquierda.mass_damper(Rodillaizquierda.damper_gc,20,Rodillaizquierda.ganancia_gc,Rodillaizquierda.position,0,rodillaizquierda_act);
        Tobilloderecho.mass_damper(Tobilloderecho.damper_gc,20,Tobilloderecho.ganancia_gc,Tobilloderecho.position,0,tobilloderecho_act);
        Tobilloizquierdo.mass_damper(Tobilloizquierdo.damper_gc,20,Tobilloizquierdo.ganancia_gc,Tobilloizquierdo.position,0,tobilloizquierdo_act);*/

    }
}


void MainWindow::on_radioButton_2_clicked(bool checked)
{
    stop_gc = true;
    stop_ai = true;
    stop_ct = false;

    if (checked == 1) {
        // Crear un hilo para ejecutar el bucle
        std::thread([this]() {
            while (stop_ct == false) { // Loop infinito, se detendrá cuando el botón de radio se desactive
                //qDebug() << "Corrector de trayectorias";
                // Coloca aquí el código que deseas ejecutar en cada iteración del bucle
                ui->lcdNumber1->display(entrada1);
                ui->lcdNumber2->display(entrada2);
                ui->lcdNumber3->display(entrada3);
                ui->lcdNumber4->display(entrada4);
                ui->lcdNumber5->display(entrada5);
                ui->lcdNumber6->display(entrada6);
                ui->lcdNumber7->display(entrada7);
                ui->lcdNumber8->display(entrada8);


                qDebug() << fuerzas;

                Caderaderecha.corrector(entrada8, entrada7, Caderaderecha.trajectory,Caderaderecha.ganancia_real,caderaderecha_act, 0);
                Caderaizquierda.corrector(entrada3, entrada4,Caderaizquierda.trajectory,Caderaizquierda.ganancia_real,caderaizquierda_act, 0);
                Rodilladerecha.corrector(entrada5, entrada6,Rodilladerecha.trajectory,Rodilladerecha.ganancia_real,rodilladerecha_act, 1);
                Rodillaizquierda.corrector(entrada1, entrada2,Rodillaizquierda.trajectory,Rodillaizquierda.ganancia_real,rodillaizquierda_act, 1);
                Tobilloderecho.corrector(0, 0,Tobilloderecho.trajectory,Tobilloderecho.ganancia_real,tobilloderecho_act, 2);
                Tobilloizquierdo.corrector(0, 0,Tobilloizquierdo.trajectory,Tobilloizquierdo.ganancia_real,tobilloizquierdo_act, 2);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }).detach(); // Desconectar el hilo del hilo principal
    }
}


void MainWindow::on_radioButton_3_clicked(bool checked)
{
    stop_gc = true;
    stop_ai = false;
    stop_ct = true;

    if (checked == 1) {
        // Crear un hilo para ejecutar el bucle
        std::thread([this]() {
            while (stop_ai == false) { // Loop infinito, se detendrá cuando el botón de radio se desactive
                //qDebug() << "Amortiguador de impulsos";
                // Coloca aquí el código que deseas ejecutar en cada iteración del bucle
                Caderaderecha.mass_spring_damper(Caderaderecha.spring_imp,Caderaderecha.damper_imp,1, 1, Caderaderecha.ganancia_imp,caderaderecha_act);
                Caderaizquierda.mass_spring_damper(Caderaizquierda.spring_imp,Caderaizquierda.damper_imp,1,1,Caderaizquierda.ganancia_imp,caderaizquierda_act);
                Rodilladerecha.mass_spring_damper(Rodilladerecha.spring_imp,Rodilladerecha.damper_imp,1,1,Rodilladerecha.ganancia_imp,rodilladerecha_act);
                Rodillaizquierda.mass_spring_damper(Rodillaizquierda.spring_imp,Rodillaizquierda.damper_imp,1,1,Rodillaizquierda.ganancia_imp,rodillaizquierda_act);
                Tobilloderecho.mass_spring_damper(Tobilloderecho.spring_imp,Tobilloderecho.damper_imp,1,1,Tobilloderecho.ganancia_imp,tobilloderecho_act);
                Tobilloizquierdo.mass_spring_damper(Tobilloizquierdo.spring_imp,Tobilloizquierdo.damper_imp,1,1,Tobilloizquierdo.ganancia_imp,tobilloizquierdo_act);

                std::this_thread::sleep_for(std::chrono::seconds(10));
            }
        }).detach(); // Desconectar el hilo del hilo principal
    }
}


void MainWindow::on_actionCadera_izquierda_triggered()
{

    if (stop_gc == false){
        Cadera_izquierda_gc.exec();
        Caderaizquierda.damper_gc = Cadera_izquierda_gc.damper;
        Caderaizquierda.ganancia_gc = Cadera_izquierda_gc.gain;
    }
    else if (stop_ai == false){
        Cadera_izquierda_ai.exec();
        Caderaizquierda.damper_imp = Cadera_izquierda_ai.damper;
        Caderaizquierda.ganancia_imp = Cadera_izquierda_ai.gain;
        Caderaizquierda.spring_imp = Cadera_izquierda_ai.spring;
    }
    else if(stop_ct == false){
        Cadera_izquierda_ct.exec();
        Caderaizquierda.damper_ct = Cadera_izquierda_ct.damper;
        Caderaizquierda.spring_ct = Cadera_izquierda_ct.spring;
        Caderaizquierda.ganancia_ct = Cadera_izquierda_ct.gain_fn;
        Caderaizquierda.ganancia_int = Cadera_izquierda_ct.gain_int;
        Caderaizquierda.ganancia_real = Cadera_izquierda_ct.gain_real;
    }
}


void MainWindow::on_actionRodilla_izquierda_triggered()
{

    if (stop_gc == false){
        Rodilla_izquierda_gc.exec();
        Rodillaizquierda.damper_gc = Rodilla_izquierda_gc.damper;
        Rodillaizquierda.ganancia_gc = Rodilla_izquierda_gc.gain;
    }
    else if (stop_ai == false){
        Rodilla_izquierda_ai.exec();
        Rodillaizquierda.damper_imp = Rodilla_izquierda_ai.damper;
        Rodillaizquierda.ganancia_imp = Rodilla_izquierda_ai.gain;
        Rodillaizquierda.spring_imp = Rodilla_izquierda_ai.spring;
    }
    else if(stop_ct == false){
        Rodilla_izquierda_ct.exec();
        Rodillaizquierda.damper_ct = Rodilla_izquierda_ct.damper;
        Rodillaizquierda.spring_ct = Rodilla_izquierda_ct.spring;
        Rodillaizquierda.ganancia_ct = Rodilla_izquierda_ct.gain_fn;
        Rodillaizquierda.ganancia_int = Rodilla_izquierda_ct.gain_int;
        Rodillaizquierda.ganancia_real = Rodilla_izquierda_ct.gain_real;
    }
}


void MainWindow::on_actionTobillo_izquierdo_triggered()
{

    if (stop_gc == false){
        Tobillo_izquierdo_gc.exec();
        Tobilloizquierdo.damper_gc = Tobillo_izquierdo_gc.damper;
        Tobilloizquierdo.ganancia_gc = Tobillo_izquierdo_gc.gain;
    }
    else if (stop_ai == false){
        Tobillo_izquierdo_ai.exec();
        Tobilloizquierdo.damper_imp = Tobillo_izquierdo_ai.damper;
        Tobilloizquierdo.ganancia_imp = Tobillo_izquierdo_ai.gain;
        Tobilloizquierdo.spring_imp = Tobillo_izquierdo_ai.spring;
    }
    else if(stop_ct == false){
        Tobillo_izquierdo_ct.exec();
        Tobilloizquierdo.damper_ct = Tobillo_izquierdo_ct.damper;
        Tobilloizquierdo.spring_ct = Tobillo_izquierdo_ct.spring;
        Tobilloizquierdo.ganancia_ct = Tobillo_izquierdo_ct.gain_fn;
        Tobilloizquierdo.ganancia_int = Tobillo_izquierdo_ct.gain_int;
        Tobilloizquierdo.ganancia_real = Tobillo_izquierdo_ct.gain_real;
    }
}


void MainWindow::on_actioncadera_derecha_triggered()
{

    if (stop_gc == false){
        Cadera_derecha_gc.exec();
        Caderaderecha.damper_gc = Cadera_derecha_gc.damper;
        Caderaderecha.ganancia_gc = Cadera_derecha_gc.gain;
    }
    else if (stop_ai == false){
        Cadera_derecha_ai.exec();
        Caderaderecha.damper_imp = Cadera_derecha_ai.damper;
        Caderaderecha.ganancia_imp = Cadera_derecha_ai.gain;
        Caderaderecha.spring_imp = Cadera_derecha_ai.spring;
    }
    else if(stop_ct == false){
        Cadera_derecha_ct.exec();
        Caderaderecha.damper_ct = Cadera_derecha_ct.damper;
        Caderaderecha.spring_ct = Cadera_derecha_ct.spring;
        Caderaderecha.ganancia_ct = Cadera_derecha_ct.gain_fn;
        Caderaderecha.ganancia_int = Cadera_derecha_ct.gain_int;
        Caderaderecha.ganancia_real = Cadera_derecha_ct.gain_real;
    }
}


void MainWindow::on_actionRodilla_derecha_triggered()
{

    if (stop_gc == false){
        Rodilla_derecha_gc.exec();
        Rodilladerecha.damper_gc = Rodilla_derecha_gc.damper;
        Rodilladerecha.ganancia_gc = Rodilla_derecha_gc.gain;
    }
    else if (stop_ai == false){
        Rodilla_derecha_ai.exec();
        Rodilladerecha.damper_imp = Rodilla_derecha_ai.damper;
        Rodilladerecha.ganancia_imp = Rodilla_derecha_ai.gain;
        Rodilladerecha.spring_imp = Rodilla_derecha_ai.spring;
    }
    else if(stop_ct == false){
        Rodilla_derecha_ct.exec();
        Rodilladerecha.damper_ct = Rodilla_derecha_ct.damper;
        Rodilladerecha.spring_ct = Rodilla_derecha_ct.spring;
        Rodilladerecha.ganancia_ct = Rodilla_derecha_ct.gain_fn;
        Rodilladerecha.ganancia_int = Rodilla_derecha_ct.gain_int;
        Rodilladerecha.ganancia_real = Rodilla_derecha_ct.gain_real;
    }
}



void MainWindow::on_actionTobillo_derecho_triggered()
{

    if (stop_gc == false){
        Tobillo_derecho_gc.exec();
        Tobilloderecho.damper_gc = Tobillo_derecho_gc.damper;
        Tobilloderecho.ganancia_gc = Tobillo_derecho_gc.gain;
    }
    else if (stop_ai == false){
        Tobillo_derecho_ai.exec();
        Tobilloderecho.damper_imp = Tobillo_derecho_ai.damper;
        Tobilloderecho.ganancia_imp = Tobillo_derecho_ai.gain;
        Tobilloderecho.spring_imp = Tobillo_derecho_ai.spring;
    }
    else if(stop_ct == false){
        Tobillo_derecho_ct.exec();
        Tobilloderecho.damper_ct = Tobillo_derecho_ct.damper;
        Tobilloderecho.spring_ct = Tobillo_derecho_ct.spring;
        Tobilloderecho.ganancia_ct = Tobillo_derecho_ct.gain_fn;
        Tobilloderecho.ganancia_int = Tobillo_derecho_ct.gain_int;
        Tobilloderecho.ganancia_real = Tobillo_derecho_ct.gain_real;
    }
}



void MainWindow::on_Sensor8_valueChanged(int value)
{
    setpoint8 = value;

}


void MainWindow::on_Sensor7_valueChanged(int value)
{
    setpoint7 = value;
}


void MainWindow::on_Sensor6_valueChanged(int value)
{
    setpoint6 = value;
}


void MainWindow::on_Sensor5_valueChanged(int value)
{
    setpoint5 = value;
}


void MainWindow::on_Sensor4_valueChanged(int value)
{
    setpoint4 = value;
}


void MainWindow::on_Sensor3_valueChanged(int value)
{
    setpoint3 = value;
}


void MainWindow::on_Sensor2_valueChanged(int value)
{
    setpoint2 = value;
}


void MainWindow::on_Sensor1_valueChanged(int value)
{
    setpoint1 = value;
}





void MainWindow::on_pushButton_released()
{
    if (!calibrating) {
        calibrating = true;
        ui->calibrationLed->setStyleSheet("background-color: red; border-radius: 10px; border: 1px solid black;");
        maxFuerzas.fill(0.0, 8); // Reinicia máximos
        qDebug() << "Calibración iniciada";

        QTimer::singleShot(30000, this, [this]() {
            calibrating = false;
            qDebug() << "Calibración finalizada";

            for (int i = 0; i < maxFuerzas.size(); ++i) {
                qDebug() << "Sensor" << i+1 << "máx:" << maxFuerzas[i];
            }

            // LED verde cuando termina
            ui->calibrationLed->setStyleSheet("background-color: green; border-radius: 10px; border: 1px solid black;");

            // Guardar como setpoints
            setpoint1 = ceil(maxFuerzas[0]);
            ui->Sensor1->setValue(setpoint1);
            setpoint2 = ceil(maxFuerzas[1]);
            ui->Sensor2->setValue(setpoint2);
            setpoint3 = ceil(maxFuerzas[2]);
            ui->Sensor3->setValue(setpoint3);
            setpoint4 = ceil(maxFuerzas[3]);
            ui->Sensor4->setValue(setpoint4);
            setpoint5 = ceil(maxFuerzas[4]);
            ui->Sensor5->setValue(setpoint5);
            setpoint6 = ceil(maxFuerzas[5]);
            ui->Sensor6->setValue(setpoint6);
            setpoint7 = ceil(maxFuerzas[6]);
            ui->Sensor7->setValue(setpoint7);
            setpoint8 = ceil(maxFuerzas[7]);
            ui->Sensor8->setValue(setpoint8);
        });
    }
}



void MainWindow::on_Caderaderecha_gain_valueChanged(int value)
{
    Caderaderecha.forcegain = value;

    ui->lcdNumber8_gain->display(value);
}


void MainWindow::on_Rodilladerecha_gain_valueChanged(int value)
{
    Rodilladerecha.forcegain = value;

    ui->lcdNumber8_gain->display(value);
}


void MainWindow::on_Caderaizquierda_gain_valueChanged(int value)
{
    Caderaizquierda.forcegain = value;

    ui->lcdNumber8_gain->display(value);
}


void MainWindow::on_Rodillaizquierda_gain_valueChanged(int value)
{
    Rodillaizquierda.forcegain = value;

    ui->lcdNumber8_gain->display(value);
}

