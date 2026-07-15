#include "ventanaemergente1.h"
#include "ui_ventanaemergente1.h"
#include <iostream>
#include <QSettings>

using namespace std;

ventanaemergente1::ventanaemergente1(QWidget *parent) :
    QDialog(parent),
    ui(new Ui::ventanaemergente1)
{
    ui->setupUi(this);
    //cargarConfiguracion();
}

ventanaemergente1::~ventanaemergente1()
{
    //guardarConfiguracion();
    delete ui;
}


void ventanaemergente1::on_horizontalSlider_valueChanged(int value)
{

    spring = value;
    ui->lcdNumber->display(spring);

}


void ventanaemergente1::on_horizontalSlider_2_valueChanged(int value)
{
    damper = value;
    ui->lcdNumber_2->display(damper);
}


void ventanaemergente1::on_horizontalSlider_3_valueChanged(int value)
{
    gain = value;
    ui->lcdNumber_3->display(gain);
}


void ventanaemergente1::on_buttonBox_accepted()
{

}

/*void VentanaEmergente::guardarConfiguracion() {
    QSettings settings;
    settings.setValue("slider_position", ui->horizontalSlider->sliderPosition());
    settings.setValue("slider_position2", ui->horizontalSlider_2->sliderPosition());
    settings.setValue("slider_position3", ui->horizontalSlider_3->sliderPosition());
}

void VentanaEmergente::cargarConfiguracion() {
    QSettings settings;
    int position = settings.value("slider_position", 0).toInt();
    ui->horizontalSlider->setSliderPosition(position);
    int position2 = settings.value("slider_position2", 0).toInt();
    ui->horizontalSlider_2->setSliderPosition(position2);
    int position3 = settings.value("slider_position3", 0).toInt();
    ui->horizontalSlider_3->setSliderPosition(position3);
}*/
