#include "ventanaemergente3.h"
#include "ui_ventanaemergente3.h"

ventanaemergente3::ventanaemergente3(QWidget *parent) :
    QDialog(parent),
    ui(new Ui::ventanaemergente3)
{
    ui->setupUi(this);
}

ventanaemergente3::~ventanaemergente3()
{
    delete ui;
}

void ventanaemergente3::on_horizontalSlider_2_valueChanged(int value)
{
    damper = value;
    ui->lcdNumber_2->display(damper);
}


void ventanaemergente3::on_horizontalSlider_3_valueChanged(int value)
{
    gain = value;
    ui->lcdNumber_3->display(gain);
}
