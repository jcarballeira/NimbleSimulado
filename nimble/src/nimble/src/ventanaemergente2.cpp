#include "ventanaemergente2.h"
#include "ui_ventanaemergente2.h"

ventanaemergente2::ventanaemergente2(QWidget *parent) :
    QDialog(parent),
    ui(new Ui::ventanaemergente2)
{
    ui->setupUi(this);
}

ventanaemergente2::~ventanaemergente2()
{
    delete ui;
}

void ventanaemergente2::on_horizontalSlider_valueChanged(int value)
{
    spring = value;
    ui->lcdNumber->display(spring);
}


void ventanaemergente2::on_horizontalSlider_2_valueChanged(int value)
{
    damper = value;
    ui->lcdNumber_2->display(damper);
}


void ventanaemergente2::on_horizontalSlider_3_valueChanged(int value)
{
    gain_fn = value;
    ui->lcdNumber_3->display(gain_fn);
}


void ventanaemergente2::on_horizontalSlider_4_valueChanged(int value)
{
    gain_real = value;
    ui->lcdNumber_4->display(gain_real);
}


void ventanaemergente2::on_horizontalSlider_5_valueChanged(int value)
{
    gain_int = value;
    ui->lcdNumber_5->display(gain_int);
}
