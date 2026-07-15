#ifndef VENTANAEMERGENTE1_H
#define VENTANAEMERGENTE1_H

#include <QDialog>

namespace Ui {
class ventanaemergente1;
}

class ventanaemergente1 : public QDialog
{
    Q_OBJECT

public:
    explicit ventanaemergente1(QWidget *parent = nullptr);
    ~ventanaemergente1();
    int spring;
    int damper;
    int gain;

private slots:
    void on_horizontalSlider_valueChanged(int value);

    void on_horizontalSlider_2_valueChanged(int value);

    void on_horizontalSlider_3_valueChanged(int value);

    void on_buttonBox_accepted();

    //void guardarConfiguracion();

    //void cargarConfiguracion();


private:
    Ui::ventanaemergente1 *ui;

};


#endif // VENTANAEMERGENTE1_H
