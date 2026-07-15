#ifndef VENTANAEMERGENTE3_H
#define VENTANAEMERGENTE3_H

#include <QDialog>

namespace Ui {
class ventanaemergente3;
}

class ventanaemergente3 : public QDialog
{
    Q_OBJECT

public:
    explicit ventanaemergente3(QWidget *parent = nullptr);
    ~ventanaemergente3();

    int damper;
    int gain;

private slots:
    void on_horizontalSlider_2_valueChanged(int value);

    void on_horizontalSlider_3_valueChanged(int value);

private:
    Ui::ventanaemergente3 *ui;
};

#endif // VENTANAEMERGENTE3_H
