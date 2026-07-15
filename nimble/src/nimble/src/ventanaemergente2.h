#ifndef VENTANAEMERGENTE2_H
#define VENTANAEMERGENTE2_H

#include <QDialog>

namespace Ui {
class ventanaemergente2;
}

class ventanaemergente2 : public QDialog
{
    Q_OBJECT

public:
    explicit ventanaemergente2(QWidget *parent = nullptr);
    ~ventanaemergente2();

    int spring;
    int damper;
    int gain_fn;
    int gain_real;
    int gain_int;

private slots:
    void on_horizontalSlider_valueChanged(int value);

    void on_horizontalSlider_2_valueChanged(int value);

    void on_horizontalSlider_3_valueChanged(int value);

    void on_horizontalSlider_4_valueChanged(int value);

    void on_horizontalSlider_5_valueChanged(int value);

private:
    Ui::ventanaemergente2 *ui;
};

#endif // VENTANAEMERGENTE2_H
