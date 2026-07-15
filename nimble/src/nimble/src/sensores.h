#ifndef SENSORES_H
#define SENSORES_H


class sensores
{
    double a, b, c;
public:
    // Constructor que recibe los parámetros específicos del sensor

        sensores(double a, double b, double c);

        // Método para calcular la fuerza en función del voltaje

        double calcularFuerza(double volt);
};

#endif // SENSORES_H
