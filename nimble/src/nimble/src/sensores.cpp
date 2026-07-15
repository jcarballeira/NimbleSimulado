#include "sensores.h"
#include <iostream>
#include <unistd.h>
#include <cmath>


using namespace std;
// Constructor

sensores::sensores(double a, double b, double c) : a(a), b(b), c(c) {}

// Método para calcular la fuerza

double sensores::calcularFuerza(double volt) {

    if (volt <= 0.1) {

        return 0.0;

    } else if (volt >= c) {

        return 50.0;

    } else {

        return pow((volt - c) / a, 1.0 / b);

    }

}
