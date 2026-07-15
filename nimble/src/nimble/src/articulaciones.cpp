#include "articulaciones.h"
#include <cmath>
#include <QDebug>
#include <vector>

// Constructor: inicializa la posición inicial
Articulaciones::Articulaciones(float initial_position) : position(initial_position) {}

// Método auxiliar para calcular la salida discreta
float Articulaciones::calculate_discrete_output(float num, const std::vector<double>& den)
{
    double result;

    // Actualización de vectores
    yvector1[2] = yvector1[1];
    yvector1[1] = yvector1[0];
    yvector1[0] = num * uvector1[1] - den[1] * yvector1[1] - den[2] * yvector1[2];

    yvector2[2] = yvector2[1];
    yvector2[1] = yvector2[0];
    yvector2[0] = num * uvector2[1] - den[1] * yvector2[1] - den[2] * yvector2[2];

    result = - yvector1[0] + yvector2[0];

    //qDebug() << result;

    return result;
}

// Modelo de masa-muelle-amortiguador
float Articulaciones::mass_spring_damper(float spring, float damper, float fuerza1, float fuerza2, float gain, int activation)
{
    if (activation == 0) {
        return position; // Si está desactivado, devuelve la posición actual
    }

    double a, a2, kdis, num;
    std::vector<double> den;

    if (damper == 2 * sqrt(spring * masa)) {
        // Caso críticamente amortiguado
        a = sqrt(spring / masa);
        kdis = (gain * masa / spring) * pow(1 - exp(-a * T), 2) / (T * exp(-a * T));
        num = kdis * T * exp(-a * T);
        den = {0.0, -2 * exp(-a * T), pow(exp(-a * T), 2)};
        //qDebug() << "Caso críticamente amortiguado";
    } else if (pow(damper / masa, 2) - 4 * spring / masa < 0) {
        // Caso subamortiguado
        a = sqrt(spring / masa);
        kdis = (gain * masa / spring) * pow(1 - exp(-a * T), 2) / (T * exp(-a * T));
        num = kdis * T * exp(-a * T);
        den = {0.0, -2 * exp(-a * T), pow(exp(-a * T), 2)};
        //qDebug() << "Caso subamortiguado";
    } else {
        // Caso sobreamortiguado
        a = -(-damper / masa - sqrt(pow(damper / masa, 2) - 4 * spring / masa)) / 2;
        a2 = -(-damper / masa + sqrt(pow(damper / masa, 2) - 4 * spring / masa)) / 2;
        kdis = (masa * gain / spring) / ((exp(-a * T) - exp(-a2 * T)) / ((1 - exp(-a * T)) * (1 - exp(-a2 * T))));
        num = kdis * (exp(-a * T) - exp(-a2 * T));
        den = {1.0, -exp(-a * T) - exp(-a2 * T), exp(-a * T) * exp(-a2 * T)};
        //qDebug() << "Caso sobreamortiguado";
    }

    // Actualización de entrada
    uvector1[1] = uvector1[0];
    uvector1[0] = fuerza1;
    uvector2[1] = uvector2[0];
    uvector2[0] = fuerza2;

    //qDebug() << fuerza1 << fuerza2;

    // Cálculo de salida
    return calculate_discrete_output(num, den);
}

// Modelo de masa-amortiguador
float Articulaciones::mass_damper(float damper, float fuerza1, float fuerza2, float gain, float poss, float lim, int activation)
{
    if (activation == 0) {
        return position; // Si está desactivado, devuelve la posición actual
    }

    float integrada1 = integrator(fuerza1, ganancia_int);
    float integrada2 = integrator(fuerza2, ganancia_int);

    double A = gain * masa / damper;
    double B = exp(-damper * T);
    double num = T * A;
    double den = B;

    // Actualización de entrada
    uvector1[0] = integrada1;
    yvector1[1] = yvector1[0];

    yvector1[0] = num * uvector1[0] - den * yvector1[1];

    uvector2[0] = integrada2;
    yvector2[1] = yvector2[0];

    yvector2[0] = num * uvector2[0] - den * yvector2[1];

    //qDebug() << fuerza;

    // Control de límites
    //if ((lim < 20 && poss > lim) || (lim >= 20 && poss < lim)) {
      //  nextposition = calculate_discrete_output(num, den);
    //}
    //qDebug() << uvector[0];
    //qDebug() << yvector[1];
    //qDebug() << yvector[0];

    return nextposition = yvector1[0] - yvector2[0];
}

// Integrador discreto
float Articulaciones::integrator(float entrada, float gain)
{
    yvectorint[0] = yvectorint[1];
    yvectorint[1] = entrada * gain + yvectorint[0];
    return yvectorint[1];
}

// Corrector de trayectorias
float Articulaciones::corrector(float fuerza1, float fuerza2, float trayectoria, float gain, int activation, int type)
{
    if (activation == 0) {
        return position; // Si está desactivado, devuelve la posición actual
    }

    float mod = mass_spring_damper(spring_ct, damper_ct, fuerza1, fuerza2, ganancia_ct, 1);
    float respuesta = - mod + trayectoria + realimentación;

    // Calcular la realimentación con el integrador
    float entrada_int = (trayectoria - respuesta) * gain;
    realimentación = integrator(entrada_int, ganancia_int);

    if (respuesta <= 0 & type == 1) {
        respuesta = 0;
    }
    else if (respuesta >= 90 & type == 1) {
        respuesta = 90;
    }
    else if (respuesta <= -30 & type == 0) {
        respuesta = -30;
    }
    else if (respuesta >= 90 & type == 0) {
        respuesta = 90;
    }
    else if (respuesta <= -30 & type == 2) {
        respuesta = -30;
    }
    else if (respuesta >= 30 & type == 2) {
        respuesta = 30;
    }


    return nextposition = respuesta;
}

