#ifndef ARTICULACIONES_H
#define ARTICULACIONES_H

#include <vector>

class Articulaciones
{
    // Variables internas para cálculos discretos
    float T = 0.01;                 // Intervalo de muestreo en segundos
    double uvector1[2] = {0.0, 0.0}; // Entrada discreta (mass-spring-damper y mass-damper)
    double yvector1[3] = {0.0, 0.0, 0.0}; // Salida discreta (mass-spring-damper y mass-damper)
    double uvectorint = 0;          // Entrada para integrador
    double yvectorint[2] = {0.0, 0.0}; // Salida para integrador
    double uvector2[2] = {0.0, 0.0}; // Entrada discreta (mass-spring-damper y mass-damper)
    double yvector2[3] = {0.0, 0.0, 0.0}; // Salida discreta (mass-spring-damper y mass-damper)

    // Métodos auxiliares
    float calculate_discrete_output(float num, const std::vector<double>& den);

public:
    // Constructor
    Articulaciones(float initial_position);

    // Métodos principales
    float mass_spring_damper(float spring, float damper, float fuerza1, float fuerza2, float gain, int activation);
    float mass_damper(float damper, float fuerza1, float fuerza2, float gain, float poss, float lim, int activation);
    float integrator(float entrada, float gain);
    float corrector(float fuerza1, float fuerza2, float trayectoria, float gain, int activation, int type);

    // Variables públicas configurables
    float spring_imp = 50;       // Constante de resorte para amortiguador de impulsos
    float damper_imp = 50;       // Constante de amortiguador para amortiguador de impulsos
    float ganancia_imp = 1;     // Ganancia para amortiguador de impulsos
    float spring_ct = 3000;        // Constante de resorte para corrector de trayectorias
    float damper_ct = 500;        // Constante de amortiguador para corrector de trayectorias
    float ganancia_ct = 0.75;      // Ganancia para corrector de trayectorias
    float ganancia_int = 1;     // Ganancia del integrador
    float ganancia_real = 0;    // Ganancia de realimentación en corrector
    float damper_gc = 50;        // Amortiguador para compensación de gravedad
    float ganancia_gc = 1;      // Ganancia para compensación de gravedad
    float trajectory = 0;       // Trayectoria deseada
    int masa = 6;           // Masa del sistema
    float realimentación = 1; // Estado inicial de la realimentación
    float position = 0;         // Posición actual del sistema
    float nextposition = 0;         // Posición actual del sistema
    int assist_joint = 80;
    float forcegain = 1;
};

#endif // ARTICULACIONES_H

