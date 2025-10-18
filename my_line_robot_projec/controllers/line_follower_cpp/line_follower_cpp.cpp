#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/DistanceSensor.hpp>
#include <iostream>
#include <cmath>

#define TIME_STEP 64
#define MAX_SPEED 6.28

using namespace webots;
using namespace std;

int main()
{
    Robot *robot = new Robot();

    // Inicializar sensores de suelo
    DistanceSensor *leftSensor = robot->getDistanceSensor("gs0");
    DistanceSensor *rightSensor = robot->getDistanceSensor("gs2");
    leftSensor->enable(TIME_STEP);
    rightSensor->enable(TIME_STEP);

    // Configurar motores
    Motor *leftMotor = robot->getMotor("left wheel motor");
    Motor *rightMotor = robot->getMotor("right wheel motor");
    leftMotor->setPosition(INFINITY);
    rightMotor->setPosition(INFINITY);
    leftMotor->setVelocity(0.0);
    rightMotor->setVelocity(0.0);

    // Ajustes del controlador (valores experimentales)
    double kp = 3.5;
    double ki = 0.0005;
    double kd = 1.2;

    double errorSum = 0.0;
    double lastError = 0.0;
    double memoryError = 0.0;

    double cruisingSpeed = 4.0;
    double maxTurn = 3.5;

    // Rango de calibración para los sensores
    double whiteReading = 1000.0;
    double blackReading = 300.0;

    while (robot->step(TIME_STEP) != -1)
    {
        double rawLeft = leftSensor->getValue();
        double rawRight = rightSensor->getValue();

        // Convertir lecturas a escala normalizada (1 = línea negra, 0 = fondo blanco)
        double left = 1.0 - ((rawLeft - blackReading) / (whiteReading - blackReading));
        double right = 1.0 - ((rawRight - blackReading) / (whiteReading - blackReading));

        left = max(0.0, min(1.0, left));
        right = max(0.0, min(1.0, right));

        // Diferencia entre sensores define la desviación
        double deviation = right - left;

        // Si perdió la línea, usar memoria del último giro
        if (left < 0.1 && right < 0.1)
        {
            deviation = memoryError * 1.2;
        }
        else
        {
            memoryError = deviation;
        }

        // Término proporcional
        double proportional = kp * deviation;

        // Acumulación del error para corrección sostenida
        errorSum += deviation * (TIME_STEP / 1000.0);
        errorSum = max(-50.0, min(50.0, errorSum)); // evitar saturación
        double integral = ki * errorSum;

        // Cambio del error para anticipar movimientos
        double errorRate = (deviation - lastError) / (TIME_STEP / 1000.0);
        double differential = kd * errorRate;

        // Combinación de los tres términos
        double correction = proportional + integral + differential;
        correction = max(-maxTurn, min(maxTurn, correction));

        // Ajustar velocidades según corrección
        double vLeft = cruisingSpeed - correction;
        double vRight = cruisingSpeed + correction;

        vLeft = max(0.0, min(MAX_SPEED, vLeft));
        vRight = max(0.0, min(MAX_SPEED, vRight));

        leftMotor->setVelocity(vLeft);
        rightMotor->setVelocity(vRight);

        lastError = deviation;

        cout << "Sensores L:" << rawLeft << " R:" << rawRight
             << " | Dev:" << deviation
             << " | P:" << proportional << " I:" << integral << " D:" << differential
             << " | Corr:" << correction
             << " | Motors L:" << vLeft << " R:" << vRight << endl;
    }

    delete robot;
    return 0;
}