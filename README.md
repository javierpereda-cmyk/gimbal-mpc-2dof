# MPC explícito para una plataforma estabilizadora 2-DOF (gimbal)

Control predictivo (MPC) con observador discreto, implementado en un Arduino UNO a 100 Hz para estabilizar los ejes pitch y roll de un gimbal accionado por servos MG995 y medido con una IMU MPU6050.

Parte de un proyecto de Control de Procesos (Ingeniería Mecatrónica, UTEC, 2026), en el que el equipo identificó la planta y comparó en hardware cinco estrategias: cascada PI-PI, LQR con acción integral, MPC, LQG y H∞. Este repositorio contiene la implementación del **MPC**.

## El problema

Servos de bajo costo con fricción, holgura y zona muerta, más una IMU MEMS ruidosa. El control clásico en cascada amplifica el ruido y produce *jitter*. El reto es rechazar perturbaciones sobre una base que se mueve, con mediciones ruidosas y un actuador saturado.

## Enfoque

1. **Identificación de la planta** a partir de escalones de PWM en lazo abierto (ajuste del 76 % en pitch y 72 % en roll):
   - Pitch: `G(s) = 437.9 / (s² + 25.44 s + 215.6)`
   - Roll: `G(s) = 402.1 / (s² + 14.32 s + 113.8)`
2. **Discretización exacta (ZOH)** a Ts = 10 ms y diseño del MPC con horizonte de predicción N = 15 (150 ms), con estado aumentado por la integral del error.
3. **MPC explícito**: sin restricciones activas, el problema cuadrático tiene solución cerrada. Se condensa offline en ganancias equivalentes (Ks, Ki), y la ley de control en línea se reduce a un producto matriz-vector que el Arduino ejecuta dentro del periodo de muestreo.
4. **Observador discreto** (Ad, Bd, Cd) para estimar ángulo y velocidad a partir de la medición, alimentado con el control realmente aplicado.
5. **Estimación de actitud** con filtro complementario (giroscopio y acelerómetro).
6. **Robustez práctica**: saturación a ±5 V equivalentes, anti-windup por integración condicional, zona muerta de ±2.5° y un factor de escala para ajustar la agresividad en hardware.

## Resultados

En simulación, el MPC tuvo la respuesta más rápida de las cinco estrategias, sin sobreimpulso (tiempo de establecimiento de 0.31 s en pitch y 0.58 s en roll). En la plataforma física estabilizó ambos ejes y eliminó el error en estado estacionario, aunque con sobreimpulso. Este se debe a dinámicas no modeladas: retardo del servo, fricción estática, acoplamiento entre ejes y el retardo de fase del filtro.

En hardware, el LQG con filtro de Kalman fue la estrategia de mejor desempeño global. El siguiente paso propuesto es migrar a un microcontrolador de 32 bits para resolver el QP en línea con restricciones.

## Hardware

Arduino UNO · MPU6050 (I²C a 400 kHz) · 2× servo MG995 · estructura de MDF cortada por láser con acoples en PETG y rodamientos 608zz.

## Telemetría

Por serial a 115200 baudios, cada 10 ms: `tiempo_ms, pitch_deg, roll_deg, pwm_x, pwm_y`, lista para graficar en MATLAB.

## Autores

Implementación del MPC: **Javier Pereda Rodríguez**.
Equipo del proyecto: Juan Antonio Ramos Vega, María José Orihuela Aylas, Omar Farid Morales Canchuricra, Javier Pereda Rodríguez y Alejandro Guerra Figueroa.
