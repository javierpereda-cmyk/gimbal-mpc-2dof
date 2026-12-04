// Controlador MPC (Model Predictive Control) para plataforma estabilizadora 2GDL
// Basado en la ESTRUCTURA del código LQG de María José Orihuela (Servo.h + MPU6050 + telemetria 10ms)
// El MPC se resuelve OFFLINE en Python (horizonte finito, sin restricciones activas
// en el analisis, con recorte a U_MAX en linea) -> se obtiene una ganancia estatica
// equivalente Ks (retroalimentacion de estados) + Ki (accion integral), igual que en
// un LQR, pero la ganancia proviene de minimizar el costo de MPC en horizonte N.
//
// Diferencia clave respecto al código LQG del equipo:
//  - El observador aqui es un OBSERVADOR DISCRETO EXACTO (Ad, Bd, Cd a Ts=10ms, ZOH),
//    no un modelo continuo integrado con Euler. Por eso NO se multiplica por dt en el
//    update del observador: el dt ya esta "adentro" de Ad y Bd.
//  - Ks, Ki salen de resolver el problema de optimizacion de MPC (horizonte N=15,
//    Ts=10ms => 150 ms de horizonte de prediccion) con pesos Q (angulo), Qi (integral
//    del error) y R (esfuerzo de control), penalizando tambien el estado aumentado xi.
//
// Planta identificada (misma que usaste para tu PC3 / prelab):
//   Pitch: 437.9 / (s^2 + 25.44 s + 215.6)
//   Roll : 402.1 / (s^2 + 14.32 s + 113.8)

#include <Wire.h>
#include <Servo.h>
#include <math.h>

// ============================================================
// TELEMETRIA PARA MATLAB
// ============================================================
unsigned long lastPrintTime = 0;
const unsigned long PRINT_INTERVAL = 10; // igual al paso de muestreo Ts

#define MPU_ADDR 0x68

// --- CONFIGURACION DE DIRECCION ---
#define DIR_X  -1
#define DIR_Y 1

Servo servoX;
Servo servoY;

// ============================================================
// REDUCTOR DE AGRESIVIDAD (igual que en el código LQG del equipo)
// 1.0 = fuerza total del disenio. 0.15 = 15% (arranca aqui y sube con cuidado).
// ============================================================
float factor_escala = 0.75f;

// --- POSICIONES BASE Y CONVERSION ---
const float centerValX = 152.0f;
const float centerValY = 120.0f;

const float VOLTIOS_A_PWM = 25.4f;
const float U_MAX = 5.0f;          // saturacion del actuador (misma que en el diseno MPC)
const float PWM_MIN = 0.0f;
const float PWM_MAX = 255.0f;

const float DEADBAND_DEG = 2.5f;

// ============================================================
// MODELO DISCRETO (Ts = 10 ms, discretizacion ZOH) Y GANANCIAS MPC
// Calculadas offline resolviendo el QP condensado sin restricciones
// (horizonte N=15, Q=80, Qi=300, R=0.02). Recalcula en MATLAB/Python si
// cambias la planta identificada o quieres otro compromiso velocidad/esfuerzo.
// ============================================================

// ============================================================
// MODELO DISCRETO (Ts = 10 ms, discretizacion ZOH) Y GANANCIAS MPC
// Actualizado desde MATLAB (Cd = [1, 0] -> Estado 1 es el angulo directo)
// ============================================================

// ---- EJE X (PITCH) ----
const float Ts = 0.01f;
const float Ad_x11 =  0.9901f, Ad_x12 =  0.0088f;
const float Ad_x21 = -1.8968f, Ad_x22 =  0.7663f;
const float Bd_x1  =  0.0201f, Bd_x2  =  3.8525f;
const float Cd_x1  =  1.0f,    Cd_x2  =  0.0f;

const float Ks_x_1 = 23.1040f;   // ganancia MPC sobre x_hat1 (angulo)
const float Ks_x_2 = 0.2841f;    // ganancia MPC sobre x_hat2 (velocidad)
const float Ki_x   = 11.5933f;   // ganancia MPC sobre el estado integral

const float L_x_1 = 1.2064f;     // Ganancia del observador para estado 1
const float L_x_2 = 25.4666f;    // Ganancia del observador para estado 2

// ---- EJE Y (ROLL) ----
const float Ad_y11 =  0.9946f, Ad_y12 =  0.0093f;
const float Ad_y21 = -1.0583f, Ad_y22 =  0.8614f;
const float Bd_y1  =  0.0192f, Bd_y2  =  3.7393f;
const float Cd_y1  =  1.0f,    Cd_y2  =  0.0f;

const float Ks_y_1 = 23.0798f;
const float Ks_y_2 = 0.3129f;
const float Ki_y   = 11.4458f;

const float L_y_1 = 1.3060f;
const float L_y_2 = 35.8533f;

// Estados del observador discreto
float x_hat_x1 = 0.0f, x_hat_x2 = 0.0f;
float x_hat_y1 = 0.0f, x_hat_y2 = 0.0f;

// Estado integral (accion integral del MPC aumentado)
float integral_e_x = 0.0f;
float integral_e_y = 0.0f;

// Control aplicado, retroalimentado al observador (antes del factor_escala)
float uAplicadoX = 0.0f;
float uAplicadoY = 0.0f;

// --- FILTROS Y SENSOR (idéntico al código LQG del equipo) ---
const float DEG_TO_RAD_F = 0.01745329252f;
const float FACTOR_DEG = 57.295779f;

float alpha = 0.96f;
float accelAlpha = 0.60f;

float roll = 0.0f, pitch = 0.0f;
float ax_f = 0, ay_f = 0, az_f = 0;
float gxf = 0, gyf = 0;

unsigned long prevTimeIMU = 0;
float roll_offset = 0, pitch_offset = 0;

int valToMicroseconds(float val) {
    val = constrain(val, 0.0f, 255.0f);
    return 1000 + (int)((val / 255.0f) * 1000.0f);
}

void leerIMU() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 14, true);

    int16_t ax_raw = (Wire.read() << 8) | Wire.read();
    int16_t ay_raw = (Wire.read() << 8) | Wire.read();
    int16_t az_raw = (Wire.read() << 8) | Wire.read();
    Wire.read(); Wire.read();
    int16_t gx_raw = (Wire.read() << 8) | Wire.read();
    int16_t gy_raw = (Wire.read() << 8) | Wire.read();
    int16_t gz_raw = (Wire.read() << 8) | Wire.read();

    float axn = ax_raw / 8192.0f;
    float ayn = ay_raw / 8192.0f;
    float azn = -(az_raw / 8192.0f);

    ax_f += accelAlpha * (axn - ax_f);
    ay_f += accelAlpha * (ayn - ay_f);
    az_f += accelAlpha * (azn - az_f);

    gxf = gx_raw / 65.5f;
    gyf = gy_raw / 65.5f;

    unsigned long now = micros();
    float dtIMU;
    if (prevTimeIMU == 0) dtIMU = 0.002f;
    else dtIMU = (now - prevTimeIMU) * 1e-6f;
    prevTimeIMU = now;

    if (dtIMU <= 0.0f || dtIMU > 0.05f) dtIMU = 0.002f;

    float accPitch = atan2(-ax_f, sqrt(ay_f * ay_f + az_f * az_f)) * FACTOR_DEG;
    float accRoll  = atan2(ay_f, sqrt(ax_f * ax_f + az_f * az_f)) * FACTOR_DEG;

    pitch = alpha * (pitch + gyf * dtIMU) + (1.0f - alpha) * accPitch;
    roll  = alpha * (roll  + gxf * dtIMU) + (1.0f - alpha) * accRoll;
}

void setup() {
    Wire.begin();
    Wire.setClock(400000);

    Serial.begin(115200);

    servoX.attach(9);
    servoY.attach(10);

    servoX.writeMicroseconds(valToMicroseconds(centerValX));
    servoY.writeMicroseconds(valToMicroseconds(centerValY));

    Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(true);
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(true);
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(true);

    unsigned long t0 = millis();
    while (millis() - t0 < 4000) {
        leerIMU();
        delay(2);
    }

    leerIMU();
    roll_offset = roll;
    pitch_offset = pitch;
}

void loop() {
    unsigned long startLoop = micros();

    leerIMU();

    // dt fijo = Ts (10 ms), el mismo con el que se discretizo el modelo MPC
    float dt = Ts;

    // --- MEDICIONES Y ERRORES ---
    float pitch_deg = pitch - pitch_offset;
    float roll_deg  = roll  - roll_offset;

    float yMedidoX = pitch_deg * DEG_TO_RAD_F;
    float yMedidoY = roll_deg  * DEG_TO_RAD_F;

    float errorX = 0.0f - yMedidoX;
    float errorY = 0.0f - yMedidoY;

    // --- DEADBAND ---
    if (fabs(pitch_deg) < DEADBAND_DEG) {
        errorX = 0.0f;
        integral_e_x *= 0.95f;
    }
    if (fabs(roll_deg) < DEADBAND_DEG) {
        errorY = 0.0f;
        integral_e_y *= 0.95f;
    }

    // ==========================================================
    // OBSERVADOR DISCRETO: EJE X
    // x_hat[k+1] = Ad*x_hat[k] + Bd*u[k] + L*(y[k]-Cd*x_hat[k])
    // (sin *dt: Ad, Bd ya son discretas a Ts=10ms)
    // ==========================================================
    float yEstimadoX = Cd_x1 * x_hat_x1 + Cd_x2 * x_hat_x2;
    float innovacionX = yMedidoX - yEstimadoX;

    float x_hat_x1_new = Ad_x11 * x_hat_x1 + Ad_x12 * x_hat_x2 + Bd_x1 * uAplicadoX + L_x_1 * innovacionX;
    float x_hat_x2_new = Ad_x21 * x_hat_x1 + Ad_x22 * x_hat_x2 + Bd_x2 * uAplicadoX + L_x_2 * innovacionX;
    x_hat_x1 = x_hat_x1_new;
    x_hat_x2 = x_hat_x2_new;

    // ==========================================================
    // OBSERVADOR DISCRETO: EJE Y
    // ==========================================================
    float yEstimadoY = Cd_y1 * x_hat_y1 + Cd_y2 * x_hat_y2;
    float innovacionY = yMedidoY - yEstimadoY;

    float x_hat_y1_new = Ad_y11 * x_hat_y1 + Ad_y12 * x_hat_y2 + Bd_y1 * uAplicadoY + L_y_1 * innovacionY;
    float x_hat_y2_new = Ad_y21 * x_hat_y1 + Ad_y22 * x_hat_y2 + Bd_y2 * uAplicadoY + L_y_2 * innovacionY;
    x_hat_y1 = x_hat_y1_new;
    x_hat_y2 = x_hat_y2_new;

    // ==========================================================
    // LEY DE CONTROL MPC (primer movimiento del horizonte, precomputado)
    // ==========================================================
    float accionEstadosX = -(Ks_x_1 * x_hat_x1 + Ks_x_2 * x_hat_x2);
    float accionEstadosY = -(Ks_y_1 * x_hat_y1 + Ks_y_2 * x_hat_y2);

    float uNoSaturadoX = accionEstadosX + Ki_x * integral_e_x;
    float uNoSaturadoY = accionEstadosY + Ki_y * integral_e_y;

    // Anti-windup por integracion condicional (mismo criterio que el código LQG del equipo)
    bool integrarX = fabs(uNoSaturadoX) < U_MAX || (uNoSaturadoX >= U_MAX && errorX < 0.0f) || (uNoSaturadoX <= -U_MAX && errorX > 0.0f);
    bool integrarY = fabs(uNoSaturadoY) < U_MAX || (uNoSaturadoY >= U_MAX && errorY < 0.0f) || (uNoSaturadoY <= -U_MAX && errorY > 0.0f);

    if (integrarX && errorX != 0.0f) integral_e_x += errorX * dt;
    if (integrarY && errorY != 0.0f) integral_e_y += errorY * dt;

    const float INT_MAX_X = U_MAX / Ki_x;
    const float INT_MAX_Y = U_MAX / Ki_y;
    integral_e_x = constrain(integral_e_x, -INT_MAX_X, INT_MAX_X);
    integral_e_y = constrain(integral_e_y, -INT_MAX_Y, INT_MAX_Y);

    float uX = constrain(accionEstadosX + Ki_x * integral_e_x, -U_MAX, U_MAX);
    float uY = constrain(accionEstadosY + Ki_y * integral_e_y, -U_MAX, U_MAX);

    // Se guarda para el observador (antes del factor_escala)
    uAplicadoX = uX;
    uAplicadoY = uY;

    // ==========================================================
    // FACTOR DE ESCALA Y CONVERSION A PWM
    // ==========================================================
    float outputX = (uX * VOLTIOS_A_PWM * DIR_X) * factor_escala;
    float outputY = (uY * VOLTIOS_A_PWM * DIR_Y) * factor_escala;

    float targetValX = centerValX + outputX;
    float targetValY = centerValY + outputY;

    targetValX = constrain(targetValX, PWM_MIN, PWM_MAX);
    targetValY = constrain(targetValY, PWM_MIN, PWM_MAX);

    servoX.writeMicroseconds(valToMicroseconds(targetValX));
    servoY.writeMicroseconds(valToMicroseconds(targetValY));

    // ==========================================================
    // TELEMETRIA (10ms) - Tiempo, PitchMedido, RollMedido, PWM_X, PWM_Y
    // ==========================================================
    if (millis() - lastPrintTime >= PRINT_INTERVAL) {
        lastPrintTime = millis();

        Serial.print(lastPrintTime);     Serial.print(",");
        Serial.print(pitch_deg, 2);      Serial.print(",");
        Serial.print(roll_deg, 2);       Serial.print(",");
        Serial.print(targetValX, 1);     Serial.print(",");
        Serial.println(targetValY, 1);
    }

    while(micros() - startLoop < 10000);
}
