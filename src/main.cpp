/* ==========================================================================
 * PROYECTO: Control Péndulo Invertido - Optimización de Ciclo de Reloj
 * MICROCONTROLADOR: ESP32-S3N16R8
 * LIBRERÍA PERSONALIZADA: RobotStepper (Liberada del cuello de botella)
 * MODIFICACIÓN: PID Estándar Completo con SCADA Haiwell Modbus TCP/IP
 * ========================================================================== */

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <Adafruit_NeoPixel.h>
#include <PID_v1.h>
#include <Preferences.h>
#include "RobotStepper.h"

// Librerías para comunicación Modbus TCP/IP y WiFi
#include <WiFi.h>
#include <ModbusIP_ESP8266.h>

// Configuración de red WiFi para el SCADA
const char* ssid = "David-2.4G";
const char* password = "Wishlord12*";

// Definición de pines y parámetros del sistema
#define I2C_SDA_PIN 1
#define I2C_SCL_PIN 2
#define PIN_LED_RGB 48  
#define NUM_PIXELS 1    
#define DIR_IZQ 6
#define STEP_IZQ 5
#define DIR_DER 7
#define STEP_DER 15
#define EN_PIN 17
#define MS3_PIN 3
#define MS2_PIN 10    
#define MS1_PIN 11    

// Instancias Modbus TCP
ModbusIP mb;
// Configuración para ip fija
IPAddress local_IP(192, 168, 1, 67);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(8, 8, 8, 8);

// Direcciones de registros Modbus (Coincidiendo con el SCADA)
#define REG_PORCENTAJE_BATERIAS 0  // 3X (Input Register) Read
#define REG_ANGULO_INCLINACION  1  // 3X (Input Register) Read
#define REG_VALOR_PID           2  // 3X (Input Register) Read
#define REG_LECTURA_SET_POINT   3  // 3X (Input Register Float - 2 Registros) Read
#define REG_RPM_MOTOR           5  // 3X (Input Register) Read

#define REG_AVANZAR             20  // 0X (Coil) Read/Write
#define REG_RETROCEDER          21  // 0X (Coil) Read/Write
#define REG_LEFT                22  // 0X (Coil) Read/Write
#define REG_RIGHT               23  // 0X (Coil) Read/Write
#define cuca                    24
#define Tokischa                25

#define REG_CONFI_SET_POINT     10 // 4X (Holding Register Float - 2 Registros) Read/Write
#define REG_CONFI_INTENSIDAD    12 // 4X (Holding Register) Read/Write
#define Bombon                       (12+1) // Kp
#define Burbuja                      (12+2) // Ki
#define Bellota                      (12+3) // Kd

// Instancias de los motores paso a paso
RobotStepper motorIzq(STEP_IZQ, DIR_IZQ, false);
RobotStepper motorDer(STEP_DER, DIR_DER, false); 
float MAX_SPEED = 26000.0; // Velocidad límite en Hz

// Pa la conexion cogia
enum Starlink {
    Wifi_INIT, Wifi_Conectanding, Wifi_Conectao, Wifi_Sex, Wifi_Creado, Sefuelaluz
};
Starlink estado = Wifi_INIT;
unsigned long Malditoeltiempoqueseacaba = 0;
bool modbusInicializado = false;

// Variables para el modo disco / arcoíris
bool ActivoMenudeo = false;
unsigned long lastDiscoUpdate = 0;
uint16_t currentHue = 0;

// Instancia del LED interno
Adafruit_NeoPixel led_interno(NUM_PIXELS, PIN_LED_RGB, NEO_GRB + NEO_KHZ800);

// Instancia del sensor MPU6050
MPU6050 mpu(Wire);

// Variables globales
bool motoresHabilitados = true;
float smoothedAngleX = 0;
float smoothedGyroX = 0;
float alpha = 0.1; 
double Setpoint, Input, OutputLibreria, OutputFinal = 0;
unsigned long lastUpdateTime = 0;
const unsigned long updateInterval = 100; 
unsigned long lastControlTime = 0;
const unsigned long controlInterval = 5; // 5ms = 200Hz
double Kp = 40.0;
double Ki = 2.0;  
double Kd = 0.6;  
float zonaMuerta = 0.0; 
const float RAMP_RATE = 0.01; 

PID myPID(&Input, &OutputLibreria, &Setpoint, Kp, Ki, Kd, DIRECT);
double kd_gyro = 16.50; 
Preferences memoriaPID;

const int pinSensorIR = 4;  
volatile bool senalDetectada = false;
volatile unsigned long ultimoPulsoTiempo = 0;
const unsigned long tiempoEspera = 100;

float SETPOINT_BASE = 28.5; 
float offsetMovimiento = 0.0;     
const float MAX_OFFSET = 1.2;     

unsigned long tiempoFaseMovimiento = 0;
bool enFaseDeAvance = true;
const unsigned long TIEMPO_AVANCE = 1000; 
const unsigned long TIEMPO_FRENO = 400;  

// Configuración RemoteXY
#define REMOTEXY_MODE__ESP32CORE_BLE
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <RemoteXY.h>
#define REMOTEXY_BLUETOOTH_NAME "Self Balancing Robot"

#pragma pack(push, 1)   
uint8_t const PROGMEM RemoteXY_CONF_PROGMEM[] =   // 110 bytes V19 
  { 255,4,0,51,0,103,0,19,0,0,0,80,101,110,100,117,108,111,32,0,
  24,2,106,200,200,84,1,1,5,0,1,36,74,31,31,87,23,16,16,0,
  2,31,85,112,0,1,35,117,32,32,86,48,17,17,0,2,31,68,111,119,
  110,0,67,1,10,104,26,45,3,99,11,100,2,26,51,1,5,96,31,31,
  70,35,16,16,0,2,31,76,101,102,116,0,1,68,97,31,31,105,35,16,
  16,0,2,31,82,105,103,104,116,0 };
  
struct {
    // input variables
  uint8_t up; // =1 if button pressed, else =0, from 0 to 1
  uint8_t down; // =1 if button pressed, else =0, from 0 to 1
  uint8_t Left; // =1 if button pressed, else =0, from 0 to 1
  uint8_t Right; // =1 if button pressed, else =0, from 0 to 1

    // output variables
  char Estado_Envio[51]; // string UTF8 end zero

    // other variable
  uint8_t connect_flag;  // =1 if wire connected, else =0
} RemoteXY;    
#pragma pack(pop)

// ======================================================================
// TAREA PARA LOS MOTORES (NÚCLEO 0)
// ======================================================================
TaskHandle_t TareaMotores;

void bucleMotores(void * parameter) {
    for(;;) {
        motorIzq.update();
        motorDer.update();
        yield(); 
    }
}
// ======================================================================

void alternarMotores() {
    motoresHabilitados = !motoresHabilitados; 
    Serial.println("\n=================================================");
    if (motoresHabilitados) {
        Serial.println(">>> MOTORES ENCENDIDOS (Sistema Activo) <<<");
    } else {
        Serial.println(">>> MOTORES APAGADOS (Sistema Pausado) <<<");
        OutputFinal = 0;
        motorIzq.stop();
        motorDer.stop();
        digitalWrite(EN_PIN, HIGH); 
        myPID.SetMode(MANUAL);     
    }
    Serial.println("=================================================\n");
}

void guardarNuevosValores(double nuevoKp, double nuevoKi, double nuevoKd) {
    memoriaPID.begin("RobotMem", false); 
    memoriaPID.putDouble("Kp", nuevoKp);
    memoriaPID.putDouble("Ki", nuevoKi);
    memoriaPID.putDouble("Kd", nuevoKd);
    memoriaPID.end();
    
    Kp = nuevoKp; Ki = nuevoKi; Kd = nuevoKd;
    myPID.SetTunings(Kp, Ki, Kd); 
    
    Serial.println("\n=================================================");
    Serial.println(">>> ¡Valores guardados permanentemente en Flash! <<<");
    Serial.println("=================================================");
}

void recalibrarMPU() {
    Serial.println("\n=================================================");
    Serial.println(">>> RECALIBRANDO MPU6050... ¡NO MOVER EL ROBOT! <<<");
    motorIzq.stop();
    motorDer.stop();
    digitalWrite(EN_PIN, HIGH); 
    myPID.SetMode(MANUAL);
    delay(1000); 
    mpu.calcOffsets(true, true); 
    smoothedAngleX = 0;
    smoothedGyroX = 0;
    Input = 0;
    OutputFinal = 0;
    Serial.println(">>> ¡Calibración exitosa! Retomando control... <<<");
    Serial.println("=================================================\n");
}

void IRAM_ATTR funcionInterrupcion() {
  senalDetectada = true;
  ultimoPulsoTiempo = millis(); 
}

void inicializarModbus() {
    if (!modbusInicializado) {
        mb.server();
        mb.addHreg(REG_PORCENTAJE_BATERIAS, 100);
        mb.addHreg(REG_ANGULO_INCLINACION, 0);
        mb.addHreg(REG_VALOR_PID, 0);
        mb.addHreg(REG_LECTURA_SET_POINT, 0);
        mb.addHreg(REG_RPM_MOTOR, 0);
        mb.addCoil(REG_AVANZAR, false);
        mb.addCoil(REG_RETROCEDER, false);
        mb.addCoil(REG_LEFT, false);
        mb.addCoil(REG_RIGHT, false);
        mb.addCoil(cuca, false); 
        mb.addCoil(Tokischa, false);
        mb.addHreg(REG_CONFI_SET_POINT, 285);
        mb.addHreg(REG_CONFI_INTENSIDAD, 255);
        
        // --- Inicializar con los valores de la Flash ---
        mb.addHreg(Bombon, (uint16_t)Kp);          // Kp entero puro
        mb.addHreg(Burbuja, (uint16_t)(Ki * 10));  // Ki con decimal
        mb.addHreg(Bellota, (uint16_t)(Kd * 10));  // Kd con decimal
        // ----------------------------------------------
        
        modbusInicializado = true;
        Serial.println("=> Servidor Modbus inicializado correctamente.");
    }
}

void Porn() {
    switch (estado) {
        // ---------------- ESTADO 1: INICIAR MODO ESTACIÓN (CASA) ----------------
        case Wifi_INIT:
            WiFi.disconnect();
            WiFi.mode(WIFI_STA);
            WiFi.config(local_IP, gateway, subnet, primaryDNS);
            WiFi.begin(ssid, password);
            Serial.println("\n[WiFi] Intentando conectar a red de casa...");
            estado = Wifi_Conectanding;
            Malditoeltiempoqueseacaba = millis();
            break;
            
        // ---------------- ESTADO 2: ESPERANDO CONEXIÓN ----------------
        case Wifi_Conectanding:
            if (WiFi.status() == WL_CONNECTED) {
                estado   = Wifi_Conectao;
                Serial.println("\n[WiFi] ¡Conectado a la red local!");
                Serial.print("[WiFi] IP del ESP32 (STA): ");
                Serial.println(WiFi.localIP());
                
                inicializarModbus();
            } 
            // Timeout de 15 segundos pa rendirse
            else if (millis() - Malditoeltiempoqueseacaba > 15000) {
                Serial.println("\n[WiFi] Fallo al conectar. Cambiando a modo propio (Access Point)...");
                estado = Wifi_Sex;
            }
            break;
            
        // ---------------- ESTADO 3: CONECTADO A CASA (OPERATIVO) ----------------
        case Wifi_Conectao:
            if (WiFi.status() != WL_CONNECTED) {
                Serial.println("\n[WiFi] ¡Conexión perdida! Reintentando...");
                estado = Wifi_INIT; // Volver a empezar el ciclo
            } else {
                mb.task(); // Atender peticiones Modbus TCP del SCADA
            }
            break;

        // ---------------- ESTADO 4: INICIAR MODO ACCESS POINT (Mio Propio) ----------------
        case Wifi_Sex: {
            WiFi.disconnect();
            WiFi.mode(WIFI_AP);
            
            // Asignamos la IP estática configurada previamente al AP
            WiFi.softAPConfig(local_IP, gateway, subnet); 
            
            // Red propia
            const char* ap_ssid = "Robot_Pornografico";
            const char* ap_password = "Culito6969";
            WiFi.softAP(ap_ssid, ap_password);
            
            Serial.println("\n[WiFi] ¡Modo Access Point activado!");
            Serial.print("[WiFi] Conéctate a la red: ");
            Serial.println(ap_ssid);
            Serial.print("[WiFi] IP del ESP32 (AP): ");
            Serial.println(WiFi.softAPIP());
            
            inicializarModbus();
            estado = Wifi_Creado;
            break;
        }

        // ---------------- ESTADO 5: MODO ACCESS POINT ACTIVO (OPERATIVO) ----------------
        case Wifi_Creado:
            mb.task(); // Atender peticiones Modbus TCP
            break;
            
        case Sefuelaluz:
            break;
    }
}

void setup() {
    disableCore0WDT();
    setCpuFrequencyMhz(240); 
    Serial.begin(460800); 
    pinMode(EN_PIN, OUTPUT);
    digitalWrite(EN_PIN, LOW); 
    pinMode(MS1_PIN, OUTPUT);
    pinMode(MS2_PIN, OUTPUT);
    pinMode(MS3_PIN, OUTPUT);
    pinMode(pinSensorIR, INPUT_PULLUP); 
    attachInterrupt(digitalPinToInterrupt(pinSensorIR), funcionInterrupcion, FALLING); 
    RemoteXY_Init();

    digitalWrite(MS1_PIN, LOW); 
    digitalWrite(MS2_PIN, LOW); 
    digitalWrite(MS3_PIN, HIGH); 

    motorIzq.begin();
    motorDer.begin();
    led_interno.begin();
    led_interno.clear();
    led_interno.show();
    
    // Cargar parámetros guardados
    memoriaPID.begin("RobotMem", false);
    Kp = memoriaPID.getDouble("Kp", 40.0);
    Ki = memoriaPID.getDouble("Ki", 2.0);
    Kd = memoriaPID.getDouble("Kd", 0.6);
    memoriaPID.end();

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000); 

    byte status = mpu.begin();
    if (status != 0) {
        Serial.println("¡ERROR! MPU6050 no encontrado.");
        while (1); 
    }

    Serial.println("Calibrando sensor... ¡NO MOVER!");
    delay(5000);
    mpu.calcOffsets(true, true); 
    mpu.update();
    
    Setpoint = SETPOINT_BASE + offsetMovimiento; 
    
    myPID.SetTunings(Kp, Ki, Kd); 
    myPID.SetMode(AUTOMATIC);
    myPID.SetSampleTime(controlInterval); 
    myPID.SetOutputLimits(-MAX_SPEED, MAX_SPEED); 
    
    // ======================================================================
    // INICIAR TAREA DE LOS MOTORES EN EL NÚCLEO 0
    // ======================================================================
    xTaskCreatePinnedToCore(
        bucleMotores,      // Función que contiene el bucle
        "TareaMotores",    // Nombre de la tarea
        10000,             // Tamaño de la pila (RAM asignada)
        NULL,              // Parámetros
        1,                 // Prioridad (1 es alta)
        &TareaMotores,     // Manejador de la tarea
        0                  // ¡Asignado al Core 0!
    );
}

void loop() {
    Porn(); // Manejo de estados WiFi y Modbus TCP
    
    // RemoteXY se mueve al loop general para no bloquear el PID
    RemoteXY_Handler(); 

    unsigned long currentMillis = millis();

    // ======================================================================
    // LAZO DE CONTROL CONTROLADO (Cada 5 milisegundos)
    // ======================================================================
    if (currentMillis - lastControlTime >= controlInterval) {
        lastControlTime = currentMillis;

        // Actualizar variables recibidas desde el SCADA
        bool scadaAvanzar = false;
        bool scadaRetroceder = false;
        bool scadaLeft = false;
        bool scadaRight = false;
        
        // Evitamos leer de Modbus si no ha sido inicializado para prevenir excepciones
        if (modbusInicializado) {
            scadaAvanzar = mb.Coil(REG_AVANZAR);
            scadaRetroceder = mb.Coil(REG_RETROCEDER);
            scadaLeft = mb.Coil(REG_LEFT);
            scadaRight = mb.Coil(REG_RIGHT);
            ActivoMenudeo = mb.Coil(Tokischa);
            
            float nuevoSetPoint = mb.Hreg(REG_CONFI_SET_POINT) / 10.0;
            if (nuevoSetPoint != SETPOINT_BASE && nuevoSetPoint > 0) { // Protección para evitar setpoints en 0 si falla lectura
                SETPOINT_BASE = nuevoSetPoint;
            }
            
            // --- NUEVA LÓGICA DE SINTONIZACIÓN PID DESDE SCADA ---
            // Leemos los registros (Kp es entero, Ki y Kd recuperan su decimal dividiendo entre 10)
            double scadaKp = mb.Hreg(Bombon);
            double scadaKi = mb.Hreg(Burbuja) / 10.0;
            double scadaKd = mb.Hreg(Bellota) / 10.0;
            
            // Solo actualizamos si el SCADA mandó valores válidos (>0) y si cambiaron
            if ((scadaKp > 0 || scadaKi > 0 || scadaKd > 0) && 
                (scadaKp != Kp || scadaKi != Ki || scadaKd != Kd)) {
                
                Kp = scadaKp;
                Ki = scadaKi;
                Kd = scadaKd;
                myPID.SetTunings(Kp, Ki, Kd);
                Serial.println(">>> PID Actualizado desde SCADA <<<");
            }

            // Verificamos si el coil 'cuca' se activó para guardar en Flash
            if (mb.Coil(cuca)) {
                guardarNuevosValores(Kp, Ki, Kd);
                mb.Coil(cuca, false); // Bajamos el coil inmediatamente después de guardar
                Serial.println(">>> Coil cuca bajado, valores guardados! <<<");
            }
            // -----------------------------------------------------
        }

        mpu.update();
        float rawAngle = mpu.getAngleX();
        smoothedAngleX = (alpha * rawAngle + (1 - alpha) * smoothedAngleX);
        
        float rawGyro = mpu.getGyroX();
        smoothedGyroX = alpha * rawGyro + (1 - alpha) * smoothedGyroX;

        float valorAbsolutoAngulo = abs(smoothedAngleX);

        // LÓGICA DE MOVIMIENTO (RemoteXY / SCADA / IR)
        float objetivoOffset = 0.0; 

        static unsigned long timerPulso = millis();
        static bool enFaseEmpuje = true;
        
        const unsigned long TIEMPO_EMPUJE = TIEMPO_AVANCE;       
        const unsigned long TIEMPO_RECUPERACION = TIEMPO_FRENO; 

        // Movimiento por SCADA o RemoteXY o IR
        bool ordenAvanzar = (RemoteXY.up == 1) || scadaAvanzar || senalDetectada;
        bool ordenRetroceder = (RemoteXY.down == 1) || scadaRetroceder;
        bool ordenDeMovimiento = ordenAvanzar || ordenRetroceder;

        if (ordenDeMovimiento) {
            if (enFaseEmpuje) {
                if (ordenAvanzar) objetivoOffset = MAX_OFFSET + 0.2;
                if (ordenRetroceder) objetivoOffset = -MAX_OFFSET + 0.2;

                if (millis() - timerPulso >= TIEMPO_EMPUJE) {
                    enFaseEmpuje = false;
                    timerPulso = millis();
                }
            } else {
                objetivoOffset = 0.0; 
                
                if (millis() - timerPulso >= TIEMPO_RECUPERACION) {
                    enFaseEmpuje = true;
                    timerPulso = millis();
                }
            }
        } else {
            objetivoOffset = 0.0;
            enFaseEmpuje = true; 
            timerPulso = millis();
        }

        if (senalDetectada && (millis() - ultimoPulsoTiempo > tiempoEspera)) {
            senalDetectada = false;
        }

        // Rampa de Aceleración Suave
        float velocidadRampa = 0.015; 

        if (offsetMovimiento < objetivoOffset) {
            offsetMovimiento += velocidadRampa;
            if (offsetMovimiento > objetivoOffset) offsetMovimiento = objetivoOffset;
        } 
        else if (offsetMovimiento > objetivoOffset) {
            offsetMovimiento -= velocidadRampa;
            if (offsetMovimiento < objetivoOffset) offsetMovimiento = objetivoOffset;
        }

        // Cálculo de Set Point y Error
        Setpoint = SETPOINT_BASE + offsetMovimiento;
        float errorAbsoluto = abs(smoothedAngleX - Setpoint);
        snprintf(RemoteXY.Estado_Envio, sizeof(RemoteXY.Estado_Envio), "Setpoint: %.2f", Setpoint);

        // Control de Seguridad y Algoritmo PID
        if (!motoresHabilitados) {
            OutputFinal = 0;
            motorIzq.stop();
            motorDer.stop();
            digitalWrite(EN_PIN, HIGH); 
            if (myPID.GetMode() == AUTOMATIC) myPID.SetMode(MANUAL);
        }
        else if (valorAbsolutoAngulo > 65.0) {
            OutputFinal = 0;
            motorIzq.stop();
            motorDer.stop();
            digitalWrite(EN_PIN, HIGH); 
            myPID.SetMode(MANUAL);      
        } 
        else if (valorAbsolutoAngulo <= zonaMuerta) {
            OutputFinal = 0;
            motorIzq.stop();
            motorDer.stop();
            digitalWrite(EN_PIN, HIGH);  
        } 
        else {
            if (myPID.GetMode() == MANUAL) myPID.SetMode(AUTOMATIC); 
            digitalWrite(EN_PIN, LOW);  
            
            Input = (double)smoothedAngleX;
            static bool integralActiva = true;
            if (errorAbsoluto > 5.0 && integralActiva) {
                myPID.SetTunings(Kp, 0.0, Kd); // Apagamos Ki si el error es mayor a 5 grados
                integralActiva = false;
            } else if (errorAbsoluto <= 5.0 && !integralActiva) {
                myPID.SetTunings(Kp, Ki, Kd);  // Restauramos Ki original si está cerca del equilibrio
                integralActiva = true;
            }
            myPID.Compute(); 
            
            OutputFinal = OutputLibreria - kd_gyro * smoothedGyroX;
            OutputFinal = constrain(OutputFinal, -MAX_SPEED, MAX_SPEED);
            
            // Lógica de Giro (SCADA o RemoteXY)
            float objetivoGiro = 0.0;
            const float MAX_GIRO_HZ = 1500.0; 
            
            if (RemoteXY.Left == 1 || scadaLeft == 1) {
                objetivoGiro = MAX_GIRO_HZ;  
            } 
            else if (RemoteXY.Right == 1 || scadaRight == 1) {
                objetivoGiro = -MAX_GIRO_HZ; 
            }

            static float giroActual = 0.0;
            float velocidadRampaGiro = 35.0; 

            if (giroActual < objetivoGiro) {
                giroActual += velocidadRampaGiro;
                if (giroActual > objetivoGiro) giroActual = objetivoGiro;
            } 
            else if (giroActual > objetivoGiro) {
                giroActual -= velocidadRampaGiro;
                if (giroActual < objetivoGiro) giroActual = objetivoGiro;
            }

            motorIzq.setSpeedHz(-OutputFinal + giroActual);
            motorDer.setSpeedHz(OutputFinal + giroActual);
        }
    }

    // ======================================================================
    // TELEMETRÍA Y ACTUALIZACIÓN SCADA (Cada 100 milisegundos)
    // ======================================================================
    if (currentMillis - lastUpdateTime >= updateInterval) {
        lastUpdateTime = currentMillis;
        
        // --- GESTIÓN DEL LED SEGÚN MODO ACTIVO ---
        if (ActivoMenudeo) {
            // MODO DISCO / ARCOÍRIS
            if (currentMillis - lastDiscoUpdate > 30) {
                lastDiscoUpdate = currentMillis;
                currentHue += 1666; 
                uint32_t color = led_interno.ColorHSV(currentHue, 255, 255);
                led_interno.setPixelColor(0, color);
            }
        } else {
            // MODO ESTADO DEL PÉNDULO (Verde / Amarillo / Rojo)
            float errorAbsoluto = abs(smoothedAngleX - Setpoint);
            if (errorAbsoluto > 15.0) {
                led_interno.setPixelColor(0, led_interno.Color(200, 0, 0)); 
            } else if (errorAbsoluto <= 2.0) {
                led_interno.setPixelColor(0, led_interno.Color(0, 200, 0)); 
            } else {
                led_interno.setPixelColor(0, led_interno.Color(255, 255, 0)); 
            }
        }

        // Aplicar brillo desde SCADA y refrescar el LED
        if (modbusInicializado) {
            uint16_t brilloScada = mb.Hreg(REG_CONFI_INTENSIDAD);
            if (brilloScada <= 255) {
                led_interno.setBrightness(brilloScada);
            }
            
            // Cálculo de RPM a partir de los Hz del PID (Paso 1/4 -> 800 pasos/rev)
            float frecuenciaPasos = abs(OutputFinal);
            uint16_t rpmCalculadas = (uint16_t)((frecuenciaPasos / 800.0) * 60.0);

            // Actualización de Registros Modbus para el SCADA
            mb.Hreg(REG_PORCENTAJE_BATERIAS, 100); // Standby
            mb.Hreg(REG_ANGULO_INCLINACION, (int16_t)(smoothedAngleX * 10)); // Ángulo para gráfica
            mb.Hreg(REG_VALOR_PID, (uint16_t)abs(OutputFinal));
            mb.Hreg(REG_RPM_MOTOR, rpmCalculadas);
            mb.Hreg(REG_LECTURA_SET_POINT, (int)(Setpoint * 10));
            
            // Actualizamos los registros de Modbus con los valores actuales
            mb.Hreg(Bombon, (uint16_t)Kp);             // Kp sin multiplicar
            mb.Hreg(Burbuja, (uint16_t)(Ki * 10));     // Ki con decimal
            mb.Hreg(Bellota, (uint16_t)(Kd * 10));     // Kd con decimal
        }

        led_interno.show();
        
        // Cálculo de RPM para el Serial Print
        float frecuenciaPasos = abs(OutputFinal);
        uint16_t rpmCalculadas = (uint16_t)((frecuenciaPasos / 800.0) * 60.0);

        Serial.print("Angulo:"); Serial.print(smoothedAngleX);
        Serial.print(",Hz_PID:"); Serial.print(OutputFinal);
        Serial.print(",RPM:"); Serial.print(rpmCalculadas);
        Serial.print(",Setpoint:"); Serial.print(Setpoint);
        Serial.print("Kp:"); Serial.print(Kp);
        Serial.print(",Ki:"); Serial.print(Ki);
        Serial.print(",Kd:"); Serial.print(Kd);
        Serial.print("outputFinal:"); Serial.println(OutputFinal);
    }

    // ======================================================================
    // MENÚ DE SINTONIZACIÓN EN VIVO (Vía Monitor Serie)
    // ======================================================================
    if (Serial.available() > 0) {
        char comando = Serial.read();        
        double valor = Serial.parseFloat(); 
        
        if (comando == 'P' || comando == 'p') {
            Kp = valor;
            myPID.SetTunings(Kp, Ki, Kd); 
            Serial.print(">>> Kp modificado a: "); Serial.println(Kp);
        }
        else if (comando == 'I' || comando == 'i') {
            Ki = valor;
            myPID.SetTunings(Kp, Ki, Kd); 
            Serial.print(">>> Ki modificado a: "); Serial.println(Ki);
        }
        else if (comando == 'D' || comando == 'd') {
            Kd = valor;
            myPID.SetTunings(Kp, Ki, Kd); 
            Serial.print(">>> Kd modificado a: "); Serial.println(Kd);
        }
        else if (comando == 'S' || comando == 's') {
            guardarNuevosValores(Kp, Ki, Kd); 
        }
        else if (comando == 'R' || comando == 'r') {
            recalibrarMPU(); 
        }
        else if (comando == 'M' || comando == 'm') {
            alternarMotores(); 
        }
        while(Serial.available() > 0) { Serial.read(); }
    }
}