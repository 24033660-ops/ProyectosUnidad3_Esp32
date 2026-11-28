#include <OneWire.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>

// --- Definición de Pines ---
const int ONE_WIRE_BUS = 4;
const int SERVO_PIN = 18;
const int RXD2 = 26;
const int TXD2 = 27;

// --- Instancias de Hardware ---
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
Servo dimmerServo;

// --- Parámetros de Control (PID y Nextion) ---
const int WAVEFORM_ID = 5;       // ID asignado a la gráfica s0 en Nextion
unsigned long lastTime = 0;
const int sampleTime = 1000;     // Tiempo de muestreo PID (1 segundo)

double Kp = 4.0, Ki = 0.3, Kd = 1.0, SP = 35.0;
double PV = 0.0, Out = 0.0, Err = 0.0;

// Variables internas del PID
double integral = 0.0;
double lastPV = 0.0;

String nextionBuffer = "";

void setup() {
  Serial.begin(115200);                                  // Monitor Serie (Debug)
  Serial2.begin(9600, SERIAL_8N1, RXD2, TXD2);           // Comunicación Nextion
  
  sensors.begin();
  sensors.setWaitForConversion(false);                   // Lecturas no bloqueantes
  sensors.requestTemperatures();
  
  dimmerServo.setPeriodHertz(50);
  dimmerServo.attach(SERVO_PIN, 500, 2400);
  dimmerServo.write(50);                                 // Posición inicial (0% - Zona muerta)
  
  delay(2000); // Esperar a que la pantalla Nextion inicie
}

void loop() {
  // 1. LEER DATOS DE LA PANTALLA NEXTION
  while (Serial2.available()) {
    char c = Serial2.read();
    nextionBuffer += c;
    
    if (c == '\n') {
      if (nextionBuffer.startsWith("CFG:")) {
        // Trama esperada: CFG:Kp,Ki,Kd,SP\n
        String data = nextionBuffer.substring(4);
        int idx1 = data.indexOf(',');
        int idx2 = data.indexOf(',', idx1 + 1);
        int idx3 = data.indexOf(',', idx2 + 1);
        
        if (idx1 > 0 && idx2 > 0 && idx3 > 0) {
          Kp = data.substring(0, idx1).toDouble();
          Ki = data.substring(idx1 + 1, idx2).toDouble();
          Kd = data.substring(idx2 + 1, idx3).toDouble();
          SP = data.substring(idx3 + 1).toDouble();
          Serial.println("Parametros actualizados desde HMI");
        }
      }
      nextionBuffer = ""; // Limpiar buffer
    }
  }

  // 2. LAZO DE CONTROL PID (Se ejecuta cada sampleTime)
  unsigned long now = millis();
  if (now - lastTime >= sampleTime) {
    double dt = (double)(now - lastTime) / 1000.0;
    lastTime = now;
    
    // Leer temperatura actual (PV) y solicitar la siguiente
    PV = sensors.getTempCByIndex(0);
    sensors.requestTemperatures();
    
    if (PV == DEVICE_DISCONNECTED_C) return; // Ignorar si falla el sensor

    // Cálculo del PID
    Err = SP - PV;
    
    // Derivada sobre la medición (Evita el "Derivative Kick" si cambia el SP)
    double dPV = (PV - lastPV) / dt;
    
    // Integración (con Anti-Windup condicional)
    double pTerm = Kp * Err;
    double dTerm = Kd * dPV;
    double tempIntegral = integral + (Err * dt);
    
    // Calcular Salida Cruda
    double rawOut = pTerm + (Ki * tempIntegral) - dTerm;
    
    // Clamping (0 a 100%) y Anti-windup
    if (rawOut > 100.0) {
      Out = 100.0;
      // Solo integrar si el error está reduciendo la saturación
      if (Err < 0) integral = tempIntegral; 
    } else if (rawOut < 0.0) {
      Out = 0.0;
      // Solo integrar si el error está reduciendo la saturación
      if (Err > 0) integral = tempIntegral;
    } else {
      Out = rawOut;
      integral = tempIntegral;
    }
    
    lastPV = PV;

    // 3. ACTUAR SOBRE EL SERVOMOTOR (Mapeo 0-100% -> 90-180 grados)
    int servoAngle = map(Out, 0, 100, 90, 180);
    dimmerServo.write(servoAngle);

    // 4. ACTUALIZAR PANTALLA NEXTION
    actualizarNextion();
  }
}

void actualizarNextion() {
  // Actualizar textos de lectura
  enviarComando("tPV.txt=\"PV: " + String(PV, 1) + " C\"");
  enviarComando("tSP.txt=\"SP: " + String(SP, 1) + " C\"");
  enviarComando("tErr.txt=\"E: " + String(Err, 1) + " C\"");
  enviarComando("tOut.txt=\"OUT: " + String(Out, 1) + " %\"");

  // --- MODIFICACIÓN DE ESCALA ---
  // Mapea la temperatura de 0C a 75C al rango interno de la gráfica (0 a 255)
  int grafPV = map((int)PV, 0, 75, 0, 255); 
  int grafSP = map((int)SP, 0, 75, 0, 255);
  
  // Límites de seguridad para evitar que la gráfica se desborde si pasa de 75 o baja de 0
  if (grafPV > 255) grafPV = 255; else if (grafPV < 0) grafPV = 0;
  if (grafSP > 255) grafSP = 255; else if (grafSP < 0) grafSP = 0;

  enviarComando("add " + String(WAVEFORM_ID) + ",0," + String(grafPV)); // Canal 0: Temperatura Actual (Azul)
  enviarComando("add " + String(WAVEFORM_ID) + ",1," + String(grafSP)); // Canal 1: SetPoint (Rojo)
}

void enviarComando(String comando) {
  Serial2.print(comando);
  Serial2.write(0xFF);
  Serial2.write(0xFF);
  Serial2.write(0xFF);
}
