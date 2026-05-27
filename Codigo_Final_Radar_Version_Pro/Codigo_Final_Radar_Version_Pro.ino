/*
 * =========================================================================
 * PROYECTO: Radar Ultrasónico 360° con ESP32
 * MÓDULOS: Motor 28BYJ-48, Sensor HC-SR04, Pantalla TFT ST7789 (240x240)
 * ARQUITECTURA: No bloqueante (Uso de millis para concurrencia)
 * =========================================================================
 */

#include <SPI.h>
#include <TFT_eSPI.h>
#include <AccelStepper.h>

// =========================================================================
// 1. CONFIGURACIÓN DEL HARDWARE Y PARÁMETROS
// =========================================================================

// --- MOTOR PASO A PASO (28BYJ-48 + ULN2003) ---
#define PIN_IN1 25
#define PIN_IN2 33
#define PIN_IN3 32
#define PIN_IN4 35

// Secuencia HALF4WIRE para el 28BYJ-48: IN1, IN3, IN2, IN4
AccelStepper motor(AccelStepper::HALF4WIRE, PIN_IN1, PIN_IN3, PIN_IN2, PIN_IN4);

const float PASOS_POR_REVOLUCION = 4096.0;
const int GRADOS_MAXIMOS = 360;
int pasosDestino = (GRADOS_MAXIMOS * PASOS_POR_REVOLUCION) / 360;

// --- SENSOR ULTRASÓNICO (HC-SR04) ---
const int pinTrig = 12;
const int pinEcho = 9;

const float MAX_DISTANCE_CM = 300.0;
// Timeout ajustado para no bloquear excesivamente el microcontrolador
const unsigned long TIMEOUT_US = MAX_DISTANCE_CM * 58.2; 

const int NUM_LECTURAS = 5;
float lecturas[NUM_LECTURAS];
int indiceFiltro = 0;
float totalFiltro = 0;

// --- PANTALLA TFT ---
TFT_eSPI tft = TFT_eSPI();

const int centroX = 120;
const int centroY = 120; // Centro geométrico de la pantalla 240x240
const int radio = 95;
int anguloAnterior = 0;

// --- CONTROL DE TIEMPO (Concurrencia) ---
unsigned long tiempoUltimaActualizacion = 0;
const int INTERVALO_ACTUALIZACION_MS = 40; // Actualiza sensor y TFT cada 40ms


// =========================================================================
// 2. INICIALIZACIÓN (SETUP)
// =========================================================================
void setup() {
  Serial.begin(115200);

  // Inicializar Pantalla TFT
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);
  dibujarFondoRadar(); // Se dibuja solo una vez al inicio

  // Inicializar Sensor Ultrasónico
  pinMode(pinTrig, OUTPUT);
  pinMode(pinEcho, INPUT);
  for (int i = 0; i < NUM_LECTURAS; i++) {
    lecturas[i] = 0;
  }

  // Inicializar Motor Paso a Paso
  motor.setMaxSpeed(800.0);     // Límite seguro para el 28BYJ-48
  motor.setAcceleration(400.0); // Movimiento fluido
  motor.moveTo(pasosDestino);   // Iniciar primer barrido
}


// =========================================================================
// 3. BUCLE PRINCIPAL (LOOP) - ARQUITECTURA NO BLOQUEANTE
// =========================================================================
void loop() {
  // 3.1 Control de Trayectoria del Motor
  if (motor.distanceToGo() == 0) {
    if (motor.currentPosition() == 0) {
      motor.moveTo(pasosDestino); // Ir a 360°
    } else {
      motor.moveTo(0);            // Volver a 0°
    }
  }

  // 3.2 Tarea programada: Leer sensor y actualizar pantalla
  unsigned long tiempoActual = millis();
  if (tiempoActual - tiempoUltimaActualizacion >= INTERVALO_ACTUALIZACION_MS) {
    
    // Calcular el ángulo matemático basado en la posición física del motor
    float anguloActualFloat = (motor.currentPosition() * 360.0) / PASOS_POR_REVOLUCION;
    int anguloActual = (int)anguloActualFloat;

    // Obtener y filtrar datos del sensor
    float distanciaCruda = medirDistancia();
    float distanciaFiltrada = MAX_DISTANCE_CM; 

    if (distanciaCruda >= 2.0 && distanciaCruda <= MAX_DISTANCE_CM) {
      distanciaFiltrada = aplicarFiltro(distanciaCruda);
    }

    // Refrescar gráficos
    actualizarRadar(anguloActual, distanciaFiltrada);

    tiempoUltimaActualizacion = tiempoActual;
  }

  // 3.3 Función crítica: Mantiene el motor girando. 
  // NUNCA debe haber un delay() en el loop que bloquee esta línea.
  motor.run(); 
}


// =========================================================================
// 4. MÓDULO SENSOR: LÓGICA DE MEDICIÓN Y FILTRADO
// =========================================================================
float medirDistancia() {
  digitalWrite(pinTrig, LOW);
  delayMicroseconds(2);
  digitalWrite(pinTrig, HIGH);
  delayMicroseconds(10);
  digitalWrite(pinTrig, LOW);
  
  // pulseIn puede bloquear el código hasta TIMEOUT_US
  unsigned long duracion = pulseIn(pinEcho, HIGH, TIMEOUT_US);
  
  if (duracion == 0) return -1.0; 
  return duracion / 58.2; 
}

float aplicarFiltro(float nuevaLectura) {
  totalFiltro = totalFiltro - lecturas[indiceFiltro];
  lecturas[indiceFiltro] = nuevaLectura;
  totalFiltro = totalFiltro + lecturas[indiceFiltro];
  indiceFiltro = (indiceFiltro + 1) % NUM_LECTURAS;
  
  return totalFiltro / NUM_LECTURAS;
}


// =========================================================================
// 5. MÓDULO GRÁFICO: RENDERIZADO EN TFT
// =========================================================================
void dibujarFondoRadar() {
  // Anillos de distancia
  tft.drawCircle(centroX, centroY, radio, TFT_GREEN);
  tft.drawCircle(centroX, centroY, radio * 0.75, TFT_GREEN);
  tft.drawCircle(centroX, centroY, radio * 0.50, TFT_GREEN);
  tft.drawCircle(centroX, centroY, radio * 0.25, TFT_GREEN);

  // Cuadrícula radial y etiquetas
  for (int i = 0; i < 360; i += 45) {
    float rad = i * PI / 180.0;
    int xExtremo = centroX - (radio * cos(rad));
    int yExtremo = centroY - (radio * sin(rad));
    tft.drawLine(centroX, centroY, xExtremo, yExtremo, TFT_DARKGREEN);

    int xLabel = centroX - ((radio + 12) * cos(rad));
    int yLabel = centroY - ((radio + 12) * sin(rad));
    tft.setTextColor(TFT_GREEN);
    tft.drawNumber(i, xLabel - 7, yLabel - 5);
  }
}

void actualizarRadar(int angulo, float distancia) {
  // 1. Borrar la línea de la posición anterior
  float radAnt = anguloAnterior * PI / 180.0;
  int xAnt = centroX - (radio * cos(radAnt));
  int yAnt = centroY - (radio * sin(radAnt));
  tft.drawLine(centroX, centroY, xAnt, yAnt, TFT_BLACK);

  // 2. Restaurar cuadrícula afectada por el borrado
  dibujarFondoRadar(); 

  // 3. Dibujar el nuevo haz de escaneo
  float rad = angulo * PI / 180.0;
  int xLine = centroX - (radio * cos(rad));
  int yLine = centroY - (radio * sin(rad));
  tft.drawLine(centroX, centroY, xLine, yLine, TFT_GREEN);

  // 4. Dibujar objetivo detectado (si está en rango)
  if (distancia < MAX_DISTANCE_CM - 5) {
    int distPx = map(distancia, 0, 300, 0, radio);
    int xObj = centroX - (distPx * cos(rad));
    int yObj = centroY - (distPx * sin(rad));
    tft.fillCircle(xObj, yObj, 3, TFT_RED);
  }

  // 5. Actualizar panel de telemetría inferior
  tft.fillRect(0, 225, 240, 15, TFT_BLACK); 
  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(1);
  
  tft.setCursor(5, 225);
  tft.print("Ang: "); tft.print(angulo); 
  
  tft.setCursor(120, 225);
  tft.print("Dist: "); tft.print(distancia, 1); tft.print(" cm");

  anguloAnterior = angulo;
}