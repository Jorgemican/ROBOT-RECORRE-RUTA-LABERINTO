#include <Wire.h> // Librería para la comunicación I2C
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_VCNL4010.h> 

// --- CONTROLES PARA MOTORES ---
#define PWM1 15  //pwm motor derecho
#define AIN1 4 // controles motor derecho
#define AIN2 2  // controles motor derecho
#define AENC1 13  // encoder motor derecho
#define AENC2 12  // encoder motor derecho

#define BIN1 17  // controles motor izquierdo
#define BIN2 5  // controles motor izquierdo
#define BENC1 27  // encoder motor izquierdo
#define BENC2 14  // encoder motor izquierdo
#define PWM2 18 //pwm motor izquierdo

#define STOP_PIN 26 // si es cero, se detiene la ejecución del programa y del robot
#define STBY 16  // standbye sera alto para activar su ejecución y cero para detner el puente H

// --- DEFINICIONES PARA LA PANTALLA OLED ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Adafruit_VCNL4010 vcnl;

// --- DEVICE ADDRESSES ---
#define QMC5883L_ADDR 0x0D // Dirección I2C del sensor QMC5883L
#define VCNL4010_ADDR 0x13  // HMC5883L I2C address


// --- Configuración del rango del sensor
#define QMC5883L_SCALE 8.0 // ±8 Gauss
#define ADC_MAX 32768.0    // Máximo valor positivo de 16 bits

// Variables para almacenar lecturas y ángulos
int proximidad;
double mx, my, mz;  // Lecturas del sensor
int angle;       // Ángulo calculado (en grados)

//--- VARIABLES PARA COTROLAR MOTORES
int direccion = 0;
int velocidad =0;
int i = 0;

// --- Prototipos de las funciones
void initializeQMC5883L();
void readQMC5883L(double &mx, double &my, double &mz);
double calculateAngle(double mx, double my);
void initializevcnl4010();
void readvncl4010(int &proximidad);

//------ENCODER DERECHO
// Variables para el encoder DERECHO
volatile long encoderCount_R = 0;
int UltimoEncoderStateAC1 = LOW;
int encoderStateAC2 = LOW;
//------ENCODER IZQUIERDO
// Variables para el encoder IZQUIERDO
volatile long encoderCount_L = 0;
int UltimoEncoderStateBC1 = LOW;
int encoderStateBC2 = LOW;

//--- CALIBRACIÓN DEL ENCODER
// --- ¡¡IMPORTANTE!! CALIBRACIÓN ---
// Ticks por centímetro: Mide cuántos "ticks" del encoder equivalen a 1 cm de avance.
const int TICKS_POR_CM = 98; // AJUSTAR ESTE VALOR, Distancia de una unidad del mapa en cm.
const int DIST_UNID_MAPA = 15; // Si cada cuadrado mide 20cm

// -------------------- ESTRUCTURA DE LA RUTA --------------------
struct Instruccion {
 int angulo_objetivo; // Dirección a la que apuntar (0-360)
 int unidades_distancia;  // Distancia a recorrer en unidades del mapa
};

// Definimos la ruta obtenida del análisis del laberinto
// Máximo 63 instrucciones
Instruccion ruta[21] = {
    {333, 4}, // NODO 16. Avanzar Sur 2 unidades
    {235, 1}, // NODO 18. 
    {145, 1}, // NODO 3. 
    {235, 1}, //  NODO 5. 
    {145, 1}, // NODO 20.
    {235, 1}, // NODO 21. 
    {333, 2}, // NODO 36. 
    {65, 1}, // NODO 34. 
    {333, 1}, // NODO 49. 
    {235, 1}, // NODO 52. 
    {333, 1}, // NODO 37.
    {65, 2}, // NODO 38.
    {145, 1}, // NODO 68.
    {60, 1}, // NODO 69.
    {333, 2}, // NODO 114.
    {235, 3}, // NODO 116.
    {330, 1}, // NODO 148.
    {235, 1}, // NODO 133.
    {330, 1}, // NODO 134. 
    {235, 5}, // NODO 164.
    {333, 1}, // NODO 165.
    
    // Fin de la ruta. El resto se deja en 0 si existen mas instrucciones.
};
int total_pasos_ruta = 23; // Número de instrucciones reales en la ruta

//-----
// the setup function IS INTERRUPTIÓN ENCODER MOTOR RIGNT
void IRAM_ATTR handleEncoder_R() {
  int ActualEncoderStateAC1 = digitalRead(AENC1);
  encoderStateAC2 = digitalRead(AENC2);
 
  if (ActualEncoderStateAC1 != UltimoEncoderStateAC1) {
    if (ActualEncoderStateAC1 == HIGH) {
      if (encoderStateAC2 == LOW) {
        encoderCount_R++;
      } else {
        encoderCount_R--;
      }
    } else {
      if (encoderStateAC2 == HIGH) {
        encoderCount_R++;
      } else {
        encoderCount_R--;
      }
    }

  }
  UltimoEncoderStateAC1 = ActualEncoderStateAC1;
}

// the setup function IS INTERRUPTIÓN ENCODER MOTOR LEFT
void IRAM_ATTR handleEncoder_L() {
  int ActualEncoderStateBC1 = digitalRead(BENC1);
  encoderStateBC2 = digitalRead(BENC2);
 
  if (ActualEncoderStateBC1 != UltimoEncoderStateBC1) {
    if (ActualEncoderStateBC1 == HIGH) {
      if (encoderStateBC2 == LOW) {
        encoderCount_L++;
      } else {
        encoderCount_L--;
      }
    } else {
      if (encoderStateBC2 == HIGH) {
        encoderCount_L++;
      } else {
        encoderCount_L--;
      }
    }

  }
  UltimoEncoderStateBC1 = ActualEncoderStateBC1;
}

//----

void setup() {
  Serial.begin(115200); // Inicialización del puerto serie para depuración
  Wire.begin();         // Inicialización del bus I2C
  initializeQMC5883L(); // Configuración del sensor
  initializevcnl4010();

// --- OLED INITIALIZATION ---
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.setTextColor(WHITE);

// --- DECLARACIÓNES PINES MOTORES ENTRADA O SALIDA
  pinMode(PWM1,OUTPUT);
  pinMode(AIN1,OUTPUT);
  pinMode(AIN2,OUTPUT);
  pinMode(AENC1,INPUT);
  pinMode(AENC2,INPUT);

  pinMode(PWM2,OUTPUT);
  pinMode(BIN1,OUTPUT);
  pinMode(BIN2,OUTPUT);
  pinMode(BENC1,INPUT);
  pinMode(BENC2,INPUT);

  pinMode(STOP_PIN,INPUT_PULLUP);
  pinMode(STBY,OUTPUT);
  digitalWrite(STBY,HIGH);

  attachInterrupt(digitalPinToInterrupt(AENC1), handleEncoder_R, CHANGE);
  Serial.println("Iniciando control del motor DERECHO");
  attachInterrupt(digitalPinToInterrupt(BENC1), handleEncoder_L, CHANGE);
  Serial.println("Iniciando control del motor IZQUIERDO");

}

void loop() {

if(digitalRead(STOP_PIN)==LOW){
   digitalWrite(STBY,LOW);
   return;}
else digitalWrite(STBY,HIGH);

  //--- Leer valores de los sensores
  readQMC5883L(mx, my, mz);
  readvncl4010(proximidad);

  // --- Calcular el ángulo en grados a partir de mx y my
  angle = calculateAngle(mx, my);

    // ---- Mostrar resultados en el puerto serie
  Serial.print("Ángulo: "); Serial.print(angle); Serial.println(" °");
  Serial.print("Proximity: "); Serial.println(proximidad);
  Serial.print("Avance: "); Serial.println(encoderCount_R);
 
  //--- REALIZAR RUTA
  display.println("--- Ejecutando Ruta ---");
  display.display();
  
  // Recorremos cada instrucción de la ruta
  for (int i = 0; i < total_pasos_ruta; i++) {
    // Actualizar pantalla con el paso actual
    display.clearDisplay();
    display.setCursor(0,0);
    display.print("Paso "); display.print(i+1); display.print("/"); display.println(total_pasos_ruta);
    display.print("PROXIMA DIRECCION: "); 
    display.println(ruta[i].angulo_objetivo); // Línea corregida

    display.print("Avanzar: "); display.print(ruta[i].unidades_distancia); display.println(" u.");
    display.display();
    // 1. Ejecutar el giro
    girar_robot(ruta[i].angulo_objetivo);
    delay(500); // Pequeña pausa entre giro y avance
    // 2. Ejecutar el avance
    avanzar_distancia(ruta[i].unidades_distancia);
    delay(500); // Pequeña pausa entre pasos
  }

  // Fin de la ruta
  parar_motores();
  display.clearDisplay();
  display.setCursor(0,16);
  display.setTextSize(2);
  display.println(" RUTA");
  display.println("COMPLETADA");
  display.display();
  //--- FIN RUTA
  // --- Mostrar resultados en OLED
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("DIRECCION ACTUAL: "); display.print(angle); display.print(" Grad");
  display.setCursor(0, 16);
  display.print("PROXIMIDAD:"); display.print(proximidad); display.print(" mm");
  display.setCursor(0, 32);
  display.print("PROXIMA DIRECCIÓN: "); display.print(ruta[i].angulo_objetivo);
  display.setCursor(0, 48);
  display.print("PROXIMA DISTANCIA: "); display.print(encoderCount_R);  // unidades_distancia  
  display.display(); // Actualizar la pantalla con el nuevo buffer

  delay(200); // Pequeño retardo
  
}

//---Función para inicializar el sensor QMC5883L y VCNL4010
void initializeQMC5883L() {
  Wire.beginTransmission(QMC5883L_ADDR);
  Wire.write(0x0B); // Registro de control
  Wire.write(0x01); // Configuración básica
  Wire.endTransmission();

  Wire.beginTransmission(QMC5883L_ADDR);
  Wire.write(0x09); // Registro de configuración
  Wire.write(0x1D); // Modo continuo, precisión estándar
  Wire.endTransmission();
}
void initializevcnl4010() {
  Serial.println("VCNL4010 test");
 
  if (! vcnl.begin()){
    Serial.println("Sensor not found :(");
    while (1);
  }
  Serial.println("Found VCNL4010");
}  
/**
 * Función para leer los valores de los sensores QMC5883L y VNCL4010
 */
void readQMC5883L(double &mx, double &my, double &mz) {
  Wire.beginTransmission(QMC5883L_ADDR);
  Wire.write(0x00);  // Registro base de lectura
  Wire.endTransmission(false);
  Wire.requestFrom(QMC5883L_ADDR, 6);

  if (Wire.available() == 6) {
    int16_t x = Wire.read() | (Wire.read() << 8);
    int16_t y = Wire.read() | (Wire.read() << 8);
    int16_t z = Wire.read() | (Wire.read() << 8);

    mx = (double)x * (QMC5883L_SCALE / ADC_MAX);
    my = (double)y * (QMC5883L_SCALE / ADC_MAX);
    mz = (double)z * (QMC5883L_SCALE / ADC_MAX);
  } else {
    Serial.println("Error leyendo datos del sensor QMC5883L");
  }
}

void readvncl4010(int &proximidad){
proximidad = vcnl.readProximity();
}

//Función para calcular el ángulo en grados

double calculateAngle(double mx, double my) {
  double angle = atan2(my, mx) * (180.0 / PI); // atan2 retorna el ángulo en radianes
  float declinationAngle = -0.3; // Declination in radians for -8° 34'
  angle += declinationAngle;          // Adjust for magnetic declination
  if (angle < 0) angle += 360.0; // Ajustar el rango de 0° a 360°
  return angle;
}
/**
 * Gira el robot sobre su propio eje.
 * velocidad Potencia PWM (0-255).
 * direccion -1 para izquierda (anti-horario), 1 para derecha (horario).
 */
void girar_sobre_eje(int velocidad, int direccion) {
  if (direccion == 1) { // Girar a la derecha (horario)
    digitalWrite(AIN1, LOW); // Izquierda adelante
    digitalWrite(AIN2, HIGH);
    digitalWrite(BIN1, HIGH);  // Derecha atrás
    digitalWrite(BIN2, LOW);
    analogWrite(PWM1, velocidad);
    analogWrite(PWM2, velocidad);
  }
  else if (direccion == 0) { // Girar a la izquierda (anti-horario)
    digitalWrite(AIN1, HIGH);  // Izquierda atrás
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW); // Derecha adelante
    digitalWrite(BIN2, HIGH);
    analogWrite(PWM2, velocidad);
    analogWrite(PWM1, velocidad);
  }
}

//---Detiene ambos motores.
void parar_motores() {
digitalWrite(AIN1, LOW);
digitalWrite(AIN2, LOW);
digitalWrite(BIN1, LOW);
digitalWrite(BIN2, LOW);
analogWrite(PWM1, 0);
analogWrite(PWM2, 0);
}
//---Retroceder motor
void retroceder_motor(int velocidad) {
digitalWrite(AIN1, HIGH);
digitalWrite(AIN2, LOW);
digitalWrite(BIN1, HIGH);
digitalWrite(BIN2, LOW);
analogWrite(PWM1, velocidad);
analogWrite(PWM2, velocidad);
}
/** Mueve el robot hacia adelante a una velocidad base.
 **velocidad Potencia PWM (0-255).
 */
void mover_adelante(int velocidad) {
  // Configurar dirección
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWM2, velocidad);
  analogWrite(PWM1, velocidad);  
}
/**
 * Gira el robot hasta alcanzar un ángulo objetivo.
 * control Bang-Bang.
 *ojo por si no funciona un controlador PID.
 * angulo_objetivo El ángulo final deseado (0-360).
 */
void girar_robot(int angulo_objetivo) {
  int error_angular = 0;
  int tolerancia = 2; // 5 grados de margen de error
  do {
    // Leer la brújula
  readQMC5883L(mx, my, mz);
    // --- Calcular el ángulo en grados a partir de mx y my
  angle = calculateAngle(mx, my);
    error_angular = angulo_objetivo - angle; // Calcular la diferencia de ángulo más corta
    if (error_angular > tolerancia) {
      girar_sobre_eje(100, 0); // Girar a la izquierda
    }
    else if (error_angular < -tolerancia) { 
      girar_sobre_eje(100, 1); // Girar a la derecha
    } 
    // Actualizar pantalla (opcional, para depuración)
    display.clearDisplay();
    display.setCursor(0,0);
    display.print("Girandoooo...");
    display.setCursor(0,16);
    display.print("Obj: "); display.print(angulo_objetivo, 0);
    display.setCursor(0,32);
    display.print("Act: "); display.print(angle, 0);
    display.setCursor(0,48);
    display.print("Error: "); display.print(error_angular, 0);
    display.display();

  } while (abs(error_angular) > tolerancia);
    parar_motores();
    display.clearDisplay();
    display.setCursor(0,32);
    display.print("Giro Completo!");
    display.display();  
}

/**
 * @brief Avanza una distancia específica en cm.
 * Usa los encoders para medir el recorrido.
 * También es una implementación simple, un PID mejoraría la rectitud.
 * @param distancia_cm Distancia a recorrer.
 */
void avanzar_distancia(int distancia) {
  
  int ticks_objetivo = distancia * TICKS_POR_CM * DIST_UNID_MAPA;
  
  // Reiniciar contadores de encoders
  encoderCount_R = 0;
  encoderCount_L = 0;

  Serial.print("Avanzando "); Serial.print(distancia); Serial.print(" cm (");
  Serial.print(ticks_objetivo); Serial.println(" ticks_objetivo)");

  while ( (encoderCount_L < ticks_objetivo) && (encoderCount_R < ticks_objetivo) ) {
    
    // Aquí se podría implementar un control PID para que vaya recto.
    // Por simplicidad, solo avanzamos con una velocidad fija.
    // Si un motor va más rápido (más ticks), se frena un poco.
    if (encoderCount_L > encoderCount_R) {
      analogWrite(PWM1, 200); //ledcWrite(0, 180); // Frena motor izquierdo
      analogWrite(PWM2, 180); //ledcWrite(1, 200); // Acelera motor derecho
      
    } else if (encoderCount_R > encoderCount_L) {
      analogWrite(PWM1, 180); // Acelera motor izquierdo
      analogWrite(PWM2, 200); ; // Frena motor derecho
    } else {
       mover_adelante(100); // Misma velocidad si van parejos
    }

    // Comprobación con sensor de proximidad (seguridad)
    readvncl4010(proximidad);
    if (proximidad > 15000) { // Valor de umbral a calibrar
      parar_motores();
      display.clearDisplay();
      display.setCursor(0,0);
      display.println("!! OBSTACULO !!");
      display.display();
      Serial.println("Obstáculo detectado!");
      delay(2000);
      break; // Salir del bucle de avance
    }
    
    // Actualizar pantalla
    display.clearDisplay();
    display.setCursor(0,0);
    display.println("Avanzando Linea Rect");
    display.setCursor(0,16);
    display.print("Obj: "); display.print(ticks_objetivo);
    display.setCursor(0,32);
    display.print("I: "); display.print(encoderCount_L);
    display.setCursor(0,48);
    display.print("D: "); display.print(encoderCount_R);
    display.display();
  }

  parar_motores();
  Serial.println("Avance completado.");
}