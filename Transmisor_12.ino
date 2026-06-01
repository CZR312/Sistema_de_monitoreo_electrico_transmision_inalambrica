// ===== ENCABEZADO DEL PROGRAMA =====
//UNIVERSIDAD MARIANO GÁLVEZ DE GUATEMALA
//FACULTAD DE INGENIERÍA, MATEMÁTICA Y CIENCIAS FÍSICAS
//INGENIERÍA ELECTRÓNICA
//Diseño e implementación de un sistema de monitoreo electrico con transmision inalambrica
//INTEGRANTES:
//PABLO ANDRES PÉREZ ALONZO (091-17-24409)
//CARLOS RUBÉN ZAMBRANO SALAZAR (091-13-12134)
//SAÚL ENMANUEL EDUARDO SARAVIA HERNÁNDEZ (1091-21-1591)
//ADXEL GIOVANNI CRUZ RAMIREZ (1392-20-22780)
//DENIS JONATAN REYES SOLÓRZANO (1091-21-11245)
//CATEDRÁTICO: ING. ALEJANDRO NAVAS
//CÓDIGO TRANSMISOR TX
// ==================== INCLUSIÓN DE LIBRERÍAS ====================

#include <SPI.h>      // Librería para comunicación SPI (necesaria para RF24)
#include <RF24.h>     // Librería para módulos RF24 (nRF24L01)
#include <ZMPT101B.h> // Librería para sensor de voltaje ZMPT101B

// ==================== CONFIGURACIÓN RF24 (RADIO) ====================

RF24 radio(7, 8);     // Crea objeto radio: CE en pin 7, CSN en pin 8
const byte direccion[6] = "00001";  // Dirección del pipe de comunicación (5 bytes)

// ==================== CONFIGURACIÓN SENSOR CORRIENTE ====================

#define PIN_CORRIENTE A0           // Pin analógico donde lee el sensor de corriente
#define SENSIBILIDAD_CORRIENTE 0.100  // Sensibilidad del sensor (Voltios/Amperio)

// ==================== CONFIGURACIÓN SENSOR VOLTAJE ====================

ZMPT101B sensorVoltaje(A5, 60.0);  // Crea objeto: pin A5, frecuencia red 60Hz

// ==================== ESTRUCTURA PARA DATOS A TRANSMITIR ====================

struct DatosMedicion {  // Define estructura de datos
  float corriente;      // Corriente medida (Amperios)
  float voltaje;        // Voltaje medido (Voltios)
  unsigned long timestamp;  // Marca de tiempo (milisegundos)
} datosEnviar;          // Crea variable datosEnviar del tipo DatosMedicion

// ==================== VARIABLES PARA CONTROL DE TIEMPOS ====================

unsigned long tiempoUltimoEnvio = 0;      // Último momento que se enviaron datos
const unsigned long INTERVALO_ENVIO = 1000;  // Intervalo de envío: 1 segundo

unsigned long tiempoUltimoMuestreo = 0;   // Último momento que se muestreó
const unsigned long INTERVALO_MUESTREO = 500;  // Muestrear cada 500ms
float ultimoVoltaje = 0;    // Último voltaje medido
float ultimaCorriente = 0;  // Última corriente medida

// ==================== VARIABLES PARA CALIBRACIÓN CORRIENTE ====================

unsigned long tiempoUltimaCalibracion = 0;  // Último tiempo de calibración
int muestrasCalibracion = 0;    // Contador de muestras para calibración
float sumaCalibracion = 0;       // Suma acumulada de lecturas para calibración
bool calibrando = true;          // Flag: true si está en calibración
float voltajeReposo = 2.50;      // Voltaje en reposo del sensor (2.5V ideal)

// ==================== VARIABLES PARA FILTRADO DE SEÑALES ====================

float voltajeFiltrado = 0;      // Voltaje con filtro pasa bajos
float corrienteFiltrada = 0;    // Corriente con filtro pasa bajos
const float ALPHA = 0.3;        // Factor de filtrado (0.3 = 30% valor nuevo)

// ==================== FUNCIÓN SETUP (SE EJECUTA UNA VEZ AL INICIO) ====================

void setup() {
  Serial.begin(9600);     // Inicia comunicación serie a 9600 baudios
  
  // --- CONFIGURACIÓN DE RADIO ---
  radio.begin();                          // Inicializa módulo RF24
  radio.openWritingPipe(direccion);       // Abre pipe para escritura con dirección
  radio.setPALevel(RF24_PA_MAX);          // Potencia máxima de transmisión
  radio.setDataRate(RF24_250KBPS);        // Velocidad de datos: 250 kbps
  radio.stopListening();                  // Modo transmisor (no escucha)
  
  // --- CONFIGURACIÓN SENSOR VOLTAJE ---
  sensorVoltaje.setSensitivity(630.0f);   // Sensibilidad del sensor voltaje (630.0f)
  
  // --- INICIO CALIBRACIÓN CORRIENTE ---
  Serial.println("CALIBRANDO SENSOR DE CORRIENTE");
  Serial.println("Desconecta la carga para la calibracion");
  tiempoUltimaCalibracion = millis();     // Guarda tiempo inicial de calibración
}

// ==================== FUNCIÓN LOOP (SE EJECUTA REPETIDAMENTE) ====================

void loop() {
  unsigned long ahora = millis();   // Obtiene tiempo actual en milisegundos
  
  // --- ETAPA 1: CALIBRACIÓN DEL SENSOR DE CORRIENTE ---
  if (calibrando) {
    if (muestrasCalibracion < 500) {    // Necesita 500 muestras
      if (ahora - tiempoUltimaCalibracion >= 5) {  // Muestrear cada 5ms
        tiempoUltimaCalibracion = ahora;
        
        // Lee voltaje del sensor y convierte de 0-1023 a 0-5V
        float lectura = analogRead(PIN_CORRIENTE) * (5.0 / 1023.0);
        sumaCalibracion += lectura;     // Acumula lectura
        muestrasCalibracion++;          // Incrementa contador
        
        // Cada 100 muestras muestra progreso
        if (muestrasCalibracion % 100 == 0) {
          Serial.print("Calibrando: ");
          Serial.print(muestrasCalibracion);
          Serial.println("/500");
        }
      }
    } else {
      // Termina calibración: calcula voltaje promedio en reposo
      voltajeReposo = sumaCalibracion / 500.0;
      calibrando = false;   // Sale del modo calibración
      
      // Muestra resultado de calibración
      Serial.print("Voltaje de reposo: ");
      Serial.println(voltajeReposo, 3);
      Serial.println("TRANSMISOR LISTO");
      Serial.println("--------------------------------");
    }
    return;   // Sale de loop mientras está calibrando
  }
  
  // --- ETAPA 2: MUESTREO DE SENSORES (cada INTERVALO_MUESTREO) ---
  if (ahora - tiempoUltimoMuestreo >= INTERVALO_MUESTREO) {
    tiempoUltimoMuestreo = ahora;   // Actualiza tiempo último muestreo
    
    // Obtiene voltaje RMS del sensor ZMPT101B
    float voltaje = sensorVoltaje.getRmsVoltage();
    
    // Mide corriente AC con 200 muestras por ciclo
    float corriente = medirCorrienteAC(200);
    
    // Aplica filtro exponencial (pasa bajos) para suavizar lecturas
    voltajeFiltrado = (ALPHA * voltaje) + ((1 - ALPHA) * voltajeFiltrado);
    corrienteFiltrada = (ALPHA * corriente) + ((1 - ALPHA) * corrienteFiltrada);
    
    // Guarda valores filtrados como "últimos" para envío
    ultimoVoltaje = voltajeFiltrado;
    ultimaCorriente = corrienteFiltrada;
  }
  
  // --- ETAPA 3: ENVÍO DE DATOS POR RADIO (cada INTERVALO_ENVIO) ---
  if (ahora - tiempoUltimoEnvio >= INTERVALO_ENVIO) {
    tiempoUltimoEnvio = ahora;   // Actualiza tiempo último envío
    
    // Llena estructura con datos actuales
    datosEnviar.corriente = ultimaCorriente;
    datosEnviar.voltaje = ultimoVoltaje;
    datosEnviar.timestamp = ahora;
    
    // Envía estructura por radio (apunta a datosEnviar, tamaño de estructura)
    bool exito = radio.write(&datosEnviar, sizeof(datosEnviar));
    
    // Muestra resultado por Serial
    if (exito) {
      Serial.print("Enviado - I: ");
      Serial.print(datosEnviar.corriente, 3);
      Serial.print(" A, V: ");
      Serial.print(datosEnviar.voltaje, 1);
      Serial.print(" V, P: ");
      Serial.print(datosEnviar.corriente * datosEnviar.voltaje, 1);  // Potencia
      Serial.println(" W");
    } else {
      Serial.println("Error al enviar");
    }
  }
}

// ==================== FUNCIÓN PARA MEDIR CORRIENTE AC ====================

float medirCorrienteAC(int numMuestras) {
  float voltajeMaximo = 0;      // Valor máximo detectado
  float voltajeMinimo = 1023;   // Valor mínimo detectado (inicia alto)
  float voltajeSensor;          // Lectura actual del sensor
  
  // Toma múltiples muestras para encontrar picos de la onda senoidal
  for(int i = 0; i < numMuestras; i++) {
    // Lee sensor y convierte a voltaje (0-5V)
    voltajeSensor = analogRead(PIN_CORRIENTE) * (5.0 / 1023.0);
    
    // Actualiza valor máximo
    if(voltajeSensor > voltajeMaximo) {
      voltajeMaximo = voltajeSensor;
    }
    // Actualiza valor mínimo
    if(voltajeSensor < voltajeMinimo) {
      voltajeMinimo = voltajeSensor;
    }
    delayMicroseconds(100);   // Pequeña pausa entre muestras
  }
  
  // Calcula voltaje pico a pico (diferencia entre máximo y mínimo)
  float voltajePicoAPico = voltajeMaximo - voltajeMinimo;
  
  // Calcula voltaje pico (mitad del pico-pico)
  float voltajePico = voltajePicoAPico / 2.0;
  
  // Convierte de voltaje pico a voltaje RMS (divide por √2 ≈ 1.414)
  float voltajeRMS = voltajePico / 1.414;
  
  // Calcula corriente RMS: 
  // (voltajeRMS - offset) / sensibilidad
  // offset = (voltajeReposo - 2.5) compensa desviación del punto medio (2.5V ideal)
  float corrienteRMS = (voltajeRMS - (voltajeReposo - 2.5)) / SENSIBILIDAD_CORRIENTE;
  
  // Umbral: si corriente es menor a 0.03A, asume 0 (elimina ruido)
  if(corrienteRMS < 0.03) {
    corrienteRMS = 0;
  }
  
  return abs(corrienteRMS);   // Retorna valor absoluto de la corriente
}