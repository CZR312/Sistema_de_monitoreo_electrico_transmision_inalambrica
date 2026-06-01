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
//CÓDIGO RECEPTOR RX
// ============================================================
// INCLUSIÓN DE LIBRERÍAS
// ============================================================

#include <SPI.h>      // Librería para comunicación SPI (necesaria para RF24)
#include <RF24.h>     // Librería para módulos de radio RF24 (nRF24L01)

// ============================================================
// CONFIGURACIÓN DEL MÓDULO RF24
// ============================================================

RF24 radio(7, 8);     // Crea objeto radio: pin 7 = CE, pin 8 = CSN
                      // CE: Chip Enable (activa transmisión/recepción)
                      // CSN: Chip Select Not (selecciona el módulo SPI)

const byte direccion[6] = "00001";  // Dirección del canal de comunicación
                                     // Misma dirección en transmisor y receptor

// ============================================================
// ESTRUCTURA DE DATOS PARA RECIBIR MEDICIONES
// ============================================================

struct DatosMedicion {
  float corriente;        // Corriente RMS en amperios
  float voltaje;          // Voltaje RMS en voltios
  unsigned long timestamp; // Marca de tiempo del transmisor (millis)
} datosRecibidos;         // Variable que almacenará los datos recibidos

// ============================================================
// VARIABLES PARA CONTROL DE TIEMPO
// ============================================================

unsigned long tiempoUltimaRecepcion = 0;  // Última vez que se recibió un paquete
unsigned long tiempoUltimoSerial = 0;     // Última vez que se imprimió en Serial
const unsigned long INTERVALO_SERIAL = 1000;   // Mostrar datos cada 1000 ms (1 segundo)
const unsigned long TIMEOUT_CONEXION = 3000;   // 3 segundos sin datos = pérdida conexión

// ============================================================
// VARIABLES DE ESTADO Y ESTADÍSTICAS
// ============================================================

bool hayDatosNuevos = false;           // Bandera para indicar datos frescos
float ultimaCorriente = 0;             // Último valor de corriente recibido
float ultimoVoltaje = 0;               // Último valor de voltaje recibido
unsigned long ultimoTimestamp = 0;     // Último timestamp recibido
int contadorPaquetes = 0;              // Total de paquetes recibidos
int paquetesConCeros = 0;              // Paquetes donde corriente y voltaje = 0
int paquetesConValores = 0;            // Paquetes con mediciones válidas (>0)

// ============================================================
// FILTRO EXPONENCIAL (PASA BAJOS)
// ============================================================
// Suaviza las lecturas eliminando ruido y fluctuaciones rápidas
// ALPHA cercano a 1: más peso al valor actual (responde rápido pero menos suave)
// ALPHA cercano a 0: más peso al valor anterior (más suave pero más lento)

float corrienteFiltrada = 0;    // Corriente suavizada con filtro
float voltajeFiltrado = 0;      // Voltaje suavizado con filtro
const float ALPHA = 0.5;         // Factor de suavizado (0.5 = media ponderada 50/50)

// ============================================================
// VARIABLES PARA VALORES MÁXIMOS
// ============================================================

float corrienteMaxima = 0;       // Corriente máxima registrada
float voltajeMaximo = 0;         // Voltaje máximo registrado
float potenciaMaxima = 0;        // Potencia máxima registrada

// ============================================================
// FUNCIÓN setup(): SE EJECUTA UNA VEZ AL INICIAR
// ============================================================

void setup() {
  
  // Inicializa comunicación serial a 9600 baudios para ver datos en Monitor Serie
  Serial.begin(9600);
  
  // Inicializa el módulo de radio RF24
  radio.begin();
  
  // Configura el pipe 0 (tubería de comunicación) con la dirección especificada
  // El receptor "escucha" en esta dirección
  radio.openReadingPipe(0, direccion);
  
  // Establece nivel de potencia de la radio al máximo para mayor alcance
  // Opciones: RF24_PA_MIN, RF24_PA_LOW, RF24_PA_HIGH, RF24_PA_MAX
  radio.setPALevel(RF24_PA_MAX);
  
  // Establece velocidad de transmisión a 250 kbps (menor velocidad = mayor alcance)
  // Opciones: RF24_250KBPS, RF24_1MBPS, RF24_2MBPS
  radio.setDataRate(RF24_250KBPS);
  
  // Pone la radio en modo receptor (escucha activa)
  radio.startListening();
  
  // ============================================================
  // MENSAJES DE INICIO EN MONITOR SERIE
  // ============================================================
  
  Serial.println("=================================");
  Serial.println("     RECEPTOR DE POTENCIA AC");
  Serial.println("=================================");
  Serial.println("Esperando datos del transmisor...");
  Serial.println();
  
  // Inicializa temporizadores con el tiempo actual
  tiempoUltimaRecepcion = millis();   // millis() = tiempo desde inicio en ms
  tiempoUltimoSerial = millis();
}

// ============================================================
// FUNCIÓN loop(): SE EJECUTA REPETIDAMENTE
// ============================================================

void loop() {
  
  // Obtiene tiempo actual en milisegundos
  unsigned long ahora = millis();
  
  // ============================================================
  // RECEPCIÓN DE DATOS POR RADIO
  // ============================================================
  
  // Verifica si hay datos disponibles en el buffer de la radio
  if (radio.available()) {
    
    // Lee los datos del buffer y los almacena en la estructura datosRecibidos
    radio.read(&datosRecibidos, sizeof(datosRecibidos));
    
    // Actualiza variables con los valores recibidos
    ultimaCorriente = datosRecibidos.corriente;
    ultimoVoltaje = datosRecibidos.voltaje;
    ultimoTimestamp = datosRecibidos.timestamp;
    
    // Actualiza tiempo de última recepción (para detectar pérdida de conexión)
    tiempoUltimaRecepcion = ahora;
    
    // Incrementa contador de paquetes recibidos
    contadorPaquetes++;
    
    // Activa bandera indicando que hay datos nuevos
    hayDatosNuevos = true;
    
    // ============================================================
    // ACTUALIZACIÓN DE VALORES MÁXIMOS
    // ============================================================
    
    // Si la corriente actual supera la máxima registrada, actualiza
    if (ultimaCorriente > corrienteMaxima) 
      corrienteMaxima = ultimaCorriente;
    
    // Si el voltaje actual supera el máximo registrado, actualiza
    if (ultimoVoltaje > voltajeMaximo) 
      voltajeMaximo = ultimoVoltaje;
    
    // Calcula potencia aparente (corriente * voltaje)
    float potencia = ultimaCorriente * ultimoVoltaje;
    
    // Si la potencia actual supera la máxima registrada, actualiza
    if (potencia > potenciaMaxima) 
      potenciaMaxima = potencia;
    
    // ============================================================
    // CLASIFICACIÓN DE PAQUETES (con/sin medición válida)
    // ============================================================
    
    // Si ambos valores son cero, incrementa contador de paquetes "vacíos"
    if (ultimaCorriente == 0 && ultimoVoltaje == 0) {
      paquetesConCeros++;
    } else {
      // Si al menos un valor es distinto de cero, incrementa contador válido
      paquetesConValores++;
    }
    
    // ============================================================
    // FILTRADO EXPONENCIAL DE SEÑALES
    // ============================================================
    // Fórmula: nuevo_filtrado = ALPHA * valor_actual + (1-ALPHA) * filtrado_anterior
    // Esto suaviza las fluctuaciones bruscas
    
    corrienteFiltrada = (ALPHA * ultimaCorriente) + ((1 - ALPHA) * corrienteFiltrada);
    voltajeFiltrado = (ALPHA * ultimoVoltaje) + ((1 - ALPHA) * voltajeFiltrado);
  }
  
  // ============================================================
  // IMPRESIÓN PERIÓDICA EN MONITOR SERIE (cada INTERVALO_SERIAL ms)
  // ============================================================
  
  // Verifica si ha pasado suficiente tiempo desde la última impresión
  if (ahora - tiempoUltimoSerial >= INTERVALO_SERIAL) {
    
    // Actualiza tiempo de última impresión
    tiempoUltimoSerial = ahora;
    
    // ============================================================
    // VERIFICACIÓN DE CONEXIÓN CON TRANSMISOR
    // ============================================================
    
    // Si pasó más de TIMEOUT_CONEXION sin recibir datos
    if (ahora - tiempoUltimaRecepcion > TIMEOUT_CONEXION) {
      // Muestra mensaje de "sin conexión" y sugerencias de solución
      Serial.println("SIN CONEXION con el transmisor");
      Serial.println("Verifica:");
      Serial.println("  - Alimentacion del transmisor");
      Serial.println("  - Distancia entre modulos RF24");
      Serial.println("--------------------------------");
      return;  // Sale de la función loop() sin mostrar mediciones (vuelve al inicio)
    }
    
    // ============================================================
    // CÁLCULO DE POTENCIA APARENTE ACTUAL
    // ============================================================
    float potencia = ultimaCorriente * ultimoVoltaje;
    
    // ============================================================
    // ENCABEZADO DE LA SALIDA
    // ============================================================
    Serial.println("=================================");
    Serial.println("        MEDICIONES ACTUALES");
    Serial.println("=================================");
    
    // ============================================================
    // MUESTRA DE CORRIENTE CON ESTADO
    // ============================================================
    Serial.print("Corriente RMS: ");
    Serial.print(ultimaCorriente, 3);  // Imprime con 3 decimales
    Serial.print(" A");
    
    // Clasificación según el valor de corriente
    if (ultimaCorriente == 0) {
      Serial.print(" [SIN CARGA]");        // 0 amperios = sin carga conectada
    } else if (ultimaCorriente < 0.5) {
      Serial.print(" [BAJA]");              // Menos de 0.5A = consumo bajo
    } else if (ultimaCorriente > 5.0) {
      Serial.print(" [ALTA]");              // Más de 5A = consumo alto
    }
    Serial.println();
    
    // ============================================================
    // MUESTRA DE VOLTAJE CON ESTADO
    // ============================================================
    Serial.print("Voltaje RMS: ");
    Serial.print(ultimoVoltaje, 1);  // Imprime con 1 decimal
    Serial.print(" V");
    
    // Clasificación según el valor de voltaje
    if (ultimoVoltaje == 0) {
      Serial.print(" [SIN ALIMENTACION]");   // 0 voltios = sin tensión
    } else if (ultimoVoltaje < 110) {
      Serial.print(" [BAJO]");               // Menos de 110V = tensión baja
    } else if (ultimoVoltaje > 130) {
      Serial.print(" [ALTO]");               // Más de 130V = tensión alta
    }
    Serial.println();
    
    // ============================================================
    // MUESTRA DE POTENCIA
    // ============================================================
    Serial.print("Potencia Aparente: ");
    Serial.print(potencia, 1);  // Imprime con 1 decimal
    Serial.println(" W");
    
    // ============================================================
    // SECCIÓN DE ESTADÍSTICAS
    // ============================================================
    Serial.println("--------------------------------");
    Serial.println("        ESTADISTICAS");
    Serial.println("--------------------------------");
    
    Serial.print("Corriente Max: ");
    Serial.print(corrienteMaxima, 3);
    Serial.println(" A");
    
    Serial.print("Voltaje Max: ");
    Serial.print(voltajeMaximo, 1);
    Serial.println(" V");
    
    Serial.print("Potencia Max: ");
    Serial.print(potenciaMaxima, 1);
    Serial.println(" W");
    
    // ============================================================
    // SECCIÓN DE CALIDAD DE DATOS
    // ============================================================
    Serial.println("--------------------------------");
    Serial.println("        CALIDAD DE DATOS");
    Serial.println("--------------------------------");
    
    Serial.print("Paquetes totales: ");
    Serial.println(contadorPaquetes);
    
    Serial.print("Con medicion: ");
    Serial.println(paquetesConValores);
    
    Serial.print("Sin medicion: ");
    Serial.println(paquetesConCeros);
    
    // Calcula y muestra porcentaje de paquetes válidos
    if (contadorPaquetes > 0) {
      float porcentajeValidos = (paquetesConValores * 100.0) / contadorPaquetes;
      Serial.print("Eficiencia: ");
      Serial.print(porcentajeValidos, 1);
      Serial.println("%");
      
      // Alerta si más del 50% de paquetes son vacíos
      if (porcentajeValidos < 50) {
        Serial.println("ALERTA: Muchos paquetes sin medicion");
      }
    }
    
    // ============================================================
    // DIAGNÓSTICO AVANZADO DE PROBLEMAS
    // ============================================================
    
    // Caso 1: Muchos paquetes recibidos pero ninguno con medición válida
    if (contadorPaquetes > 5 && paquetesConValores == 0) {
      Serial.println("ALERTA CRITICA: No se reciben mediciones validas");
      Serial.println("Posibles causas:");
      Serial.println("  1. Sensores no conectados correctamente");
      Serial.println("  2. Sin carga conectada al circuito");
      Serial.println("  3. Problemas en la calibracion del transmisor");
      Serial.println("  4. Fusible del sensor de corriente danado");
      Serial.println();
    } 
    // Caso 2: Hay corriente pero voltaje cero (anomalía en sensor de voltaje)
    else if (ultimoVoltaje == 0 && ultimaCorriente > 0) {
      Serial.println("ADVERTENCIA: Corriente sin voltaje detectado");
      Serial.println("Posible problema en sensor de voltaje");
      Serial.println();
    } 
    // Caso 3: Hay voltaje pero corriente cero (circuito abierto o sin carga)
    else if (ultimaCorriente == 0 && ultimoVoltaje > 0) {
      Serial.println("INFO: Voltaje presente sin carga conectada");
      Serial.println();
    }
    
    // Línea final de separación
    Serial.println("=================================");
    Serial.println();
    
    // Resetea la bandera de datos nuevos
    hayDatosNuevos = false;
  }
}