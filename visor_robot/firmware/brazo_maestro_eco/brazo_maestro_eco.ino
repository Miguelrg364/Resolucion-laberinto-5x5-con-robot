// brazo_maestro + 3 cambios para el visor (buscar "VISOR"):
//   - BT<x,y   eco de la señal de inicio enviada al robot
//   - BT>...   eco de cada mensaje recibido del robot
//   - CASA     mensaje del robot al volver a [0,0]
#include <InverseK.h>
#include <Braccio.h>
#include <Servo.h>
#include <SoftwareSerial.h>

#define out 2
#define s2 7
#define s3 8

#define RX A2
#define TX A3

// --- ASIGNACIÓN EXPLÍCITA DE COORDENADAS POR COLOR ---
#define COORD_ROJO   "0,4"
#define COORD_NEGRO  "4,0"
#define COORD_BLANCO "4,4"
#define TAM_LABERINTO 5

int countRed = 0;
int countGreen = 0;
int countBlue = 0;

// Estructura para guardar los rangos de cada color mapeado
struct RangoColor {
  int rMin, rMax;
  int gMin, gMax;
  int bMin, bMax;
};

RangoColor rangoRojo, rangoNegro, rangoBlanco;

Servo base, shoulder, elbow, wrist_rot, wrist_ver, gripper;

// Agrupamos coordenadas y offsets para que cada bloque sea independiente
struct PuntoConfig {
  float x, y, z;                          // Coordenadas teóricas
  int offM1, offM2, offM3, offM4, offM5;  // Correcciones para este punto exacto
};

// Calibración manual
//                    { x ,      y ,    z , base, hombro, codo, muñecaV, muñecaR }
PuntoConfig bloque1 = { -137, 125, 40,  0,  0,  0,  0,  0 };
PuntoConfig bloque2 = { -164, 61, 35,  0,  0,  0,  0,  5 };
PuntoConfig bloque3 = { -185, -10, 40,  0,  0,  0,  0,  35 };
PuntoConfig tolva   = { -118, -36, 70,  0,  0,  0,  0,  45 };

const int PINZA_ABIERTA = 73;
const int PINZA_CERRADA = 10;
const int OFFSET_BAJADA_HOMBRO = -20;

// Valores actuales inicializados a una posición segura
int actualM1 = 90, actualM2 = 45, actualM3 = 180, actualM4 = 180, actualM5 = 90, actualM6 = PINZA_ABIERTA; 

String penultimoComando = "";
String ultimoComando = "";

// Configuración Bluetooth
SoftwareSerial btSerial(RX, TX);

// MEMORIA VISUAL DEL LABERINTO
enum Direccion {NORTE = 0, ESTE = 1, SUR = 2, OESTE = 3};
const uint8_t MASCARA_DIR[4] = {1, 2, 4, 8};
const uint8_t MASCARA_VISITADO = 16;

uint8_t mapaVisual[5][5] = {0};
int8_t posRobotX = 0;
int8_t posRobotY = 0;


void setup() {
  Serial.begin(9600);
  Serial.setTimeout(100);
  btSerial.begin(9600);
  Braccio.begin();

  Link base1, upperarm, forearm, hand;
  base1.init(0, b2a(0.0), b2a(180.0));
  upperarm.init(125, b2a(15.0), b2a(165.0));
  forearm.init(125, b2a(0.0), b2a(180.0));
  hand.init(190, b2a(0.0), b2a(180.0));

  InverseK.attach(base1, upperarm, forearm, hand);

  // Sensor RGB 
  pinMode(s2, OUTPUT); 
  pinMode(s3, OUTPUT);
  pinMode(out, INPUT);

  calibrarSensorColor();

  Serial.println(F("Escriba un comando (B1, B2, B3, TOLVA, COGER, SOLTAR):"));
}


void loop() {
  // 1. LECTURA DE ÓRDENES DESDE EL MONITOR SERIE DEL PC
  if (Serial.available() > 0) {
    String comando = Serial.readStringUntil('\n');
    comando.trim();
    comando.toUpperCase();

    if (comando.length() > 0) {
      Serial.print(F("Comando recibido: ["));
      Serial.print(comando);
      Serial.println(F("]"));
    }

    bool comandoValido = false;

    if (comando == "B1")          { irPuntoInversa(bloque1); comandoValido = true; }
    else if (comando == "B2")     { irPuntoInversa(bloque2); comandoValido = true; }
    else if (comando == "B3")     { irPuntoInversa(bloque3); comandoValido = true; }
    else if (comando == "TOLVA")  { irPuntoInversa(tolva); comandoValido = true; }
    else if (comando == "COGER")  { cogerDirecta(); comandoValido = true; Braccio.ServoMovement(20, 0, 40, 180, 170, 0, PINZA_ABIERTA); }
    else if (comando == "SOLTAR") { soltarDirecta(); comandoValido = true; Braccio.ServoMovement(20, 0, 40, 180, 170, 0, PINZA_ABIERTA); }
    else if (comando.length() > 0) {
      Serial.println(F("Comando no reconocido. Use: B1, B2, B3, TOLVA, COGER, SOLTAR"));
    }
    
    if (comandoValido) {
      penultimoComando = ultimoComando;
      ultimoComando = comando;
      
      // Comprobar si la secuencia es TOLVA y luego SOLTAR
      if (penultimoComando == "TOLVA" && ultimoComando == "SOLTAR") {
        bool ordenProcesada = false;
        
        while (!ordenProcesada) {
          Serial.println(F("Secuencia detectada (TOLVA -> SOLTAR). Escaneando color..."));
          String colorDetectado = leerColorTolva();
          
          String colorLimpio = colorDetectado;
          if (colorDetectado.startsWith("INICIO_")) {
            colorLimpio = colorDetectado.substring(7);
          }
          
          Serial.print(F("SE HA DETECTADO EL COLOR "));
          Serial.print(colorLimpio);
          Serial.println(F(", ¿DESEAS ENVIAR LA ORDEN? (S/N)"));
          
          while (Serial.available() == 0) {
            delay(10);
          }
          
          String respuesta = Serial.readStringUntil('\n');
          respuesta.trim();
          respuesta.toUpperCase();
          
          if (respuesta == "S") {
            String coordenadasDestino = "";
            if (colorLimpio == "ROJO")        coordenadasDestino = COORD_ROJO;
            else if (colorLimpio == "NEGRO")  coordenadasDestino = COORD_NEGRO;
            else if (colorLimpio == "BLANCO") coordenadasDestino = COORD_BLANCO;

            if (coordenadasDestino != "") {
              btSerial.println(coordenadasDestino); // Envía "X,Y\n" al robot
              Serial.print(F("BT<")); Serial.println(coordenadasDestino);   // VISOR
              
              Serial.print(F("Coordenadas '"));
              Serial.print(coordenadasDestino);
              Serial.println(F("' enviadas por Bluetooth. Esperando telemetría del robot..."));
              ordenProcesada = true;
            } else {
              Serial.println(F("Color no reconocido. Re-escaneando..."));
            }
          } else if (respuesta == "N") {
            Serial.println(F("Orden rechazada. Re-escaneando..."));
          } else {
            Serial.println(F("Respuesta no válida. Por favor introduce 'S' o 'N'."));
          }
          
          while (Serial.available() > 0) Serial.read();
        }
        
        penultimoComando = "";
        ultimoComando = "";
      }
    }

    while (Serial.available() > 0) Serial.read();
  }

  // 2. RECEPCIÓN DE TELEMETRÍA BLUETOOTH DESDE EL ROBOT ESCLAVO
  if (btSerial.available() > 0) {
    String mensajeBT = btSerial.readStringUntil('\n');
    mensajeBT.trim();
    if (mensajeBT.length() > 0) {
      procesarMensajeRobot(mensajeBT);
    }
  }
}

// RECEPCIÓN DE MENSAJES BLUETOOTH
void procesarMensajeRobot(String msg) {
  Serial.print(F("BT>")); Serial.println(msg);   // VISOR: eco exacto para el PC

  if (msg == "CASA") {                           // VISOR
    Serial.println(F("[BT RECIBIDO] El robot ha vuelto a la casilla de inicio"));
  }
  else if (msg == "FIN") {
    Serial.println(F("[BT RECIBIDO] ¡El robot ha alcanzado la meta!"));
    imprimirLaberinto();
  }
  else {
    int primeraComa = msg.indexOf(',');
    int segundaComa = msg.lastIndexOf(',');

    if (primeraComa != -1 && segundaComa != -1 && primeraComa != segundaComa) {
      int coordX = msg.substring(0, primeraComa).toInt();
      int coordY = msg.substring(primeraComa + 1, segundaComa).toInt();
      uint8_t paredes = (uint8_t)msg.substring(segundaComa + 1).toInt();

      if (coordX >= 0 && coordX < 5 && coordY >= 0 && coordY < 5) {
        actualizarMapaVisual(coordX, coordY, paredes);
        imprimirLaberinto();
      }
    }
    else {
      Serial.println(F("[BT ERROR] El mensaje recibido no se ajusta al formato esperado: "));
      Serial.println(msg);
    }
  } 
}

// IMPRESIÓN Y ACTUALIZACIÓN DE LABERINTO
void actualizarMapaVisual(int x, int y, uint8_t datos) {
  posRobotX = x;
  posRobotY = y;
  mapaVisual[x][y] |= (datos | MASCARA_VISITADO);

  // Propagar paredes espejo
  if ((datos & MASCARA_DIR[NORTE]) && y < TAM_LABERINTO - 1) mapaVisual[x][y + 1] |= MASCARA_DIR[SUR];
  if ((datos & MASCARA_DIR[ESTE])  && x < TAM_LABERINTO - 1) mapaVisual[x + 1][y] |= MASCARA_DIR[OESTE];
  if ((datos & MASCARA_DIR[SUR])   && y > 0)                 mapaVisual[x][y - 1] |= MASCARA_DIR[NORTE];
  if ((datos & MASCARA_DIR[OESTE]) && x > 0)                 mapaVisual[x - 1][y] |= MASCARA_DIR[ESTE];
}

bool esCasillaVisible(int x, int y) {
  if (mapaVisual[x][y] & MASCARA_VISITADO) return true;

  // Comprobar si algún vecino visitado no tiene pared hacia esta casilla
  if (y < TAM_LABERINTO - 1 && (mapaVisual[x][y + 1] & MASCARA_VISITADO) && !(mapaVisual[x][y + 1] & MASCARA_DIR[SUR]))   return true;
  if (y > 0                 && (mapaVisual[x][y - 1] & MASCARA_VISITADO) && !(mapaVisual[x][y - 1] & MASCARA_DIR[NORTE])) return true;
  if (x < TAM_LABERINTO - 1 && (mapaVisual[x + 1][y] & MASCARA_VISITADO) && !(mapaVisual[x + 1][y] & MASCARA_DIR[OESTE])) return true;
  if (x > 0                 && (mapaVisual[x - 1][y] & MASCARA_VISITADO) && !(mapaVisual[x - 1][y] & MASCARA_DIR[ESTE]))  return true;

  return false;
}

void imprimirLaberinto() {
  Serial.println(F("\n=== ESTADO DEL LABERINTO ==="));
  Serial.println(F("+---+---+---+---+---+"));

  for (int y = TAM_LABERINTO - 1; y >= 0; y--) {
    // 1. Fila de casillas y paredes verticales
    Serial.print(F("|")); // Pared exterior Oeste
    for (int x = 0; x < TAM_LABERINTO; x++) {
      if (x == posRobotX && y == posRobotY) {
        Serial.print(F(" R ")); // Última posición reportada por el robot
      } else if (esCasillaVisible(x, y)) {
        Serial.print(F("   ")); // Visitada o adyacente accesible
      } else {
        Serial.print(F(" X ")); // Casilla oculta
      }

      // Separador Este
      if (x == TAM_LABERINTO - 1) {
        Serial.print(F("|")); // Pared exterior Este
      } else if (mapaVisual[x][y] & MASCARA_DIR[ESTE]) {
        Serial.print(F("|")); // Pared interna detectada
      } else {
        Serial.print(F(" ")); // Pasillo libre o sin explorar
      }
    }
    Serial.println();

    // 2. Separador horizontal inferior (Pared Sur)
    if (y == 0) {
      Serial.println(F("+---+---+---+---+---+"));
    } else {
      Serial.print(F("+"));
      for (int x = 0; x < TAM_LABERINTO; x++) {
        if (mapaVisual[x][y] & MASCARA_DIR[SUR]) {
          Serial.print(F("---")); // Pared interna detectada
        } else {
          Serial.print(F("   ")); // Pasillo libre o sin explorar
        }
        Serial.print(F("+"));
      }
      Serial.println();
    }
  }
  Serial.println(F("============================"));
}


void irPuntoInversa(PuntoConfig p) {
  float a0, a1, a2, a3;
  
  if (InverseK.solve(p.x, p.y, p.z, a0, a1, a2, a3)) {
    int baseM1 = a2b(a0);
    int shoulderM2 = a2b(a1);
    int elbowM3 = a2b(a2);
    int wirst_verM4 = a2b(a3);
    int wirst_rotM5 = 0;

    actualM1 = constrain(baseM1 + p.offM1, 0, 180);
    actualM2 = constrain(shoulderM2 + p.offM2, 0, 180);
    actualM3 = constrain(elbowM3 + p.offM3, 0, 180);
    actualM4 = constrain(wirst_verM4 + p.offM4, 0, 180);
    actualM5 = constrain(wirst_rotM5 + p.offM5, 0, 180);

    Braccio.ServoMovement(20, actualM1, actualM2, actualM3, actualM4, actualM5, actualM6);
    
    Serial.print(F("Posicionado en (")); Serial.print(p.x); Serial.print(F(",")); Serial.print(p.y); Serial.println(F(")"));
    Serial.print(F("Valores motores: ")); Serial.print(actualM1); Serial.print(F(",")); Serial.print(actualM2); Serial.print(F(",")); Serial.print(actualM3); 
    Serial.print(F(",")); Serial.print(actualM4); Serial.print(F(",")); Serial.print(actualM5); Serial.print(F(",")); Serial.println(actualM6);
  } else {
    Serial.println(F("Error: El bloque está en una zona físicamente imposible."));
  }
}

void soltarDirecta() {
  Serial.println(F("Bajando hombro para soltar..."));
  int m2_abajo = constrain(actualM2 - OFFSET_BAJADA_HOMBRO, 15, 165);
  
  Braccio.ServoMovement(20, actualM1, m2_abajo, actualM3, actualM4, actualM5, PINZA_ABIERTA);
  delay(800);
  actualM6 = PINZA_CERRADA;
  Braccio.ServoMovement(20, actualM1, m2_abajo, actualM3, actualM4, actualM5, actualM6);
  delay(800);
  Braccio.ServoMovement(20, actualM1, actualM2, actualM3, actualM4, actualM5, actualM6);
  delay(800);
}

void cogerDirecta() {
  Serial.println(F("Bajando para coger..."));
  int m2_abajo = constrain(actualM2 - OFFSET_BAJADA_HOMBRO, 15, 165);
  
  Braccio.ServoMovement(20, actualM1, m2_abajo, actualM3, actualM4, actualM5, PINZA_CERRADA);
  delay(800);
  actualM6 = PINZA_ABIERTA;
  Braccio.ServoMovement(20, actualM1, m2_abajo, actualM3, actualM4, actualM5, actualM6);
  delay(800);
  Braccio.ServoMovement(20, actualM1, actualM2, actualM3, actualM4, actualM5, actualM6);
  delay(800);
}

String leerColorTolva() {
  digitalWrite(s2, LOW);
  digitalWrite(s3, LOW);
  countRed = pulseIn(out, LOW);
  delay(20);
  
  digitalWrite(s2, LOW);
  digitalWrite(s3, HIGH);
  countBlue = pulseIn(out, LOW);
  delay(20);
  
  digitalWrite(s2, HIGH);
  digitalWrite(s3, HIGH);
  countGreen = pulseIn(out, LOW);
  delay(20);
  
  Serial.print(F("Lectura actual -> R:")); Serial.print(countRed);
  Serial.print(F(" G:")); Serial.print(countGreen);
  Serial.print(F(" B:")); Serial.println(countBlue);

  if (countRed   >= rangoRojo.rMin && countRed   <= rangoRojo.rMax &&
      countGreen >= rangoRojo.gMin && countGreen <= rangoRojo.gMax &&
      countBlue  >= rangoRojo.bMin && countBlue  <= rangoRojo.bMax) { 
    return "INICIO_ROJO";
  } 
  else if (countRed   >= rangoNegro.rMin && countRed   <= rangoNegro.rMax &&
           countGreen >= rangoNegro.gMin && countGreen <= rangoNegro.gMax &&
           countBlue  >= rangoNegro.bMin && countBlue  <= rangoNegro.bMax) {
    return "INICIO_NEGRO";
  } 
  else if (countRed   >= rangoBlanco.rMin && countRed   <= rangoBlanco.rMax &&
           countGreen >= rangoBlanco.gMin && countGreen <= rangoBlanco.gMax &&
           countBlue  >= rangoBlanco.bMin && countBlue  <= rangoBlanco.bMax) {
    return "INICIO_BLANCO";
  }
  else {
    return "NINGUNO";
  }
}

void esperarTecla() {
  while (Serial.available() > 0) Serial.read();
  while (Serial.available() == 0) {
    delay(10);
  }
  while (Serial.available() > 0) Serial.read();
}

void calibrarSensorColor() {
  Serial.println(F("--- ASISTENTE DE CALIBRACIÓN DE COLORES ---"));

  Serial.println(F("1. Coloque el objeto ROJO frente al sensor y pulse ENTER..."));
  esperarTecla();
  digitalWrite(s2, LOW); digitalWrite(s3, LOW); int rRojo = pulseIn(out, LOW); delay(20);
  digitalWrite(s2, LOW); digitalWrite(s3, HIGH); int bRojo = pulseIn(out, LOW); delay(20);
  digitalWrite(s2, HIGH); digitalWrite(s3, HIGH); int gRojo = pulseIn(out, LOW); delay(20);
  
  rangoRojo.rMin = rRojo - 20; rangoRojo.rMax = rRojo + 20;
  rangoRojo.gMin = gRojo - 20; rangoRojo.gMax = gRojo + 20;
  rangoRojo.bMin = bRojo - 20; rangoRojo.bMax = bRojo + 20;
  Serial.println(F("-> ¡Rojo calibrado!"));

  Serial.println(F("2. Coloque el objeto NEGRO frente al sensor y pulse ENTER..."));
  esperarTecla();
  digitalWrite(s2, LOW); digitalWrite(s3, LOW); int rNegro = pulseIn(out, LOW); delay(20);
  digitalWrite(s2, LOW); digitalWrite(s3, HIGH); int bNegro = pulseIn(out, LOW); delay(20);
  digitalWrite(s2, HIGH); digitalWrite(s3, HIGH); int gNegro = pulseIn(out, LOW); delay(20);
  
  rangoNegro.rMin = rNegro - 20; rangoNegro.rMax = rNegro + 20;
  rangoNegro.gMin = gNegro - 20; rangoNegro.gMax = gNegro + 20;
  rangoNegro.bMin = bNegro - 20; rangoNegro.bMax = bNegro + 20;
  Serial.println(F("-> ¡Negro calibrado!"));

  Serial.println(F("3. Coloque el objeto BLANCO frente al sensor y pulse ENTER..."));
  esperarTecla();
  digitalWrite(s2, LOW); digitalWrite(s3, LOW); int rBlanco = pulseIn(out, LOW); delay(20);
  digitalWrite(s2, LOW); digitalWrite(s3, HIGH); int bBlanco = pulseIn(out, LOW); delay(20);
  digitalWrite(s2, HIGH); digitalWrite(s3, HIGH); int gBlanco = pulseIn(out, LOW); delay(20);
  
  rangoBlanco.rMin = rBlanco - 20; rangoBlanco.rMax = rBlanco + 20;
  rangoBlanco.gMin = gBlanco - 20; rangoBlanco.gMax = gBlanco + 20;
  rangoBlanco.bMin = bBlanco - 20; rangoBlanco.bMax = bBlanco + 20;
  Serial.println(F("-> ¡Blanco calibrado!\n--- CALIBRACIÓN FINALIZADA ---\n"));
}

float b2a(float b){ return b / 180.0 * PI - HALF_PI; }
float a2b(float a) { return (a + HALF_PI) * 180 / PI; }