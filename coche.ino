#include <Adafruit_NeoPixel.h>
#include <avr/power.h>
#include <Servo_megaTinyCore.h>

#define CNY4 1
#define CNY3 2
#define CNY2 3
#define CNY1 4
#define BUZZER 5
#define LED 8
#define BPWM 9
#define AIN_ 10
#define BIN_ 11
#define ECHO 12
#define TRIG 13
#define IO 14
#define STBY 15
#define APWM 16

#define referencia_negro 800
#define referencia_blanco 300

#define USAR_LINEA 1
#define DEBUG 1

#define ANGULO_MIN 0
#define ANGULO_MAX 180
#define ANGULO_FRENTE 90
#define PASO_ANGULO 15
#define NUM_MEDIDAS ((ANGULO_MAX - ANGULO_MIN) / PASO_ANGULO + 1)
#define TIEMPO_SERVO_MS 50
#define DIST_MAX 200

#define MS_POR_GRADO 3
#define SIGNO_GIRO 1

#define NUMPIXELS 1
Adafruit_NeoPixel pixels(NUMPIXELS, LED, NEO_GRB + NEO_KHZ800);

Servo servoUS;

char nuevaOrden = 'I';

#define negro 0
#define blanco 1
#define sin_superficie 2

#define EVADIR_DELANTE 1
#define EVADIR_ATRAS   2

int velocidadActual;
int distanciaActual;

int velocidadBase = 180;
int distanciaBase = 15;

int velocidadAumentada = 255;
int distanciaAumentada = 50;

int distancias[NUM_MEDIDAS];

void setup() {
  Serial.begin(9600);

  pixels.begin();
  pixels.clear();
  pixels.show();

  pinMode(APWM, OUTPUT);
  pinMode(AIN_, OUTPUT);
  pinMode(BIN_, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  digitalWrite(STBY, LOW);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  pinMode(CNY4, INPUT);
  pinMode(CNY3, INPUT);
  pinMode(CNY2, INPUT);
  pinMode(CNY1, INPUT);

  servoUS.attach(IO);
  servoUS.write(ANGULO_FRENTE);
  delay(500);

  velocidadActual = velocidadBase;
  distanciaActual = distanciaBase;

  digitalWrite(STBY, HIGH);
}

void loop() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    c = toupper(c);

    if (c == 'R' || c == 'B' || c == 'N') {
      nuevaOrden = c;

      if (nuevaOrden == 'R') {
        pixels.setPixelColor(0, pixels.Color(255, 0, 0));
        pixels.show();
        velocidadActual = velocidadAumentada;
      }
      else if (nuevaOrden == 'B') {
        pixels.setPixelColor(0, pixels.Color(255, 255, 255));
        pixels.show();
      }
      else if (nuevaOrden == 'N') {
        pixels.setPixelColor(0, pixels.Color(0, 0, 0));
        pixels.show();
        distanciaActual = distanciaAumentada;
      }
    }
    while (Serial.available() > 0) Serial.read();
  }

  if (nuevaOrden == 'I') {
    velocidadActual = velocidadBase;
    distanciaActual = distanciaBase;
  }

  merodear();
}

void motores(int velA, int velB) {
  if (velA >= 0) {
    digitalWrite(AIN_, HIGH);
    analogWrite(APWM, velA);
  } else {
    digitalWrite(AIN_, LOW);
    analogWrite(APWM, abs(velA));
  }

  if (velB >= 0) {
    digitalWrite(BIN_, HIGH);
    analogWrite(BPWM, velB);
  } else {
    digitalWrite(BIN_, LOW);
    analogWrite(BPWM, abs(velB));
  }
}

short lectura_sensor(unsigned int sensor) {
  int valor_leido = analogRead(sensor);
  if (valor_leido <= referencia_blanco) return blanco;
  if (valor_leido >= referencia_negro) return negro;
  return sin_superficie;
}

int obtenerDistancia() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long tiempo = pulseIn(ECHO, HIGH, 12000UL);
  if (tiempo == 0) return DIST_MAX;

  int distancia = tiempo / 58;
  if (distancia > DIST_MAX) distancia = DIST_MAX;
  return distancia;
}

void barrido() {
  motores(0, 0);

  servoUS.write(ANGULO_MIN);
  delay(300);

#if DEBUG
  Serial.println(F("--- BARRIDO (angulo: distancia cm) ---"));
#endif

  for (int i = 0; i < NUM_MEDIDAS; i++) {
    int angulo = ANGULO_MIN + i * PASO_ANGULO;
    servoUS.write(angulo);
    delay(TIEMPO_SERVO_MS);
    distancias[i] = obtenerDistancia();

#if DEBUG
    Serial.print(angulo);
    Serial.print(F(": "));
    Serial.println(distancias[i]);
#endif
  }

  servoUS.write(ANGULO_FRENTE);
  delay(250);
}

int anguloMasLibre() {
  int mejorAngulo = ANGULO_FRENTE;
  int mejorDistancia = -1;

  for (int i = 0; i < NUM_MEDIDAS; i++) {
    int angulo = ANGULO_MIN + i * PASO_ANGULO;
    int d = distancias[i];
    if (d > mejorDistancia ||
        (d == mejorDistancia && abs(angulo - ANGULO_FRENTE) < abs(mejorAngulo - ANGULO_FRENTE))) {
      mejorDistancia = d;
      mejorAngulo = angulo;
    }
  }
  return mejorAngulo;
}

void girar(int grados) {
  int g = grados * SIGNO_GIRO;
  int tiempo = abs(grados) * MS_POR_GRADO;

  if (g >= 0) motores(velocidadBase, -velocidadBase);
  else        motores(-velocidadBase, velocidadBase);

  delay(tiempo);
  motores(0, 0);
}

void evadirLinea(int tipoPosicion) {
  if (tipoPosicion == EVADIR_DELANTE) {
    motores(-velocidadBase, -velocidadBase);
    delay(400);
    motores(velocidadBase, -velocidadBase);
    delay(600);
  }
  else if (tipoPosicion == EVADIR_ATRAS) {
    motores(velocidadBase, velocidadBase);
    delay(500);
  }
}

void merodear() {
#if USAR_LINEA
  if (lectura_sensor(CNY1) == blanco || lectura_sensor(CNY4) == blanco) { evadirLinea(EVADIR_DELANTE); delay(500); return; }
  if (lectura_sensor(CNY2) == blanco || lectura_sensor(CNY3) == blanco) { evadirLinea(EVADIR_ATRAS);   delay(500); return; }
#endif

  int dFrente = obtenerDistancia();
  if (dFrente > distanciaActual) {
    motores(velocidadActual, velocidadActual);
    return;
  }

  barrido();
  int angulo = anguloMasLibre();
  int dMejor = distancias[(angulo - ANGULO_MIN) / PASO_ANGULO];

#if DEBUG
  Serial.print(F("Mejor angulo: "));
  Serial.print(angulo);
  Serial.print(F(" ("));
  Serial.print(dMejor);
  Serial.println(F(" cm)"));
#endif

  if (dMejor < distanciaActual) {
    girar(180);
  } else {
    girar(angulo - ANGULO_FRENTE);
  }
}
