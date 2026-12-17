#include <Arduino.h>

// ============================================================================
// 1. PINOS (ARDUINO UNO R3 + TB6612FNG)
// ============================================================================
const uint8_t PIN_TRIG = 6,  PIN_ECHO = A3;               // HC-SR04
const uint8_t PIN_IV   = A0;                              // Sensor IV (A0)
const uint8_t PIN_STBY = 2;                               // STBY do TB6612FNG (D2)
const uint8_t PIN_IN1  = 7,  PIN_IN2  = 8,  PIN_ENA = 9;  // AIN1, AIN2, PWMA (Dir)
const uint8_t PIN_IN3  = 11, PIN_IN4  = 12, PIN_ENB = 10; // BIN1, BIN2, PWMB (Esq)
const uint8_t PIN_LED  = LED_BUILTIN;                     // LED D13

// ============================================================================
// 2. CALIBRACAO (N20 12V + BATERIA 3S 12,6V + LM2596 NO VIN)
// ============================================================================
const bool DEBUG_SERIAL       = false; // true apenas nos testes via USB
const bool INVERTER_MOTOR_DIR = true;
const bool INVERTER_MOTOR_ESQ = true;

// Cronometre do ligar ate a roda mexer (ajuste mantendo tempo REAL > 5,05s)
const unsigned long TEMPO_ESPERA_MS = 5050;

// Sensor IV (Vermelho=18 | Branco=19 | Preto=38)
const int     LIMIAR_BORDA_PRETA     = 29;
const bool    PRETO_MAIOR_QUE_BRANCO = true;
const uint8_t CONFIRMACOES_BORDA     = 2; // ~0,7 ms total (sem trava de 1 ms)

// Ultrassonico (ignora parede de acrilico a 21 cm da borda)
const int DIST_MIN_CM    = 2;  // Filtra ruido 0-1 cm
const int DIST_TRAVA_CM  = 5;  // <= 5 cm trava no maximo ate ver a linha preta
const int DIST_LIMITE_CM = 21; // Ataca apenas se for < 21 cm (2 a 20 cm)

// Velocidades (0 a 255)
const int VEL_ATAQUE_MIN = 180; // Velocidade inicial a 20 cm
const int VEL_ATAQUE_MAX = 255; // Potencia maxima ao chegar em 5 cm (baixe p/ 225 se derrapar)
const int VEL_BUSCA      = 215; // Giro 360 rapido
const int VEL_RE_BORDA   = 255; // Re maxima para puxar o robo de volta p/ pista
const int VEL_GIRO_180   = 255; // Giro de 180 graus p/ apontar ao centro

// Tempos de evasao calibrados para 12,6V
const unsigned long TEMPO_FREIO_BORDA_MS = 15;   // Freio curto (protege o driver sem deslizar)
const unsigned long TEMPO_RE_BORDA_MS    = 260;  // Recuo firme (~8-12 cm); ajuste de 40 em 40 ms
const unsigned long TEMPO_GIRO_180_MS    = 420;  // 180 graus (ajuste de 30 em 30 ms na pista)
const unsigned long TEMPO_DEADTIME_MS    = 15;   // Protege o TB6612FNG na inversao
const unsigned long TEMPO_MEMORIA_ALVO   = 200;  // Mantem ataque se perder 1-2 ecos
const unsigned long TEMPO_GIRO_DESENGATE = 150;
const unsigned long LIMITE_EMPURRE_MS    = 3800; // Desengata antes dos 5s (ataque normal)

// ============================================================================
// 3. ESTADOS E VARIAVEIS
// ============================================================================
enum EstadoRobo {
  ESPERA_5S,
  BUSCA,
  ATAQUE,
  ATAQUE_TRAVADO,
  EVASAO_FREIO,
  EVASAO_RE_BORDA,
  EVASAO_GIRO_180,
  DESENGATE_RE,
  DESENGATE_GIRO
};

EstadoRobo estadoAtual = ESPERA_5S;
unsigned long tInicioEstado = 0, tSonar = 0, tAvistou = 0, tDebug = 0;
unsigned long deadEsq = 0, deadDir = 0;

int     distCm             = 999;
int     ultimaDistValidaCm = DIST_LIMITE_CM - 1;
int     leituraIV          = 0;
int     atualEsq           = 0, atualDir = 0;
uint8_t contBorda          = 0;
bool    giroDireita        = true;

// ============================================================================
// 4. CONTROLE DOS MOTORES (DIRETO + FREIO ATIVO + DEADTIME)
// ============================================================================
void aplicarHardware(uint8_t pA, uint8_t pB, uint8_t pPwm, int vel, bool inv) {
  if (inv) vel = -vel;
  vel = constrain(vel, -255, 255);
  if (vel > 0) {
    digitalWrite(pA, HIGH); digitalWrite(pB, LOW);
    if (vel >= 255) digitalWrite(pPwm, HIGH); else analogWrite(pPwm, vel);
  } else if (vel < 0) {
    digitalWrite(pA, LOW);  digitalWrite(pB, HIGH);
    if (vel <= -255) digitalWrite(pPwm, HIGH); else analogWrite(pPwm, -vel);
  } else {
    digitalWrite(pA, LOW);  digitalWrite(pB, LOW);  digitalWrite(pPwm, LOW);
  }
}

int filtrarInversao(int atual, int alvo, unsigned long agora, unsigned long &fimDead) {
  if ((atual > 0 && alvo < 0) || (atual < 0 && alvo > 0)) {
    fimDead = agora + TEMPO_DEADTIME_MS;
    return 0;
  }
  if (agora < fimDead) return 0;
  return alvo;
}

void moverMotores(int esq, int dir, unsigned long agora) {
  atualEsq = filtrarInversao(atualEsq, constrain(esq, -255, 255), agora, deadEsq);
  atualDir = filtrarInversao(atualDir, constrain(dir, -255, 255), agora, deadDir);
  aplicarHardware(PIN_IN1, PIN_IN2, PIN_ENA, atualDir, INVERTER_MOTOR_DIR);
  aplicarHardware(PIN_IN3, PIN_IN4, PIN_ENB, atualEsq, INVERTER_MOTOR_ESQ);
}

// Curto-freio nativo do TB6612FNG (trava o eixo antes de engatar a re)
void freiarMotores() {
  atualEsq = atualDir = 0;
  deadEsq  = deadDir  = 0;
  digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, HIGH); digitalWrite(PIN_ENA, HIGH);
  digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, HIGH); digitalWrite(PIN_ENB, HIGH);
}

void pararMotores() {
  atualEsq = atualDir = 0;
  deadEsq  = deadDir  = 0;
  aplicarHardware(PIN_IN1, PIN_IN2, PIN_ENA, 0, false);
  aplicarHardware(PIN_IN3, PIN_IN4, PIN_ENB, 0, false);
}

// ============================================================================
// 5. SENSORES E CALCULO DE VELOCIDADE PROGRESSIVA
// ============================================================================
int lerDistanciaCm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 2000); // Timeout ~34 cm
  return (dur == 0) ? 999 : (int)(dur * 0.0343 / 2.0);
}

int mediana3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

int lerIVFiltrado() {
  int a = analogRead(PIN_IV);
  int b = analogRead(PIN_IV);
  int c = analogRead(PIN_IV);
  return mediana3(a, b, c);
}

// Leitura continua sem espera: reage a linha preta em ~0,7 ms
bool verificarBorda() {
  leituraIV = lerIVFiltrado();
  bool naLinha = PRETO_MAIOR_QUE_BRANCO
                   ? (leituraIV >= LIMIAR_BORDA_PRETA)
                   : (leituraIV <= LIMIAR_BORDA_PRETA);
  if (naLinha) {
    if (contBorda < CONFIRMACOES_BORDA) contBorda++;
  } else {
    contBorda = 0;
  }
  return (contBorda >= CONFIRMACOES_BORDA);
}

bool alvoPerto()     { return (distCm >= DIST_MIN_CM && distCm <= DIST_TRAVA_CM); }
bool alvoNoAlcance() { return (distCm >= DIST_MIN_CM && distCm < DIST_LIMITE_CM); }

int calcularVelAtaque() {
  int d = constrain(ultimaDistValidaCm, DIST_TRAVA_CM, DIST_LIMITE_CM - 1);
  return map(d, DIST_LIMITE_CM - 1, DIST_TRAVA_CM, VEL_ATAQUE_MIN, VEL_ATAQUE_MAX);
}

bool emEvasao() {
  return (estadoAtual == EVASAO_FREIO ||
          estadoAtual == EVASAO_RE_BORDA ||
          estadoAtual == EVASAO_GIRO_180);
}

void mudarEstado(EstadoRobo novo) {
  estadoAtual = novo;
  tInicioEstado = millis();
}

// ============================================================================
// 6. SETUP E LOOP PRINCIPAL
// ============================================================================
void setup() {
  if (DEBUG_SERIAL) Serial.begin(9600);
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW); // Driver travado no boot
  pinMode(PIN_IN1, OUTPUT);  pinMode(PIN_IN2, OUTPUT); pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);  pinMode(PIN_IN4, OUTPUT); pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pararMotores();
  tInicioEstado = millis();
}

void loop() {
  unsigned long agora = millis();

  // Pausa o ultrassonico durante ATAQUE_TRAVADO e EVASAO para nao atrasar o IV
  bool sonarAtivo = (estadoAtual != ATAQUE_TRAVADO && !emEvasao());
  if (sonarAtivo && (agora - tSonar >= 15)) {
    tSonar = agora;
    distCm = lerDistanciaCm();
    if (alvoNoAlcance()) {
      tAvistou = agora;
      ultimaDistValidaCm = distCm;
    }
  }

  // Espera obrigatoria de 5 segundos
  if (estadoAtual == ESPERA_5S) {
    digitalWrite(PIN_STBY, LOW);
    pararMotores();
    digitalWrite(PIN_LED, (agora / 250) % 2);
    if (agora >= TEMPO_ESPERA_MS) {
      digitalWrite(PIN_STBY, HIGH); // Libera o TB6612FNG
      digitalWrite(PIN_LED, HIGH);
      contBorda = 0;
      if (alvoPerto())          mudarEstado(ATAQUE_TRAVADO);
      else if (alvoNoAlcance()) { tAvistou = agora; mudarEstado(ATAQUE); }
      else                      mudarEstado(BUSCA);
    }
    return;
  }

  // Prioridade maxima: detectou linha preta -> freio curto -> re longa -> giro 180
  if (!emEvasao() && verificarBorda()) {
    contBorda = 0;
    distCm = 999;
    giroDireita = !giroDireita;
    freiarMotores();
    mudarEstado(EVASAO_FREIO);
  }

  // Maquina de estados
  switch (estadoAtual) {
    case BUSCA:
      if (alvoPerto())     { mudarEstado(ATAQUE_TRAVADO); break; }
      if (alvoNoAlcance()) { tAvistou = agora; mudarEstado(ATAQUE); break; }
      moverMotores(giroDireita ? VEL_BUSCA : -VEL_BUSCA, giroDireita ? -VEL_BUSCA : VEL_BUSCA, agora);
      break;

    case ATAQUE: {
      if (alvoPerto())                                { mudarEstado(ATAQUE_TRAVADO); break; }
      if (agora - tAvistou > TEMPO_MEMORIA_ALVO)      { mudarEstado(BUSCA); break; }
      if (agora - tInicioEstado >= LIMITE_EMPURRE_MS) { mudarEstado(DESENGATE_RE); break; }
      int velProg = calcularVelAtaque();
      moverMotores(velProg, velProg, agora);
      break;
    }

    case ATAQUE_TRAVADO:
      moverMotores(VEL_ATAQUE_MAX, VEL_ATAQUE_MAX, agora);
      break;

    case EVASAO_FREIO:
      freiarMotores();
      if (agora - tInicioEstado >= TEMPO_FREIO_BORDA_MS) mudarEstado(EVASAO_RE_BORDA);
      break;

    case EVASAO_RE_BORDA:
      moverMotores(-VEL_RE_BORDA, -VEL_RE_BORDA, agora);
      if (agora - tInicioEstado >= TEMPO_RE_BORDA_MS) mudarEstado(EVASAO_GIRO_180);
      break;

    case EVASAO_GIRO_180:
      moverMotores(giroDireita ? VEL_GIRO_180 : -VEL_GIRO_180, giroDireita ? -VEL_GIRO_180 : VEL_GIRO_180, agora);
      if (agora - tInicioEstado >= TEMPO_GIRO_180_MS) {
        contBorda = 0;
        distCm = lerDistanciaCm();
        tSonar = millis();
        if (alvoPerto())          mudarEstado(ATAQUE_TRAVADO);
        else if (alvoNoAlcance()) { tAvistou = tSonar; ultimaDistValidaCm = distCm; mudarEstado(ATAQUE); }
        else                      mudarEstado(BUSCA);
      }
      break;

    case DESENGATE_RE:
      moverMotores(-VEL_RE_BORDA, -VEL_RE_BORDA, agora);
      if (agora - tInicioEstado >= 180) { giroDireita = !giroDireita; mudarEstado(DESENGATE_GIRO); }
      break;

    case DESENGATE_GIRO:
      moverMotores(giroDireita ? VEL_GIRO_180 : -VEL_GIRO_180, giroDireita ? -VEL_GIRO_180 : VEL_GIRO_180, agora);
      if (agora - tInicioEstado >= TEMPO_GIRO_DESENGATE) mudarEstado(BUSCA);
      break;
  }

  if (DEBUG_SERIAL && agora - tDebug >= 250) {
    tDebug = agora;
    Serial.print("IV:"); Serial.print(leituraIV);
    Serial.print(" Dist:"); Serial.print(distCm);
    Serial.print(" Est:"); Serial.println(estadoAtual);
  }
}
// === FIM DO CODIGO ===