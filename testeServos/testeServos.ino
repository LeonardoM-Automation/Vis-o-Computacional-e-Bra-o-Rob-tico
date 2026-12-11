#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Teste de servos via monitor serial (115200, terminador "Nova linha").
//
// Comandos:
//   a <canal> <angulo>        move suave para o angulo (0..180)
//   p <canal> <pulso>         envia pulso bruto (ticks) -> serve p/ achar limites
//   lim <canal> <min> <max>   define pulsoMin/pulsoMax daquele canal (ticks)
//   todos <angulo>            move todos os canais (0..5) para o angulo, um por vez
//   off <canal>               solta o servo (sem torque)
//   pos                       mostra angulos e limites atuais
//   ajuda                     mostra esta lista

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const uint8_t N = 6;                 // canais 0..5 do PCA9685
int pulsoMin[N] = {150, 150, 150, 150, 150, 150};
int pulsoMax[N] = {600, 600, 600, 600, 600, 600};
float atual[N];                      // angulo atual (graus); -1 = desconhecido

const int PULSO_ABS_MIN = 100;       // protecao: nunca passa disso
const int PULSO_ABS_MAX = 650;
const float PASSO_GRAUS = 1.0f;      // 1 grau a cada ATRASO_MS ~ 66 graus/s
const int ATRASO_MS = 15;

bool canalOk(int c) { return c >= 0 && c < N; }

int angParaPulso(uint8_t c, float ang) {
  ang = constrain(ang, 0.0f, 180.0f);
  return pulsoMin[c] + (int)((pulsoMax[c] - pulsoMin[c]) * ang / 180.0f);
}

void moveSuave(uint8_t c, float alvo) {
  alvo = constrain(alvo, 0.0f, 180.0f);
  if (atual[c] < 0) {                // posicao desconhecida: nao da pra suavizar
    atual[c] = alvo;
    pwm.setPWM(c, 0, angParaPulso(c, alvo));
    return;
  }
  while (fabsf(alvo - atual[c]) > PASSO_GRAUS) {
    atual[c] += (alvo > atual[c]) ? PASSO_GRAUS : -PASSO_GRAUS;
    pwm.setPWM(c, 0, angParaPulso(c, atual[c]));
    delay(ATRASO_MS);
  }
  atual[c] = alvo;
  pwm.setPWM(c, 0, angParaPulso(c, alvo));
}

void ajuda() {
  Serial.println("a <canal> <angulo>       | p <canal> <pulso>");
  Serial.println("lim <canal> <min> <max>  | todos <angulo>");
  Serial.println("off <canal>              | pos | ajuda");
}

void mostraPos() {
  for (uint8_t c = 0; c < N; c++) {
    Serial.printf("canal %u: ", c);
    if (atual[c] < 0) Serial.print("angulo ?");
    else Serial.printf("angulo %.0f", atual[c]);
    Serial.printf("  limites %d..%d\n", pulsoMin[c], pulsoMax[c]);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(10);
  for (uint8_t c = 0; c < N; c++) atual[c] = -1;
  Serial.println("Teste de servos. ATENCAO: o 1o comando de cada canal vai direto ao alvo.");
  Serial.println("Comece por um angulo proximo de onde o servo ja esta (ex.: 90).");
  ajuda();
}

void loop() {
  if (!Serial.available()) return;
  String linha = Serial.readStringUntil('\n');
  linha.trim();
  if (linha.length() == 0) return;
  const char* s = linha.c_str();

  char cmd[8] = {0};
  sscanf(s, "%7s", cmd);
  int c, mn, mx;
  float v;

  if (!strcmp(cmd, "a") && sscanf(s, "%*s %d %f", &c, &v) == 2 && canalOk(c)) {
    moveSuave(c, v);
    Serial.printf("canal %d -> %.0f graus (pulso %d)\n", c, atual[c], angParaPulso(c, atual[c]));

  } else if (!strcmp(cmd, "p") && sscanf(s, "%*s %d %f", &c, &v) == 2 && canalOk(c)) {
    int pulso = constrain((int)v, PULSO_ABS_MIN, PULSO_ABS_MAX);
    pwm.setPWM(c, 0, pulso);
    atual[c] = -1;                   // nao sabemos mais o angulo
    Serial.printf("canal %d -> pulso %d\n", c, pulso);

  } else if (!strcmp(cmd, "lim") && sscanf(s, "%*s %d %d %d", &c, &mn, &mx) == 3 && canalOk(c)) {
    mn = constrain(mn, PULSO_ABS_MIN, PULSO_ABS_MAX);
    mx = constrain(mx, PULSO_ABS_MIN, PULSO_ABS_MAX);
    if (mn >= mx) { Serial.println("min deve ser menor que max"); return; }
    pulsoMin[c] = mn;
    pulsoMax[c] = mx;
    atual[c] = -1;
    Serial.printf("canal %d: limites %d..%d\n", c, mn, mx);

  } else if (!strcmp(cmd, "todos") && sscanf(s, "%*s %f", &v) == 1) {
    for (uint8_t i = 0; i < N; i++) moveSuave(i, v);
    Serial.printf("todos -> %.0f graus\n", v);

  } else if (!strcmp(cmd, "off") && sscanf(s, "%*s %d", &c) == 1 && canalOk(c)) {
    pwm.setPWM(c, 0, 0);
    atual[c] = -1;
    Serial.printf("canal %d solto\n", c);

  } else if (!strcmp(cmd, "pos")) {
    mostraPos();

  } else {
    Serial.println("Comando invalido.");
    ajuda();
  }
}