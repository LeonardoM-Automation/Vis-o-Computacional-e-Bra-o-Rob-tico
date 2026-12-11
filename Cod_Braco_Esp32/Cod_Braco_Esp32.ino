#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
/*
struct Junta{
  int id;
  float Teta; 
}
Junta Juntas[6];
for(i=0;i<6;i++)
{
  Juntas[i].id = i;
  Juntas[i].Teta = 0;
}
*/
int CANAL=0;
const int JUNTA_1 = 0;
const int JUNTA_2 = 1;
const int JUNTA_3 = 2;
const int JUNTA_4 = 3;
const int JUNTA_5 = 4;
//const int JUNTA_6 = 5;
//Coordenadas desejadas
//Pos_Desejada[3];
float X;
float Y;
float Z;
//Coordenadas do punho
//Pos_Punho[3];
float Xc;
float Yc;
float Zc;
//CordenadasDiretas
/*
float Xd;
float Yd;
float Zd;
*/
//Angulos das juntas
float Teta1;
float Teta2;
float Teta3;
float Teta4;
float Teta5;
float Teta6;
//variaveis auxiliares
unsigned long tempoAtual;
unsigned long tempoAnterior;
unsigned long intervalo = 200;
float D1;
float D2;
float Kc;
float Lc;
const int PULSO_MIN = 102;  // Equivalente a ~500 µs (0 graus)
const int PULSO_MAX = 512;  // Equivalente a ~2500 µs (180 graus)
int pulsoAnterior[5];
int i;
int j;
int k;
//const float PI = 3.1416
//Matrizes;
float R30[3][3];//transposta de R03
float R06[3][3];
float R36[3][3];
//dimensões construtivas em (mm)
/*
const float d1 = 9.75f;
const float a2 = 12.00f;
const float a3 = 12.00f;
const float d6 = 8.75f;
*/
const float d1 = 100.0f;
const float a2 = 120.0f;
const float a3 = 240.0f;
//const float d6 = 5.0f;

//função que calcula a posição do centro do punho, dada uma posição desejada______________________________________________________________________________________________________________________________________________________________________________________________
inline void PunhoPos()
{
  Xc = X; //- R06[0][2]*d6;
  Yc = Y; //- R06[1][2]*d6;
  Zc = Z; //- R06[2][2]*d6;
}
//função que calcula o Kc que será usado em outras equações______________________________________________________________________________________________________________________________________________________________________________________________
inline void Calcular_Kc()
{
  Kc = sqrt(sq(Xc)+sq(Yc));
}


//função que calcula o Lc que será usado em outras equações______________________________________________________________________________________________________________________________________________________________________________________________
inline void Calcular_Lc()
{
  Lc = sqrt(sq(Kc)+sq(Zc-d1));
  if (Lc < 0.0001f) Lc = 0.0001f;
}


//função que calcula os Ds que serão usados em outras equações______________________________________________________________________________________________________________________________________________________________________________________________
inline void Calcular_Ds()
{
  D1 = (sq(Lc) - sq(a2) - sq(a3))/(2*a2*a3);
  D2 = (sq(a2) + sq(Lc) - sq(a3))/(2*a2*Lc);
  D1 = constrain(D1,-1.0f,1.0f);
  D2 = constrain(D2,-1.0f,1.0f);
}


//função que calcula a transposta de R03______________________________________________________________________________________________________________________________________________________________________________________________
/*
inline void Calcular_R30()
{
  float s1 = sin(Teta1);
  float s2 = sin(Teta2);
  float s3 = sin(Teta3);
  float c1 = cos(Teta1);
  float c2 = cos(Teta2);
  float c3 = cos(Teta3);

  R30[0][0] = c1*c2*c3 - s2*s3*c1;
  R30[1][0] = -s3*c1*c2 - s2*c1*c3;
  R30[2][0] = s1;
  R30[0][1] = s1*c2*c3 - s1*s2*s3;
  R30[1][1] = -s1*s3*c2 - s1*s2*c3;
  R30[2][1] = -c1;
  R30[0][2] = s2*c3 + s3*c2;
  R30[1][2] = -s2*s3 + c2*c3;
  R30[2][2] = 0.0f;
  Xd = a3*c1*c2*c3 - a3*s1*s3*c2 +a2*c1*c2;
  Yd = a3*s1*c2*c3 - a3*s1*s2*s3 - a2*s1*c2;
  Zd = a3*s2*c3 + a3*s3*c2 + a2*c2 + d1;
}
*/

//leva o bloco até o destino______________________________________________________________________________________________________________________________________________________________________________________________

inline void levarBloco()
{
  //implementar função pra levar bloco
}




//função que calcula R36 que será usada para achar os Tetas 4 5 e 6______________________________________________________________________________________________________________________________________________________________________________________________
/*
inline void Calcular_R36()
{
  for(i = 0; i<3; i++)
  {
    for(j = 0; j<3; j++)
    {
      R36[i][j] = 0;
      for(k = 0; k<3; k++)
      {
        R36[i][j] += R30[i][k]*R06[k][j];
        
      }
    }
  }
}
*/
//função que calcula toddos os angulos Tetas_______________________________________________________________________________________________
inline void Angulos()
{
  PunhoPos();
  Calcular_Kc();
  Calcular_Lc();
  Calcular_Ds();
  Teta1 = atan2(Yc,Xc);
  Teta3 = atan2(sqrt(1-sq(D1)),D1);
  Teta2 = (atan2(Zc-d1,Kc) + atan2(sqrt(1-sq(D2)),D2)); 
  /*
  Calcular_R30();
  Calcular_R36();
  float r22 = constrain(R36[2][2], -1.0f, 1.0f);
  Teta4 = atan2(R36[0][2],R36[1][2]);
  Teta5 = atan2(r22,sqrt(1-sq(r22)));
  Teta6 = atan2(-R36[2][0],R36[2][1]);
  */
}


inline void lerPosDesejada()
{
  if (Serial.available() > 0) 
  {
    // Ignora cliques acidentais apenas no Enter (\r ou \n)
    char primeiroChar = Serial.peek();
    if (primeiroChar == '\r' || primeiroChar == '\n') 
    {
      Serial.read();
      return;
    }
    // Extrai os 3 valores numéricos
    X = Serial.parseFloat();
    Y = Serial.parseFloat();
    Z = Serial.parseFloat();
    // Limpa o restante da linha (\r e \n) para a próxima digitação
    while (Serial.available() > 0) 
    {
    Serial.read();
    }
  }
}

void moverServoParaAngulo(uint8_t canal, float angulo) 
{
  
  angulo = constrain(angulo, 0.0, 180.0);
  
  // Converte o ângulo decimal para ticks (0 a 4095)
  int pulso = (int)((angulo / 180.0) * (PULSO_MAX - PULSO_MIN) + PULSO_MIN);
  
  pwm.setPWM(canal, 0, pulso);
  pulsoAnterior[canal] = pulso;  
}

inline void moverRobo()
{
    moverServoParaAngulo(JUNTA_1, Teta1); 
    moverServoParaAngulo(JUNTA_2, Teta2);    
    moverServoParaAngulo(JUNTA_3, Teta3);
    moverServoParaAngulo(JUNTA_4, Teta4);
    moverServoParaAngulo(JUNTA_5, Teta5);
    //moverServoParaAngulo(JUNTA_6, 0);
}

//converte os angulos para graus para serem mostrados no serial e serem usados na função mover(talvez remover depois para diminuir processamento)
inline void converterAngulos()
{
  Teta1 = (Teta1*180/PI);
  Teta2 = (Teta2*180/PI);
  Teta3 = (Teta3*180/PI);
  Teta4 = 0;
  Teta5 = 0;
  //Teta6 = Teta6*180/PI;
}


void setup()
{

  X = 250.0f;
  Y = 0.0f;
  Z = 100.0f;
  for(i=0;i<5;i++)
  {
    pulsoAnterior[i] = PULSO_MIN;
  }
/*
  for(i = 0; i<3; i++)
  {
    for( j= 0; j<3; j++)
    {
      R06[i][j] = 0.0f;
      if(i==j)
      {
        R06[i][j] = 1.0f;
      }
    }
  }
  R06[0][2] = 1.0f;
  R06[1][2] = 0.0f;
  R06[2][2] = 0.0f;
*/
  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setPWMFreq(50);        // 50 Hz para servos
  delay(1000);
  moverServoParaAngulo(JUNTA_1, 90.0f);
}

void loop()
{
  
  lerPosDesejada();
  Angulos();
  converterAngulos();
  moverRobo();
  tempoAtual = millis();
  if(tempoAtual-tempoAnterior>=intervalo)
  {
    tempoAnterior=tempoAtual;
    Serial.print(" X:");
    Serial.print(Xc);
    Serial.print(" Y:");
    Serial.print(Yc);
    Serial.print(" Z:");
    Serial.print(Zc);
    Serial.print(" Teta1:");
    Serial.print(Teta1);
    Serial.print(" Teta2:");
    Serial.print(Teta2);
    Serial.print(" Teta3:");
    Serial.print(Teta3);
    Serial.print(" Teta4:");
    Serial.print(Teta4);
    Serial.print(" Teta5:");
    Serial.print(Teta5);
    //Serial.print(" Teta6:");
    //Serial.print(Teta6);

    
    Serial.println();
    Serial.println();
    /*
    for(i=0;i<3;i++)
    {
      Serial.println();
      Serial.print("|");
      for(j=0;j<3;j++)
      {
        Serial.print(R30[j][i]);
        Serial.print("|");
      }
    }
    */
  }
}