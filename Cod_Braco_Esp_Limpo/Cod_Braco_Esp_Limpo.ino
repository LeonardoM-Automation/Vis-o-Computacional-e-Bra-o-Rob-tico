#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

//Guarda informações de cada junta
struct Junta
{
  int id;
  int pulsoDestino;
  int pulsoAnterior;
  float teta; 
};
Junta Juntas[5];



//variaveis auxiliares
unsigned long tempoAtual;
unsigned long tempoAnterior;
unsigned long intervalo;
float D1;
float D2;
float Kc;
float Lc;
int i;
int j;
int k;
bool PEGAR;
int LimitadorGarra;
char Cor;



//dimensões construtivas em (mm)
const float d1 = 150.0f;
const float a2 = 120.0f;
const float a3 = 120.0f;
const float garra = 120.0f;



//Coordenadas desejadas
float Pos_Desejada[3];
const float Pos_R[3] = {0.0f,a2+a3,d1};
const float Pos_G[3] = {a2+a3,0.0f,d1};
const float Pos_B[3] = {sqrt(sq(a2)+sq(a3)),sqrt(sq(a2)+sq(a3)),d1};



//Configurações
const int CANAL=0;
const int PULSO_MIN = 102;  // Equivalente a ~500 µs (0 graus)
const int PULSO_MAX = 512;  // Equivalente a ~2500 µs (180 graus)
const int Pino_Base = 1;
const int Pino_Ombro = 4;
const int Pino_Cotovelo = 7;
const int Pino_Pulso = 8;
const int Pino_Garra = 11;

























//função que calcula o Kc que será usado em outras equações______________________________________________________________________________________________________________________________________________________________________________________________
inline void Calcular_Kc()
{
  Kc = sqrt(sq(Pos_Desejada[0])+sq(Pos_Desejada[1]));
}




















//função que calcula o Lc que será usado em outras equações______________________________________________________________________________________________________________________________________________________________________________________________
inline void Calcular_Lc()
{
  Lc = sqrt(sq(Kc)+sq(Pos_Desejada[2]-d1));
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
























//leva o bloco até o destino______________________________________________________________________________________________________________________________________________________________________________________________

inline void Inicio()
{
  do
  { 
    for(i=1;i<3;i++)
    {
      if(Juntas[i].pulsoAnterior<307)
      {
        Juntas[i].pulsoAnterior++; 
      }else if(Juntas[i].pulsoAnterior>307)
      {
        Juntas[i].pulsoAnterior--;
      }
      pwm.setPWM(Juntas[i].id,0,Juntas[i].pulsoAnterior);
    }
  delay(15);
  }while( Juntas[1].pulsoAnterior!=307 || Juntas[2].pulsoAnterior!=307 );
}






//le a proxima posição para a qual o robo deve ir______________________________________________________________________________________________________________________________________________________________________________________________

void lerPosDesejada()
{
  if (PEGAR)
  {   
    if (!Serial.available()) return;
    //Inicio();
    LimitadorGarra = 2;

    String linha = Serial.readStringUntil('\n');
    linha.trim();
    if (linha.length() == 0) return;

    float x, y, z;
    char c;
    if (sscanf(linha.c_str(), "%f %f %f %c", &x, &y, &z, &c) == 4)
    {
      c = toupper(c);
      if (c == 'R' || c == 'G' || c == 'B')
      {
        Pos_Desejada[0] = x;
        Pos_Desejada[1] = y;
        Pos_Desejada[2] = z + garra;
        Cor = c;
        return;
      }
    }
    Serial.println("Comando invalido. Use: X Y Z COR (ex: 100 50 20 R)");
    return;   // mantém a posição anterior em vez de resetar
  }else
  {
    if(LimitadorGarra == 1)
    {
      Inicio();
    }
    
    if(Cor == 'R')
    {
      for(i=0;i<3;i++)
      {
        Pos_Desejada[i]=Pos_R[i];
      }
    }else if(Cor == 'G')
    {
      for(i=0;i<3;i++)
      {
        Pos_Desejada[i]=Pos_G[i];
      }
    }else if(Cor == 'B')
    {
      for(i=0;i<3;i++)
      {
        Pos_Desejada[i]=Pos_B[i];
      }
    }
    return;
  }
}






















//função que calcula toddos os angulos Tetas_______________________________________________________________________________________________
inline void Angulos()
{
  Calcular_Kc();
  Calcular_Lc();
  Calcular_Ds();
  
  Juntas[0].teta = atan2(Pos_Desejada[1],Pos_Desejada[0]);
  Juntas[1].teta = (atan2(Pos_Desejada[2]-d1,Kc) + atan2(sqrt(1-sq(D2)),D2));
  Juntas[2].teta = atan2(sqrt(1-sq(D1)),D1);
  Juntas[3].teta = PI/2 - atan2(Pos_Desejada[2]-d1,Kc);
  
  

  if(PEGAR)
  {
    Juntas[4].teta = 0.0f;
    PEGAR = false;
  }else
  {
    Juntas[4].teta = 0.785398f;
    PEGAR = true;
  }
 
}

















//converte os angulos para graus para serem mostrados no serial e serem usados na função mover(talvez remover depois para diminuir processamento)
/*inline void converterAngulos()
{
  for(i=0;i<4;i++)
  {
    Juntas[i].teta = (Juntas[i].teta*180/PI);
  }
}
*/



















inline void calcularPulso() 
{
  for(i=0;i<5;i++)
  {
    Juntas[i].teta = constrain(Juntas[i].teta, 0.0, PI);
    Juntas[i].pulsoDestino = (int)((Juntas[i].teta / PI) * (PULSO_MAX - PULSO_MIN) + PULSO_MIN);
  }
}















inline void moverRobo()
{

  do
  { 
    for(i=0;i<4;i++)
    {
      if(Juntas[i].pulsoAnterior<Juntas[i].pulsoDestino)
      {
        Juntas[i].pulsoAnterior++; 
      }else if(Juntas[i].pulsoAnterior>Juntas[i].pulsoDestino)
      {
        Juntas[i].pulsoAnterior--;
      }
      pwm.setPWM(Juntas[i].id,0,Juntas[i].pulsoAnterior);
    }
  delay(15);
  }while(Juntas[0].pulsoAnterior!=Juntas[0].pulsoDestino || Juntas[1].pulsoAnterior!=Juntas[1].pulsoDestino || Juntas[2].pulsoAnterior!=Juntas[2].pulsoDestino || Juntas[3].pulsoAnterior!=Juntas[3].pulsoDestino);

  if(LimitadorGarra>0)
  {
    do
    {
      if(Juntas[4].pulsoAnterior<Juntas[4].pulsoDestino)
      {
        Juntas[4].pulsoAnterior++; 
      }else if(Juntas[4].pulsoAnterior>Juntas[4].pulsoDestino)
      {
        Juntas[4].pulsoAnterior--;
      }
      pwm.setPWM(Juntas[4].id,0,Juntas[4].pulsoAnterior);
      delay(50);
    }while(Juntas[4].pulsoAnterior!=Juntas[4].pulsoDestino);
  }

}
















void setup()
{
  PEGAR = true;
  intervalo = 500;
  LimitadorGarra = 2;


  Pos_Desejada[0] = a3;
  Pos_Desejada[1] = 0.0f;
  Pos_Desejada[2] = d1+a2;


  for(i=0;i<4;i++)
  {
    Juntas[i].pulsoDestino = PULSO_MIN;
    Juntas[i].pulsoAnterior = PULSO_MIN;
    Juntas[i].teta = 0;
  }
  Juntas[1].pulsoAnterior = 307;
  Juntas[2]. pulsoAnterior = 307;


  Juntas[0].id = Pino_Base;
  Juntas[1].id = Pino_Ombro;
  Juntas[2].id = Pino_Cotovelo;
  Juntas[3].id = Pino_Pulso;
  Juntas[4].id = Pino_Garra;

  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setPWMFreq(50);        
  delay(1000);
}












void loop()
{
  lerPosDesejada();
  Angulos();
  calcularPulso();
  moverRobo(); 
  if(LimitadorGarra > 0)
    {
      LimitadorGarra -= 1;
    }
  tempoAtual = millis();
  if(tempoAtual-tempoAnterior>=intervalo)
  {
    tempoAnterior=tempoAtual;
    
    Serial.print(" X:");
    Serial.print(Pos_Desejada[0]);
    Serial.print(" Y:");
    Serial.print(Pos_Desejada[1]);
    Serial.print(" Z:");
    Serial.print(Pos_Desejada[2]);
    for(i=0;i<5;i++)
    {
      Serial.print(" Teta");
      Serial.print(i+1);
      Serial.print(": ");
      Serial.print(Juntas[i].teta*180/PI); 
    }
    Serial.println();
  }
}