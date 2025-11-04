//ALGORITMO DEEP DETERMINIST POLICY GRADIENT PARA CONTROL DE
//NIVEL DE AGUA EN TANQUE - OPERATIVO 
////////////////////////////////////////////////////////////
//-----------------------------------------------------------
//LIBRERIAS
#include <math.h>
#include <TimerOne.h>
#include <EasyUltrasonic.h>

#define salida_pwm 3  //pin PWM motobomba
#define in1 4         //pin sentido1
#define in2 5         //pin sentido2

#define TRIGPIN 10    //pin trig ultrasonido
#define ECHOPIN 9     //pin echo ultrasonido
#define led_indicador 13

EasyUltrasonic ultrasonic;

//Pesos y bias de red Actor:
float pesos_capa_oculta[4][3] = { //opcion 2
  {5.4533,-13.5117,3.6298},
  {3.8741,6.6371,3.5727},
  {0.5256,-28.3073,8.3432},
  {4.3450,6.4443,7.1596}
};

float bias_capa_oculta[4] = 
  {-0.1793,7.2211,2.6589,7.6527};

float pesos_capa_salida[4] =
{-7.78,7.3422,-6.2676,5.735};

float bias_capa_salida = 0.9598;

//varialbles de control
float input,altura,integral_error,error,output=0.0;
float setPoint=0.0;
float entradas[3];

//tiempo de muestreo
float Ts = 5.0;

//otras variables
bool interfaz_externa = false;

void Muestreo(void){
  //1. calculo de error
  error = setPoint - altura;  //ENTRADA 2 ++++++++++++++++++++++++

  //2. calculo de integral del error
  integral_error += error * Ts;
  if(integral_error > 255) integral_error = 255;
  if(integral_error < -255) integral_error = -255;

  //3. insertamos las observaciones
  entradas[0] = integral_error;
  entradas[1] = error;
  entradas[2] = altura;
  
  //4. calculo de la señal de control por la red Actor
  output = red_neuronal_actor(entradas);    //+++++++++++++++++++++++++++++++

  //5. limitar señal de control
  if(output>=100.0) output=100.0;
  if(output<=0.0) output=0.0;
  
  //6. aplicamos la señal de control en el PWM de la motobomba
  digitalWrite(in1,HIGH);
  digitalWrite(in2,LOW);
  analogWrite(salida_pwm,map(output,0,100,80,255)); //motobomba se activa con pwm=100
}

void setup() {
  //configuracion de pines de entrada, salidas y inicializacion de librerias
  Serial.begin(9600);
  ultrasonic.attach(TRIGPIN,ECHOPIN);
  Timer1.initialize(5000000);   //interrupcion cada 5 segundos
  Timer1.attachInterrupt(Muestreo); //funcion que se ejecutara cada 5 seg

  pinMode(led_indicador,OUTPUT);
  pinMode(salida_pwm,OUTPUT);
  pinMode(in1,OUTPUT);
  pinMode(in2,OUTPUT);
  analogWrite(salida_pwm,0);
}

void loop() {
  String dato,degC;
  int i,ini,fin;
  //LECTURA DE DATOS: NIVEL DE AGUA
  input = ultrasonic.getDistanceCM();
  altura = -1.0505*input + 20.04 - 0.4;   //regresion lineal para ajuste de datos
  //RECEPCION DE DATOS POR PUERTO SERIAL
  if(Serial.available()){
    dato=Serial.readString();
    for(i=0;i<10;i++){
      if(dato[i]=='S'){
        ini=i+1;
        i=10;
      }
    }
    for(i=ini;i<10;i++){
      if(dato[i]=='$'){
        fin=i;
        i=10;
      }
    }
    degC = dato.substring(ini,fin); //la señal escalon
    setPoint = degC.toDouble();
  }
  //TRANSMISION DE DATOS POR PUERTO SERIAL
  if(interfaz_externa){
    Serial.print("I");
    Serial.print(altura);
    Serial.print("F");
    Serial.print("I");
    Serial.print(altura);
    Serial.print("F");
    Serial.print("C");
    Serial.print(output);
    Serial.print("R");
    Serial.print("C");
    Serial.print(output);
    Serial.print("R");
  }
  else{
    Serial.println("nivel de agua:(cm),setPoint (cm),Potencia (%)");
    Serial.print(altura);
    Serial.print(",");
    Serial.print(setPoint);
    Serial.print(",");
    Serial.println(output);
  }
  delay(1000);
}

//FUNCIONES Y PROCEDIMIMENTOS:
float relu(float x){
  float a;
  if (x > 0){
    a = x;
  }
  else{
    a = 0;
  }
  return a;
}

float red_neuronal_actor(float entradas[3]){
  float capa_oculta[4];
  //calculo de la capa oculta
  for(int i=0; i<4; i++){
    capa_oculta[i] = bias_capa_oculta[i];
    for(int j=0; j<3; j++){
      capa_oculta[i] += entradas[j]*pesos_capa_oculta[i][j];
    }
    capa_oculta[i] = relu(capa_oculta[i]);
  }
  
  //calculo de la salida
  float salida = bias_capa_salida;
  for(int i=0; i<4; i++){
    salida += capa_oculta[i]*pesos_capa_salida[i]; 
  }
  return relu(salida);  //salida final 
}
