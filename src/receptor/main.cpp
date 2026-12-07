#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include "protocolo.h"

// Pinos Ponte H MX1508
const int pinoIN1 = 10; // Motor Esq - Frente
const int pinoIN2 = 11; // Motor Esq - Trás
const int pinoIN3 = 12; // Motor Dir - Frente
const int pinoIN4 = 13; // Motor Dir - Trás

// Configurações de Velocidade e Compensação
const int VEL_FRENTE = 150; 
const int VEL_GIRO   = 150;

const float COMPENSACAO_DIR = 0.95; 
const float COMPENSACAO_ESQ = 1.0; 

mensagem_t msgRecebida;

// Controle de tempos de movimento
unsigned long tempoUltimoComando = 0;
unsigned long tempoMovimentoAtual = 0; // Armazena quanto tempo o movimento atual deve durar

const unsigned long TEMPO_ANDAR = 1000; // Tempo que ele fica andando (ms)
const unsigned long TEMPO_GIRO  = 200; // Tempo MENOR para os giros (ms) - Ajuste como preferir

// --- Funções de Movimentação ---
void pararMotores() {
  analogWrite(pinoIN1, 0);
  analogWrite(pinoIN2, 0);
  analogWrite(pinoIN3, 0);
  analogWrite(pinoIN4, 0);
}

void moverFrente() {
  analogWrite(pinoIN1, VEL_FRENTE * COMPENSACAO_ESQ);
  analogWrite(pinoIN2, 0);
  analogWrite(pinoIN3, VEL_FRENTE * COMPENSACAO_DIR);
  analogWrite(pinoIN4, 0);
}

void girarDireita() {
  analogWrite(pinoIN1, 0);
  analogWrite(pinoIN2, VEL_GIRO * COMPENSACAO_ESQ); 
  analogWrite(pinoIN3, VEL_GIRO * COMPENSACAO_DIR);
  analogWrite(pinoIN4, 0); 
}

void girarEsquerda() {
  analogWrite(pinoIN1, VEL_GIRO * COMPENSACAO_ESQ);
  analogWrite(pinoIN2, 0);
  analogWrite(pinoIN3, 0);
  analogWrite(pinoIN4, VEL_GIRO * COMPENSACAO_DIR); 
}

// Callback chamado quando um comando chega
void OnDataRecv(const uint8_t * mac, const uint8_t *incomingData, int len) {
  memcpy(&msgRecebida, incomingData, sizeof(msgRecebida));
  
  Serial.print("Comando recebido: ");
  Serial.println(msgRecebida.comando);

  tempoUltimoComando = millis(); // Reseta o temporizador

  // Mapeamento dos comandos definindo tempos diferentes
  if (strcmp(msgRecebida.comando, "andar") == 0 || strcmp(msgRecebida.comando, "frente") == 0) {
    tempoMovimentoAtual = TEMPO_ANDAR; // Usa o tempo maior
    moverFrente();
  } 
  else if (strcmp(msgRecebida.comando, "direita") == 0) {
    tempoMovimentoAtual = TEMPO_GIRO; // Usa o tempo menor
    girarDireita();
  } 
  else if (strcmp(msgRecebida.comando, "esquerda") == 0) {
    tempoMovimentoAtual = TEMPO_GIRO; // Usa o tempo menor
    girarEsquerda();
  } 
}

void setup() {
  Serial.begin(115200);

  // Configura Pinos dos Motores
  pinMode(pinoIN1, OUTPUT);
  pinMode(pinoIN2, OUTPUT);
  pinMode(pinoIN3, OUTPUT);
  pinMode(pinoIN4, OUTPUT);
  pararMotores();

  // Inicializa Wi-Fi em modo Station
  WiFi.mode(WIFI_STA);

  // Inicializa ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao inicializar ESP-NOW");
    return;
  }
  
  esp_now_register_recv_cb(OnDataRecv);
  Serial.println("Receptor pronto. Aguardando comandos...");
}

void loop() {
  // A parada de segurança agora usa a variável dinâmica 'tempoMovimentoAtual'
  if (millis() - tempoUltimoComando > tempoMovimentoAtual) {
    pararMotores();
  }
  
  delay(10);
}