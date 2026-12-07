#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>
#include <teago-project-1_inferencing.h>
#include <WiFi.h>
#include <esp_now.h>
#include "protocolo.h"

// ------------- Rede (ESP-NOW) -------------
// Substitua pelo endereço MAC do ESP32 RECEPTOR
uint8_t enderecoReceptor[] = {0x44, 0x1B, 0xF6, 0x8C, 0xAD, 0x30};

mensagem_t msgEnvio;
esp_now_peer_info_t peerInfo;

// ---------------- I2S ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
#define I2S_SCK 42
#define I2S_WS  40
#define I2S_SD  41

// ------------- Processamento -------------
const int   SAMPLE_RATE = 16000;
const float GAIN        = 15.849f;
const float HP_CUTOFF   = 300.0f;
const float LP_CUTOFF   = 7000.0f;

float hp_alpha, lp_alpha;
float hp_prev_x = 0.0f, hp_prev_y = 0.0f;
float lp_prev_y = 0.0f;

// ------------- Deteccao -------------
const float         LIMIAR      = 0.80f;
const unsigned long COOLDOWN_MS = 1500;
unsigned long ultimo_comando = 0;

short audio_buffer[EI_CLASSIFIER_RAW_SAMPLE_COUNT];
int buffer_index = 0;

void setupI2S() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 16,
    .dma_buf_len = 512,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };
  i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
  i2s_set_pin(I2S_PORT, &pins);
  i2s_zero_dma_buffer(I2S_PORT);
}

int microphone_audio_signal_get_data(size_t offset, size_t length, float *out_ptr) {
  numpy::int16_to_float(&audio_buffer[offset], out_ptr, length);
  return 0;
}

// Callback de confirmação de envio (opcional, bom para debug)
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("Status do envio: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Sucesso" : "Falha");
}

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) { delay(10); }

  // Inicializa Wi-Fi e ESP-NOW
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao inicializar ESP-NOW");
    return;
  }
  
  esp_now_register_send_cb(OnDataSent);
  
  memcpy(peerInfo.peer_addr, enderecoReceptor, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Falha ao adicionar receptor");
    return;
  }

  hp_alpha = expf(-2.0f * PI * HP_CUTOFF / SAMPLE_RATE);
  lp_alpha = 1.0f - expf(-2.0f * PI * LP_CUTOFF / SAMPLE_RATE);

  setupI2S();
  Serial.println("Microfone e ESP-NOW iniciados!");
}

void loop() {
  int32_t raw_samples[256];
  size_t bytes_read = 0;

  i2s_read(I2S_PORT, raw_samples, sizeof(raw_samples), &bytes_read, portMAX_DELAY);
  int n = bytes_read / sizeof(int32_t);

  for (int i = 0; i < n; i++) {
    float x = (float)(raw_samples[i] >> 8);

    float hp = hp_alpha * (hp_prev_y + x - hp_prev_x);
    hp_prev_x = x;
    hp_prev_y = hp;

    float lp = lp_prev_y + lp_alpha * (hp - lp_prev_y);
    lp_prev_y = lp;

    float y = (lp / 256.0f) * GAIN;
    if (y > 32767.0f)  y = 32767.0f;
    if (y < -32768.0f) y = -32768.0f;

    audio_buffer[buffer_index++] = (short)y;

    if (buffer_index >= EI_CLASSIFIER_RAW_SAMPLE_COUNT) {
      signal_t signal;
      signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
      signal.get_data = &microphone_audio_signal_get_data;

      ei_impulse_result_t result = { 0 };
      EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);

      if (err == EI_IMPULSE_OK) {
        float max_val = 0.0f;
        int max_idx = -1;
        for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
          if (result.classification[ix].value > max_val) {
            max_val = result.classification[ix].value;
            max_idx = ix;
          }
        }

        if (max_idx >= 0 && max_val > LIMIAR) {
          const char* comando = result.classification[max_idx].label;

          if (strcmp(comando, "ruido") != 0 && strcmp(comando, "desconhecido") != 0) {
            if (millis() - ultimo_comando > COOLDOWN_MS) {
              ultimo_comando = millis();
              Serial.printf("\nCOMANDO: %s (Certeza: %d%%)\n", comando, (int)(max_val * 100));

              // PREPARA E ENVIA A MENSAGEM VIA REDE
              strncpy(msgEnvio.comando, comando, sizeof(msgEnvio.comando));
              esp_now_send(enderecoReceptor, (uint8_t *) &msgEnvio, sizeof(msgEnvio));
            }
          }
        }
      }

      int overlap = EI_CLASSIFIER_RAW_SAMPLE_COUNT / 2;
      memmove(audio_buffer, &audio_buffer[overlap], overlap * sizeof(short));
      buffer_index = overlap;
    }
  }
}