/*
 * ==============================================================================
 * PROJETO 2 - CONTROLE DIGITAL DE TEMPERATURA (GRUPO 1) - PASSO 6
 * Controle PI Anti-Windup no Espaço de Estados + Observador de Perturbações
 * Versão com Equações de Estado Diretas (Sem Matrizes / Sem Loops)
 * Alunos: Samira & André - UnB 2026.1
 * Placa: ESP32 Dev Module
 * ------------------------------------------------------------------------------
 * Mapeamento Físico de Portas / Pinos (Bancada):
 * - Sensor LM35 Processo (Aquecedor): GPIO 34 
 * - Sensor LM35 Ambiente:            GPIO 32 
 * - Saída PWM Aquecedor (TIP31C):    GPIO 25 (1000 Hz, 16 bits: 0 a 65535)
 * - Saída PWM Cooler (Driver/TIP31): GPIO 26 (33 Hz, 16 bits: 0 a 65535)
 * - LED Onboard (Heartbeat):         GPIO 2
 * ==============================================================================
 */

#include <Arduino.h>
#include <math.h>

// --- 1. Mapeamento de Pinos da Bancada ---
const int PINO_LM35_PROCESSO = 34; // (Processo - Aquecedor)
const int PINO_LM35_AMBIENTE = 32; // (Ambiente)
const int PINO_PWM_AQUECEDOR = 25; // Saída PWM para TIP31 (Resistores de Aquecimento)
const int PINO_PWM_COOLER    = 26; // Saída PWM para TIP31 (Driver do Cooler)
const int PINO_LED_STATUS    = 2;  // LED Onboard para sinalização de amostragem

// --- 2. Configurações do PWM (LEDC - 16 Bits: 0 a 65535) ---
const int CANAL_AQUECEDOR    = 0;     // Timer 0 -> 1000 Hz
const int CANAL_COOLER       = 2;     // Canal 2 usa Timer 1 (independente do aquecedor!)
const int FREQ_PWM_AQUECEDOR = 1000;  // 1 kHz para o aquecedor
const int FREQ_PWM_COOLER    = 33;    // 33 Hz para o cooler 
const int RES_PWM            = 16;    // 16 bits (faixa 0 a 65535)
const uint32_t PWM_MAX_16B   = 65535;
const float FATOR_10_PARA_16_BITS = 64.0f; //65536.0f / 1024.0f;

// Parâmetros da perturbação triangular do Cooler (em % de duty cycle)
constexpr float COOLER_W0_PCT  = 30.0f; // Patamar constante W0 = 30% (19661)
constexpr float COOLER_AMP_PCT = 15.0f; // Amplitude A = 15% -> oscila entre 35% e 65%
static_assert((COOLER_W0_PCT - COOLER_AMP_PCT >= 0.0f) && (COOLER_W0_PCT + COOLER_AMP_PCT <= 100.0f),
              "Duty cycle do cooler fora da faixa 0-100%!");

static bool terminou = false;

// --- 3. Parâmetros do Processo e Projeto (Grupo 1 - Parte5.m) ---
const unsigned long TS_MS = 3335;  // Ts = 3.335 s = 3355 ms
const float Ts  = 3.335f;

const float Kp  = 0.1239f;
const float Tp1 = 449.04f;
const float Tp2 = 31.96f;
const float Tz  = 367.32f;

const float Am  = (Tz - Tp1) / (Tp2 - Tp1);
const float Bm  = 1.0f - Am;

const float PO        = 45.0f;          // Ponto de Operação [°C]
const float SAT_10B   = 1023.0f;        // Saturação na escala 10 bits (1023 -> 65535 em 16 bits)
const float w0        = 0.06544985f;    // Frequência fundamental Grupo 1 [rad/s]
const float T_onda    = (2.0f * PI) / w0; // Período = 96.0 s (exato para Grupo 1)
const float cos_w0_Ts = cosf(w0 * Ts);

// --- 4. Ganhos do Controlador e Observador (Grupo 1) ---
const float K[4]  = { -0.08248622f, -5.61999941f, 64.59947045f, 0.46592840f };
const float Ki    = 0.46592840f;
const float Nb    = 4.70210403f;

const float L[4]  = { 462.29268053f, 23.32737115f, 2.14461041f, 1.57884201f }; //{ 216.110064f, 19.416373f, 1.660086f, 1.269508f };
const float Lo[2] = { 56.70952549f, 61.05213666f }; //{ 35.729817f, 40.770314f };

// Chaves de controle do experimento
const bool ATIVAR_ANTI_WINDUP = true;
const bool ATIVAR_OBS_W       = true;
const bool COMPENSAR_TA       = true;

// --- 5. Variáveis Globais de Estado ---
float x1e = 0.0f, x2e = 0.0f, x3e = 0.0f, x4e = 0.0f; // Observador do Processo
float xs1 = 0.0f, xs2 = 0.0f;                         // Observador de Perturbações senoidais
float x4_pi = 0.0f;                                   // Estado do canal PI

// --- 6. Variáveis de Temporização e Métricas ---
unsigned long tempo_inicio = 0;
unsigned long tempo_anterior = 0;
float tempo_decorrido_s = 0.0f;
bool led_estado = false;
float ISE = 0.0f; // Integral of Squared Error (avaliada entre 2100s e 3000s)

// --- Leitura Filtrada do LM35 em °C (Atenuação 0 dB -> 0 a 110 °C) ---
float lerTemperaturaLM35(int pino) {
    long soma_adc = 0;
    const int NUM_AMOSTRAS = 30;

    analogRead(pino);
    delayMicroseconds(200);

    for (int i = 0; i < NUM_AMOSTRAS; i++) {
        soma_adc += analogRead(pino);
        delayMicroseconds(2000);
    }
    float media_adc = (float)soma_adc / (float)NUM_AMOSTRAS;
    return (media_adc / 4095.0f) * 110.0f;
}

// --- Modo de Operação do Cooler ---
int obterModoCooler(float t) {
    if (t < 1000.0f) return 0;  // Desligado
    if (t < 1800.0f) return 1;  // Degrau constante (W0 = 30%)
    if (t < 3000.0f) return 2;  // Onda triangular (T = 96.0 s, Grupo 1)
    if (t < 3600.0f) return 1;  // Degrau constante (W0 = 30%)
    return 0;                   // Desligado após 3600s
}

// --- Cálculo do Duty Cycle (%) e Contagens 16 bits do Cooler ---
uint32_t calcularPWMCooler16b(float t) {
    int modo = obterModoCooler(t);
    float duty_pct = 0.0f;

    if (modo == 0) {
        duty_pct = 0.0f;
    } else if (modo == 1) {
        duty_pct = COOLER_W0_PCT; // 30%
    } else if (modo == 2) {
        // Fase de 0 a 1 dentro do período de 96 s (+0.25 faz começar em 50% subindo)
        float phase = fmodf((t - 1800.0f) / T_onda + 0.25f, 1.0f);
        float tri   = 1.0f - 4.0f * fabsf(phase - 0.5f); // Triângulo simétrico [-1, +1] em torno do valor da perturbação constante
        duty_pct    = COOLER_W0_PCT + COOLER_AMP_PCT * tri;
    }

    uint32_t w_counts = (uint32_t)((duty_pct / 100.0f) * 65535.0f + 0.5f);
    if (w_counts > PWM_MAX_16B) w_counts = PWM_MAX_16B;
    return w_counts;
}

// --- Gerador da Referência (Degraus de +/- 5°C em torno do PO = 45 °C) ---
float calcularSetpoint(float t) {
    if (t < 400.0f)  return PO - 5.0f; // 40.0 °C
    if (t < 800.0f)  return PO + 5.0f; // 50.0 °C
    if (t < 1200.0f) return PO - 5.0f; // 40.0 °C
    if (t < 1600.0f) return PO + 5.0f; // 50.0 °C
    if (t < 2000.0f) return PO - 5.0f; // 40.0 °C
    if (t < 2400.0f) return PO + 5.0f; // 50.0 °C
    if (t < 2800.0f) return PO - 5.0f; // 40.0 °C
    if (t < 3200.0f) return PO + 5.0f; // 50.0 °C
    if (t < 3600.0f) return PO - 5.0f; // 40.0 °C
    return PO;
}

// Função determinando em quais pinos/canais da ESP introduzir o sinal PWM
static void escreverPWM(uint32_t duty_aq, uint32_t duty_co) {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(PINO_PWM_AQUECEDOR, duty_aq);
    ledcWrite(PINO_PWM_COOLER, duty_co);
#else
    ledcWrite(CANAL_AQUECEDOR, duty_aq);
    ledcWrite(CANAL_COOLER, duty_co);
#endif
}

// Função genérica para desligar os sinais emitidos pela ESP32
static void desligarExperimento(float ise) {
    escreverPWM(0, 0);
    Serial.print("% FIM  ISE(2100-3000 s) = ");
    Serial.println(ise, 2);
    terminou = true;
}

void setup() {
    Serial.begin(115200);
    delay(100);

    pinMode(PINO_LED_STATUS, OUTPUT);
    digitalWrite(PINO_LED_STATUS, LOW);

    analogSetAttenuation(ADC_0db);

    // Configuração do PWM LEDC em 16 bits (Aquecedor = 1000 Hz, Cooler = 33 Hz)
    #if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcAttachChannel(PINO_PWM_AQUECEDOR, FREQ_PWM_AQUECEDOR, RES_PWM, CANAL_AQUECEDOR);
        ledcAttachChannel(PINO_PWM_COOLER, FREQ_PWM_COOLER, RES_PWM, CANAL_COOLER);
    #else
        ledcSetup(CANAL_AQUECEDOR, FREQ_PWM_AQUECEDOR, RES_PWM);
        ledcAttachPin(PINO_PWM_AQUECEDOR, CANAL_AQUECEDOR);

        ledcSetup(CANAL_COOLER, FREQ_PWM_COOLER, RES_PWM);
        ledcAttachPin(PINO_PWM_COOLER, CANAL_COOLER);
    #endif

    // Reset inicial de quaisquer estado previamente existentes na ESP32
    escreverPWM(0, 0);

    Serial.println("% ==============================================================================");
    Serial.println("% PROJETO 2 - CONTROLE DIGITAL (GRUPO 1) - PASSO 6 (EQUACOES DIRETAS)");
    Serial.println("% Ts = 3.335s | Aquecedor = 1000Hz | Cooler = 33Hz (T_onda = 96.0s)");
    Serial.println("% Formato: tempo_s , setpoint , temp_y , temp_amb , u_sat_10b , U , pwm_aq_16b , pwm_cooler_16b , obs_we , ISE");
    Serial.println("% ==============================================================================");

    tempo_inicio = millis();
    tempo_anterior = tempo_inicio;
}

void loop() {
    if (terminou) return;

    unsigned long tempo_atual = millis();

    if (tempo_atual - tempo_anterior >= TS_MS) {
        tempo_anterior = tempo_atual;
        tempo_decorrido_s = (float)(tempo_atual - tempo_inicio) / 1000.0f;

        // Desliga automaticamente após o tempo do experimento
        if (tempo_decorrido_s >= 3601.0f) {
            desligarExperimento(ISE);
            return;
        }

        led_estado = !led_estado;
        digitalWrite(PINO_LED_STATUS, led_estado ? HIGH : LOW);

        // 1. Leituras analógicas das temperaturas em °C
        float y_temp = lerTemperaturaLM35(PINO_LM35_PROCESSO);
        float ta_amb = lerTemperaturaLM35(PINO_LM35_AMBIENTE);

        // Caso a temperatura passe de um certo valor, desligar a ESP32
        if (y_temp >= 65.0f) {
            desligarExperimento(ISE);
            return;
        }

        // Filtro IIR suave na leitura
        static float y_filt  = 0.0f;
        static float ta_filt = 0.0f;
        static bool  iniciado = false;

        if (!iniciado) {
            y_filt  = y_temp;
            ta_filt = ta_amb;
            iniciado = true;
        } else {
            y_filt  = 0.70f * y_temp + 0.30f * y_filt;
            y_temp  = y_filt;
            ta_filt = 0.30f * ta_amb + 0.70f * ta_filt;
            ta_amb  = ta_filt;
        }

        // 2. Cálculo dinâmico do Setpoint e da Perturbação do Cooler (33 Hz, T = 96 s)
        float r_setpoint = calcularSetpoint(tempo_decorrido_s);
        uint32_t w_cooler_pwm_16b = calcularPWMCooler16b(tempo_decorrido_s);

        // Compensação da Temperatura Ambiente
        float y_modelo = COMPENSAR_TA ? (y_temp - ta_amb) : y_temp;
        float r_modelo = COMPENSAR_TA ? (r_setpoint - ta_amb) : r_setpoint;

        // 3. Erros de rastreamento e de estimação do observador
        float e_r = r_modelo - y_modelo;
        float y_e = x4e;
        float e_e = y_modelo - y_e;

        // 4. Realimentação de Estados Observados (K * xe) e Perturbação Estimada (We)
        float K_xe = K[0] * x1e + K[1] * x2e + K[2] * x3e + K[3] * x4e;
        float We   = ATIVAR_OBS_W ? xs1 : 0.0f;

        // 5. Canal PI e Lei de Controle
        float U_PI = (Nb * r_modelo) + (Ki * x4_pi);
        float U    = U_PI - K_xe - We;

        // 6. Bloco de Saturação (0 a SAT_10B)
        float Us = U;
        if (Us > SAT_10B) Us = SAT_10B;
        if (Us < 0.0f)    Us = 0.0f;

        // 7. Conversão para 16 bits e escrita nos PWMs
        uint32_t pwm_aquecedor_16b = (uint32_t)(Us * FATOR_10_PARA_16_BITS);
        if (pwm_aquecedor_16b > PWM_MAX_16B) pwm_aquecedor_16b = PWM_MAX_16B;

        escreverPWM(pwm_aquecedor_16b, w_cooler_pwm_16b);

        // 8. Cálculo da métrica ISE entre 2100s e 3000s
        if (tempo_decorrido_s >= 2100.0f && tempo_decorrido_s <= 3000.0f) {
            ISE += (e_r * e_r) * Ts;
        }

        // =====================================================================
        // 9. ATUALIZAÇÃO DIRETA DOS ESTADOS PARA O PRÓXIMO CICLO (k + 1)
        // =====================================================================

        // A) Integrador PI com Anti-Windup
        bool saturado = (U > SAT_10B) || (U < 0.0f);
        float entrada_int = (ATIVAR_ANTI_WINDUP && saturado) ? 0.0f : e_r;
        float x4_pi_next  = x4_pi + entrada_int;

        // B) Observador do Modelo do Processo
        float x1e_next = (1.0f - Ts / Tp1) * x1e + Kp * (U + We) + L[0] * e_e;
        float x2e_next = (1.0f - Ts / Tp2) * x2e + Kp * (U + We) + L[1] * e_e;
        float x3e_next = (Am * Ts / Tp1) * x1e + (Bm * Ts / Tp2) * x2e + L[2] * e_e;
        float x4e_next = x3e + L[3] * e_e;

        // C) Observador de Perturbações Senoidais
        float xs1_next = 2.0f * cos_w0_Ts * xs1 - xs2 + Lo[0] * e_e;
        float xs2_next = xs1 + Lo[1] * e_e;

        // Atualização dos Estados 
        x4_pi = x4_pi_next;
        x1e   = x1e_next;
        x2e   = x2e_next;
        x3e   = x3e_next;
        x4e   = x4e_next;
        xs1   = xs1_next;
        xs2   = xs2_next;

        // 10. Envio de dados por porta serial (para aquisição em tempo real no MATLAB)

        Serial.print(tempo_decorrido_s, 2); Serial.print(",");
        Serial.print(r_setpoint, 2);        Serial.print(",");
        Serial.print(y_temp, 2);            Serial.print(",");
        Serial.print(ta_amb, 2);            Serial.print(",");
        Serial.print(Us, 2);                Serial.print(",");
        Serial.print(U, 2);                 Serial.print(",");
        Serial.print(pwm_aquecedor_16b);    Serial.print(",");
        Serial.print(w_cooler_pwm_16b);     Serial.print(",");
        Serial.print(We, 2);                Serial.print(",");
        Serial.println(ISE, 2);
    }
}