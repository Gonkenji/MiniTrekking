#include "sensor_TOF.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdio.h>
#include "VL53L1X.h"

#define TOF_I2C_PORT    i2c0
#define TOF_I2C_SDA_PIN 4
#define TOF_I2C_SCL_PIN 5

// --- PARÂMETROS DE ALCANCE MÁXIMO E PRECISÃO ---
// Timing Budget válido no Modo 2 (Long): 20, 33, 50, 100, 200, 500 ms.
// 100 ms (10 Hz): melhor equilíbrio para alcance máximo (~3,5 a 4,0 m) com robô em movimento.
// 200 ms (5 Hz):  alcance máximo absoluto até em alvos escuros (ideal se o robô andar mais devagar).
#define TOF_TIMING_BUDGET_MS    100
#define TOF_INTERMEASUREMENT_MS 100

// Matriz óptica (SPADs): 16x16 usa 100% dos 256 fotodiodos (4x mais sinal que 8x8 -> alcance máximo).
// Se o sensor estiver baixo no chassi e enxergar o chão a ~1,5 m, reduza apenas o Y para 10 ou 12.
#define TOF_ROI_X 16
#define TOF_ROI_Y 16

// Exige 2 quadros seguidos sem sinal (status == 2) antes de liberar a leitura para 4000 mm
#define SEM_SINAL_DEBOUNCE 2

// XS4 = pino físico 16 (GP12), XS5 = pino físico 15 (GP11)
static const uint XSHUT_PINS[NUM_TOF] = {12, 11};
static const uint8_t ENDERECOS_TOF[NUM_TOF] = {0x30, 0x31};

// Offset manual em mm (deixe 0 para preservar a calibração de fábrica da ST na memória do chip)
static const int16_t TOF_OFFSETS_MM[NUM_TOF] = {0, 0};

static uint16_t dev_tof[NUM_TOF] = {0x29, 0x29};
static uint8_t polaridade_tof[NUM_TOF] = {0, 0};
static bool tof_ativo[NUM_TOF] = {false, false};

// Buffers para filtro de mediana de 3 amostras e debounce de campo aberto
static uint16_t hist_dist[NUM_TOF][3] = {{0}};
static uint8_t hist_idx[NUM_TOF] = {0, 0};
static bool filtro_iniciado[NUM_TOF] = {false, false};
static uint8_t cont_sem_sinal[NUM_TOF] = {0, 0};
static TofDebugInfo debug_tof[NUM_TOF] = {{255, 0, 0, 0}, {255, 0, 0, 0}};

static inline bool is_data_ready_L1X(int idx) {
    uint8_t status = 0;
    VL53L1X_RdByte(dev_tof[idx], 0x0031, &status);
    return (status & 0x01) == polaridade_tof[idx];
}

static inline uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

void tof_init() {
    // 1. Inicializa o barramento I2C0 a 400 kHz
    i2c_init(TOF_I2C_PORT, 400 * 1000);
    gpio_set_function(TOF_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(TOF_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);

    // 2. Desliga os 2 sensores via XSHUT para evitar colisão em 0x29
    for (int i = 0; i < NUM_TOF; i++) {
        gpio_init(XSHUT_PINS[i]);
        gpio_set_dir(XSHUT_PINS[i], GPIO_OUT);
        gpio_put(XSHUT_PINS[i], 0);
    }
    sleep_ms(20);

    // 3. Acorda, valida, reendereça e aplica perfil de alcance máximo
    for (int i = 0; i < NUM_TOF; i++) {
        gpio_put(XSHUT_PINS[i], 1);
        sleep_ms(15);

        uint16_t addr_padrao = 0x29;
        if (VL53L1X_I2C_Init(addr_padrao, TOF_I2C_PORT) == 0) {
            VL53L1X_SetI2CAddress(addr_padrao, ENDERECOS_TOF[i] << 1);
            dev_tof[i] = ENDERECOS_TOF[i];

            VL53L1X_SensorInit(dev_tof[i]);

            // 100% da matriz de fotodiodos (16x16) para maximizar a coleta de fótons
            VL53L1X_SetROI(dev_tof[i], TOF_ROI_X, TOF_ROI_Y);

            // Modo 2 = Long Range (até 4000 mm)
            VL53L1X_SetDistanceMode(dev_tof[i], 2);

            // Orçamento de tempo longo aumenta a relação sinal-ruído (SNR) e a precisão em distância longa
            VL53L1X_SetTimingBudgetInMs(dev_tof[i], TOF_TIMING_BUDGET_MS);
            VL53L1X_SetInterMeasurementInMs(dev_tof[i], TOF_INTERMEASUREMENT_MS);

            // Só sobrescreve o offset de fábrica se houver calibração manual configurada
            if (TOF_OFFSETS_MM[i] != 0) {
                VL53L1X_SetOffset(dev_tof[i], TOF_OFFSETS_MM[i]);
            }

            VL53L1X_GetInterruptPolarity(dev_tof[i], &polaridade_tof[i]);
            VL53L1X_StartRanging(dev_tof[i]);

            tof_ativo[i] = true;
            printf("ToF [%d] (XSHUT GP%u) OK -> 0x%02X | Long Range %ux%u %ums\n",
                   i, XSHUT_PINS[i], dev_tof[i], TOF_ROI_X, TOF_ROI_Y, TOF_TIMING_BUDGET_MS);
        } else {
            tof_ativo[i] = false;
            printf("[ERRO] ToF [%d] (XSHUT GP%u) nao respondeu em 0x29!\n", i, XSHUT_PINS[i]);
        }
    }
}

void tof_update(uint16_t dist_tof[NUM_TOF]) {
    for (int i = 0; i < NUM_TOF; i++) {
        if (!tof_ativo[i]) continue;

        if (is_data_ready_L1X(i)) {
            VL53L1X_Result_t res;

            // Lê distância, status, sinal e luz ambiente em uma única transação I2C
            VL53L1X_GetResult(dev_tof[i], &res);
            VL53L1X_ClearInterrupt(dev_tof[i]);

            debug_tof[i].status     = res.status;
            debug_tof[i].dist_bruta = res.distance;
            debug_tof[i].sig_spad   = res.sigPerSPAD;
            debug_tof[i].ambient    = res.ambient;

            if (res.status == 0) {
                // --- MEDIÇÃO ESTRITAMENTE VÁLIDA ---
                cont_sem_sinal[i] = 0;

                uint16_t d = res.distance;
                if (d > TOF_MAX_DIST_MM) d = TOF_MAX_DIST_MM;
                else if (d < TOF_MIN_DIST_MM) d = TOF_MIN_DIST_MM;

                if (!filtro_iniciado[i]) {
                    hist_dist[i][0] = hist_dist[i][1] = hist_dist[i][2] = d;
                    filtro_iniciado[i] = true;
                    dist_tof[i] = d;
                } else {
                    hist_dist[i][hist_idx[i]] = d;
                    hist_idx[i] = (hist_idx[i] + 1) % 3;
                    dist_tof[i] = mediana3(hist_dist[i][0], hist_dist[i][1], hist_dist[i][2]);
                }
            } else if (res.status == 2) {
                // --- SIGNAL FAIL: sem alvo no alcance (campo aberto) ---
                if (cont_sem_sinal[i] < SEM_SINAL_DEBOUNCE) {
                    cont_sem_sinal[i]++;
                }
                if (cont_sem_sinal[i] >= SEM_SINAL_DEBOUNCE) {
                    dist_tof[i] = TOF_MAX_DIST_MM;
                    hist_dist[i][0] = hist_dist[i][1] = hist_dist[i][2] = TOF_MAX_DIST_MM;
                    filtro_iniciado[i] = true;
                }
            }
            // Status 1 (Sigma/ruído), 4 (Out of bounds) e 7 (Wrap-around):
            // descartados silenciosamente para evitar obstáculos fantasmas ou apagar paredes reais.
        }
    }
}

TofDebugInfo tof_get_debug(int idx) {
    if (idx < 0 || idx >= NUM_TOF) {
        return {255, 0, 0, 0};
    }
    return debug_tof[idx];
}