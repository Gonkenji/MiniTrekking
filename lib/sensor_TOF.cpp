#include "sensor_TOF.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdio.h>
#include "VL53L1X.h"

#define TOF_I2C_PORT     i2c0
#define TOF_I2C_SDA_PIN  4
#define TOF_I2C_SCL_PIN  5
#define XSHUT_UNUSED_XS1 15 // Pino físico 20 (mantido em 0 para não colidir em 0x29)

// 100 kHz para diagnóstico estável com 4 módulos; após todos funcionarem, pode subir para (400 * 1000)
#define TOF_I2C_FREQ_HZ (100 * 1000)

// --- PARÂMETROS DE ALCANCE MÁXIMO E PRECISÃO ---
#define TOF_TIMING_BUDGET_MS    100
#define TOF_INTERMEASUREMENT_MS 100

// Matriz óptica (SPADs): 16x16 = alcance máximo.
// Se algum sensor enxergar o chão no chassi, reduza TOF_ROI_Y para 10 ou 12.
#define TOF_ROI_X 16
#define TOF_ROI_Y 16

// Exige 2 quadros seguidos sem sinal (status == 2) antes de liberar a leitura para 4000 mm
#define SEM_SINAL_DEBOUNCE 2

// Ordem de boot começando pelos sensores já validados (XS4 e XS5):
// [0] XS4 = GP12 (físico 16) | [1] XS5 = GP11 (físico 15)
// [2] XS3 = GP13 (físico 17) | [3] XS2 = GP14 (físico 19)
static const uint XSHUT_PINS[NUM_TOF]       = {11, 12, 13, 14};
static const uint8_t ENDERECOS_TOF[NUM_TOF] = {0x30, 0x31, 0x32, 0x33};
static const char* NOMES_TOF[NUM_TOF]       = {"XS4", "XS5", "XS3", "XS2"};

// Offset manual em mm (deixe 0 para preservar a calibração de fábrica da ST)
static const int16_t TOF_OFFSETS_MM[NUM_TOF] = {0, 0, 0, 0};

static uint16_t dev_tof[NUM_TOF];
static uint8_t polaridade_tof[NUM_TOF];
static bool tof_ativo[NUM_TOF];

// Buffers para filtro de mediana de 3 amostras e debounce de campo aberto
static uint16_t hist_dist[NUM_TOF][3];
static uint8_t hist_idx[NUM_TOF];
static bool filtro_iniciado[NUM_TOF];
static uint8_t cont_sem_sinal[NUM_TOF];
static TofDebugInfo debug_tof[NUM_TOF];

static inline void log_flush() {
    fflush(stdout);
    sleep_ms(10);
}

static inline bool is_data_ready_L1X(int idx) {
    uint8_t status = 0;
    if (VL53L1X_RdByte(dev_tof[idx], 0x0031, &status) != 0) {
        return false;
    }
    return (status & 0x01) == polaridade_tof[idx];
}

static inline uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

void tof_init() {
    // 0. Garante que XS1 (GP15) fique desligado caso haja um 5º sensor plugado
    gpio_init(XSHUT_UNUSED_XS1);
    gpio_set_dir(XSHUT_UNUSED_XS1, GPIO_OUT);
    gpio_put(XSHUT_UNUSED_XS1, 0);

    // 1. Zera estados internos e desliga todos os 4 sensores via XSHUT
    for (int i = 0; i < NUM_TOF; i++) {
        dev_tof[i]         = 0x29;
        polaridade_tof[i]  = 0;
        tof_ativo[i]       = false;
        hist_dist[i][0]    = 0;
        hist_dist[i][1]    = 0;
        hist_dist[i][2]    = 0;
        hist_idx[i]        = 0;
        filtro_iniciado[i] = false;
        cont_sem_sinal[i]  = 0;
        debug_tof[i]       = {255, 0, 0, 0};

        gpio_init(XSHUT_PINS[i]);
        gpio_set_dir(XSHUT_PINS[i], GPIO_OUT);
        gpio_put(XSHUT_PINS[i], 0);
    }
    sleep_ms(20);

    // 2. Testa eletricamente SDA e SCL antes de iniciar o I2C
    gpio_init(TOF_I2C_SDA_PIN);
    gpio_init(TOF_I2C_SCL_PIN);
    gpio_set_dir(TOF_I2C_SDA_PIN, GPIO_IN);
    gpio_set_dir(TOF_I2C_SCL_PIN, GPIO_IN);
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);
    sleep_ms(2);

    bool sda_ok = gpio_get(TOF_I2C_SDA_PIN);
    bool scl_ok = gpio_get(TOF_I2C_SCL_PIN);
    printf("[DIAG] Barramento em repouso -> SDA=%d | SCL=%d\n", sda_ok, scl_ok);
    log_flush();

    if (!sda_ok || !scl_ok) {
        printf("[ERRO] Barramento I2C travado em 0V! Verifique curto ou sensor invertido.\n");
        log_flush();
        return;
    }

    // 3. Inicializa o barramento I2C0
    i2c_init(TOF_I2C_PORT, TOF_I2C_FREQ_HZ);
    gpio_set_function(TOF_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(TOF_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(TOF_I2C_SDA_PIN);
    gpio_pull_up(TOF_I2C_SCL_PIN);

    // Confirma que nenhum sensor permaneceu acordado em 0x29 com todos os XSHUT em 0
    uint8_t dummy = 0;
    int vazando = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
    printf("[DIAG] Todos XSHUT=0 -> 0x29 respondeu? %s\n",
           (vazando >= 0) ? "SIM (algum XSHUT falhou!)" : "NAO (OK)");
    log_flush();

    // 4. Acorda, valida, reendereça e configura um sensor por vez
    for (int i = 0; i < NUM_TOF; i++) {
        printf("-> [%d] %s (XSHUT GP%u): acordando...\n", i, NOMES_TOF[i], XSHUT_PINS[i]);
        log_flush();

        gpio_put(XSHUT_PINS[i], 1);
        sleep_ms(15);

        uint16_t addr_padrao = 0x29;
        printf("   Testando ID em 0x29...\n");
        log_flush();

        if (VL53L1X_I2C_Init(addr_padrao, TOF_I2C_PORT) == 0) {
            printf("   Trocando endereco para 0x%02X...\n", ENDERECOS_TOF[i]);
            log_flush();

            VL53L1X_SetI2CAddress(addr_padrao, ENDERECOS_TOF[i] << 1);
            dev_tof[i] = ENDERECOS_TOF[i];
            sleep_ms(5);

            int ack_novo  = i2c_read_timeout_us(TOF_I2C_PORT, (uint8_t)dev_tof[i], &dummy, 1, false, 5000);
            int ack_velho = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
            printf("   Pos-troca -> 0x%02X: %s | 0x29: %s\n",
                   dev_tof[i],
                   (ack_novo >= 0) ? "OK" : "SEM ACK",
                   (ack_velho >= 0) ? "AINDA RESPONDE!" : "livre");
            log_flush();

            if (ack_novo < 0) {
                printf("   [ERRO] %s nao respondeu no novo endereco 0x%02X!\n", NOMES_TOF[i], dev_tof[i]);
                log_flush();
                tof_ativo[i] = false;
                continue;
            }

            printf("   Rodando SensorInit...\n");
            log_flush();

            VL53L1X_Status_t st_init = VL53L1X_SensorInit(dev_tof[i]);
            if (st_init != 0) {
                int voltou = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
                printf("   [ERRO] SensorInit falhou (st=%d: %s) | Voltou p/ 0x29? %s\n",
                       st_init,
                       (st_init == 2) ? "TIMEOUT aguardando 1a medicao" : "erro I2C",
                       (voltou >= 0) ? "SIM (reset/queda de tensao!)" : "NAO");
                log_flush();
                tof_ativo[i] = false;
                continue;
            }

            VL53L1X_SetROI(dev_tof[i], TOF_ROI_X, TOF_ROI_Y);
            VL53L1X_SetDistanceMode(dev_tof[i], 2); // Long Range (até 4000 mm)
            VL53L1X_SetTimingBudgetInMs(dev_tof[i], TOF_TIMING_BUDGET_MS);
            VL53L1X_SetInterMeasurementInMs(dev_tof[i], TOF_INTERMEASUREMENT_MS);

            if (TOF_OFFSETS_MM[i] != 0) {
                VL53L1X_SetOffset(dev_tof[i], TOF_OFFSETS_MM[i]);
            }

            VL53L1X_GetInterruptPolarity(dev_tof[i], &polaridade_tof[i]);
            VL53L1X_StartRanging(dev_tof[i]);

            tof_ativo[i] = true;
            printf("   ToF [%d] %s OK -> 0x%02X | Long Range %dx%d %dms\n",
                   i, NOMES_TOF[i], dev_tof[i], TOF_ROI_X, TOF_ROI_Y, TOF_TIMING_BUDGET_MS);
        } else {
            tof_ativo[i] = false;
            int ack = i2c_read_timeout_us(TOF_I2C_PORT, 0x29, &dummy, 1, false, 5000);
            uint16_t id = 0;
            if (ack >= 0) {
                VL53L1X_GetSensorId(0x29, &id);
            }
            printf("   [ERRO] ToF [%d] %s falhou em 0x29! ACK: %s | ID: 0x%04X (esp: 0xEACC)\n",
                   i, NOMES_TOF[i], (ack >= 0) ? "SIM" : "NAO", id);
        }
        log_flush();
    }
}

void tof_update(uint16_t dist_tof[NUM_TOF]) {
    for (int i = 0; i < NUM_TOF; i++) {
        if (!tof_ativo[i]) continue;

        if (is_data_ready_L1X(i)) {
            VL53L1X_Result_t res;

            // Lê distância, status, sinal e luz ambiente em uma única transação I2C
            if (VL53L1X_GetResult(dev_tof[i], &res) != 0) {
                continue;
            }
            VL53L1X_ClearInterrupt(dev_tof[i]);

            debug_tof[i].status     = res.status;
            debug_tof[i].dist_bruta = res.distance;
            debug_tof[i].sig_spad   = res.sigPerSPAD;
            debug_tof[i].ambient    = res.ambient;

            if (res.status == 0) {
                // Medição estritamente válida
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
                // Signal Fail: campo aberto além do alcance
                if (cont_sem_sinal[i] < SEM_SINAL_DEBOUNCE) {
                    cont_sem_sinal[i]++;
                }
                if (cont_sem_sinal[i] >= SEM_SINAL_DEBOUNCE) {
                    dist_tof[i] = TOF_MAX_DIST_MM;
                    hist_dist[i][0] = hist_dist[i][1] = hist_dist[i][2] = TOF_MAX_DIST_MM;
                    filtro_iniciado[i] = true;
                }
            }
            // Status 1, 4 e 7 descartados para evitar obstáculos fantasmas ou apagar paredes
        }
    }
}

TofDebugInfo tof_get_debug(int idx) {
    if (idx < 0 || idx >= NUM_TOF) {
        return {255, 0, 0, 0};
    }
    return debug_tof[idx];
}

const char* tof_get_nome(int idx) {
    if (idx < 0 || idx >= NUM_TOF) return "???";
    return NOMES_TOF[idx];
}

uint8_t tof_get_endereco(int idx) {
    if (idx < 0 || idx >= NUM_TOF) return 0x00;
    return ENDERECOS_TOF[idx];
}

bool tof_esta_ativo(int idx) {
    if (idx < 0 || idx >= NUM_TOF) return false;
    return tof_ativo[idx];
}