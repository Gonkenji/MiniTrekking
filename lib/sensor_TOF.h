#pragma once
#include <cstdint>

#define NUM_TOF 2

#define TOF_MIN_DIST_MM 20
#define TOF_MAX_DIST_MM 4000

// Informações extras para diagnóstico no terminal (opcional no código principal)
struct TofDebugInfo {
    uint8_t status;      // 0 = OK, 1 = Sigma (ruído), 2 = Sem sinal (aberto), 4 = Fora de faixa, 7 = Wrap-around
    uint16_t dist_bruta; // Última distância bruta lida (mm)
    uint16_t sig_spad;   // Intensidade do retorno por SPAD (kcps)
    uint16_t ambient;    // Luz ambiente captada (kcps)
};

// Inicializa I2C0 (400 kHz), reendereça os 2 VL53L1X via XSHUT e aplica o perfil de longo alcance
void tof_init();

// Leitura não-bloqueante com filtro de status e mediana de 3 amostras [0 = XS4, 1 = XS5]
void tof_update(uint16_t dist_tof[NUM_TOF]);

// Retorna os últimos dados brutos de diagnóstico do sensor [idx]
TofDebugInfo tof_get_debug(int idx);