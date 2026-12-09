#include <stdio.h>
#include "pico/stdlib.h"
#include "sensor_TOF.h"

static const char* status_texto(uint8_t st) {
    switch (st) {
        case 0:   return "OK       ";
        case 1:   return "RUIDO    ";
        case 2:   return "ABERTO   ";
        case 4:   return "FORA_RNG ";
        case 7:   return "WRAP_IGN ";
        default:  return "AGUARD   ";
    }
}

int main() {
    stdio_init_all();
    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }
    sleep_ms(500);

    printf("\n--- Teste 2x ToF VL53L1X (Alcance Maximo Seguro) ---\n");
    tof_init();
    sleep_ms(2500); // Tempo para conferir o log de inicialização

    uint16_t dist_tof[NUM_TOF] = {TOF_MAX_DIST_MM, TOF_MAX_DIST_MM};
    uint32_t last_sensor_read = 0;
    uint32_t last_terminal_print = 0;

    while (true) {
        uint32_t current_time = to_ms_since_boot(get_absolute_time());

        // Polling não-bloqueante a cada 10 ms (idêntico ao Core 0)
        if (current_time - last_sensor_read >= 10) {
            tof_update(dist_tof);
            last_sensor_read = current_time;
        }

        // Atualização do terminal a cada 100 ms com distância filtrada + diagnóstico
        if (current_time - last_terminal_print >= 100) {
            TofDebugInfo d0 = tof_get_debug(0);
            TofDebugInfo d1 = tof_get_debug(1);

            printf("\033[H\033[J");
            printf("=== ToF VL53L1X - MODO ALCANCE MAXIMO ===\n");
            printf("XS4 (0x30): %4u mm | Bruta: %4u mm | St: %u (%s) | Sig: %4u | Amb: %4u\n",
                   dist_tof[0], d0.dist_bruta, d0.status, status_texto(d0.status), d0.sig_spad, d0.ambient);
            printf("XS5 (0x31): %4u mm | Bruta: %4u mm | St: %u (%s) | Sig: %4u | Amb: %4u\n",
                   dist_tof[1], d1.dist_bruta, d1.status, status_texto(d1.status), d1.sig_spad, d1.ambient);
            printf("=========================================\n");

            last_terminal_print = current_time;
        }
    }

    return 0;
}