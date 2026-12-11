#include <stdio.h>
#include "pico/stdlib.h"
#include "sensor_TOF.h"

static const char* status_texto(uint8_t st) {
    switch (st) {
        case 0:  return "OK      ";
        case 1:  return "RUIDO   ";
        case 2:  return "ABERTO  ";
        case 4:  return "FORA_RNG";
        case 7:  return "WRAP_IGN";
        default: return "AGUARD  ";
    }
}

int main() {
    stdio_init_all();
    while (!stdio_usb_connected()) {
        sleep_ms(100);
    }
    sleep_ms(500);

    printf("\n--- Teste 5x ToF VL53L1X (Alcance Maximo + Diagnostico) ---\n");
    tof_init();

    bool algum_ativo = false;
    for (int i = 0; i < NUM_TOF; i++) {
        if (tof_esta_ativo(i)) {
            algum_ativo = true;
        }
    }

    if (!algum_ativo) {
        printf("\nNenhum sensor foi iniciado. Log mantido na tela para diagnostico.\n");
        fflush(stdout);
        while (true) {
            sleep_ms(1000);
        }
    }

    printf("\nIniciando leituras em 5 segundos...\n");
    fflush(stdout);
    sleep_ms(5000);

    uint16_t dist_tof[NUM_TOF] = {
        TOF_MAX_DIST_MM, TOF_MAX_DIST_MM, TOF_MAX_DIST_MM, TOF_MAX_DIST_MM, TOF_MAX_DIST_MM
    };
    uint32_t last_sensor_read = 0;
    uint32_t last_terminal_print = 0;

    while (true) {
        uint32_t current_time = to_ms_since_boot(get_absolute_time());

        // Polling não-bloqueante a cada 10 ms (idêntico ao Core 0)
        if (current_time - last_sensor_read >= 10) {
            tof_update(dist_tof);
            last_sensor_read = current_time;
        }

        // Atualização do terminal a cada 100 ms
        if (current_time - last_terminal_print >= 100) {
            printf("\033[H\033[J");
            printf("=== 5x ToF VL53L1X - MODO ALCANCE MAXIMO ===\n");
            for (int i = 0; i < NUM_TOF; i++) {
                if (!tof_esta_ativo(i)) {
                    printf("%s (0x%02X): [INATIVO - falhou no boot]\n",
                           tof_get_nome(i), tof_get_endereco(i));
                    continue;
                }
                TofDebugInfo d = tof_get_debug(i);
                printf("%s (0x%02X): %4u mm | Bruta: %4u mm | St: %u (%s) | Sig: %4u | Amb: %4u\n",
                       tof_get_nome(i), tof_get_endereco(i), dist_tof[i], d.dist_bruta,
                       d.status, status_texto(d.status), d.sig_spad, d.ambient);
            }
            printf("============================================\n");

            last_terminal_print = current_time;
        }
    }

    return 0;
}