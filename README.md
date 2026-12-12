# MiniTrekking (Firmware `Trekking`)

Firmware embarcado em C/C++ para um robô móvel autônomo de tração diferencial baseado na **Raspberry Pi Pico 2 W (RP2350)**. O projeto combina leitura de sensores inerciais e de distância, odometria por encoders em quadratura via PIO, mapeamento probabilístico por grade de ocupação (*occupancy grid*), planejamento de trajetória com algoritmo **A\***, controle **PD** diferencial e telemetria via servidor HTTP em Wi-Fi (modo Access Point).

> Documentação referente ao commit `f169fdc` (`Controle_PD`) na branch `main`.

---

## 1. Propósito e Arquitetura Geral

O firmware divide as tarefas de tempo real e de planejamento entre os dois núcleos do RP2350:

- **Core 0 (`src/Trekking_Core0.cpp`) — Tempo real, sensoriamento e atuação:**
  - Inicializa sincronização entre núcleos (`mutex_rota`, `mutex_sensores`, `cs_estado`), sensores, ponte H (PWM), PIO0 para os encoders e um timer periódico de 10 ms (`odometria_timer_callback`) para atualizar a posição estimada `(pos_x_global, pos_y_global)`.
  - Lê a IMU **ICM-20948** (SPI0) a cada 2 ms (500 Hz) para integrar o ângulo de guinada (`yaw_global`).
  - Lê três sensores de distância ToF (**VL53L1X** frontal e dois **VL53L0X** laterais) via I2C0 a cada 10 ms.
  - Lê o sensor de cor **TCS34725** via I2C1 a cada 25 ms.
  - Executa a malha de controle a cada 10 ms (100 Hz), dividida em duas fases:
    1. **Fase 1 — Varredura inicial (`estado_corrida` 0, 1 e 2):** gira no próprio eixo para +45° (135° globais), depois -45° (45° globais) e, por fim, alinha-se ao primeiro ponto da rota calculada pelo A\*.
    2. **Fase 2 — Navegação PD (`estado_corrida >= 3`):** segue a rota usando um ponto de *lookahead* (+3 células), aplica controle PD linear e angular com compensação de zona morta e limitação de PWM, dispara recálculo se o erro lateral exceder `150 mm` e para ao ficar a menos de `60 mm` do objetivo final.

- **Core 1 (`src/Trekking_Core1.cpp`) — Mapeamento, planejamento e telemetria:**
  - Inicializa o Wi-Fi da Pico 2 W em modo Access Point e sobe um servidor TCP/HTTP na porta `80` (`lib/wifi.cpp`).
  - A cada 100 ms, obtém um snapshot da pose e das leituras ToF, projeta 3 raios por sensor no mapa de ocupação `40×40` (`2000×2000 mm`, resolução `50 mm/célula`) via algoritmo de linha de Bresenham com histerese (`lib/mapeamento.h`), atualiza os dados de telemetria e verifica se algum ponto da rota atual foi obstruído.
  - Quando `flag_recalcular_rota` está ativa, executa a busca **A\*** (`lib/navegacao.cpp`) considerando um robô de tamanho `2×2` células até o ponto de destino configurado (`poi_x`, `poi_y`) e atualiza `rota_atual_global` e `rota_wifi_grid`.

---

## 2. Estrutura de Diretórios e Papel dos Módulos

```text
.
├── CMakeLists.txt             # Definição do alvo Trekking, SDK 2.2.0, placa pico2_w e bibliotecas
├── pico_sdk_import.cmake      # Script oficial para localizar ou baixar o Raspberry Pi Pico SDK
├── .gitignore                 # Ignora diretório build/ mantendo .vscode/*
├── .vscode/                   # Configurações da extensão Raspberry Pi Pico, CMake/Ninja, OpenOCD e debug
│   ├── c_cpp_properties.json  # Configuração de IntelliSense (compilador ARM e compile_commands.json)
│   ├── cmake-kits.json        # Kit CMake integrado aos comandos da extensão Raspberry Pi Pico
│   ├── extensions.json        # Extensões recomendadas do VS Code
│   ├── launch.json            # Perfis de depuração Cortex-Debug via OpenOCD (interno e externo)
│   ├── settings.json          # Variáveis de ambiente PICO_SDK_PATH/PICO_TOOLCHAIN_PATH e Ninja
│   └── tasks.json             # Tarefas de build (Ninja), gravação (picotool) e flash/reset (OpenOCD)
├── src/
│   ├── Trekking_Core0.cpp     # Entrada principal (main), encoders/odometria, sensores e malha PD
│   └── Trekking_Core1.cpp     # Entrada do Core 1 (core1_main), mapeamento ToF, A* e atualização Wi-Fi
└── lib/
    ├── shared_data.h          # Declaração dos mutexes, critical_section e variáveis compartilhadas (IPC)
    ├── encoder.pio            # Programa PIO em assembly para decodificação de encoder em quadratura
    ├── mapeamento.h           # Grid 40x40 (int8_t), conversões mm<->grid e raycasting de Bresenham
    ├── navegacao.h            # Interface do planejador A* e limiar de obstáculo
    ├── navegacao.cpp          # Implementação do A* (8 direções, colisão 2x2) e verificação de bloqueio
    ├── sensor_IMU.h           # Interface da IMU
    ├── sensor_IMU.cpp         # Driver SPI0 do ICM-20948, calibração de bias/inclinação e integração de yaw
    ├── sensor_TOF.h           # Interface do conjunto de sensores ToF
    ├── sensor_TOF.cpp         # Inicialização via XSHUT, reendereçamento I2C0 e leitura dos 3 ToFs
    ├── sensor_cor.h           # Interface do sensor de cor e detecção de placa amarela
    ├── sensor_cor.cpp         # Driver I2C1 do TCS34725 e função detectar_placa_amarela()
    ├── I2C.h / I2C.cpp        # Wrapper C++ estilo Arduino/Wire sobre hardware_i2c do Pico SDK
    ├── VL53L0X.h / VL53L0X.cpp# Driver C++ do sensor VL53L0X (adaptado da API ST STSW-IMG005)
    ├── VL53L1X.h / VL53L1X.cpp# Driver C++ do sensor VL53L1X (adaptado da API ST ULD)
    ├── wifi.h / wifi.cpp      # Configuração do Access Point (CYW43) e servidor HTTP lwIP (porta 80)
    └── LWIPOPTS.H             # Parâmetros bare-metal (NO_SYS=1) e buffers TCP/RAM do lwIP
```

---

## 3. Dependências, Requisitos de Ambiente e Hardware

### Software e Toolchain (conforme `CMakeLists.txt` e `.vscode/`)

| Componente | Versão / Configuração no repositório | Origem |
| :--- | :--- | :--- |
| **Placa alvo (`PICO_BOARD`)** | `pico2_w` (Raspberry Pi Pico 2 W — RP2350) | `CMakeLists.txt:23` |
| **Raspberry Pi Pico SDK** | `2.2.0` | `CMakeLists.txt:15`, `.vscode/settings.json` |
| **Toolchain ARM GNU** | `14_2_Rel1` (`arm-none-eabi-gcc`/`g++`) | `CMakeLists.txt:16`, `.vscode/settings.json` |
| **Padrões de linguagem** | C11 / C++17 | `CMakeLists.txt:5-6` |
| **CMake** | Mínimo `3.13` (`v3.31.5` configurado no VS Code) | `CMakeLists.txt:3`, `.vscode/settings.json:19` |
| **Ninja** | `v1.12.1` | `.vscode/settings.json:39`, `.vscode/tasks.json:8` |
| **picotool** | `2.2.0-a4` | `CMakeLists.txt:17`, `.vscode/tasks.json:23` |
| **OpenOCD** | `0.12.0+dev` (interface `cmsis-dap.cfg`, opcional para debug/flash SWD) | `.vscode/tasks.json:41`, `.vscode/launch.json:11` |
| **Extensões VS Code** | `raspberry-pi.raspberry-pi-pico`, `ms-vscode.cpptools`, `ms-vscode.cpptools-extension-pack`, `marus25.cortex-debug`, `ms-vscode.vscode-serial-monitor` | `.vscode/extensions.json` |

### Bibliotecas do Pico SDK Linkadas (`CMakeLists.txt:69-79`)

- `pico_stdlib` (com `stdio` via USB habilitado e UART desabilitada em `CMakeLists.txt:65-66`)
- `pico_multicore`
- `pico_cyw43_arch_lwip_threadsafe_background`
- `hardware_spi`, `hardware_i2c`, `hardware_pio`, `hardware_pwm`, `hardware_timer`
- `hardware_dma` *(linkada no `CMakeLists.txt`, sem uso direto no código atual)*

### Requisitos de Hardware e Mapeamento de Pinos (extraído do código)

| Subsistema | Componente | Interface / Periférico | Pinos GPIO | Detalhes no código |
| :--- | :--- | :--- | :--- | :--- |
| **Controlador** | Raspberry Pi Pico 2 W | RP2350 + Wi-Fi CYW43 | — | `CMakeLists.txt:23` |
| **Motor Esquerda (A)** | Ponte H | PWM + 2× GPIO direção | PWM `1`, DIR1 `3`, DIR2 `2` | `src/Trekking_Core0.cpp:49-51` |
| **Motor Direita (B)** | Ponte H | PWM + 2× GPIO direção | PWM `10`, DIR1 `8`, DIR2 `9` | `src/Trekking_Core0.cpp:53-55` |
| **Encoder Direita** | Quadratura (pull-up) | `pio0` (`sm_dir`) | Base `20` (`20` e `21`) | `src/Trekking_Core0.cpp:45`, `lib/encoder.pio:38-45` |
| **Encoder Esquerda** | Quadratura (pull-up) | `pio0` (`sm_esq`) | Base `26` (`26` e `27`) | `src/Trekking_Core0.cpp:46`, `lib/encoder.pio:38-45` |
| **IMU** | ICM-20948 (`WHO_AM_I=0xEA`) | `spi0` @ 1 MHz | MISO `16`, CS `17`, SCK `18`, MOSI `19` | `lib/sensor_IMU.cpp:7-11,86,105` |
| **ToF Frontal** | VL53L1X | `i2c0` @ 400 kHz | SDA `4`, SCL `5`, XSHUT `11` | Reendereçado `0x29` → `0x32` (`lib/sensor_TOF.cpp:9-18`) |
| **ToF Esquerdo (+30°)** | VL53L0X (S1) | `i2c0` @ 400 kHz | SDA `4`, SCL `5`, XSHUT `12` | Reendereçado → `0x30` (`lib/sensor_TOF.cpp:14,19`, `Trekking_Core1.cpp:47`) |
| **ToF Direito (-30°)** | VL53L0X (S2) | `i2c0` @ 400 kHz | SDA `4`, SCL `5`, XSHUT `13` | Reendereçado → `0x31` (`lib/sensor_TOF.cpp:15,20`, `Trekking_Core1.cpp:52`) |
| **Sensor de Cor** | TCS34725 | `i2c1` @ 400 kHz | SDA `6`, SCL `7` | Endereço `0x29` (`lib/sensor_cor.cpp:5,11-12,20`) |

> **Parâmetros mecânicos codificados (`src/Trekking_Core0.cpp:60-64`):** raio da roda `15.0 mm`, redução do motor `10.0`, `14.0` pulsos por volta do motor (`PPR_TOTAL = 140.0`).
> **Informação não encontrada no repositório:** modelo exato da ponte H, tensão/tipo de bateria, diagrama elétrico/esquemático e lista completa de materiais (BOM).

---

## 4. Instalação, Compilação e Execução

> **Atenção (sistemas *case-sensitive*, como Linux):** no estado atual do repositório, há divergências de maiúsculas/minúsculas entre nomes de arquivos reais e referências no build/código (`CMakeLists.txt:47` usa `lib/sensor_imu.cpp` para `lib/sensor_IMU.cpp`; `src/Trekking_Core0.cpp:11,13` e `lib/sensor_IMU.cpp:1` incluem `"sensor_tof.h"` e `"sensor_imu.h"`; e `lib/LWIPOPTS.H` está em maiúsculas). O projeto foi configurado para compilar via extensão Raspberry Pi Pico no VS Code em ambiente *case-insensitive* (Windows). Em Linux, a compilação falhará enquanto esses nomes não forem padronizados (ver `MELHORIAS.md`).

### Opção A — Via VS Code e Extensão Oficial Raspberry Pi Pico (fluxo configurado no repositório)

1. Instale o **VS Code** e a extensão **`raspberry-pi.raspberry-pi-pico`** (e demais extensões listadas em `.vscode/extensions.json`).
2. Abra a pasta raiz do repositório no VS Code. A extensão gerencia automaticamente em `~/.pico-sdk/` (ou `%USERPROFILE%\.pico-sdk\` no Windows) o Pico SDK `2.2.0`, toolchain `14_2_Rel1`, CMake `v3.31.5`, Ninja `v1.12.1`, `picotool` `2.2.0-a4` e OpenOCD `0.12.0+dev`, conforme `.vscode/settings.json` e `CMakeLists.txt:9-21`.
3. Com `"raspberry-pi-pico.cmakeAutoConfigure": true` (`.vscode/settings.json:36`), a pasta `build/` é configurada automaticamente com o gerador `Ninja`.
4. Execute a tarefa de compilação **`Compile Project`** (`.vscode/tasks.json:5-19`), que invoca:
   ```bash
   ninja -C build
   ```
   A diretiva `pico_add_extra_outputs(Trekking)` (`CMakeLists.txt:81`) gera os artefatos de firmware na pasta `build/` (incluindo `Trekking.elf` e `Trekking.uf2`).
5. **Gravação e execução na Pico 2 W:**
   - **Via USB (`picotool`):** coloque a placa em modo BOOTSEL (ou com suporte a reset via picotool) e execute a tarefa **`Run Project`** (`.vscode/tasks.json:21-37`), que executa:
     ```bash
     picotool load <caminho-do-alvo> -fx
     ```
   - **Via SWD / CMSIS-DAP (`OpenOCD`):** utilize a tarefa **`Flash`** (`.vscode/tasks.json:39-56`) ou inicie uma sessão de depuração com **`Pico Debug (Cortex-Debug)`** (`.vscode/launch.json:5-29`).

### Opção B — Via Linha de Comando (CMake + Ninja)

Com o Pico SDK `2.2.0`, ARM GNU Toolchain (`arm-none-eabi-*`), CMake e Ninja disponíveis no ambiente (ou usando `PICO_SDK_FETCH_FROM_GIT=1`, suportado em `pico_sdk_import.cmake:33-56`):

```bash
export PICO_SDK_PATH=/caminho/para/pico-sdk
cmake -G Ninja -B build -DPICO_BOARD=pico2_w
ninja -C build
```

Para gravar via `picotool` (conforme `.vscode/tasks.json:23-28`):

```bash
picotool load build/Trekking.uf2 -fx
```

### Monitoramento e Telemetria em Execução

- **Console Serial USB:** o `stdio` está ativado em USB (`CMakeLists.txt:66`), exibindo mensagens de inicialização da IMU (`WHO_AM_I` em `lib/sensor_IMU.cpp:102-110`) e logs de depuração do `VL53L0X` (`lib/VL53L0X.cpp:74-292`). Pode ser acompanhado via `ms-vscode.vscode-serial-monitor`.
- **Painel Web (Wi-Fi AP):** ao iniciar o Core 1, a Pico 2 W cria uma rede Wi-Fi WPA2 em modo Access Point (`lib/wifi.cpp:120`) e inicia um servidor HTTP na porta `80` (`lib/wifi.cpp:124`) que retorna o mapa ASCII `40×40` (legenda: `R` robô, `#` obstáculo, `+` rota A\*, `.` espaço livre) e telemetria de pose, sensores ToF e erros PD, com atualização automática a cada 2 segundos.

---

## 5. Configurações Necessárias

Todas as configurações atuais residem diretamente nos arquivos-fonte (não há arquivo `.env` ou sistema de configuração externa no repositório):

- **Credenciais do Access Point Wi-Fi (`lib/wifi.cpp:120`):** defina o `<SSID>` e a `<SENHA_WPA2>` desejados na chamada `cyw43_arch_enable_ap_mode(...)` antes de compilar. **Não mantenha credenciais reais versionadas em repositórios públicos.**
- **Rede / Endereçamento IP do Access Point:** o código não configura endereço IP estático explícito nem inicializa um servidor DHCP (`lib/wifi.cpp:118-129`). A comunicação HTTP ocorre na porta `80` sobre a configuração de interface padrão do modo AP do Pico SDK/CYW43; caso o dispositivo cliente não receba endereço automaticamente, configure um IP compatível na sub-rede padrão do AP ou adicione um servidor DHCP ao firmware.
- **Coordenada de Destino (POI) (`src/Trekking_Core1.cpp:13-14`):** ajuste `poi_x` e `poi_y` (em milímetros, atualmente `100.0f` e `800.0f`).
- **Pose Inicial (`src/Trekking_Core0.cpp:22-24`):** `pos_x_global`, `pos_y_global` e `yaw_global` (em milímetros e graus).
- **Constantes Mecânicas e de Controle PD (`src/Trekking_Core0.cpp:60-73,87`):** `RAIO_RODA_MM`, `REDUCAO_MOTOR`, `PULSOS_POR_VOLTA_MOTOR`, `KP_LINEAR`, `KD_LINEAR`, `KP_ANGULAR`, `KD_ANGULAR`, `PWM_MAX_TESTE`, `PWM_MIN_MOVER` e `PWM_VARREDURA`.
- **Parâmetros do Mapa e Obstáculos (`lib/mapeamento.h:11-19`, `lib/navegacao.h:8`):** `MAP_SIZE_MM` (`2000.0f`), `MAP_RESOLUTION_MM` (`50.0f`), `PESO_OCUPADO`, `PESO_LIVRE` e `LIMIAR_OBSTACULO` (`50`).
- **Calibração da IMU (`lib/sensor_IMU.cpp:46-82`):** o robô deve permanecer **completamente imóvel** durante a inicialização (500 amostras × 2 ms ≈ 1 s) para medição do offset do giroscópio e da inclinação de montagem.

---

## 6. Limitações Conhecidas e Pendências Visíveis no Repositório

1. **Portabilidade de build (Windows vs. Linux):** nomes de arquivos/includes com capitalização inconsistente (`sensor_imu.cpp` vs `sensor_IMU.cpp`, `sensor_tof.h` vs `sensor_TOF.h`, `LWIPOPTS.H`) e tarefas `.vscode/` apontando para executáveis `.exe` impedem compilação e depuração diretas em Linux/macOS.
2. **Riscos críticos de estabilidade em tempo de execução:**
   - `calcular_A_star()` aloca ~20,8 KB de matrizes locais na stack do Core 1 (`lib/navegacao.cpp:48-50`), excedendo o tamanho padrão da stack do Core 1 no Pico SDK.
   - `idx_rota_global` não é reiniciado quando o Core 1 recalcula uma nova rota (`src/Trekking_Core1.cpp:83-93`).
   - Há acessos concorrentes sem sincronização entre Core 0, Core 1 e callbacks do lwIP (`mapa_grid`, `rota_wifi_grid`, `rota_atual_global` e `buffer[8192]` zero-copy).
3. **Sensor de cor não integrado à lógica de missão:** o TCS34725 é inicializado e lido a cada 25 ms (`src/Trekking_Core0.cpp:284-287`), mas suas leituras são descartadas e `detectar_placa_amarela()` (`lib/sensor_cor.cpp:52`) nunca é chamada.
4. **Missão limitada a um único ponto fixo:** apenas um destino `(poi_x, poi_y)` hardcoded em `src/Trekking_Core1.cpp:13-14`, sem sequência de múltiplos alvos nem reconfiguração via rede.
5. **Ausência de proteções físicas e de falha:** não há botão de partida/parada de emergência (os motores iniciam automaticamente após o boot e calibração da IMU), não há watchdog de hardware, e falhas na IMU (`WHO_AM_I != 0xEA`) ou no barramento I2C podem travar o firmware indefinidamente.
6. **Ausência de servidor DHCP no modo AP:** clientes Wi-Fi conectados ao AP não recebem IP automaticamente pelo firmware atual.
7. **Sem testes automatizados, CI/CD ou arquivo de licença:** não existem testes unitários, workflows de integração contínua nem arquivo `LICENSE` no repositório.

Para o diagnóstico completo linha a linha e plano de correção priorizado, consulte [MELHORIAS.md](MELHORIAS.md).
