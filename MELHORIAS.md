# Plano Técnico de Melhorias — MiniTrekking

Análise técnica completa do repositório no commit `f169fdc` (`Controle_PD`, branch `main`), priorizada em quatro níveis (**Crítico**, **Alto**, **Médio** e **Baixo**).

> **Legenda de esforço estimado:**
> - **P (Pequeno):** até 2 horas
> - **M (Médio):** 0,5 a 2 dias
> - **G (Grande):** 2 a 5+ dias

---

## 1. Prioridade Crítica (Correção Imediata)

### C1. Estouro de pilha (Stack Overflow) iminente no Core 1 em `calcular_A_star`
- **Localização:** `lib/navegacao.cpp:48-50`, `CMakeLists.txt:69-79`
- **Problema concreto:** A função `calcular_A_star()` aloca na **stack** do Core 1 três matrizes locais de `40×40`: `bool fechado[40][40]` (1.600 B), `int custo_g[40][40]` (6.400 B) e `std::pair<int, int> pai[40][40]` (12.800 B), totalizando **~20,8 KB** (sem contar a pilha de chamadas e a `std::priority_queue`). O `CMakeLists.txt` não aumenta `PICO_CORE1_STACK_SIZE` (padrão do Pico SDK: 2 KB), gerando risco direto de corrupção de memória e *HardFault* no Core 1 assim que o A\* executa.
- **Ação recomendada:** Mover `fechado`, `custo_g` e `pai` para buffers `static` (reutilizados e zerados a cada chamada no Core 1) ou compactar os tipos (ex.: `uint16_t` para custos e `int8_t`/`uint8_t` para coordenadas do pai, reduzindo para ~6,4 KB estáticos). Adicionalmente, avaliar configuração explícita de stack via `PICO_CORE1_STACK_SIZE` no `CMakeLists.txt` se necessário.
- **Esforço estimado:** **P** (1–2 horas)

### C2. Condições de corrida (Data Races) entre Core 0, Core 1 e callbacks do lwIP
- **Localização:** `src/Trekking_Core0.cpp:346,361-365,420-421`, `src/Trekking_Core1.cpp:69,84,87-90`, `lib/mapeamento.h:44,61`, `lib/shared_data.h:21-30`, `lib/wifi.cpp:53,65-85,94-98`
- **Problema concreto:**
  1. `src/Trekking_Core0.cpp:346` lê `rota_atual_global.empty()`, `rota_atual_global.size()` e `flag_recalcular_rota` **fora** de `mutex_rota`, concorrendo com `rota_atual_global = nova_rota` no Core 1 (`src/Trekking_Core1.cpp:84`). Acesso concorrente sem lock a `std::vector` é *Undefined Behavior* (pode ler ponteiro/tamanho inválido durante realocação).
  2. `mapa_grid` (`lib/mapeamento.h:44,61`) e `rota_wifi_grid` (`src/Trekking_Core1.cpp:87-90`) são escritos no Core 1 e lidos sem qualquer sincronização dentro de `http_recv_callback` (`lib/wifi.cpp:76,78,80`), que executa em contexto assíncrono do `pico_cyw43_arch_lwip_threadsafe_background`.
  3. `lib/wifi.cpp:65-66,94-96` lê `pos_x_global`, `pos_y_global`, `yaw_global`, `erro_dist_global`, `erro_ang_global` e `tof_*_global` sem `cs_estado` ou mutex; além disso, `erro_dist_global` e `erro_ang_global` são gravados sob `mutex_rota` (`src/Trekking_Core0.cpp:361-362`) e sem lock (`src/Trekking_Core0.cpp:420-421`), contradizendo `lib/shared_data.h:21` ("Protegidos por mutex_sensores").
  4. `lib/wifi.cpp:53,98` passa `static char buffer[8192]` para `tcp_write(..., 0)` (zero-copy, sem `TCP_WRITE_FLAG_COPY`). Se uma segunda requisição HTTP chegar antes de a primeira concluir o envio TCP, o conteúdo ainda referenciado pelo lwIP será corrompido.
- **Ação recomendada:**
  - Envolver toda leitura/escrita de `rota_atual_global` e `flag_recalcular_rota` em `mutex_rota` (ou usar `std::atomic<bool>` para a flag).
  - Criar uma estrutura de snapshot de telemetria (com *double buffering* ou cópia protegida dentro de `cyw43_arch_lwip_begin()`/`end()` no Core 1) para que `http_recv_callback` leia apenas dados imutáveis/sincronizados, sem acessar `mapa_grid` ou `cs_estado` diretamente.
  - Alocar buffer por conexão (ou controlar estado de envio ativo e/ou usar `TCP_WRITE_FLAG_COPY` respeitando `tcp_sndbuf(tpcb)`).
- **Esforço estimado:** **M** (1–1,5 dia)

### C3. `idx_rota_global` nunca é zerado ao recalcular uma nova rota no Core 1
- **Localização:** `src/Trekking_Core0.cpp:34,346,354,374`, `src/Trekking_Core1.cpp:83-93`, `lib/shared_data.h:28-31`
- **Problema concreto:** `idx_rota_global` só existe em `src/Trekking_Core0.cpp:34` (não está declarado em `lib/shared_data.h`). Quando o Core 1 calcula e substitui `rota_atual_global = nova_rota` (`src/Trekking_Core1.cpp:84`), `idx_rota_global` mantém o índice da rota antiga. Se a nova rota for mais curta que `idx_rota_global` (ou após atingir um destino anterior em `src/Trekking_Core0.cpp:374`, onde `idx_rota_global = rota_atual_global.size()`), a condição `idx_rota_global < rota_atual_global.size()` (`src/Trekking_Core0.cpp:346,354`) será falsa e o robô ficará parado ou pulará todo o trecho inicial da nova rota.
- **Ação recomendada:** Exportar `idx_rota_global` em `lib/shared_data.h` (protegido por `mutex_rota`) e atribuir `idx_rota_global = 0;` dentro da seção crítica de `mutex_rota` em `src/Trekking_Core1.cpp:83-93` sempre que `rota_atual_global` for substituída.
- **Esforço estimado:** **P** (30 minutos)

### C4. Incompatibilidade de capitalização (*case-sensitivity*) quebra compilação em Linux/CI
- **Localização:** `CMakeLists.txt:47`, `src/Trekking_Core0.cpp:11,13`, `lib/sensor_IMU.cpp:1`, `lib/LWIPOPTS.H:1`
- **Problema concreto:**
  - `CMakeLists.txt:47` referencia `lib/sensor_imu.cpp`, mas o arquivo no repositório é `lib/sensor_IMU.cpp`.
  - `src/Trekking_Core0.cpp:11` inclui `"sensor_tof.h"`, mas o arquivo é `lib/sensor_TOF.h`.
  - `src/Trekking_Core0.cpp:13` e `lib/sensor_IMU.cpp:1` incluem `"sensor_imu.h"`, mas o arquivo é `lib/sensor_IMU.h`.
  - `lib/LWIPOPTS.H` está em maiúsculas, mas o Pico SDK/lwIP busca `"lwipopts.h"` em minúsculas.
  Em sistemas de arquivos *case-sensitive* (Linux, containers Docker, GitHub Actions Ubuntu), o build falha imediatamente.
- **Ação recomendada:** Padronizar nomes de arquivos e diretivas `#include` em minúsculas (`sensor_imu.h/.cpp`, `sensor_tof.h/.cpp`, `lwipopts.h`) usando `git mv` e atualizar `CMakeLists.txt` e os `#include`s correspondentes.
- **Esforço estimado:** **P** (30 minutos)

### C5. Leitura de encoder via `pio_sm_exec` pode ler registrador `X` invertido (`~x`)
- **Localização:** `src/Trekking_Core0.cpp:133-137,140-152`, `lib/encoder.pio:13-16,23-26`
- **Problema concreto:** Para incrementar `X` em PIO, `lib/encoder.pio` executa `mov x, ~x` (`L13`/`L23`), `jmp x--` (`L14`/`L24`) e novamente `mov x, ~x` (`L16`/`L26`). Entretanto, `get_encoder_count()` (`src/Trekking_Core0.cpp:133-137`) injeta `in x, 32` e `push` via `pio_sm_exec()` assincronamente durante o callback de timer de 10 ms (`src/Trekking_Core0.cpp:144-145`). Se a interrupção ocorrer entre os dois `mov x, ~x`, o valor retornado será `~contagem` (erro na casa de bilhões de pulsos), corrompendo permanentemente `pos_x_global` e `pos_y_global`. Além disso, `get_encoder_count()` não drena eventuais resíduos do RX FIFO antes da leitura.
- **Ação recomendada:** Substituir `lib/encoder.pio` pelo programa oficial `quadrature_encoder.pio` do `pico-examples` (que usa tabela de transição de estados com decremento/incremento atômico ou envia `X` continuamente para o RX FIFO via DMA/autopush seguro) e drenar o FIFO corretamente antes de ler.
- **Esforço estimado:** **M** (0,5 dia)

### C6. Loops infinitos e chamadas I2C/SPI bloqueantes sem timeout podem travar o robô
- **Localização:** `lib/VL53L1X.cpp:12,16,143-145,193-194,545-547,571-573,597-599`, `lib/VL53L0X.cpp:50,914,1043`, `lib/sensor_TOF.cpp:96-98,106-108`, `lib/I2C.cpp:63,83,93`, `lib/sensor_cor.cpp:16,43-44`, `lib/sensor_IMU.cpp:105-112`
- **Problema concreto:**
  - `lib/VL53L1X.cpp:143-145,545-547,571-573,597-599` executam `do { status = VL53L1X_CheckForDataReady(dev, &tmp); } while (tmp == 0);` sem timeout, sem verificar `status != 0` e com `tmp` não inicializado caso `status != 0` em `lib/VL53L1X.cpp:193-194`.
  - `lib/VL53L0X.cpp:50` inicia `io_timeout = 0` (timeout desabilitado), e `setTimeout(50)` só é chamado **após** `sensor.init()` (`lib/sensor_TOF.cpp:96-98,106-108`); se um VL53L0X falhar durante `init()`, os loops em `lib/VL53L0X.cpp:914` e `1043` travam para sempre.
  - `lib/I2C.cpp:63,83,93`, `lib/VL53L1X.cpp:12,16` e `lib/sensor_cor.cpp:16,43-44` usam `i2c_write_blocking` / `i2c_read_blocking` sem limite de tempo (em vez de `*_timeout_us`), travando o Core 0 em caso de *bus lockup*.
  - `lib/sensor_IMU.cpp:105-112` entra em `while(true)` infinito se `WHO_AM_I != 0xEA`, impossibilitando recuperação ou telemetria de erro.
- **Ação recomendada:** Migrar chamadas I2C para `i2c_write_timeout_us` / `i2c_read_timeout_us`, chamar `setTimeout(...)` antes de `VL53L0X::init()`, adicionar limites de tempo e checagem de `status` em todos os loops de polling do `VL53L1X.cpp`, e retornar `bool` de `imu_init()` para o chamador tratar a falha (parando motores e reportando erro via LED/USB/Wi-Fi).
- **Esforço estimado:** **M** (1 dia)

### C7. Credenciais Wi-Fi hardcoded e vulnerabilidades no parser/buffer HTTP
- **Localização:** `lib/wifi.cpp:41-52,91-96,113-116,120`
- **Problema concreto:**
  - `lib/wifi.cpp:120` contém o SSID e a senha WPA2 em texto claro versionados diretamente no repositório Git.
  - `lib/wifi.cpp:41-52` chama `strncmp(request, "GET /favicon", 12)` e `strncmp(request, "GET", 3)` sem validar `p->len >= 12` / `p->len >= 3` — um pacote TCP curto provoca leitura fora dos limites do buffer (`out-of-bounds read`).
  - `lib/wifi.cpp:91-96` usa `sprintf(ptr, ...)` sem checagem do espaço restante em `buffer[8192]` (risco de buffer overflow caso `MAP_CELLS` ou o HTML cresçam).
  - Não há callback `tcp_err()` registrado em `http_accept_callback` (`lib/wifi.cpp:113-116`), nem proteção para `pbuf` fragmentado (`p->next`).
- **Ação recomendada:** Externalizar SSID e senha via definições de compilação/arquivo local ignorado no `.gitignore` (ex.: `wifi_credentials.h` com template `wifi_credentials.example.h`, e rotacionar a senha exposta no histórico). Validar `p->len` antes de inspecionar `p->payload`, substituir `strcpy`/`sprintf` por `snprintf` com controle de tamanho restante, e registrar callback `tcp_err()`.
- **Esforço estimado:** **P** (2 horas)

---

## 2. Prioridade Alta (Bugs Funcionais e Robustez)

### A1. Truncamento de `timeout_start_ms` (`uint16_t`) quebra timeouts do VL53L0X após 65,5 s
- **Localização:** `lib/VL53L0X.h:253`, `lib/VL53L0X.cpp:26,29`
- **Problema concreto:** `timeout_start_ms` é `uint16_t` (`lib/VL53L0X.h:253`), mas `startTimeout()` atribui o retorno `uint32_t` de `to_ms_since_boot(get_absolute_time())` (`lib/VL53L0X.cpp:26`). Em `checkTimeoutExpired()` (`lib/VL53L0X.cpp:29`), a subtração `(uint32_t)(to_ms_since_boot(...) - timeout_start_ms)` promove `timeout_start_ms` para `uint32_t`: após **65,535 segundos** de execução, a diferença passa a ser `>= 65536`, disparando falso timeout imediato sempre que qualquer loop de espera executar.
- **Ação recomendada:** Alterar o tipo de `timeout_start_ms` em `lib/VL53L0X.h:253` para `uint32_t` (ou manter a subtração explicitamente em aritmética `uint32_t`).
- **Esforço estimado:** **P** (15 minutos)

### A2. Reenvio duplicado de `_txBuffer` a cada leitura I2C em `I2C::requestFrom`
- **Localização:** `lib/I2C.cpp:59-71,82-90`, `lib/VL53L0X.cpp:340-345,355-360,371-376,403-408`
- **Problema concreto:** `I2C::endTransmission()` (`lib/I2C.cpp:59-71`) transmite `_txBuffer`, mas **não zera `_txBufferLength`**. Logo em seguida, `VL53L0X::readReg*()` e `readMulti()` chamam `bus->requestFrom(address, ...)` (`lib/VL53L0X.cpp:344,359,375,407`), que encontra `_txBufferLength > 0` (`lib/I2C.cpp:82`) e reenvia todo o `_txBuffer` novamente com `nostop = true`. Isso duplica o tráfego I2C em cada leitura dos dois VL53L0X e pode corromper registradores sensíveis a escrita/auto-incremento.
- **Ação recomendada:** Zerar `_txBufferLength = 0;` e `_txBufferIndex = 0;` ao final de `I2C::endTransmission()` (`lib/I2C.cpp:64`) e após o envio em `I2C::requestFrom()` (`lib/I2C.cpp:90`), além de suportar parâmetro opcional `bool sendStop` em `endTransmission(bool sendStop = true)` para *repeated start* padronizado.
- **Esforço estimado:** **P** (1 hora)

### A3. Configuração inválida do VL53L1X (`InterMeasurement` < `TimingBudget`) e ROI divergente
- **Localização:** `lib/sensor_TOF.cpp:81-87`
- **Problema concreto:** `lib/sensor_TOF.cpp:86-87` configura `VL53L1X_SetTimingBudgetInMs(dev_l1x, 100)` e em seguida `VL53L1X_SetInterMeasurementInMs(dev_l1x, 45)`. Pela especificação do VL53L1X (ST UM2510), o período *InterMeasurement* deve ser `>= TimingBudget` (recomendado `TimingBudget + 4 ms`); valores menores causam comportamento indefinido/perda de medições. Além disso, `lib/sensor_TOF.cpp:81-83` comenta redução para `4×4` (~15°), mas chama `VL53L1X_SetROI(dev_l1x, 8, 8)`.
- **Ação recomendada:** Ajustar a combinação para valores válidos (ex.: `TimingBudget = 33 ms` ou `50 ms` com `InterMeasurement = 40 ms` ou `55 ms`, ou `TimingBudget = 100 ms` com `InterMeasurement = 105 ms`) e alinhar o ROI (`4×4` vs `8×8`) aos offsets angulares usados no raycasting (`src/Trekking_Core1.cpp:36`).
- **Esforço estimado:** **P** (30 minutos + validação em bancada)

### A4. Bugs no controle PD: *derivative kick* em ±π, memória não resetada e PWM sem clamp
- **Localização:** `src/Trekking_Core0.cpp:103,121,130,377-384,419-423`
- **Problema concreto:**
  1. Em `src/Trekking_Core0.cpp:380`, `d_ang = e_ang - ultimo_erro_ang` não normaliza a diferença para `[-π, π]`. Se `e_ang` cruzar a fronteira ±180°, `d_ang` salta ~6,28 rad, gerando pulso violento nos motores.
  2. `ultimo_erro_dist` e `ultimo_erro_ang` não são reiniciados ao sair da varredura (`estado_corrida` 2 → 3), ao trocar de rota ou ao entrar no `else` de parada (`src/Trekking_Core0.cpp:419-423`), causando pico derivativo no ciclo seguinte.
  3. O cálculo assume `dt` constante de 10 ms (`src/Trekking_Core0.cpp:377-378`), ignorando o *jitter* introduzido pelas leituras I2C síncronas e espera de mutex.
  4. `set_motores()` (`src/Trekking_Core0.cpp:121,130`) usa `fabsf(pwm_esq)` (conversão float desnecessária em `int`) sem garantir clamp ao `wrap` do PWM (`255`, linha `103`).
- **Ação recomendada:** Normalizar `d_ang` para `[-π, π]`, resetar `ultimo_erro_dist`/`ultimo_erro_ang` (ou usar flag `primeiro_ciclo_pd`) nas transições de estado/rota, calcular `dt_real` em segundos para o termo D, e aplicar `std::clamp(abs(pwm), 0, 255)` em `set_motores()`.
- **Esforço estimado:** **P** (1–2 horas)

### A5. Inconsistência na orientação inicial (`yaw_global = 180°` vs `yaw_lido + 90°`)
- **Localização:** `src/Trekking_Core0.cpp:24,235,261,305-320`, `lib/sensor_IMU.cpp:16`
- **Problema concreto:** `yaw_global` nasce como `180.0f` (`src/Trekking_Core0.cpp:24`), mas a cada 2 ms recebe `yaw_lido + 90.0f` (`src/Trekking_Core0.cpp:261`), onde `yaw_internal` inicia em `0.0f` (`lib/sensor_IMU.cpp:16`). Assim, `yaw_global` salta de `180°` para `90°` na primeira leitura da IMU (valor assumido pela varredura em `src/Trekking_Core0.cpp:305-320`). Se `odometria_timer_callback` disparar antes da primeira leitura da IMU, integrará deslocamento na direção errada.
- **Ação recomendada:** Inicializar `yaw_global = 90.0f;` (ou definir uma constante única `YAW_INICIAL_GRAUS = 90.0f` compartilhada entre inicialização, offset da IMU e ângulos de varredura).
- **Esforço estimado:** **P** (15 minutos)

### A6. Defeitos lógicos no planejador A\* e na verificação de limites da rota
- **Localização:** `lib/navegacao.cpp:18-46,89-102`, `src/Trekking_Core1.cpp:88-90`
- **Problema concreto:**
  1. `lib/navegacao.cpp:42-43` recua `goal_x`/`goal_y` quando na borda `MAP_CELLS - 1`, mas **não** aplica o mesmo tratamento a `start_x`/`start_y`, fazendo `is_colisao_2x2(start_x, start_y)` (`L46`) abortar o A\* se o robô encostar na borda superior/direita.
  2. `is_colisao_2x2()` (`lib/navegacao.cpp:18-36`) checa `[cx..cx+1, cy..cy+1]` (assimétrico para +X/+Y), mas a penalidade de células suspeitas/desconhecidas (`lib/navegacao.cpp:89-96`) avalia somente a célula `[nx][ny]`, ignorando as outras 3 células ocupadas pelo robô.
  3. A heurística em `lib/navegacao.cpp:102` usa distância Manhattan `(abs(dx) + abs(dy)) * 10` junto com movimento em 8 direções (custo diagonal `14`). Como Manhattan superestima o custo real em diagonal (`20 > 14`), a heurística não é admissível e pode produzir rotas subótimas.
  4. `src/Trekking_Core1.cpp:88-90` escreve em `rota_wifi_grid[ponto.first][ponto.second]` sem validar limites `0 <= x, y < MAP_CELLS`.
- **Ação recomendada:** Tratar borda também para `start_x`/`start_y`, avaliar a penalidade máxima nas 4 células do footprint 2×2 (ou inflar obstáculos no grid de custo), trocar a heurística para distância octile (`10 * max(dx, dy) + 4 * min(dx, dy)`), e adicionar checagem de limites antes de escrever em `rota_wifi_grid`.
- **Esforço estimado:** **M** (0,5 dia)

### A7. Leituras inválidas do ToF apagam paredes reais e valores iniciais geram obstáculos fantasma
- **Localização:** `lib/sensor_TOF.cpp:123-133`, `lib/mapeamento.h:74-77`, `src/Trekking_Core0.cpp:26-28`, `src/Trekking_Core1.cpp:40-54`
- **Problema concreto:**
  - Quando o VL53L1X retorna um `status_range` de erro (`lib/sensor_TOF.cpp:131-133`), `dist_l1x` é forçado para `4000 mm`. No Core 1 (`src/Trekking_Core1.cpp:42`), `processar_leitura_tof(..., 3000)` interpreta `dist_mm >= 3000` (`lib/mapeamento.h:74-77`) como espaço livre e executa raycasting apagando células até 3 metros à frente — ou seja, **erros de sensor apagam paredes legítimas**.
  - As variáveis globais iniciais `dist_l1x_global = 2500`, `dist_s1_global = 600`, `dist_s2_global = 600` (`src/Trekking_Core0.cpp:26-28`) podem ser lidas pelo Core 1 antes da primeira medição válida; em particular, `2500 < 3000` registra um obstáculo inexistente a 2,5 m à frente.
- **Ação recomendada:** Retornar uma flag de validade por sensor (ou usar sentinela dedicada, ex.: `0` ou `0xFFFF`, ignorada pelo raycasting em vez de `4000`) para distinguir "leitura inválida/erro" de "sem obstáculo no alcance". Inicializar as distâncias globais como inválidas (`0`) até a primeira leitura bem-sucedida.
- **Esforço estimado:** **P** (1–2 horas)

### A8. Sensor de cor TCS34725 lido continuamente sem uso e sem validação de erro I2C
- **Localização:** `src/Trekking_Core0.cpp:217,243,284-287`, `lib/sensor_cor.cpp:16,39-50,52-74`
- **Problema concreto:** `color_update(c, r, g, b)` ocupa o barramento `i2c1` e o Core 0 a cada 25 ms, mas `c, r, g, b` nunca são utilizados e `detectar_placa_amarela()` (`lib/sensor_cor.cpp:52`) é código morto. Além disso, `lib/sensor_cor.cpp:16,43-44` ignora o retorno de `i2c_write_blocking`/`i2c_read_blocking`; se o sensor não responder, `cor_data[8]` (`L40`) contém lixo de stack não inicializado.
- **Ação recomendada:** Verificar o retorno das operações I2C em `color_init()`/`color_update()` (retornando `bool` e zerando `cor_data` ou preservando última leitura válida) e integrar `detectar_placa_amarela()` à máquina de estados da corrida (ou desabilitar a leitura periódica enquanto não estiver em uso).
- **Esforço estimado:** **P** (1–2 horas)

### A9. Falta de tratamento de erros em `wifi_init_ap`, `tof_init`, PIO e bugs no driver `VL53L1X.cpp`
- **Localização:** `lib/wifi.cpp:119-127`, `lib/sensor_TOF.cpp:33-35,76,96,106`, `src/Trekking_Core0.cpp:226-235`, `lib/VL53L1X.h:9`, `lib/VL53L1X.cpp:11-17,43-58,313,335,345,561,576,612`
- **Problema concreto:**
  - `lib/wifi.cpp:124-126`: retorno de `tcp_bind()` não é verificado; `tcp_listen(pcb)` pode retornar `NULL` e `tcp_accept(pcb, ...)` é chamado sem checagem de ponteiro nulo. `cyw43_arch_init()` (`L119`) falha silenciosamente sem log.
  - `lib/sensor_TOF.cpp:76,96,106`: falhas de inicialização dos 3 sensores ToF são silenciadas, e `tof_update()` continua consultando sensores não inicializados (`is_data_ready_L1X` em `L33-35` ainda lê `status` não inicializado caso `VL53L1X_RdByte` falhe).
  - `src/Trekking_Core0.cpp:226-235`: retornos de `pio_add_program`, `pio_claim_unused_sm` e `add_repeating_timer_ms` não são verificados.
  - `lib/VL53L1X.cpp:11,15`: `Pico_I2CRead`/`Pico_I2CWrite` recebem `uint8_t len` (truncando `count + 2` se `count >= 254`, embora `VL53L1X_I2C_BUF_SIZE` seja `256` em `lib/VL53L1X.h:9`) e não checam `i2c_dev == NULL`; `VL53L1X_ReadMulti` (`L54`) executa `data[0] = reg;` inutilmente antes de ler.
  - `lib/VL53L1X.cpp:561,576`: `int16_t avgDist` acumula 50 amostras de distância (até 200.000 mm), sofrendo **integer overflow** em `int16_t` (máx. 32.767) se `VL53L1X_CalibrateOffset` for chamada.
  - `lib/VL53L1X.cpp:313,335,345,612`: divisões por `clockPLL`, `spNb`, `targetDistInMm` e `avgSpadNb` sem proteção contra zero (e truncamento `(uint16_t)tmp` na linha `313`).
- **Ação recomendada:** Checar todos os retornos de inicialização com logs diagnósticos e flags de disponibilidade (`l1x_ok`, `s1_ok`, `s2_ok`, `wifi_ok`); corrigir `int32_t avgDist`, tipo `size_t`/`uint16_t` para `len`, proteção contra divisão por zero e `NULL` em `VL53L1X.cpp` e `wifi.cpp`.
- **Esforço estimado:** **M** (0,5–1 dia)

---

## 3. Prioridade Média (Arquitetura, Confiabilidade e Dívida Técnica)

### M1. Código monolítico no Core 0 e acoplamento via `extern` manuais
- **Localização:** `src/Trekking_Core0.cpp:18-430`, `lib/wifi.cpp:8-27`, `lib/wifi.h:5`, `lib/navegacao.cpp:8`
- **Problema concreto:**
  - `src/Trekking_Core0.cpp` mistura infraestrutura IPC, configuração de pinos, driver de ponte H, leitura de encoders, odometria, cálculo de erro de trajetória, máquina de estados e controlador PD.
  - `lib/wifi.cpp:8-17` redeclara variáveis globais `extern` manualmente em vez de incluir `shared_data.h`; `lib/wifi.cpp:23-27` recebe `x, y, yaw` em `wifi_atualizar_dados()` e os descarta sem uso.
  - `lib/wifi.h:5` hardcoda `[40][40]` em vez de usar `MAP_CELLS` (`lib/mapeamento.h:14`).
  - `lib/navegacao.cpp:8` redefine `#define LIMIAR_OBSTACULO 50` já presente em `lib/navegacao.h:8`.
- **Ação recomendada:** Extrair módulos coesos (`motores.h/.cpp`, `odometria.h/.cpp`, `controle_pd.h/.cpp`, `config_pins.h`), centralizar todo o estado compartilhado em `shared_data.h/.cpp` (preferencialmente encapsulado em structs com getters/setters thread-safe), remover redefinições duplicadas e corrigir a assinatura/implementação de `wifi_atualizar_dados()`.
- **Esforço estimado:** **G** (2–3 dias)

### M2. Ausência de servidor DHCP no modo Access Point
- **Localização:** `lib/wifi.cpp:118-129`, `lib/LWIPOPTS.H:32`
- **Problema concreto:** O firmware habilita o modo AP via `cyw43_arch_enable_ap_mode()` (`lib/wifi.cpp:120`) e liga `LWIP_DHCP 1` (`lib/LWIPOPTS.H:32`, que corresponde ao cliente DHCP do lwIP), mas não inicializa um servidor DHCP. Dispositivos móveis/notebooks conectados à rede AP podem falhar ao obter endereço IP automaticamente sem configuração manual de IP estático.
- **Ação recomendada:** Integrar o módulo `dhcpserver` (padrão do `pico-examples/pico_w/wifi/access_point`) em `wifi_init_ap()` para atribuir IPs automaticamente aos clientes conectados e documentar a porta/endpoint no console USB.
- **Esforço estimado:** **M** (0,5 dia)

### M3. IMU ICM-20948: drift de integração pura, reset de banco, SPI implícito e aritmética `double`
- **Localização:** `lib/sensor_IMU.cpp:14-16,75-86,98-127,130-149`
- **Problema concreto:**
  - `yaw_internal` (`lib/sensor_IMU.cpp:147`) usa apenas integração de Euler do giroscópio, acumulando *drift* angular ao longo da corrida (sem fusão com o magnetômetro interno AK09916 ou integração trapezoidal) e sem normalização periódica (`wrap`).
  - `imu_init()` lê `WHO_AM_I` (`0x00`, linha `99`) sem antes garantir seleção do Banco 0 (`REG_BANK_SEL = 0x7F -> 0x00`) nem resetar o chip (`PWR_MGMT_1`): após um soft reset da Pico 2 W com o sensor ainda alimentado em outro banco, `WHO_AM_I` falha falsamente.
  - `spi_init()` (`L86`) não chama `spi_set_format()` explicitamente; `GYRO_CONFIG_1 = 0x19` (`L124`) usa número mágico sem constantes documentadas.
  - `lib/sensor_IMU.cpp:75-81,143` chama `atan2`, `sqrt`, `sin`, `cos` e `fabs` (versões `double`) em vez de `atan2f`/`sqrtf`/`sinf`/`cosf`/`fabsf`, penalizando desempenho na FPU single-precision do Cortex-M33 (RP2350).
- **Ação recomendada:** Selecionar Banco 0 e realizar soft reset antes de ler `WHO_AM_I`, configurar `spi_set_format(SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST)`, substituir funções matemáticas `double` por `float`, usar constantes nomeadas para registradores/bitmasks e adotar integração trapezoidal (avaliando fusão com magnetômetro/odometria em etapa posterior).
- **Esforço estimado:** **M** (0,5–1 dia)

### M4. Dívida de build no `CMakeLists.txt` e configurações `.vscode/` presas ao Windows
- **Localização:** `CMakeLists.txt:34,52-56,76`, `.vscode/tasks.json:41,60,79`, `.vscode/launch.json:11`, `.vscode/c_cpp_properties.json:14,16-17`
- **Problema concreto:**
  - `CMakeLists.txt:34` mantém `file(GLOB ICM_DRIVER_SOURCES "lib/icm20948/*.c")` apontando para diretório inexistente no repositório.
  - `CMakeLists.txt:76` linka `hardware_dma`, não utilizada em nenhum fonte.
  - Não há ativação de warnings do compilador (`-Wall -Wextra`) para capturar bugs como variáveis não usadas (`c, r, g, b`), comparações signed/unsigned e redefinições de macros.
  - `.vscode/tasks.json:41,60,79`, `.vscode/launch.json:11` e `.vscode/c_cpp_properties.json:14` usam caminhos hardcoded com `.exe` (Windows-only), e `.vscode/c_cpp_properties.json:16-17` declara `c17`/`c++14` divergindo de `CMakeLists.txt:5-6` (`C 11`/`C++ 17`).
- **Ação recomendada:** Remover o `GLOB` obsoleto e `hardware_dma` (até ser usada de fato), adicionar `target_compile_options(Trekking PRIVATE -Wall -Wextra)`, remover `.exe` das configurações padrão do `.vscode/` (mantendo overrides no bloco `"windows"`) e alinhar padrões C/C++ no `c_cpp_properties.json`.
- **Esforço estimado:** **P** (1–2 horas)

### M5. Falta de segurança operacional: partida imediata, sem watchdog e parâmetros fixos
- **Localização:** `src/Trekking_Core0.cpp:22-24,67-73,212-238`, `src/Trekking_Core1.cpp:13-14`
- **Problema concreto:**
  - O robô liga os motores automaticamente logo após `sleep_ms(2000)` + calibração da IMU (~1 s), sem botão físico de *start/stop* ou trava de segurança.
  - Não utiliza `hardware_watchdog` para garantir desligamento dos motores/recuperação em caso de travamento de qualquer núcleo.
  - Pose inicial, único POI (`poi_x`, `poi_y`) e ganhos PD estão hardcoded, exigindo recompilação e regravação a cada ajuste de pista ou bancada.
- **Ação recomendada:** Adicionar botão de partida/parada (ou comando via HTTP) antes de habilitar `set_motores()`, habilitar `watchdog_enable()` com alimentação periódica segura e suportar lista de waypoints (POIs) e ajuste de parâmetros PD via cabeçalho de configuração dedicado ou endpoint HTTP protegido.
- **Esforço estimado:** **M** (1–2 dias)

### M6. Trigonometria e leitura PIO dentro da ISR com interrupções desabilitadas
- **Localização:** `src/Trekking_Core0.cpp:140-162`
- **Problema concreto:** `odometria_timer_callback` roda em contexto de interrupção de hardware (`repeating_timer`) e segura `critical_section_enter_blocking(&cs_estado)` (que desabilita IRQs no núcleo) durante chamadas `pio_sm_exec`, `cosf()` e `sinf()`, aumentando latência de interrupções (incluindo USB/CYW43).
- **Ação recomendada:** Reduzir o trabalho na ISR apenas para leitura rápida dos contadores/sinalização de flag (ou manter o cálculo trigonométrico fora da `critical_section`, atualizando apenas `pos_x_global` e `pos_y_global` dentro da seção crítica).
- **Esforço estimado:** **P** (1–2 horas)

### M7. Comentários desatualizados e logs de depuração em produção
- **Localização:** `lib/mapeamento.h:16-19`, `lib/VL53L0X.cpp:71-77,113-115,281-292`
- **Problema concreto:**
  - `lib/mapeamento.h:17` comenta peso livre `-5`, mas a linha `19` define `#define PESO_LIVRE -20`.
  - `lib/VL53L0X.cpp:71` inclui `<stdio.h>` no meio do arquivo (já há `<cstdio>` em `L14`) e mantém diversos `printf("[VL53L0X DEBUG] ...")` ativos em produção.
- **Ação recomendada:** Alinhar comentários ao código real, remover `#include <stdio.h>` duplicado e condicionar logs de depuração a uma macro (ex.: `#ifdef VL53L0X_DEBUG`).
- **Esforço estimado:** **P** (30 minutos)

---

## 4. Prioridade Baixa (Qualidade, Automação e Higiene de Código)

### B1. Ausência de testes unitários em host e pipeline de CI/CD
- **Localização:** Não encontrado no repositório (não existem diretórios `tests/`, `CTest` no `CMakeLists.txt` nem workflows em `.github/workflows/`).
- **Problema concreto:** Toda validação hoje depende de hardware físico e execução manual. Módulos puramente algorítmicos — `lib/mapeamento.h` (conversões e Bresenham), `lib/navegacao.cpp` (A\* e detecção de bloqueio), `calcular_erro_rota_otimizado()` (`src/Trekking_Core0.cpp:164-210`) e `detectar_placa_amarela()` (`lib/sensor_cor.cpp:52-74`) — não possuem cobertura automatizada, permitindo que regressões (como o erro de *case-sensitivity* ou bugs de borda do A\*) cheguem à `main`.
- **Ação recomendada:**
  1. Desacoplar a lógica pura de navegação/mapeamento/controle dos headers do Pico SDK e criar suíte de testes unitários executável em host Linux/Windows via CTest (ex.: Catch2 ou GoogleTest) cobrindo bordas de grid, recálculo de rota, wrap-around de ±π e detecção de cor.
  2. Adicionar workflow no GitHub Actions (`.github/workflows/ci.yml`) que execute build cruzado para `pico2_w` com o Pico SDK `2.2.0` + `arm-none-eabi-gcc` e rode os testes unitários a cada PR/push.
- **Esforço estimado:** **G** (2–3 dias)

### B2. Otimizações pontuais, includes redundantes e formatação
- **Localização:** `src/Trekking_Core0.cpp:249-268,370`, `lib/mapeamento.h:6`, `lib/sensor_TOF.cpp:4,54-56`, `CMakeLists.txt:59`
- **Problema concreto:**
  - `src/Trekking_Core0.cpp:370` usa `powf(alvo_final_x - px, 2)` em vez de multiplicação direta (`dx * dx + dy * dy`, já usada em `L181`), consumindo mais ciclos de CPU em microcontrolador.
  - `lib/mapeamento.h:6` e `lib/sensor_TOF.cpp:4` incluem `<stdio.h>` sem utilizar nenhuma função dele.
  - `lib/sensor_TOF.cpp:54-56` configura `gpio_pull_up` antes de `i2c_bus.begin()`, que repete exatamente a mesma chamada em `lib/I2C.cpp:18-19`.
  - `src/Trekking_Core0.cpp:249-268` possui indentação inconsistente dentro do `while (true)` em relação às linhas `270-428`.
  - `CMakeLists.txt:59` mantém versão fixa `"0.1"` sem versionamento semântico ou integração com tags Git.
- **Ação recomendada:** Trocar `powf(..., 2)` por multiplicação direta, remover includes e pull-ups redundantes e adotar `.clang-format` para formatação consistente.
- **Esforço estimado:** **P** (1 hora)

### B3. Modernização da telemetria Web (substituir `<meta refresh>` por JSON/Canvas)
- **Localização:** `lib/wifi.cpp:53-98`
- **Problema concreto:** A página HTML é recarregada por inteiro a cada 2 segundos via `<meta http-equiv='refresh' content='2'>` (`lib/wifi.cpp:58`), remontando um buffer estático de 8 KB a cada requisição e gerando sobrecarga de RAM/TCP no RP2350.
- **Ação recomendada:** Servir uma página estática leve em `/` (em `const char*` na Flash, sem consumir RAM) e expor um endpoint `/api/state` compacto (JSON ou binário RLE do grid `40×40`) atualizado via `fetch()` no navegador.
- **Esforço estimado:** **M** (0,5–1 dia)

---

## 5. Informações Não Encontradas no Repositório

Os itens abaixo foram verificados em todos os arquivos da branch `main` (`f169fdc`) e **não foram encontrados no código**:

- **Testes automatizados** (unitários, integração ou simulação HIL/SIL).
- **Pipelines de CI/CD** (ex.: `.github/workflows/`), linters (`clang-tidy`, `cppcheck`) ou formatadores (`.clang-format`).
- **Arquivo de licença (`LICENSE`)** e documentação de atribuição/licença dos drivers adaptados (`VL53L0X`, `VL53L1X`, `I2C`).
- **Esquemático elétrico, diagrama de ligações e BOM completo** (modelo da ponte H, motores, bateria, reguladores de tensão e pull-ups externos dos barramentos I2C).
- **Servidor DHCP** para o modo Access Point Wi-Fi e definição explícita de endereço IP do servidor HTTP.
- **Diretório `lib/icm20948/`** referenciado por `file(GLOB ICM_DRIVER_SOURCES "lib/icm20948/*.c")` em `CMakeLists.txt:34`.
- **Integração funcional da detecção de placa amarela** (`detectar_placa_amarela` existe em `lib/sensor_cor.cpp:52`, mas sem chamadas no firmware).
