#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>
#include <fcntl.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/i2c_slave.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "autorizacao_chute.h"
#include "autorizacao_chute_testes.h"
#include "kicker_sim_testes.h"
#include "preditor_chegada_testes.h"
#include "escuta_radio.h"
#include "tof050c.h"

// Modo SIMULAÇÃO (Etapa 3): habilitado SOMENTE pelo ambiente
// esp32-c3-supermini-sim do platformio.ini (-DKICKER_SIMULACAO=1).
#ifndef KICKER_SIMULACAO
#define KICKER_SIMULACAO 0
#endif
#if KICKER_SIMULACAO
#include "kicker_sim_firmware.h"
#endif

namespace {

constexpr gpio_num_t PIN_LEITURA = GPIO_NUM_0;
constexpr gpio_num_t PIN_CHUTE = GPIO_NUM_1;
constexpr gpio_num_t PIN_FAULT = GPIO_NUM_2;
constexpr gpio_num_t PIN_DONE = GPIO_NUM_3;
constexpr gpio_num_t PIN_CARREGAMENTO = GPIO_NUM_4;
constexpr gpio_num_t PIN_I2C_SDA = GPIO_NUM_6;
constexpr gpio_num_t PIN_I2C_SCL = GPIO_NUM_7;
constexpr adc_channel_t ADC_CANAL = ADC_CHANNEL_0;  // GPIO0 no ESP32-C3
constexpr uint16_t ENDERECO_I2C = 0x42;
constexpr size_t TAMANHO_STATUS_I2C = 14;

constexpr float ADC_EM_200V = 3700.0f;
constexpr float TENSAO_CALIBRACAO = 200.0f;
constexpr float FATOR_CALIBRACAO = 1.0f;
constexpr uint8_t AMOSTRAS_ADC = 16;
constexpr uint32_t INTERVALO_LOG_MS = 100;
constexpr uint32_t TIMEOUT_CARGA_MS = 15000;
constexpr uint32_t TEMPO_IGNORAR_SINAIS_MS = 5;
constexpr uint32_t FILTRO_DONE_MS = 2;
constexpr uint32_t FILTRO_FAULT_MS = 2;
constexpr float SETPOINT_MINIMO = 20.0f;
constexpr float SETPOINT_MAXIMO = 200.0f;
constexpr float TENSAO_MAXIMA_SEGURANCA = 205.0f;

// Pré-carga mantida: ARMADA AUTOMATICAMENTE no boot (após PRE_CARGA_ATRASO_BOOT_MS).
// Enquanto armada, recarrega o capacitor até PRE_CARGA_ALVO_V sempre que a tensão
// cair abaixo de PRE_CARGA_RECARGA_V. Cada recarga usa a mesma rotina de carga
// (limite de 205 V, timeout de 15 s, FAULT#, DONE#). Desarmada por "pre off",
// "2"/I2C 02 ou por proteção; rearma com "pre on" ou "1"/I2C 01.
constexpr bool PRE_CARGA_ARMAR_NO_BOOT = true;
constexpr uint32_t PRE_CARGA_ATRASO_BOOT_MS = 2000;
constexpr float PRE_CARGA_ALVO_V = 50.0f;
constexpr float PRE_CARGA_RECARGA_V = 45.0f;
constexpr uint32_t PRE_CARGA_INTERVALO_MIN_MS = 1000;   // entre o fim de uma carga e a próxima recarga
constexpr uint8_t PRE_CARGA_MAX_RECARGAS_JANELA = 6;    // por janela de PRE_CARGA_JANELA_MS
constexpr uint32_t PRE_CARGA_JANELA_MS = 60000;
constexpr uint32_t PRE_CARGA_DURACAO_MAX_MS = 0;  // 0 = sem limite de tempo (sempre ativa)
static_assert(PRE_CARGA_RECARGA_V < PRE_CARGA_ALVO_V, "histerese da pre-carga invertida");
static_assert(PRE_CARGA_ALVO_V >= SETPOINT_MINIMO && PRE_CARGA_ALVO_V <= SETPOINT_MAXIMO,
              "pre-carga fora dos limites de setpoint");
// Alvo e limiar de recarga da pré-carga em uso. "pre alvo <V> [histerese]" altera SÓ
// em RAM (ex.: calibração a 150 V); todo boot volta a PRE_CARGA_ALVO_V / _RECARGA_V.
constexpr float PRE_CARGA_HISTERESE_V = PRE_CARGA_ALVO_V - PRE_CARGA_RECARGA_V;
float pre_carga_alvo_v = PRE_CARGA_ALVO_V;
float pre_carga_recarga_v = PRE_CARGA_RECARGA_V;

const char *TAG = "kicker";

adc_oneshot_unit_handle_t adc_handle;
i2c_slave_dev_handle_t i2c_handle;
SemaphoreHandle_t mutex_estado;
QueueHandle_t fila_comandos;
QueueHandle_t fila_eventos_i2c;

bool carregando;
bool auto_chute_ativo;
float tensao_auto_chute;
uint64_t inicio_carga;
uint64_t ultimo_log;
uint64_t inicio_done_low;
uint64_t inicio_fault_low;
float valor_setado = 200.0f;
float alvo_carga = 200.0f;  // alvo da carga em andamento (setpoint ou pré-carga)
bool carga_eh_pre;          // a carga em andamento é uma recarga da pré-carga
uint64_t fim_ultima_carga;

bool pre_carga_armada;
uint64_t pre_carga_inicio;
uint64_t pre_carga_janela_inicio;
uint8_t pre_carga_recargas_janela;
uint32_t pre_carga_total_recargas;
uint64_t pre_carga_ultima_recarga;

float valor_atual;
uint16_t leitura_adc;
char buffer_serial[32];
size_t indice_serial;

enum class TipoComando : uint8_t { Iniciar, Parar, Chute, Setpoint, Percentual };
struct ComandoRemoto { TipoComando tipo; float valor; };
enum class TipoEventoI2c : uint8_t { Recebido, LeituraSolicitada };
struct EventoI2c {
    TipoEventoI2c tipo;
    uint8_t tamanho;
    uint8_t dados[4];
    uint8_t total;  // bytes realmente recebidos (saturado em 255); dados[] guarda só os 4 primeiros
};
struct EstadoCompartilhado {
    float tensao;
    float alvo;
    float setpoint;
    uint16_t adc;
    bool carregando;
    bool auto_chute;
    bool done;
    bool fault;
    bool bola;             // BOLA_PRESENTE com leitura recente (flag bit 4)
    bool chute_bloqueado;  // último pedido de chute terminou sem chute (flag bit 5)
} estado_compartilhado;

// Autorização do chute real: todo pedido (Serial, I2C, auto-kick) passa por aqui.
autorizacao::Autorizador autorizador;
// Chute preditivo: a bola em movimento é chutada quando o preditor estima que ela
// toca o kicker dentro da antecipação configurada. Ajustável pela serial ("pred ...").
bool predicao_ativa = true;
chegada::Config config_chegada;
bool ultimo_chute_bloqueado;

uint32_t eventos_i2c_descartados;

// Diagnóstico do I2C escravo (comando "i2c" na Serial): mostra cada escrita do
// mestre e, a cada 1 s, quantas leituras/seleções de registrador chegaram.
volatile bool log_i2c = false;
uint32_t i2c_leituras;      // pedidos de leitura de status
uint32_t i2c_selecoes;      // escritas "00" (seleciona o registrador de status)
uint32_t i2c_comandos;      // escritas aceitas (exceto "00")
uint32_t i2c_rejeitados;    // escritas inválidas ou fila cheia

uint64_t agora_ms() { return static_cast<uint64_t>(esp_timer_get_time()) / 1000ULL; }
void esperar_ms(uint32_t ms)
{
    const TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay(ticks > 0 ? ticks : 1);
}
bool done_ativo() { return gpio_get_level(PIN_DONE) == 0; }
bool fault_ativo() { return gpio_get_level(PIN_FAULT) == 0; }

void desarmar_pre_carga(const char *motivo)
{
    if (!pre_carga_armada) return;
    pre_carga_armada = false;
    printf("[PRE] DESARMADA: %s | %lu recarga(s)\n", motivo, static_cast<unsigned long>(pre_carga_total_recargas));
}

void parar_carregamento(const char *motivo);

// Falha na leitura do ADC: sem saber a tensão, não se pode carregar. Antes isso
// reiniciava o ESP (ESP_ERROR_CHECK) e, como a pré-carga arma no boot, a carga
// recomeçaria em seguida. Agora a carga é cortada e a pré-carga desarmada.
bool adc_ok = true;
uint32_t falhas_adc;

void tratar_falha_adc(esp_err_t erro)
{
    ++falhas_adc;
    if (adc_ok) printf("ADC: FALHA NA LEITURA (%s) | carga bloqueada\n", esp_err_to_name(erro));
    adc_ok = false;
    if (carregando) parar_carregamento("FALHA NA LEITURA DO ADC");
    desarmar_pre_carga("falha na leitura do ADC");
}

// Retorna false se a leitura falhou (valor_atual mantém a última leitura válida).
bool atualizar_leitura()
{
    uint32_t soma = 0;
    for (uint8_t i = 0; i < AMOSTRAS_ADC; ++i) {
        int bruto = 0;
        const esp_err_t erro = adc_oneshot_read(adc_handle, ADC_CANAL, &bruto);
        if (erro != ESP_OK) {
            tratar_falha_adc(erro);
            return false;
        }
        soma += static_cast<uint32_t>(bruto);
        esp_rom_delay_us(50);
    }
    if (!adc_ok) printf("ADC: leitura restabelecida (pre-carga continua desarmada: use pre on ou 1)\n");
    adc_ok = true;
    const uint16_t media = static_cast<uint16_t>(soma / AMOSTRAS_ADC);
    float tensao = media * TENSAO_CALIBRACAO / ADC_EM_200V * FATOR_CALIBRACAO;
    if (tensao < 0.5f) tensao = 0.0f;

    xSemaphoreTake(mutex_estado, portMAX_DELAY);
    leitura_adc = media;
    valor_atual = tensao;
    xSemaphoreGive(mutex_estado);
    return true;
}

void mostrar_status()
{
    atualizar_leitura();
    printf("\n========== STATUS ==========\n");
    printf("Carregamento: %s\nSetpoint: %.1f V\nADC: %u\nTensão medida: %.1f V\n",
           carregando ? "ON" : "OFF", valor_setado, leitura_adc, valor_atual);
    if (auto_chute_ativo) printf("Auto-Kick: ARMADO para %.1f V\n", tensao_auto_chute);
    else printf("Auto-Kick: DESARMADO\n");
    if (pre_carga_armada)
        printf("Pre-carga: ARMADA (%.0f V, recarga < %.0f V) | recargas: %lu | armada ha %llu s\n",
               pre_carga_alvo_v, pre_carga_recarga_v, static_cast<unsigned long>(pre_carga_total_recargas),
               static_cast<unsigned long long>((agora_ms() - pre_carga_inicio) / 1000));
    else printf("Pre-carga: DESARMADA (rearmar: pre on ou 1)\n");
    printf("Chute: exige bola | bola agora: %s | pedido pendente: %s | autorizados: %lu | bloqueados: %lu\n",
           tof050c::bola_presente_autorizada() ? "PRESENTE" : "AUSENTE", autorizador.pendente() ? "SIM" : "NAO",
           static_cast<unsigned long>(autorizador.autorizacoes()), static_cast<unsigned long>(autorizador.bloqueios()));
    printf("DONE#: %d - %s\n", gpio_get_level(PIN_DONE), done_ativo() ? "ATIVO" : "INATIVO");
    printf("FAULT#: %d - %s\n", gpio_get_level(PIN_FAULT), fault_ativo() ? "ATIVO" : "INATIVO");
    printf("ADC: %s | falhas de leitura: %lu\n", adc_ok ? "OK" : "FALHA (carga bloqueada)",
           static_cast<unsigned long>(falhas_adc));
    printf("CHARGE: %d\nKICK: %d\n============================\n",
           gpio_get_level(PIN_CARREGAMENTO), gpio_get_level(PIN_CHUTE));
}

void parar_carregamento(const char *motivo)
{
    auto_chute_ativo = false;
    const float tensao = valor_atual;
    const bool estava_carregando = carregando;
    const uint64_t tempo = estava_carregando ? agora_ms() - inicio_carga : 0;
    gpio_set_level(PIN_CARREGAMENTO, 0);
    carregando = false;
    carga_eh_pre = false;
    fim_ultima_carga = agora_ms();
    inicio_done_low = inicio_fault_low = 0;
    printf("\n============================\nCarga encerrada: %s\n", motivo);
    if (estava_carregando) printf("Tempo de carga: %llu ms\n", static_cast<unsigned long long>(tempo));
    printf("Tensão no desligamento: %.1f V\n============================\n", tensao);
}

// Única função que liga o LT3751 (GPIO4). alvo: tensão em que a carga para.
void iniciar_carregamento_ate(float alvo, bool pre_carga)
{
#if KICKER_SIMULACAO
    // Barreira final: em simulação nenhum caminho (Serial, I2C, auto-kick, pré-carga) liga o LT3751.
    gpio_set_level(PIN_CARREGAMENTO, 0);
    printf("[KICKER] BLOQUEADO (SIMULACAO): GPIO4 (CARREGAMENTO) nao e acionado\n");
    return;
#endif
    atualizar_leitura();
    if (carregando) {
        // Ex.: comando "1" durante uma recarga da pré-carga: segue até o setpoint.
        if (!pre_carga && alvo > alvo_carga) {
            alvo_carga = alvo;
            carga_eh_pre = false;
            printf("Carga em andamento: alvo elevado para %.1f V\n", alvo_carga);
        } else {
            printf("O carregamento já está ligado.\n");
        }
        return;
    }
    if (fault_ativo()) { printf("Carga não iniciada: FAULT# está ativo.\n"); return; }
    if (!adc_ok) { printf("Carga não iniciada: falha na leitura do ADC.\n"); return; }
    // Nunca liga o LT3751 já no alvo ou acima dele: cada ligada dura alguns ms antes
    // de controlar_carregamento() cortar, e esse pulso soma energia no capacitor.
    // Pedidos repetidos (ex.: auto-kick a cada 100 ms pelo rádio) "bombeavam" a
    // tensão de 50 V até passar de 200 V (medido: 217 V).
    if (valor_atual >= TENSAO_MAXIMA_SEGURANCA) {
        printf("Carga não iniciada: %.1f V >= limite de segurança (%.0f V).\n", valor_atual, TENSAO_MAXIMA_SEGURANCA);
        return;
    }
    if (valor_atual >= alvo) {
        printf("Carga não iniciada: %.1f V já >= alvo (%.1f V).\n", valor_atual, alvo);
        return;
    }
    gpio_set_level(PIN_CARREGAMENTO, 0);
    gpio_set_level(PIN_CHUTE, 0);
    esperar_ms(5);
    inicio_carga = ultimo_log = agora_ms();
    inicio_done_low = inicio_fault_low = 0;
    alvo_carga = alvo;
    carga_eh_pre = pre_carga;
    carregando = true;
    gpio_set_level(PIN_CARREGAMENTO, 1);
    if (pre_carga) printf("[PRE] Carregamento ON (alvo %.0f V)\n", alvo);
    else printf("\n============================\nCarregamento ON\n============================\n");
}

void iniciar_carregamento() { iniciar_carregamento_ate(valor_setado, false); }

void solicitar_chute()
{
#if KICKER_SIMULACAO
    // Barreira final: em simulação nenhum caminho gera pulso no GPIO1.
    gpio_set_level(PIN_CHUTE, 0);
    printf("[KICKER] BLOQUEADO (SIMULACAO): GPIO1 (CHUTE) nao e acionado\n");
    return;
#endif
    if (carregando) parar_carregamento("COMANDO KICK / AUTO-KICK");
    gpio_set_level(PIN_CARREGAMENTO, 0);
    const int64_t t_disparo_us = esp_timer_get_time();
    gpio_set_level(PIN_CHUTE, 1);
    // Linha de calibração (mesmo relógio das linhas "C," do TOF): K,<t_us>,<tensao_v>
    printf("K,%lld,%.1f\n", static_cast<long long>(t_disparo_us), valor_atual);
    esperar_ms(50);
    gpio_set_level(PIN_CHUTE, 0);
    printf("KICK disparado!\n");
}

// Avalia o pedido de chute pendente com a última leitura do TOF (cópia protegida
// por mutex, sem I2C) e o FAULT#. É o ÚNICO lugar que chama solicitar_chute().
void processar_autorizacao_chute()
{
    tof050c::Leitura tof = {};
    autorizacao::Entrada e = {};
    if (tof050c::obter_leitura(&tof)) {
        e.sensor_ok = tof.sensor_ok;
        e.tem_amostra = tof.tem_amostra;
        e.leitura_valida = tof.valida;
        e.bola_presente = tof.bola_presente;
        e.instante_ms = tof.instante_ms;
        e.chegada_prevista = predicao_ativa && chegada::hora_de_disparar(tof.chegada, esp_timer_get_time(), config_chegada);
    }
    e.fault = fault_ativo();

    using Tipo = autorizacao::Decisao::Tipo;
    const autorizacao::Decisao d = autorizador.atualizar(agora_ms(), e);
    switch (d.tipo) {
        case Tipo::Autorizado: {
            const int64_t t_autorizacao_us = esp_timer_get_time();
            solicitar_chute();  // primeiro o pulso (dura 50 ms): o log não pode atrasar o chute
            if (e.chegada_prevista && !e.bola_presente)
                printf("[CHUTE] AUTORIZADO (%s) por PREDICAO | ultima leitura %u mm | v %.2f m/s | contato previsto"
                       " em %+lld ms | pedido ha %lu ms\n",
                       autorizacao::nome_origem(d.origem), tof.distancia_mm, tof.chegada.v_mm_ms,
                       static_cast<long long>((tof.chegada.t_contato_us - t_autorizacao_us) / 1000),
                       static_cast<unsigned long>(d.idade_pedido_ms));
            else
                printf("[CHUTE] AUTORIZADO (%s) | bola %u mm | pedido ha %lu ms\n", autorizacao::nome_origem(d.origem),
                       tof.distancia_mm, static_cast<unsigned long>(d.idade_pedido_ms));
            ultimo_chute_bloqueado = false;
            break;
        }
        case Tipo::Bloqueio:
            printf("[CHUTE] Aguardando (%s): %s\n", autorizacao::nome_origem(d.origem),
                   autorizacao::descrever_motivo(d.motivo));
            break;
        case Tipo::Expirado:
            printf("[CHUTE] BLOQUEADO (%s): %s | pedido expirou apos %lu ms\n", autorizacao::nome_origem(d.origem),
                   autorizacao::descrever_motivo(d.motivo), static_cast<unsigned long>(d.idade_pedido_ms));
            ultimo_chute_bloqueado = true;
            break;
        case Tipo::Descartado:
            printf("[CHUTE] DESCARTADO (%s): %s\n", autorizacao::nome_origem(d.origem),
                   autorizacao::descrever_motivo(d.motivo));
            ultimo_chute_bloqueado = true;
            break;
        case Tipo::Nada:
            break;
    }
}

// Pedido de chute de qualquer origem: nunca aciona o GPIO1 diretamente.
void pedir_chute(autorizacao::Origem origem)
{
    const bool substituiu = autorizador.solicitar(agora_ms(), origem);
    printf("[CHUTE] Pedido (%s)%s: exige bola presente em ate 200 ms\n", autorizacao::nome_origem(origem),
           substituiu ? ", substituiu o pendente" : "");
    processar_autorizacao_chute();  // avalia na hora: com a bola já presente, chuta sem esperar o loop
}

// Auto-kick ("NN%" pela Serial, I2C 05 PP): carrega até o alvo e então pede o chute.
// Se a tensão JÁ está no alvo (caso comum com pedidos repetidos pelo rádio), pede o
// chute direto, SEM ligar o carregador: cada ligada somaria energia ao capacitor.
void armar_auto_chute(float alvo_v)
{
    tensao_auto_chute = alvo_v;
    atualizar_leitura();
    if (valor_atual >= alvo_v) {
        auto_chute_ativo = false;
        if (valor_atual > alvo_v + 15.0f)
            printf("[CHUTE] AVISO: auto-kick para %.0f V, mas o capacitor esta em %.1f V (chute mais forte)\n", alvo_v,
                   valor_atual);
        pedir_chute(autorizacao::Origem::AutoKick);
        return;
    }
    auto_chute_ativo = true;
    iniciar_carregamento();
}

void cancelar_pedido_chute(const char *motivo)
{
    if (autorizador.cancelar()) {
        ultimo_chute_bloqueado = true;
        printf("[CHUTE] Pedido CANCELADO: %s\n", motivo);
    }
}

void controlar_carregamento()
{
    if (!carregando) { inicio_done_low = inicio_fault_low = 0; return; }
    const uint64_t agora = agora_ms();
    const uint64_t tempo = agora - inicio_carga;
    // Limite, timeout e FAULT também desarmam a pré-carga: exigem "pre on" de novo.
    if (valor_atual >= TENSAO_MAXIMA_SEGURANCA) {
        parar_carregamento("LIMITE DE SEGURANÇA");
        desarmar_pre_carga("limite de seguranca");
    } else if (auto_chute_ativo && valor_atual >= tensao_auto_chute) {
        // Para a carga no alvo e PEDE o chute: ele só ocorre com a bola presente.
        printf("\n>> ALVO DE PORCENTAGEM ATINGIDO! Pedindo chute (exige bola)... <<\n");
        parar_carregamento("AUTO-KICK: ALVO ATINGIDO");
        pedir_chute(autorizacao::Origem::AutoKick);
    } else if (valor_atual >= alvo_carga) parar_carregamento(carga_eh_pre ? "PRE-CARGA ATINGIDA" : "SETPOINT DO ADC");
    else if (tempo >= TIMEOUT_CARGA_MS) {
        parar_carregamento("TIMEOUT");
        desarmar_pre_carga("timeout de carga");
    } else if (tempo >= TEMPO_IGNORAR_SINAIS_MS) {
        if (fault_ativo()) {
            if (!inicio_fault_low) inicio_fault_low = agora;
            if (agora - inicio_fault_low >= FILTRO_FAULT_MS) {
                parar_carregamento("FAULT DO LT3751");
                desarmar_pre_carga("FAULT do LT3751");
                return;
            }
        } else inicio_fault_low = 0;
        if (done_ativo()) {
            if (!inicio_done_low) inicio_done_low = agora;
            if (agora - inicio_done_low >= FILTRO_DONE_MS) parar_carregamento("DONE DO LT3751");
        } else inicio_done_low = 0;
    }
}

void armar_pre_carga()
{
#if KICKER_SIMULACAO
    printf("[PRE] Indisponivel no modo simulacao (grave o ambiente esp32-c3-supermini).\n");
    return;
#endif
    if (pre_carga_armada) { printf("[PRE] Ja esta armada.\n"); return; }
    if (fault_ativo()) { printf("[PRE] NAO armada: FAULT# esta ativo.\n"); return; }
    if (!adc_ok) { printf("[PRE] NAO armada: falha na leitura do ADC.\n"); return; }
    const uint64_t agora = agora_ms();
    pre_carga_armada = true;
    pre_carga_inicio = pre_carga_janela_inicio = agora;
    pre_carga_recargas_janela = 0;
    pre_carga_total_recargas = 0;
    pre_carga_ultima_recarga = 0;
    if (PRE_CARGA_DURACAO_MAX_MS)
        printf("[PRE] ARMADA: alvo %.0f V | recarga abaixo de %.0f V | max %u recargas/%lu s | desarma em %lu s\n",
               pre_carga_alvo_v, pre_carga_recarga_v, PRE_CARGA_MAX_RECARGAS_JANELA,
               static_cast<unsigned long>(PRE_CARGA_JANELA_MS / 1000),
               static_cast<unsigned long>(PRE_CARGA_DURACAO_MAX_MS / 1000));
    else
        printf("[PRE] ARMADA: alvo %.0f V | recarga abaixo de %.0f V | max %u recargas/%lu s | sem limite de tempo\n",
               pre_carga_alvo_v, pre_carga_recarga_v, PRE_CARGA_MAX_RECARGAS_JANELA,
               static_cast<unsigned long>(PRE_CARGA_JANELA_MS / 1000));
}

// "1"/I2C 01: além de carregar até o setpoint, rearma a pré-carga se estiver desarmada.
void rearmar_pre_carga_com_comando_de_carga()
{
#if !KICKER_SIMULACAO
    if (!pre_carga_armada) armar_pre_carga();
#endif
}

// Chamada a cada volta do loop, depois de controlar_carregamento().
void controlar_pre_carga()
{
    if (!pre_carga_armada) return;
    const uint64_t agora = agora_ms();
    if (PRE_CARGA_DURACAO_MAX_MS && agora - pre_carga_inicio >= PRE_CARGA_DURACAO_MAX_MS) {
        if (carregando && carga_eh_pre) parar_carregamento("PRE-CARGA: DURACAO MAXIMA");
        desarmar_pre_carga("duracao maxima atingida");
        return;
    }
    if (carregando) return;  // carga normal ou recarga em andamento
    if (fault_ativo()) {
        desarmar_pre_carga("FAULT# ativo");
        return;
    }
    if (valor_atual >= pre_carga_recarga_v) return;
    if (fim_ultima_carga && agora - fim_ultima_carga < PRE_CARGA_INTERVALO_MIN_MS) return;

    if (agora - pre_carga_janela_inicio >= PRE_CARGA_JANELA_MS) {
        pre_carga_janela_inicio = agora;
        pre_carga_recargas_janela = 0;
    }
    if (pre_carga_recargas_janela >= PRE_CARGA_MAX_RECARGAS_JANELA) {
        desarmar_pre_carga("recargas demais na janela (fuga excessiva, DONE precoce ou ADC incorreto?)");
        return;
    }
    ++pre_carga_recargas_janela;
    ++pre_carga_total_recargas;
    if (pre_carga_ultima_recarga)
        printf("[PRE] Recarga #%lu: %.1f V -> %.0f V | %.1f s desde a anterior\n",
               static_cast<unsigned long>(pre_carga_total_recargas), valor_atual, pre_carga_alvo_v,
               (agora - pre_carga_ultima_recarga) / 1000.0f);
    else
        printf("[PRE] Recarga #%lu: %.1f V -> %.0f V\n", static_cast<unsigned long>(pre_carga_total_recargas),
               valor_atual, pre_carga_alvo_v);
    pre_carga_ultima_recarga = agora;
    iniciar_carregamento_ate(pre_carga_alvo_v, true);
}

void imprimir_log()
{
    const uint64_t agora = agora_ms();
    if (!carregando || agora - ultimo_log < INTERVALO_LOG_MS) return;
    ultimo_log = agora;
    printf("Tensão: %.1f V | Tempo: %llu ms\n", valor_atual,
           static_cast<unsigned long long>(agora - inicio_carga));
}

void publicar_estado_compartilhado()
{
    const bool bola = tof050c::bola_presente_autorizada();  // fora do mutex do kicker
    xSemaphoreTake(mutex_estado, portMAX_DELAY);
    estado_compartilhado.tensao = valor_atual;
    estado_compartilhado.alvo = tensao_auto_chute;
    estado_compartilhado.setpoint = valor_setado;
    estado_compartilhado.adc = leitura_adc;
    estado_compartilhado.carregando = carregando;
    estado_compartilhado.auto_chute = auto_chute_ativo;
    estado_compartilhado.done = done_ativo();
    estado_compartilhado.fault = fault_ativo();
    estado_compartilhado.bola = bola;
    estado_compartilhado.chute_bloqueado = ultimo_chute_bloqueado;
    xSemaphoreGive(mutex_estado);
}

void mostrar_predicao()
{
    printf("[PRED] %s | contato %u mm | antecipacao %.1f ms | %u leituras | v %.2f-%.1f m/s | janela pos-contato %lu ms\n",
           predicao_ativa ? "ATIVA" : "DESLIGADA", config_chegada.d_contato_mm,
           config_chegada.latencia_kicker_us / 1000.0f, config_chegada.amostras_regressao, config_chegada.v_min_mm_ms,
           config_chegada.v_max_mm_ms, static_cast<unsigned long>(config_chegada.janela_pos_contato_us / 1000));
}

// "pred" | "pred on" | "pred off" | "pred lat <ms>" | "pred dc <mm>" | "pred n <2-6>"
void processar_comando_predicao(const char *arg)
{
    while (*arg == ' ') ++arg;
    char *fim = nullptr;
    if (!*arg) {
        mostrar_predicao();
        return;
    }
    if (!strcasecmp(arg, "on")) predicao_ativa = true;
    else if (!strcasecmp(arg, "off")) predicao_ativa = false;
    else if (!strncasecmp(arg, "lat ", 4)) {
        const float ms = strtof(arg + 4, &fim);
        if (fim == arg + 4 || ms < 0.0f || ms > 100.0f) { printf("[PRED] latencia invalida (0-100 ms)\n"); return; }
        config_chegada.latencia_kicker_us = static_cast<uint32_t>(ms * 1000.0f);
    } else if (!strncasecmp(arg, "dc ", 3)) {
        const long mm = strtol(arg + 3, &fim, 10);
        if (fim == arg + 3 || mm < 10 || mm > 100) { printf("[PRED] contato invalido (10-100 mm)\n"); return; }
        config_chegada.d_contato_mm = static_cast<uint8_t>(mm);
    } else if (!strncasecmp(arg, "n ", 2)) {
        const long n = strtol(arg + 2, &fim, 10);
        if (fim == arg + 2 || n < 2 || n > chegada::MAX_AMOSTRAS) { printf("[PRED] n invalido (2-6)\n"); return; }
        config_chegada.amostras_regressao = static_cast<uint8_t>(n);
    } else {
        printf("[PRED] uso: pred | pred on | pred off | pred lat <ms> | pred dc <mm> | pred n <2-6>\n");
        return;
    }
    tof050c::configurar_chegada(config_chegada);
    mostrar_predicao();
}

void processar_comando(char *comando)
{
    if (!comando || !comando[0]) return;
    for (size_t i = 0; comando[i]; ++i) if (comando[i] == ',') comando[i] = '.';
#if KICKER_SIMULACAO
    // Carga/chute/setpoint viram eventos simulados; "status" e "tof" seguem abaixo.
    if (kicker_sim_fw::processar_comando_serial(comando)) return;
#endif
    char *sinal = strchr(comando, '%');
    if (sinal) {
        *sinal = '\0';
        char *fim;
        const float percentual = strtof(comando, &fim);
        if (fim != comando && !*fim && percentual > 0.0f && percentual <= 100.0f) {
            printf(">>> Disparo automático engatilhado para %.1f%% (%.1f V) <<<\n", percentual,
                   percentual / 100.0f * SETPOINT_MAXIMO);
            armar_auto_chute(percentual / 100.0f * SETPOINT_MAXIMO);
        } else printf("Porcentagem inválida. Envie de 1%% a 100%%.\n");
        return;
    }
    if (!strcmp(comando, "1")) {
        rearmar_pre_carga_com_comando_de_carga();
        iniciar_carregamento();
        return;
    }
    if (!strcmp(comando, "2")) {
        parar_carregamento("COMANDO MANUAL");
        desarmar_pre_carga("comando 2 (parar)");
        cancelar_pedido_chute("comando 2 (parar)");
        return;
    }
    if (!strncasecmp(comando, "pre alvo", 8)) {
        // "pre alvo <V> [histerese_V]": histerese opcional de 2 a 30 V (padrão 5 V).
        float alvo = 0.0f, histerese = PRE_CARGA_HISTERESE_V;
        int lidos = 0, consumidos = 0;
        const char *args = comando + 8;
        if (sscanf(args, " %f%n", &alvo, &consumidos) == 1) {
            lidos = 1;
            int mais = 0;
            if (sscanf(args + consumidos, " %f%n", &histerese, &mais) == 1) consumidos += mais;
            while (args[consumidos] == ' ') ++consumidos;
        }
        if (!lidos || args[consumidos] || alvo < SETPOINT_MINIMO || alvo > SETPOINT_MAXIMO || histerese < 2.0f ||
            histerese > 30.0f) {
            printf("[PRE] Invalido. Use: pre alvo <%.0f-%.0f> [histerese 2-30] (em V)\n", SETPOINT_MINIMO,
                   SETPOINT_MAXIMO);
            return;
        }
        pre_carga_alvo_v = alvo;
        pre_carga_recarga_v = alvo - histerese;
        if (carregando && carga_eh_pre) alvo_carga = pre_carga_alvo_v;  // recarga em andamento segue o novo alvo
        printf("[PRE] ATENCAO: alvo da pre-carga = %.0f V (recarga < %.0f V). Vale ate o proximo boot (padrao %.0f V).\n",
               pre_carga_alvo_v, pre_carga_recarga_v, PRE_CARGA_ALVO_V);
        if (!pre_carga_armada) printf("[PRE] Pre-carga desarmada: use 'pre on' para armar.\n");
        return;
    }
    if (!strcasecmp(comando, "pre on")) { armar_pre_carga(); return; }
    if (!strcasecmp(comando, "pre off")) {
        if (carregando && carga_eh_pre) parar_carregamento("PRE-CARGA DESARMADA");
        if (pre_carga_armada) desarmar_pre_carga("comando pre off");
        else printf("[PRE] Ja esta desarmada.\n");
        return;
    }
    if (!strcasecmp(comando, "pre")) { mostrar_status(); return; }
    if (!strcmp(comando, "3")) { pedir_chute(autorizacao::Origem::Serial); return; }
    if (!strcasecmp(comando, "teste")) {
        const auto escrever = [](const char *linha) { printf("%s\n", linha); };
        const int falhas = autorizacao::executar_testes(escrever) + chegada::executar_testes(escrever) +
                           kicker_sim::executar_testes(escrever);
        printf("Testes: %s\n", falhas ? "HA REPROVACOES" : "TODOS APROVADOS");
        return;
    }
    if (!strcasecmp(comando, "i2c")) {
        log_i2c = !log_i2c;
        printf("I2C: log %s\n", log_i2c ? "LIGADO (escritas do mestre + resumo a cada 1 s)" : "DESLIGADO");
        return;
    }
    if (!strcasecmp(comando, "status") || !strcasecmp(comando, "s")) { mostrar_status(); return; }
    if (!strncasecmp(comando, "tof", 3)) { tof050c::processar_comando(comando + 3); return; }
    if (!strncasecmp(comando, "pred", 4)) { processar_comando_predicao(comando + 4); return; }
    if (!strncasecmp(comando, "radio", 5)) { escuta::processar_comando(comando + 5); return; }
    char *fim;
    const float novo = strtof(comando, &fim);
    if (fim != comando && !*fim) {
        // Durante uma recarga da pré-carga o setpoint é aceito: ela segue até o
        // próprio alvo (alvo_carga) e o novo setpoint vale para o próximo "1".
        if (carregando && !carga_eh_pre) printf("Pare o carregamento antes de alterar o setpoint.\n");
        else if (novo >= SETPOINT_MINIMO && novo <= SETPOINT_MAXIMO) {
            valor_setado = novo;
            printf("Novo setpoint: %.1f V\n", valor_setado);
        } else printf("Setpoint inválido. Use de %.0f a %.0f V.\n", SETPOINT_MINIMO, SETPOINT_MAXIMO);
        return;
    }
    printf("Comando inválido: %s\n", comando);
}

void ler_serial()
{
    char c;
    while (read(STDIN_FILENO, &c, 1) == 1) {
        if (c == '\n' || c == '\r') {
            if (indice_serial) {
                buffer_serial[indice_serial] = '\0';
                processar_comando(buffer_serial);
                indice_serial = 0;
            }
        } else if (c == '\b' || c == 127) {
            if (indice_serial) --indice_serial;
        } else if (indice_serial < sizeof(buffer_serial) - 1) buffer_serial[indice_serial++] = c;
        else { indice_serial = 0; printf("Comando muito longo.\n"); }
    }
}

void inicializar_hardware()
{
    gpio_config_t saidas = {};
    saidas.pin_bit_mask = (1ULL << PIN_CARREGAMENTO) | (1ULL << PIN_CHUTE);
    saidas.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&saidas));
    gpio_set_level(PIN_CARREGAMENTO, 0);
    gpio_set_level(PIN_CHUTE, 0);
    gpio_config_t entradas = {};
    entradas.pin_bit_mask = (1ULL << PIN_DONE) | (1ULL << PIN_FAULT);
    entradas.mode = GPIO_MODE_INPUT;
    entradas.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&entradas));

    adc_oneshot_unit_init_cfg_t unidade = {};
    unidade.unit_id = ADC_UNIT_1;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unidade, &adc_handle));
    adc_oneshot_chan_cfg_t canal = {};
    canal.atten = ADC_ATTEN_DB_12;
    canal.bitwidth = ADC_BITWIDTH_12;
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CANAL, &canal));
}

uint8_t crc8(const uint8_t *dados, size_t tamanho)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < tamanho; ++i) {
        crc ^= dados[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

uint16_t para_decivolts(float tensao)
{
    if (tensao <= 0.0f) return 0;
    if (tensao >= 6553.5f) return UINT16_MAX;
    return static_cast<uint16_t>(tensao * 10.0f + 0.5f);
}

void escrever_u16_le(uint8_t *destino, uint16_t valor)
{
    destino[0] = static_cast<uint8_t>(valor & 0xff);
    destino[1] = static_cast<uint8_t>(valor >> 8);
}

bool i2c_requisicao_cb(i2c_slave_dev_handle_t, const i2c_slave_request_event_data_t *, void *)
{
    const EventoI2c evento{TipoEventoI2c::LeituraSolicitada, 0, {}, 0};
    BaseType_t tarefa_acordada = pdFALSE;
    if (xQueueSendFromISR(fila_eventos_i2c, &evento, &tarefa_acordada) != pdTRUE)
        __atomic_fetch_add(&eventos_i2c_descartados, 1U, __ATOMIC_RELAXED);
    return tarefa_acordada == pdTRUE;
}

bool i2c_recebimento_cb(i2c_slave_dev_handle_t, const i2c_slave_rx_done_event_data_t *dados, void *)
{
    EventoI2c evento{TipoEventoI2c::Recebido, 0, {}, 0};
    evento.total = static_cast<uint8_t>(dados->length > 255 ? 255 : dados->length);
    const uint32_t copiar = dados->length < sizeof(evento.dados) ? dados->length : sizeof(evento.dados);
    for (uint32_t i = 0; i < copiar; ++i) evento.dados[i] = dados->buffer[i];
    evento.tamanho = dados->length <= sizeof(evento.dados) ? static_cast<uint8_t>(dados->length) : 0xff;
    BaseType_t tarefa_acordada = pdFALSE;
    if (xQueueSendFromISR(fila_eventos_i2c, &evento, &tarefa_acordada) != pdTRUE)
        __atomic_fetch_add(&eventos_i2c_descartados, 1U, __ATOMIC_RELAXED);
    return tarefa_acordada == pdTRUE;
}

bool enfileirar_comando_i2c(const EventoI2c &evento)
{
    if (evento.tamanho == 1 && evento.dados[0] == 0x00) return true;  // Seleciona o registrador de status.

    ComandoRemoto comando{};
    switch (evento.dados[0]) {
        case 0x01:
            if (evento.tamanho != 1) return false;
            comando.tipo = TipoComando::Iniciar;
            break;
        case 0x02:
            if (evento.tamanho != 1) return false;
            comando.tipo = TipoComando::Parar;
            break;
        case 0x03:
            if (evento.tamanho != 1) return false;
            comando.tipo = TipoComando::Chute;
            break;
        case 0x04: {
            if (evento.tamanho != 3) return false;
            const uint16_t decivolts = static_cast<uint16_t>(evento.dados[1]) |
                                      (static_cast<uint16_t>(evento.dados[2]) << 8);
            comando.valor = decivolts / 10.0f;
            if (comando.valor < SETPOINT_MINIMO || comando.valor > SETPOINT_MAXIMO) return false;
            comando.tipo = TipoComando::Setpoint;
            break;
        }
        case 0x05:
            if (evento.tamanho != 2 || evento.dados[1] < 1 || evento.dados[1] > 100) return false;
            comando.tipo = TipoComando::Percentual;
            comando.valor = evento.dados[1];
            break;
        default:
            return false;
    }
    return xQueueSend(fila_comandos, &comando, 0) == pdTRUE;
}

void tarefa_i2c(void *)
{
    uint8_t sequencia = 0;
    uint8_t ultimo_resultado = 0;
    while (true) {
        EventoI2c evento;
        if (xQueueReceive(fila_eventos_i2c, &evento, portMAX_DELAY) != pdTRUE) continue;
        if (evento.tipo == TipoEventoI2c::Recebido) {
            ultimo_resultado = (evento.tamanho > 0 && evento.tamanho != 0xff && enfileirar_comando_i2c(evento)) ? 0 : 1;
            const bool selecao = !ultimo_resultado && evento.tamanho == 1 && evento.dados[0] == 0x00;
            if (selecao) ++i2c_selecoes;
            else if (ultimo_resultado) ++i2c_rejeitados;
            else ++i2c_comandos;
            if (log_i2c && !selecao) {
                char hex[16] = {};
                const uint8_t n = evento.total < 4 ? evento.total : 4;
                for (uint8_t i = 0; i < n; ++i) snprintf(hex + i * 3, 4, "%02X ", evento.dados[i]);
                printf("[I2C] RX %u byte(s): %s%s-> %s\n", evento.total, hex, evento.total > 4 ? "... " : "",
                       ultimo_resultado ? "REJEITADO" : "ACEITO");
            } else if (ultimo_resultado) {
                ESP_LOGW(TAG, "Comando I2C inválido ou fila cheia");
            }
            continue;
        }
        ++i2c_leituras;

        EstadoCompartilhado estado;
        xSemaphoreTake(mutex_estado, portMAX_DELAY);
        estado = estado_compartilhado;
        xSemaphoreGive(mutex_estado);

        uint8_t resposta[TAMANHO_STATUS_I2C] = {};
        resposta[0] = 0xa5;
        resposta[1] = 0x02;  // v2: 03 exige bola, 01/02 afetam a pré-carga, flags bits 4-5
        resposta[2] = (estado.carregando ? 1U : 0U) |
                      (estado.auto_chute ? 2U : 0U) |
                      (estado.done ? 4U : 0U) |
                      (estado.fault ? 8U : 0U) |
                      (estado.bola ? 16U : 0U) |             // extensão compatível: bits antes sempre 0
                      (estado.chute_bloqueado ? 32U : 0U);
        resposta[3] = sequencia++;
        escrever_u16_le(&resposta[4], para_decivolts(estado.tensao));
        escrever_u16_le(&resposta[6], para_decivolts(estado.setpoint));
        escrever_u16_le(&resposta[8], para_decivolts(estado.alvo));
        escrever_u16_le(&resposta[10], estado.adc);
        resposta[12] = ultimo_resultado;
        resposta[13] = crc8(resposta, TAMANHO_STATUS_I2C - 1);

        uint32_t escritos = 0;
        const esp_err_t erro = i2c_slave_write(i2c_handle, resposta, sizeof(resposta), &escritos, 100);
        if (erro != ESP_OK || escritos != sizeof(resposta))
            ESP_LOGW(TAG, "Resposta I2C incompleta: %lu/%u (%s)", static_cast<unsigned long>(escritos),
                     static_cast<unsigned>(sizeof(resposta)), esp_err_to_name(erro));
    }
}

void iniciar_i2c()
{
    i2c_slave_config_t config = {};
    config.i2c_port = I2C_NUM_0;
    config.sda_io_num = PIN_I2C_SDA;
    config.scl_io_num = PIN_I2C_SCL;
    config.clk_source = I2C_CLK_SRC_DEFAULT;
    config.send_buf_depth = 64;
    config.receive_buf_depth = 64;
    config.slave_addr = ENDERECO_I2C;
    config.addr_bit_len = I2C_ADDR_BIT_LEN_7;
    config.flags.enable_internal_pullup = true;
    ESP_ERROR_CHECK(i2c_new_slave_device(&config, &i2c_handle));

    i2c_slave_event_callbacks_t callbacks = {};
    callbacks.on_request = i2c_requisicao_cb;
    callbacks.on_receive = i2c_recebimento_cb;
    ESP_ERROR_CHECK(i2c_slave_register_event_callbacks(i2c_handle, &callbacks, nullptr));
    if (xTaskCreate(tarefa_i2c, "kicker_i2c", 4096, nullptr, 12, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "Falha ao criar tarefa I2C");
        abort();
    }
    printf("I2C escravo: endereço 0x%02X, SDA=GPIO%d, SCL=GPIO%d\n",
           ENDERECO_I2C, PIN_I2C_SDA, PIN_I2C_SCL);
}

// Resumo do I2C escravo a cada 1 s (só com o log "i2c" ligado). Mostra também
// segundos sem nenhum tráfego, para distinguir "mestre não envia" de "comando rejeitado".
void imprimir_resumo_i2c()
{
    static uint64_t ultimo = 0;
    static uint32_t leituras = 0, selecoes = 0, comandos = 0, rejeitados = 0, descartados = 0;
    const uint64_t agora = agora_ms();
    if (!log_i2c) { ultimo = agora; return; }
    if (agora - ultimo < 1000) return;
    ultimo = agora;
    const uint32_t l = i2c_leituras, s = i2c_selecoes, c = i2c_comandos, r = i2c_rejeitados,
                   d = __atomic_load_n(&eventos_i2c_descartados, __ATOMIC_RELAXED);
    printf("[I2C] 1 s: %lu leitura(s) de status | %lu selecao(oes) 00 | %lu comando(s) | %lu rejeitado(s) | "
           "%lu evento(s) perdido(s)%s\n",
           static_cast<unsigned long>(l - leituras), static_cast<unsigned long>(s - selecoes),
           static_cast<unsigned long>(c - comandos), static_cast<unsigned long>(r - rejeitados),
           static_cast<unsigned long>(d - descartados),
           (l == leituras && s == selecoes && c == comandos && r == rejeitados) ? "  <-- NENHUM TRAFEGO" : "");
    leituras = l; selecoes = s; comandos = c; rejeitados = r; descartados = d;
}

void processar_fila_remota()
{
    ComandoRemoto comando;
    while (xQueueReceive(fila_comandos, &comando, 0) == pdTRUE) {
#if KICKER_SIMULACAO
        // Mesmo protocolo I2C; em simulação os comandos viram eventos simulados.
        using kicker_sim_fw::ComandoRemoto;
        ComandoRemoto sim = ComandoRemoto::Parar;
        switch (comando.tipo) {
            case TipoComando::Iniciar: sim = ComandoRemoto::Carga; break;
            case TipoComando::Parar: sim = ComandoRemoto::Parar; break;
            case TipoComando::Chute: sim = ComandoRemoto::Chute; break;
            case TipoComando::Setpoint: sim = ComandoRemoto::Setpoint; break;
            case TipoComando::Percentual: sim = ComandoRemoto::Percentual; break;
        }
        kicker_sim_fw::processar_comando_remoto(sim, comando.valor);
        continue;
#endif
        switch (comando.tipo) {
            case TipoComando::Iniciar:
                rearmar_pre_carga_com_comando_de_carga();
                iniciar_carregamento();
                break;
            case TipoComando::Parar:
                parar_carregamento("COMANDO REMOTO");
                desarmar_pre_carga("comando I2C 0x02 (parar)");
                cancelar_pedido_chute("comando I2C 0x02 (parar)");
                break;
            case TipoComando::Chute:
                pedir_chute(autorizacao::Origem::I2c);
                break;
            case TipoComando::Setpoint:
                if (carregando && !carga_eh_pre) printf("I2C: pare o carregamento antes de alterar o setpoint.\n");
                else {
                    valor_setado = comando.valor;
                    printf("Novo setpoint remoto: %.1f V\n", valor_setado);
                }
                break;
            case TipoComando::Percentual:
                printf("Disparo remoto armado para %.0f%% (%.1f V)\n", comando.valor,
                       comando.valor / 100.0f * SETPOINT_MAXIMO);
                armar_auto_chute(comando.valor / 100.0f * SETPOINT_MAXIMO);
                break;
        }
    }
}

}  // namespace

extern "C" void app_main()
{
    // Sem o driver USB-Serial/JTAG instalado, o ESP-IDF 6.1 nunca informa bytes
    // disponíveis em leitura não bloqueante: os comandos da Serial não chegavam.
    // Com o driver, a escrita espera no máximo 50 ms uma única vez se o buffer
    // encher (ninguém lendo) e depois descarta, sem travar o loop.
    usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb_config.tx_buffer_size = 1024;
    if (usb_serial_jtag_driver_install(&usb_config) == ESP_OK) usb_serial_jtag_vfs_use_driver();
    else ESP_LOGW(TAG, "Driver USB-Serial/JTAG nao instalado: comandos pela Serial indisponiveis");
    setvbuf(stdout, nullptr, _IONBF, 0);
    fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
    mutex_estado = xSemaphoreCreateMutex();
    fila_comandos = xQueueCreate(8, sizeof(ComandoRemoto));
    fila_eventos_i2c = xQueueCreate(16, sizeof(EventoI2c));
    if (!mutex_estado || !fila_comandos || !fila_eventos_i2c) {
        ESP_LOGE(TAG, "Falha ao criar objetos do FreeRTOS");
        abort();
    }

    inicializar_hardware();
    atualizar_leitura();
    publicar_estado_compartilhado();
    printf("\n================================\nESP32-C3 iniciado com ESP-IDF\n================================\n");
    printf("Comandos: 1=carga, 2=parar, 3=chute, status=estado, 20-200=setpoint, 1%%-100%%=auto-kick\n");
    printf("          pre on / pre off = pre-carga mantida em %.0f V (recarga < %.0f V), pre = estado\n",
           PRE_CARGA_ALVO_V, PRE_CARGA_RECARGA_V);
    iniciar_i2c();
    tof050c::iniciar();  // Leitura do sensor, detector de presença e preditor de chegada.
    tof050c::configurar_chegada(config_chegada);
    escuta::iniciar();  // diagnóstico: escuta passiva da linha ELRS -> STM32 (GPIO21)
    mostrar_predicao();
#if KICKER_SIMULACAO
    kicker_sim_fw::iniciar();
#endif

    // Pré-carga sempre ativa: arma sozinha PRE_CARGA_ATRASO_BOOT_MS após o boot
    // (nunca no firmware de simulação). Com FAULT# ativo, armar_pre_carga() recusa.
    const uint64_t instante_boot = agora_ms();
    bool armar_pre_carga_pendente = PRE_CARGA_ARMAR_NO_BOOT && !KICKER_SIMULACAO;
    if (armar_pre_carga_pendente)
        printf("[PRE] ATENCAO: pre-carga de %.0f V sera armada automaticamente em %lu ms\n", PRE_CARGA_ALVO_V,
               static_cast<unsigned long>(PRE_CARGA_ATRASO_BOOT_MS));

    while (true) {
        if (armar_pre_carga_pendente && agora_ms() - instante_boot >= PRE_CARGA_ATRASO_BOOT_MS) {
            armar_pre_carga_pendente = false;
            armar_pre_carga();
        }
        atualizar_leitura();
        controlar_carregamento();
        controlar_pre_carga();
        ler_serial();
        processar_fila_remota();
        imprimir_resumo_i2c();
        processar_autorizacao_chute();
        imprimir_log();
        publicar_estado_compartilhado();
#if KICKER_SIMULACAO
        // Reforço: as saídas físicas são mantidas em 0 a cada ciclo.
        gpio_set_level(PIN_CARREGAMENTO, 0);
        gpio_set_level(PIN_CHUTE, 0);
        kicker_sim_fw::atualizar(valor_atual, fault_ativo());
#endif
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
