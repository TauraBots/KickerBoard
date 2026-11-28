#include "escuta_radio.h"

#include <cstdio>
#include <cstring>

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

namespace escuta {

uint16_t crc16(const uint8_t *dados, uint16_t n)
{
    uint16_t crc = 0xFFFF;  // CRC-16/CCITT-FALSE, igual ao SSL-MotorDriver
    for (uint16_t i = 0; i < n; ++i) {
        crc ^= static_cast<uint16_t>(dados[i]) << 8;
        for (uint8_t b = 0; b < 8; ++b) crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

static uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

bool Parser::fechar_quadro(Quadro *q)
{
    if (u16(&buf_[TAMANHO_D1 - 2]) != crc16(buf_, TAMANHO_D1 - 2)) {
        ++c_.crc_ruim;
        // Ressincroniza: procura um novo início dentro do bloco recebido.
        for (uint8_t i = 1; i + 2 < TAMANHO_D1; ++i) {
            if (buf_[i] == SOF0 && buf_[i + 1] == SOF1 && buf_[i + 2] == TIPO_D1) {
                n_ = static_cast<uint8_t>(TAMANHO_D1 - i);
                memmove(buf_, &buf_[i], n_);
                return false;
            }
        }
        reiniciar();
        return false;
    }
    q->sequencia = u16(&buf_[4]);
    for (uint8_t r = 0; r < 3; ++r) {
        const uint8_t *s = &buf_[6 + r * 8];
        q->robos[r] = Slot{static_cast<int16_t>(u16(s)), static_cast<int16_t>(u16(s + 2)),
                           static_cast<int16_t>(u16(s + 4)), s[6], s[7]};
    }
    if (tem_seq_) {
        const uint16_t delta = static_cast<uint16_t>(q->sequencia - ultima_seq_);
        if (delta == 0) ++c_.duplicados;
        else if (delta < 0x8000 && delta > 1) c_.perdidos += delta - 1U;
    }
    tem_seq_ = true;
    ultima_seq_ = q->sequencia;
    ++c_.quadros_ok;
    reiniciar();
    return true;
}

bool Parser::processar(uint8_t b, Quadro *q)
{
    ++c_.bytes;
    if (n_ == 0) {
        if (b == SOF0) buf_[n_++] = b;
        return false;
    }
    if (n_ == 1) {
        if (b == SOF1) buf_[n_++] = b;
        else if (b != SOF0) reiniciar();
        return false;
    }
    if (n_ == 2) {
        if (b == TIPO_D1) {
            buf_[n_++] = b;
        } else {
            ++c_.outros_tipos;  // pacote válido de outro tipo ou ruído
            reiniciar();
            if (b == SOF0) buf_[n_++] = b;
        }
        return false;
    }
    buf_[n_++] = b;
    return n_ == TAMANHO_D1 ? fechar_quadro(q) : false;
}

#if defined(ESP_PLATFORM)
namespace {

constexpr uart_port_t PORTA = UART_NUM_1;
volatile bool log_ativo = false;
volatile uint8_t robo_mostrado = 1;  // 0=A, 1=B, 2=C

void tarefa(void *)
{
    Parser parser;
    Quadro q = {};
    Quadro ultimo = {};
    bool tem_ultimo = false;
    uint8_t flags_antes = 0;
    Contadores antes;
    int64_t t_resumo = esp_timer_get_time();
    int64_t t_ultimo_quadro = 0, maior_intervalo = 0;
    uint32_t segundos_sem_bytes = 0;
    uint8_t buf[64];

    while (true) {
        const int n = uart_read_bytes(PORTA, buf, sizeof(buf), pdMS_TO_TICKS(20));
        const int64_t agora = esp_timer_get_time();
        for (int i = 0; i < n; ++i) {
            if (!parser.processar(buf[i], &q)) continue;
            if (t_ultimo_quadro && agora - t_ultimo_quadro > maior_intervalo) maior_intervalo = agora - t_ultimo_quadro;
            t_ultimo_quadro = agora;
            const Slot &s = q.robos[robo_mostrado];
            // Borda de subida do KICK do robô escolhido: é o que vira chute no STM32.
            if (log_ativo && tem_ultimo && (s.flags & FLAG_KICK) && !(flags_antes & FLAG_KICK))
                printf("[RADIO] KICK robo %c: power %u%% seq %u\n", 'A' + robo_mostrado, s.kick_power, q.sequencia);
            flags_antes = s.flags;
            ultimo = q;
            tem_ultimo = true;
        }

        if (agora - t_resumo < 1000000) continue;
        const Contadores &c = parser.contadores();
        const uint32_t bytes = c.bytes - antes.bytes;
        segundos_sem_bytes = bytes ? 0 : segundos_sem_bytes + 1;
        if (log_ativo) {
            const Slot &s = ultimo.robos[robo_mostrado];
            printf("[RADIO] 1 s: %lu bytes | %lu D1 ok | %lu CRC ruim | %lu outros | %lu perdidos | %lu dup | "
                   "maior intervalo %lld ms | seq %u | %c: %s vx %d vy %d w %d%s\n",
                   static_cast<unsigned long>(bytes), static_cast<unsigned long>(c.quadros_ok - antes.quadros_ok),
                   static_cast<unsigned long>(c.crc_ruim - antes.crc_ruim),
                   static_cast<unsigned long>(c.outros_tipos - antes.outros_tipos),
                   static_cast<unsigned long>(c.perdidos - antes.perdidos),
                   static_cast<unsigned long>(c.duplicados - antes.duplicados),
                   static_cast<long long>(maior_intervalo / 1000), ultimo.sequencia, 'A' + robo_mostrado,
                   (s.flags & FLAG_ENABLED) ? "EN" : "desab", s.vx_milli, s.vy_milli, s.omega_milli,
                   bytes ? "" : (segundos_sem_bytes > 1 ? "  <-- SEM BYTES DO RADIO" : "  <-- sem bytes"));
        }
        antes = c;
        maior_intervalo = 0;
        t_resumo = agora;
    }
}

}  // namespace

void iniciar()
{
    uart_config_t cfg = {};
    cfg.baud_rate = BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    if (uart_driver_install(PORTA, 1024, 0, 0, nullptr, 0) != ESP_OK || uart_param_config(PORTA, &cfg) != ESP_OK ||
        uart_set_pin(PORTA, UART_PIN_NO_CHANGE, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        printf("[RADIO] Falha ao iniciar a escuta no GPIO%d\n", PIN_RX);
        return;
    }
    gpio_pullup_en(static_cast<gpio_num_t>(PIN_RX));  // linha em repouso = 1 (sem fio: não gera lixo)
    xTaskCreate(tarefa, "escuta_radio", 3072, nullptr, 2, nullptr);
    printf("[RADIO] Escuta passiva: GPIO%d @ %d baud (comando 'radio' liga o log; use resistor em serie!)\n", PIN_RX,
           BAUD);
}

void processar_comando(const char *arg)
{
    while (*arg == ' ') ++arg;
    if (!*arg) {
        log_ativo = !log_ativo;
        printf("[RADIO] log %s (robo %c)\n", log_ativo ? "LIGADO" : "DESLIGADO", 'A' + robo_mostrado);
        return;
    }
    const char c = static_cast<char>(*arg | 0x20);
    if (c >= 'a' && c <= 'c' && !arg[1]) {
        robo_mostrado = static_cast<uint8_t>(c - 'a');
        printf("[RADIO] mostrando robo %c\n", 'A' + robo_mostrado);
        return;
    }
    printf("[RADIO] uso: radio | radio a|b|c\n");
}
#endif

}  // namespace escuta
