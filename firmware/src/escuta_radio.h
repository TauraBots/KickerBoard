#pragma once

// Escuta PASSIVA da linha serial RX do ELRS -> STM32 (diagnóstico).
//
// Um fio da saída do receptor ELRS (a linha que entra no RX do STM32), COM UM
// RESISTOR DE 1-2,2 kOhm EM SÉRIE, vai ao GPIO21 do kicker (GND comum). O kicker
// só lê: conta os quadros D1 (32 bytes, CRC16-CCITT), os erros, a sequência e
// as flags do robô escolhido. Responde "o rádio ainda entrega pacotes ao robô?".
//
// O resistor é obrigatório: na partida, a ROM da ESP32-C3 escreve no GPIO21
// (TX padrão da UART0); sem ele, a ESP e o receptor disputariam a linha.

#include <cstdint>

namespace escuta {

constexpr int PIN_RX = 21;
constexpr int BAUD = 9600;

constexpr uint8_t SOF0 = 0x55;
constexpr uint8_t SOF1 = 0xAA;
constexpr uint8_t TIPO_D1 = 0xD1;
constexpr uint8_t TAMANHO_D1 = 32;
constexpr uint8_t FLAG_KICK = 1U << 0;
constexpr uint8_t FLAG_ENABLED = 1U << 4;

uint16_t crc16(const uint8_t *dados, uint16_t n);

struct Slot {
    int16_t vx_milli, vy_milli, omega_milli;
    uint8_t kick_power, flags;
};

struct Quadro {
    uint16_t sequencia;
    Slot robos[3];
};

struct Contadores {
    uint32_t bytes = 0;
    uint32_t quadros_ok = 0;
    uint32_t crc_ruim = 0;
    uint32_t outros_tipos = 0;   // E0, E2, F0... (não D1)
    uint32_t perdidos = 0;       // saltos de sequência
    uint32_t duplicados = 0;
};

// Parser de bytes (lógica pura, testável no PC).
class Parser {
public:
    // Retorna true quando um quadro D1 válido terminou em `q`.
    bool processar(uint8_t b, Quadro *q);
    const Contadores &contadores() const { return c_; }

private:
    void reiniciar() { n_ = 0; }
    bool fechar_quadro(Quadro *q);

    uint8_t buf_[TAMANHO_D1] = {};
    uint8_t n_ = 0;
    bool tem_seq_ = false;
    uint16_t ultima_seq_ = 0;
    Contadores c_;
};

// Inicia a UART1 no GPIO21 e a tarefa de escuta (prioridade baixa).
void iniciar();

// Comando serial "radio [a|b|c]": sem argumento liga/desliga o log; com letra,
// escolhe o robô cujas flags são mostradas (padrão: B).
void processar_comando(const char *argumento);

}  // namespace escuta
