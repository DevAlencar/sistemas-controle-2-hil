/*
 * Projeto Sistemas de Controle II -- Controlador discreto embarcado (HIL via serial)
 * Hardware: Arduino Uno (ATmega328P, 16 MHz)
 *
 * Controlador: D(z) = (B0 + B1 z^-1) / (1 + A1 z^-1)   (ver controller_params.h)
 *              u[k] = -A1*u[k-1] + B0*e[k] + B1*e[k-1],  e[k] = r[k] - y[k]
 *
 * A planta Gp(s) = 1/(s(s+1)) roda no computador (Python). A cada período Ts,
 * disparado pela interrupção do Timer1, o firmware executa, NESTA ORDEM:
 *   (1) aguarda a interrupção do timer (Ts);
 *   (2) lê o "sensor": última medida y[k] recebida pela serial;
 *   (3) calcula u[k] (com saturação em +-U_MAX);
 *   (4) envia u[k] imediatamente ao atuador: quadro 'U' pela serial (entrada da
 *       planta simulada) e PWM no pino 3 (indicação física do esforço de controle);
 *   (5) só então atualiza os estados (e[k-1], u[k-1]) e transmite a telemetria
 *       (k, r[k], y[k], u[k]) no quadro 'T'.
 *
 * Protocolo (binário, little-endian, 115200 8N1):
 *   Quadro = 0xA5 0x5A | tipo (1 B) | carga útil | checksum (soma de tipo+carga, mod 256)
 *   PC  -> MCU : 'Y' {uint32 k; float y}     medida da planta para a amostra k
 *                'R' {float r}               nova referência (vale a partir do próximo tick)
 *                'S' {}                      inicia (zera estados e contador k)
 *                'P' {}                      para o laço de controle
 *   MCU -> PC  : 'U' {uint32 k; float u}     ação de controle u[k] (atuação)
 *                'T' {uint32 k; float r; float y; float u; uint16 lat_us; uint8 flags}
 *                'H' {}                      pronto (enviado após reset)
 *   flags: bit0 = u saturado, bit1 = medida y atrasada (não chegou a tempo),
 *          bit2 = overrun (perdeu-se ao menos um tick do timer)
 *   Quadros recebidos com tipo desconhecido ou checksum inválido são descartados.
 *
 * Compilação da variante com estado saturado (apenas para a comparação da Seção 6.3):
 *   arduino-cli compile --fqbn arduino:avr:uno \
 *     --build-property "compiler.cpp.extra_flags=-DESTADO_SATURADO=1" hil_controlador
 */
#include <Arduino.h>
#include "controller_params.h"

// Estratégia de atualização do estado u[k-1] quando há saturação:
//   0 = o estado guarda u NÃO saturado (u_calc) -- versão final;
//   1 = o estado guarda u saturado (aplicado)   -- variante usada só na comparação
//       da Seção 6.3 do relatório (compilar com -DESTADO_SATURADO=1).
#ifndef ESTADO_SATURADO
#define ESTADO_SATURADO 0
#endif

// ----------------------------------------------------------------------------
// Configuração
// ----------------------------------------------------------------------------
static const uint32_t BAUD = 115200;
static const uint8_t PIN_PWM = 3;        // Timer2 (Timer1 é usado para o Ts)
static const uint8_t PIN_LED = LED_BUILTIN;
static const uint8_t SYNC0 = 0xA5, SYNC1 = 0x5A;

// ----------------------------------------------------------------------------
// Estado compartilhado com a ISR
// ----------------------------------------------------------------------------
static volatile uint8_t ticks_pendentes = 0;

ISR(TIMER1_COMPA_vect) {
  if (ticks_pendentes < 255) ticks_pendentes++;
}

// ----------------------------------------------------------------------------
// Estado do controlador
// ----------------------------------------------------------------------------
static bool ativo = false;
static uint32_t k = 0;
static float r_ref = 0.0f;          // r[k]
static float e_ant = 0.0f;          // e[k-1]
static float u_ant = 0.0f;          // u[k-1] (não saturado se ESTADO_SATURADO == 0)
static float y_medido = 0.0f;       // última medida recebida
static uint32_t y_medido_k = 0;     // índice k da última medida recebida

// ----------------------------------------------------------------------------
// Timer1 em modo CTC: f = 16 MHz / (256 * (OCR1A + 1)) -> Ts exato
// ----------------------------------------------------------------------------
static void configura_timer1(uint16_t ts_ms) {
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  // 16e6/256 = 62500 Hz -> 62,5 contagens por ms
  OCR1A = (uint16_t)((62500UL * ts_ms) / 1000UL - 1UL);   // 50 ms -> 3124
  TCCR1B |= (1 << WGM12);               // CTC
  TCCR1B |= (1 << CS12);                // prescaler 256
  TIMSK1 |= (1 << OCIE1A);              // interrupção por comparação
  interrupts();
}

// ----------------------------------------------------------------------------
// Transmissão de quadros
// ----------------------------------------------------------------------------
static void envia_quadro(uint8_t tipo, const uint8_t *dados, uint8_t n) {
  uint8_t buf[32];
  uint8_t cs = tipo;
  buf[0] = SYNC0;
  buf[1] = SYNC1;
  buf[2] = tipo;
  for (uint8_t i = 0; i < n; i++) {
    buf[3 + i] = dados[i];
    cs += dados[i];
  }
  buf[3 + n] = cs;
  Serial.write(buf, 4 + n);   // cabe no buffer de TX (64 B): não bloqueia
}

struct __attribute__((packed)) PacoteU { uint32_t k; float u; };
struct __attribute__((packed)) PacoteT {
  uint32_t k; float r; float y; float u; uint16_t lat_us; uint8_t flags;
};

// ----------------------------------------------------------------------------
// Recepção de quadros (máquina de estados não bloqueante)
// ----------------------------------------------------------------------------
static uint8_t rx_estado = 0, rx_tipo = 0, rx_n = 0, rx_esperado = 0, rx_cs = 0;
static uint8_t rx_buf[16];

static uint8_t tamanho_carga(uint8_t tipo) {
  switch (tipo) {
    case 'Y': return 8;
    case 'R': return 4;
    case 'S': return 0;
    case 'P': return 0;
    default:  return 0xFF;
  }
}

static void reinicia_controlador() {
  k = 0;
  e_ant = 0.0f;
  u_ant = 0.0f;
  y_medido = 0.0f;
  y_medido_k = 0;
  analogWrite(PIN_PWM, 128);
}

static void trata_quadro(uint8_t tipo, const uint8_t *d) {
  switch (tipo) {
    case 'Y': {
      uint32_t kk; float yy;
      memcpy(&kk, d, 4);
      memcpy(&yy, d + 4, 4);
      y_medido = yy;
      y_medido_k = kk;
      break;
    }
    case 'R':
      memcpy((void *)&r_ref, d, 4);
      break;
    case 'S':
      reinicia_controlador();
      noInterrupts();
      TCNT1 = 0;
      ticks_pendentes = 0;
      interrupts();
      ativo = true;
      digitalWrite(PIN_LED, HIGH);
      break;
    case 'P':
      ativo = false;
      digitalWrite(PIN_LED, LOW);
      analogWrite(PIN_PWM, 128);
      break;
  }
}

static void processa_serial() {
  while (Serial.available() > 0) {
    uint8_t b = (uint8_t)Serial.read();
    switch (rx_estado) {
      case 0: rx_estado = (b == SYNC0) ? 1 : 0; break;
      case 1: rx_estado = (b == SYNC1) ? 2 : (b == SYNC0 ? 1 : 0); break;
      case 2:
        rx_tipo = b;
        rx_esperado = tamanho_carga(b);
        if (rx_esperado == 0xFF) { rx_estado = 0; break; }
        rx_cs = b;
        rx_n = 0;
        rx_estado = (rx_esperado == 0) ? 4 : 3;
        break;
      case 3:
        rx_buf[rx_n++] = b;
        rx_cs += b;
        if (rx_n >= rx_esperado) rx_estado = 4;
        break;
      case 4:
        if (b == rx_cs) trata_quadro(rx_tipo, rx_buf);
        rx_estado = 0;
        break;
    }
  }
}

// ----------------------------------------------------------------------------
// Atuador físico (indicação): PWM 0..255 <-> u em [-U_MAX, +U_MAX]
// ----------------------------------------------------------------------------
static inline void aciona_pwm(float u) {
  int duty = (int)((u + U_MAX) * (255.0f / (2.0f * U_MAX)) + 0.5f);
  analogWrite(PIN_PWM, constrain(duty, 0, 255));
}

// ----------------------------------------------------------------------------
void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_PWM, OUTPUT);
  analogWrite(PIN_PWM, 128);
  Serial.begin(BAUD);
  configura_timer1(TS_MS);
  envia_quadro('H', nullptr, 0);
}

void loop() {
  // Recepção contínua entre ticks (medidas y e comandos do PC)
  processa_serial();

  // (1) aguarda a interrupção do timer
  if (ticks_pendentes == 0) return;
  uint8_t flags = 0;
  noInterrupts();
  if (ticks_pendentes > 1) flags |= 0x04;       // overrun
  ticks_pendentes = 0;
  interrupts();
  if (!ativo) return;

  const uint32_t t0 = micros();

  // (2) lê o sensor: medida y[k] recebida da planta
  processa_serial();                           // drena bytes que chegaram no limite
  const float y = y_medido;
  if (y_medido_k != k) flags |= 0x02;          // medida não corresponde à amostra k

  // (3) calcula u[k] pela equação a diferenças
  const float r = r_ref;
  const float e = r - y;
  const float u_calc = -CTRL_A1 * u_ant + CTRL_B0 * e + CTRL_B1 * e_ant;
  float u = u_calc;                            // u efetivamente aplicado (saturado)
  if (u > U_MAX)  { u = U_MAX;  flags |= 0x01; }
  if (u < -U_MAX) { u = -U_MAX; flags |= 0x01; }

  // (4) atuação imediata: planta (serial) e PWM
  PacoteU pu = {k, u};
  envia_quadro('U', (const uint8_t *)&pu, sizeof(pu));
  aciona_pwm(u);
  const uint16_t lat = (uint16_t)(micros() - t0);

  // (5) somente após atuar: atualiza estados e envia telemetria
  //     Versão final (ESTADO_SATURADO == 0): o estado guarda u NÃO saturado.
  //     D(z) não tem integrador (sem windup) e o controlador permanece o filtro
  //     linear projetado, preservando o quase-cancelamento (zero 0,951220 x polo
  //     0,951229) após saturar.
  e_ant = e;
#if ESTADO_SATURADO
  u_ant = u;                                   // variante: estado com u saturado
#else
  u_ant = u_calc;                              // versão final: u não saturado
#endif
  PacoteT pt = {k, r, y, u, lat, flags};
  envia_quadro('T', (const uint8_t *)&pt, sizeof(pt));
  k++;
}
