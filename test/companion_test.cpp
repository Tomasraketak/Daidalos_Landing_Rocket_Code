// =====================================================================
//  Host test: the real Examples/Pyro_Companion/Pyro_Companion.ino
//
//  actcon_test checks the rules in actcon_pyro.h; this runs the sketch
//  around them against a UART that behaves like arduino-pico's SerialUART:
//  32 byte hardware TX FIFO at 921600 baud, write() blocks when it is full,
//  availableForWrite() returns 0 or 1 and NOT the number of free bytes.
//
//  Run:  cd test && make companion
// =====================================================================
#define EXAMPLE_ARDUINO_STUB_H          // this file replaces example_stub/Arduino.h
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <deque>
#include <vector>

#define HIGH   1
#define LOW    0
#define INPUT  0
#define OUTPUT 1
#define D0 26
#define D1 27
#define D2 28
#define D3 29
#define D6 0
#define D7 1
#define D8 2
#define D9 4

static uint64_t t_us = 1000000;         // simulated clock
static int      g_out[40];
static uint32_t millis(void) { return (uint32_t)(t_us / 1000); }
static void pinMode(uint8_t, uint8_t) {}
static void digitalWrite(uint8_t p, int v) { g_out[p] = v; }
static int  analogRead(uint8_t p) { return p == D0 ? 3000 : 100; }   // igniter on CH1 only
static void analogReadResolution(int) {}

struct UsbStub {
    void begin(uint32_t) {}
    int  available(void) { return 0; }
    int  read(void) { return -1; }
    __attribute__((format(printf, 2, 3))) int printf(const char *, ...) { return 0; }
};
struct UartStub {
    static constexpr double US_PER_BYTE = 10.0 * 1e6 / 921600.0;
    std::deque<uint8_t>  rx;
    std::vector<uint8_t> tx;
    double   busy_until = 0;            // when the last queued byte has left
    uint64_t max_block_us = 0;
    void begin(uint32_t) {}
    void setTX(uint8_t) {}
    void setRX(uint8_t) {}
    bool setFIFOSize(size_t) { return true; }
    int  available(void) { return (int)rx.size(); }
    int  read(void) { const int c = rx.front(); rx.pop_front(); return c; }
    double queued(void) const { return busy_until > (double)t_us ? (busy_until - (double)t_us) / US_PER_BYTE : 0.0; }
    int  availableForWrite(void) { return queued() < 32.0 ? 1 : 0; }
    size_t write(const uint8_t *b, size_t n) {
        const uint64_t t0 = t_us;
        for (size_t i = 0; i < n; i++) {
            while (queued() > 31.0) t_us++;
            if (busy_until < (double)t_us) busy_until = (double)t_us;
            busy_until += US_PER_BYTE;
            tx.push_back(b[i]);
        }
        if (t_us - t0 > max_block_us) max_block_us = t_us - t0;
        return n;
    }
};
static UsbStub  Serial;
static UartStub Serial1;

#include "../Ariadna_V2/Examples/Pyro_Companion/Pyro_Companion.ino"

static int s_fail = 0, s_pass = 0;
#define CHECK(cond) do { if (cond) s_pass++; else { s_fail++; \
    printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

// ---- the Master's side (as Actuator_Console: nav_send / nav_service) ----
static ariadna_rx_t         m_rx;
static actcon_pyro_report_t m_rep;
static uint32_t m_reports = 0, m_last = 0, m_seq = 1;
static bool     m_heartbeat = true;

static void m_send(uint8_t cmd, uint8_t ch = 0, uint16_t ms = 0, int repeats = 3)
{
    actcon_pyro_cmd_t c;
    memset(&c, 0, sizeof(c));
    c.cmd = cmd; c.ch = ch; c.pulse_ms = ms;
    c.seq = cmd == ACTCON_CMD_HEARTBEAT ? 0 : m_seq++;
    uint8_t f[ARIADNA_FRAME_MAX];
    const uint16_t n = ariadna_encode(f, ACTCON_PKT_PYRO_CMD, &c, sizeof(c));
    for (int i = 0; i < repeats; i++) Serial1.rx.insert(Serial1.rx.end(), f, f + n);
}

/** Run the sketch; returns how long output `pin` was HIGH, ms. */
static double run(uint32_t ms, uint8_t pin = D3)
{
    const uint64_t end = t_us + (uint64_t)ms * 1000;
    static uint64_t next_hb = 0;
    uint64_t high = 0;
    while (t_us < end) {
        if (m_heartbeat && t_us >= next_hb) { next_hb = t_us + 100000; m_send(ACTCON_CMD_HEARTBEAT, 0, 0, 1); }
        const uint64_t t0 = t_us;
        loop();
        t_us += 20;
        if (g_out[pin]) high += t_us - t0;
        for (uint8_t b : Serial1.tx) {
            const uint8_t *pl; uint8_t len;
            if (ariadna_rx_byte(&m_rx, b, &pl, &len) == ACTCON_PKT_PYRO_REPORT &&
                ariadna_unpack(pl, len, &m_rep, sizeof(m_rep))) { m_reports++; m_last = millis(); }
        }
        Serial1.tx.clear();
    }
    return (double)high / 1000.0;
}

int main()
{
    ariadna_rx_init(&m_rx);
    setup();

    // reports: 20 Hz, correct content
    CHECK(run(1000) == 0.0);
    CHECK(m_reports >= 19 && m_reports <= 21);
    CHECK(m_rep.raw[0] == 3000 && m_rep.raw[1] == 100);
    CHECK(m_rep.cont_mask == 0x01 && m_rep.threshold == CONT_THRESHOLD);
    CHECK(m_rep.armed == 0 && m_rep.firing_mask == 0 && m_rep.fired_mask == 0);

    // FIRE while disarmed: refused, and the Master is told
    m_send(ACTCON_CMD_FIRE, 1, 200);
    CHECK(run(500) == 0.0);
    CHECK(m_rep.last_reject == ACTCON_REJ_NOT_ARMED);

    // ARM is seen by the Master (it refuses FIRE until it is)
    m_send(ACTCON_CMD_ARM);
    CHECK(run(200) == 0.0);
    CHECK(m_rep.armed == 1 && m_rep.arm_left_ds > 500);

    // one 200 ms pulse; reporting does not stretch it
    m_send(ACTCON_CMD_FIRE, 1, 200);
    const uint32_t before = m_reports;
    const double h = run(100);
    CHECK(m_rep.firing_mask == 0x01);
    const double pulse = h + run(400);
    printf("pulse %.2f ms for 200, report write blocks at most %llu us\n", pulse,
           (unsigned long long)Serial1.max_block_us);
    CHECK(pulse > 198.0 && pulse < 202.0);
    CHECK(m_reports - before >= 9);
    CHECK(m_rep.armed == 0 && m_rep.firing_mask == 0 && m_rep.fired_mask == 0x01);

    // Master heartbeat lost in a pulse: cut and disarmed, reports go on
    m_send(ACTCON_CMD_ARM); run(100);
    m_heartbeat = false;
    run(150);
    m_send(ACTCON_CMD_FIRE, 1, 1000);
    const double cut = run(1500);
    CHECK(cut > 0.0 && cut < 510.0);
    CHECK(m_rep.armed == 0 && m_rep.firing_mask == 0);
    CHECK(millis() - m_last <= 60);

    // the 30 byte report fits the 32 byte FIFO: the loop never waits for it
    CHECK(Serial1.max_block_us == 0);

    printf("companion_test: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
