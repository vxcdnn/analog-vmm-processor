#include <Arduino.h>

// Arduino Mega 2560 acting as a pure I/O slave for the analog VMM crossbar.
// All computation happens on the host; this firmware only moves bits.
//
// Serial protocol, 115200 8N1, one ASCII line per command:
//   W <dac> <ch> <code>                          -> "OK" | "ERR"   write one DAC channel
//   R                                            -> "a,b,c"        read ADC A0,A1,A2 (raw)
//   L                                            -> "OK"           transparent mode + LDAC
//   P <dac> <ch> <code_pulse> <code_idle> <us>   -> "OK <us>"      timed gate pulse
//   ?                                            -> FW_ID          capability probe
//
// 'R' returns PHYSICAL A0,A1,A2 order. A0 and A2 are swapped on the PCB; the host
// (hw_core.interfaces.RealArduino.read_adcs) undoes that and returns logical columns.
//
// Physical Arduino pin → PCB signal mapping.
// PCB DIGITAL header carries signal IO(pin+19) but connector is shifted by one position.
// Actual connections as installed (do not change without rewiring):
//   Arduino 50 → PCB DIN  (IO51) — U1 & U2 serial data input
//   Arduino 53 → PCB SCLK (IO52) — U1 & U2 serial clock
//   Arduino 52 → PCB SYNC_W (IO53) — U1 SYNC* (CS, weights DAC)
//   Arduino 49 → PCB SYNC_I (IO48) — U2 SYNC* (CS, inputs DAC)
//   Arduino 48 → PCB LDAC  (IO49) — U1 & U2 LDAC*
//   Arduino A0-A2 → PCB AD0-AD2 — TIA column outputs

static const int SPI_DIN    = 50;  // data out (on Arduino MISO pin, overridden as GPIO output)
static const int SPI_CLK    = 53;  // clock (on Arduino SS pin, used as GPIO output)
static const int CS_WEIGHTS = 52;  // U1 SYNC* (on Arduino SCK pin, used as GPIO output)
static const int CS_INPUTS  = 49;  // U2 SYNC*
static const int LDAC_PIN   = 48;  // U1 & U2 LDAC*
static const int ADC_PINS[] = {A0, A1, A2};

// Firmware identity, returned by the '?' command. Firmware without the pulse command
// answers "ERR" to '?', which is how the host detects that 'P' is unavailable.
static const char FW_ID[] = "VMM-FW 2 CMD:WRLP";

static char    rx_buf[64];
static uint8_t rx_idx = 0;

// Software SPI. AD5328 captures DIN on FALLING edge of SCLK (CPOL=0, CPHA=1).
static void spiTransfer16(uint16_t data) {
    for (int8_t i = 15; i >= 0; i--) {
        digitalWrite(SPI_DIN, (data >> i) & 1);
        digitalWrite(SPI_CLK, HIGH);
        digitalWrite(SPI_CLK, LOW);
    }
}

// AD5328 packet: bit15=0 (DAC write), bits14:12=A2:A0 channel, bits11:0=data.
static void writeDAC(int dac_id, int channel, int value) {
    uint16_t packet = ((uint16_t)(channel & 0x07) << 12) | (value & 0x0FFF);
    int cs = (dac_id == 1) ? CS_WEIGHTS : CS_INPUTS;
    digitalWrite(cs, LOW);
    spiTransfer16(packet);
    digitalWrite(cs, HIGH);
}

static void pulseLDAC() {
    // AD5328 power-on default: LDAC High mode — DAC registers locked, hardware LDAC ignored.
    // Re-send 0xA000 (transparent mode) unconditionally so this survives any power-on order.
    // 0xA000: bit15=1 (control), bits14:13=01 (LDAC mode), bits1:0=00 (LDAC Low = transparent).
    static const uint16_t LDAC_TRANSPARENT = 0xA000;
    digitalWrite(CS_WEIGHTS, LOW);
    spiTransfer16(LDAC_TRANSPARENT);
    digitalWrite(CS_WEIGHTS, HIGH);
    digitalWrite(CS_INPUTS, LOW);
    spiTransfer16(LDAC_TRANSPARENT);
    digitalWrite(CS_INPUTS, HIGH);

    digitalWrite(LDAC_PIN, LOW);
    delayMicroseconds(1);
    digitalWrite(LDAC_PIN, HIGH);
}

// Parse up to n whitespace-separated integers; returns how many were read.
// Used instead of sscanf for the pulse command because the width does not fit in an int
// (16 bit on AVR) and the %lu conversion depends on which avr-libc scanf variant the
// linker pulls in. strtol is always available and always 32 bit here.
static uint8_t parseLongs(const char *s, long *out, uint8_t n) {
    uint8_t i = 0;
    char *end;
    while (i < n) {
        long v = strtol(s, &end, 10);
        if (end == s) break;          // no digits left
        out[i++] = v;
        s = end;
    }
    return i;
}

// delayMicroseconds() is only accurate below 16383 us; chain calls for longer pulses.
static void delayUs(unsigned long us) {
    while (us > 16000UL) {
        delayMicroseconds(16000);
        us -= 16000UL;
    }
    if (us > 0UL) delayMicroseconds((unsigned int)us);
}

// Atomic gate pulse: drive one DAC channel to code_pulse, hold, return to code_idle.
// The sequence runs entirely inside the firmware, so the width is set by a timer instead
// of by USB/serial round-trip latency (which is milliseconds and jittery).
//
// Applied width = requested width + one 16-bit software-SPI write (~200 us, digitalWrite
// bit-banging) + AD5328 settling (8 us typ / 10 us max, slew 0.7 V/us). The practical
// floor is therefore ~250 us; requesting less still yields a valid pulse, just not a
// shorter one. The measured width is returned so the host logs what was actually applied.
//
// Both DACs are in transparent mode (0xA000), so each write updates the output
// immediately and no LDAC pulse is needed inside the sequence.
static unsigned long pulseDAC(int dac_id, int channel, int code_pulse,
                              int code_idle, unsigned long width_us) {
    unsigned long t0 = micros();
    writeDAC(dac_id, channel, code_pulse);
    delayUs(width_us);
    writeDAC(dac_id, channel, code_idle);
    return micros() - t0;
}

static void processCommand(const char *cmd) {
    switch (cmd[0]) {
        case 'W': {
            int dac, ch, val;
            if (sscanf(cmd + 1, "%d %d %d", &dac, &ch, &val) == 3
                    && dac >= 1 && dac <= 2
                    && ch  >= 0 && ch  <= 7
                    && val >= 0 && val <= 4095) {
                writeDAC(dac, ch, val);
                Serial.println("OK");
            } else {
                Serial.println("ERR");
            }
            break;
        }
        case 'P': {
            // P <dac> <ch> <code_pulse> <code_idle> <width_us>  ->  "OK <measured_us>"
            long a[5];
            if (parseLongs(cmd + 1, a, 5) == 5
                    && a[0] >= 1 && a[0] <= 2
                    && a[1] >= 0 && a[1] <= 7
                    && a[2] >= 0 && a[2] <= 4095
                    && a[3] >= 0 && a[3] <= 4095
                    && a[4] >= 0) {
                unsigned long applied = pulseDAC((int)a[0], (int)a[1], (int)a[2],
                                                 (int)a[3], (unsigned long)a[4]);
                Serial.print("OK ");
                Serial.println(applied);
            } else {
                Serial.println("ERR");
            }
            break;
        }
        case '?':
            Serial.println(FW_ID);
            break;
        case 'L':
            pulseLDAC();
            Serial.println("OK");
            break;
        case 'R':
            for (int i = 0; i < 3; i++) {
                if (i > 0) Serial.print(',');
                Serial.print(analogRead(ADC_PINS[i]));
            }
            Serial.println();
            break;
        default:
            Serial.println("ERR");
            break;
    }
}

void setup() {
    Serial.begin(115200);

    pinMode(SPI_DIN,    OUTPUT);
    pinMode(SPI_CLK,    OUTPUT);
    pinMode(CS_WEIGHTS, OUTPUT);
    pinMode(CS_INPUTS,  OUTPUT);
    pinMode(LDAC_PIN,   OUTPUT);

    digitalWrite(SPI_DIN,    LOW);
    digitalWrite(SPI_CLK,    LOW);
    digitalWrite(CS_WEIGHTS, HIGH);
    digitalWrite(CS_INPUTS,  HIGH);
    digitalWrite(LDAC_PIN,   HIGH);

    // Best-effort transparent mode at boot. Lost if RIGOL 5V not yet on.
    // notebook cell dr000002 calls pulse_ldac() unconditionally to re-establish.
    static const uint16_t LDAC_TRANSPARENT = 0xA000;
    digitalWrite(CS_WEIGHTS, LOW);
    spiTransfer16(LDAC_TRANSPARENT);
    digitalWrite(CS_WEIGHTS, HIGH);
    digitalWrite(CS_INPUTS, LOW);
    spiTransfer16(LDAC_TRANSPARENT);
    digitalWrite(CS_INPUTS, HIGH);

    analogReference(DEFAULT);
}

void loop() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (rx_idx > 0) {
                rx_buf[rx_idx] = '\0';
                processCommand(rx_buf);
                rx_idx = 0;
            }
        } else if (rx_idx < (uint8_t)(sizeof(rx_buf) - 1)) {
            rx_buf[rx_idx++] = c;
        }
    }
}
