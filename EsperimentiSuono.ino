#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

// Configurazione Display OLED
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define SCREEN_ADDR    0x3C

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Configurazione Pin (Pin 4 = PD4, Pin 2 = PD2 / INT0)
#define TRIGGER_PIN    4
#define ECHO_PIN       2

// Limiti validità misura in tick da 0,5 µs (es. 100 µs min, 23.500 µs max ≈ 4 m)
#define MIN_TICKS      200U
#define MAX_TICKS      47000U

// Configurazione Media Mobile Parametrica (Potenza di 2: 5=32, 6=64, 7=128)
#define SAMPLE_SHIFT   6
#define NUM_SAMPLES    (1U << SAMPLE_SHIFT)
#define SAMPLE_MASK    (NUM_SAMPLES - 1)

// Temporizzazioni
#define MEAS_INT_US    50000UL // 20 campioni al secondo (evita echi residui)
#define DISPLAY_INT_MS 100UL   // Aggiornamento display ogni 100 ms (10 FPS)

unsigned long ping_time = 0;
unsigned long display_time = 0;

// Variabili per il Buffer Circolare nell'ISR
volatile uint16_t buffer_campioni[NUM_SAMPLES] = {0};
volatile uint32_t somma_mobile = 0;
volatile uint8_t  indice_circolare = 0;
volatile bool     nuovo_campione = false;
volatile bool     buffer_inizializzato = false;
volatile bool     misura_in_corso = false;

void setup() {
  pinMode(TRIGGER_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIGGER_PIN, LOW);

  if (!display.begin(SCREEN_ADDR, true)) {
    for (;;); // Blocca se il display non risponde
  }

  Wire.setClock(100000);

  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("Avvio sensore..."));
  display.display();

  // Configura Timer1 a 16 bit: prescaler = 8 -> 16 MHz / 8 = 2 MHz (0,5 µs per tick)
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << CS11);
  TCNT1  = 0;
  interrupts();

  // Attiva interrupt hardware sul Pin 2 per entrambi i fronti (salita e discesa)
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoISR, CHANGE);

  ping_time = micros();
  display_time = millis();
}

void loop() {
  unsigned long current_micros = micros();
  unsigned long current_millis = millis();

  // 1. Invio impulso Trigger (10 µs) a 20 Hz
  if ((current_micros - ping_time) >= MEAS_INT_US) {
    ping_time += MEAS_INT_US;
    inviaTrigger();
  }

  // 2. Aggiornamento Display ogni 100 ms (10 FPS)
  if (nuovo_campione && (current_millis - display_time) >= DISPLAY_INT_MS) {
    display_time = current_millis;

    noInterrupts();
    uint32_t somma_locale = somma_mobile;
    nuovo_campione = false;
    interrupts();

    // Conversione da somma di tick (0,5 µs) a centesimi di µs:
    // (somma / NUM_SAMPLES) * 0.5 * 100 = (somma * 50) >> SAMPLE_SHIFT
    uint32_t media_centesimi = (somma_locale * 50UL) >> SAMPLE_SHIFT;
    uint16_t parte_intera    = media_centesimi / 100;
    uint8_t  parte_decimale  = media_centesimi % 100;

    display.clearDisplay();

    // Intestazione
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print(F("Tempo volo ("));
    display.print(NUM_SAMPLES);
    display.println(F("pt)"));
    display.drawLine(0, 12, 128, 12, SH110X_WHITE);

    // Valore principale
    display.setTextSize(3);
    display.setCursor(0, 18);
    display.print(parte_intera);
    display.print('.');
    if (parte_decimale < 10) {
      display.print('0');
    }
    display.print(parte_decimale);

    // Unità di misura
    display.setTextSize(2);
    display.setCursor(95, 45);
    display.print(F("uS"));

    display.display();

    // Riallinea il timer per evitare accodamenti dopo la scrittura I2C
    ping_time = micros();
  }
}

// Genera impulso preciso da 10 µs sul Pin 4 (PD4)
inline void inviaTrigger(void) {
  misura_in_corso = false;
  PORTD &= ~(1 << PD4);
  delayMicroseconds(2);
  PORTD |= (1 << PD4);
  delayMicroseconds(10);
  PORTD &= ~(1 << PD4);
}

// Routine di Interrupt Hardware su Pin 2 (INT0)
void echoISR(void) {
  // Controllo rapido dello stato del Pin 2 (PD2) tramite registro hardware
  if (PIND & (1 << PD2)) {
    // Fronte di salita: azzera Timer1 e il flag di overflow
    TCNT1 = 0;
    TIFR1 = (1 << TOV1);
    misura_in_corso = true;
  } else if (misura_in_corso) {
    // Fronte di discesa: leggi subito il registro del Timer1
    uint16_t ticks = TCNT1;
    bool overflow = (TIFR1 & (1 << TOV1));
    misura_in_corso = false;

    // Accetta la misura solo se non c'è stato overflow (32,7 ms) ed è nei limiti
    if (!overflow && ticks >= MIN_TICKS && ticks <= MAX_TICKS) {
      if (!buffer_inizializzato) {
        // Pre-riempie il buffer alla prima lettura valida per evitare la rampa da zero
        for (uint8_t i = 0; i < NUM_SAMPLES; i++) {
          buffer_campioni[i] = ticks;
        }
        somma_mobile = (uint32_t)ticks * NUM_SAMPLES;
        buffer_inizializzato = true;
      } else {
        somma_mobile = somma_mobile - buffer_campioni[indice_circolare] + ticks;
        buffer_campioni[indice_circolare] = ticks;
        indice_circolare = (indice_circolare + 1) & SAMPLE_MASK;
      }
      nuovo_campione = true;
    }
  }
}
