#include <Arduino.h>
#include <RadioLib.h>

#ifndef BREEZEDUDE_RADIO_SX1276
  #define BREEZEDUDE_RADIO_SX1276 1
#endif
#ifndef BREEZEDUDE_RADIO_SX1262
  #define BREEZEDUDE_RADIO_SX1262 1
#endif
#ifndef BREEZEDUDE_RADIO_LLCC68
  #define BREEZEDUDE_RADIO_LLCC68 1
#endif

#include "tools.h"
#include "fanet.h"
#include "defines.h"
#include "logging.h"


extern LORA_MODULE lora_module;
#define LORA_SYNCWORD 0xF1 //SX1262: 0xF4 0x14 https://blog.classycode.com/lora-sync-word-compatibility-between-sx127x-and-sx126x-460324d1787a is handled by RadioLib

extern volatile int wakeup_source;


extern PhysicalLayer* radio_phy;

// The configured FANET frequency in Hz, as RadioLib 8 takes it. LORA_FREQ is a
// float in MHz; rounded to whole kHz first, so 868.2 becomes 868200000 and not
// the 868200012 the float holds.
uint32_t radio_freq_hz();
// The LoRa settings of the FANET channel, ready for begin().
ConfigLoRa_t radio_fanet_config();
extern volatile bool transmittedFlag;
extern volatile bool loraReceivedFlag;
// A received packet waits to be read, and the sleep loops will read it.
bool lora_packet_waiting();

// Runtime counters reset on boot, exposed via HW Info debug type 3
extern uint16_t fanet_forward_counter;
extern uint16_t fanet_rx_counter;


void set_fanet_send_flag(void);

void irq_lora_rec();

void en_rx_sleep();
// The chip has left RX by some way other than dis_rx_sleep().
void radio_rx_stopped();

void dis_rx_sleep();


void radio_sleep();

// Listen-Before-Talk channel check. Returns true when safe to transmit.
// Call after dis_rx_sleep(). max_attempts: number of CAD retries (default 5).
bool lbt_channel_free(int max_attempts = 5);

bool fanet_rx();
// Returns ms until the queued forward packet should be sent, 0 if none pending
// or if the scheduled time has already passed. Use to reschedule RTC wakeup.
uint32_t fanet_forward_delay_ms();
// Transmits a queued FANET forward packet. Call from main loop when no TX is active.
// Returns true when transmission was started (caller should set send_active).
bool fanet_forward_check();
bool radio_init();
// TX_POWER: a changed value is marked by radio_tx_params_changed()
// and written to the chip by radio_prepare_tx(), right before startTransmit().
void radio_tx_params_changed();
void radio_prepare_tx();
// True while the scheduled repeater decides when the receiver runs.
bool repeater_sched_active();

// Receiver on-time and elapsed ms since the last reset of the two, booked in
// radio_sleep(); the rx_duty of the repeater report.
void radio_rx_duty_get(uint32_t *rx_ms, uint32_t *total_ms);
void radio_rx_duty_reset();

// Channel noise, dBm, from every RSSI the station measures anyway: the LBT
// check before a transmission, and the idle receiver of a repeater at each
// wakeup. Nothing is switched on for it. false while there is no sample.
void noise_note(int16_t rssi_dbm);
bool noise_stats(int16_t *min_dbm, int16_t *avg_dbm, int16_t *max_dbm, uint32_t *samples);