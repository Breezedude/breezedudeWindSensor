#pragma once
#include <Arduino.h>
#include "fanet.h"

#ifndef BREEZEDUDE_ENABLE_LORA_OTA
  #define BREEZEDUDE_ENABLE_LORA_OTA 1
#endif

#ifndef OTA_LORA_PROTOCOL_VERSION
  #define OTA_LORA_PROTOCOL_VERSION 4U
#endif
#ifndef OTA_LORA_MAX_CHUNK
  #define OTA_LORA_MAX_CHUNK 192U
#endif
// How long the station listens after its OTA HWInfo for the ground station's
// answer (FANET ACK or config update). This happens once an hour, so it is worth
// keeping short. The chain it has to cover, counted from the end of the
// station's own transmission:
//   ground station receives and forwards      ~0.1 s
//   internet up to the backend               0.1 ... 1.0 s  (cellular at the top end)
//   backend waits for all ground stations      1.0 s
//   internet back down                       0.1 ... 1.0 s
//   ground station transmits the answer      0.1 ... 0.5 s  (queue and airtime)
// Typically about 1.5 s, worst case about 3.6 s; 5 s leaves margin over the
// worst case. The previous 15 s was a value from development.
#ifndef OTA_LORA_RX_WINDOW_MS
  #define OTA_LORA_RX_WINDOW_MS 5500UL
#endif
// The first part of that window nobody can answer in: the backend alone waits
// 1.2 s for other ground stations before it decides. The receiver is switched
// on for the answer only after this long.
#ifndef OTA_LORA_RX_DELAY_MS
  #define OTA_LORA_RX_DELAY_MS 1000UL
#endif
// Hold window: after every other HWInfo packet (types 1, 3, 4) the station
// listens this long for a FANET ACK. A ground station that has an update ready
// answers at once, without asking the backend; the station then sends its OTA
// announcement right away instead of at the next full hour. That gives an
// update eight to ten chances an hour instead of one.
#ifndef OTA_LORA_HOLD_WINDOW_MS
  #define OTA_LORA_HOLD_WINDOW_MS 300UL
#endif
// Holds answered per 24 h. Each costs an announcement and a listening window,
// so this only keeps a ground station gone wrong from asking forever.
#ifndef OTA_LORA_HOLD_MAX_PER_DAY
  #define OTA_LORA_HOLD_MAX_PER_DAY 15U
#endif
// A firmware on trial (bootloader 4.2.2) confirms itself once it has finished
// a transmission and has been up this long.
#ifndef OTA_LORA_CONFIRM_AFTER_MS
  #define OTA_LORA_CONFIRM_AFTER_MS 60000UL
#endif
// A firmware on trial whose radio does not work restarts itself, so the
// bootloader counts the start and goes back after three of them. Only on clear
// evidence, never because nothing was sent: no radio found, or this many
// transmissions started and none of them completed - and not before this much
// uptime, and not on a low battery. See ota_trial_poll().
#ifndef OTA_LORA_TRIAL_GIVE_UP_MS
  #define OTA_LORA_TRIAL_GIVE_UP_MS 600000UL
#endif
#ifndef OTA_LORA_TRIAL_FAILED_TX
  #define OTA_LORA_TRIAL_FAILED_TX 3U
#endif
// After the ACK the station switches to fast RX mode and waits for the START
// packet. That only happens when an update really begins - rarely, and with the
// watchdog paused - so it keeps the generous value: shortening it saves nothing
// measurable and risks aborting a real update.
#ifndef OTA_LORA_START_WAIT_MS
  #define OTA_LORA_START_WAIT_MS 10000UL   // the updater sends START right after its ACK; 15 s was more than it needs
#endif
// How long a running session waits for the next chunk. The updater gives up on
// a chunk after 15 attempts, about 68 s, and tells the station with an ABORT;
// when that is lost the station used to stay in fast RX for 15 minutes, awake,
// with the watchdog paused and no weather sent. 90 s covers the updater's
// longest retry run with margin.
#ifndef OTA_LORA_SESSION_TIMEOUT_MS
  #define OTA_LORA_SESSION_TIMEOUT_MS 90000UL
#endif
// Earliest answer to a received packet. The updater needs a few milliseconds
// from the end of its transmission until it listens. A chunk that completes a
// flash row is answered late enough by the row write alone; one that does not
// (every fourth at 192 bytes per chunk and 256 per row) was answered at once,
// and that ACK was lost every time - one second of waiting for each.
#ifndef OTA_LORA_ACK_TURNAROUND_MS
  #define OTA_LORA_ACK_TURNAROUND_MS 8UL
#endif
// Set by the updater in the START packet's chunk_size field when it can
// continue a transfer at the sequence number the station answers with. The
// field is not part of the signed data, and a station that does not know the
// flag clamps the value to OTA_LORA_MAX_CHUNK.
#ifndef OTA_LORA_START_FLAG_RESUME
  #define OTA_LORA_START_FLAG_RESUME 0x8000U
#endif
// Error signal on the red LED: this many flashes of this length, with pauses
// of the same length. Driven from the main loop, which sleeps in between.
#ifndef OTA_LORA_ERROR_BLINK_COUNT
  #define OTA_LORA_ERROR_BLINK_COUNT 4U
#endif
#ifndef OTA_LORA_ERROR_BLINK_MS
  #define OTA_LORA_ERROR_BLINK_MS 100UL
#endif
#ifndef OTA_LORA_IDLE_DEBUG_MS
  #define OTA_LORA_IDLE_DEBUG_MS 350UL
#endif
// Simplified non-verbose USB progress summary: re-print the current
// percentage at least this often, so a stalled transfer still gives
// periodic feedback even without new chunks arriving.
#ifndef OTA_LORA_SUMMARY_INTERVAL_MS
  #define OTA_LORA_SUMMARY_INTERVAL_MS 5000UL
#endif
// Proactive ack-resend: if the next chunk hasn't arrived within this many ms
// since the last accepted chunk, re-send the ack for next_seq (in case our
// previous ack got lost), up to OTA_LORA_PROACTIVE_ACK_MAX times. Spaced so
// all resends happen well within the GS's ack-timeout window, avoiding a
// full chunk retransmit.
#ifndef OTA_LORA_PROACTIVE_ACK_INTERVAL_MS
  #define OTA_LORA_PROACTIVE_ACK_INTERVAL_MS 1000UL
#endif
#ifndef OTA_LORA_PROACTIVE_ACK_MAX
  #define OTA_LORA_PROACTIVE_ACK_MAX 3U
#endif
#ifndef OTA_LORA_NO_UPDATE_COOLDOWN_MS
  #define OTA_LORA_NO_UPDATE_COOLDOWN_MS 1000*3600UL
#endif
#ifndef OTA_LORA_FAST_BW_KHZ
  #define OTA_LORA_FAST_BW_KHZ 500U
#endif
#ifndef OTA_LORA_FAST_SF
  #define OTA_LORA_FAST_SF 7U
#endif
#ifndef OTA_LORA_FAST_CR
  #define OTA_LORA_FAST_CR 5U
#endif
#ifndef OTA_LORA_FAST_PREAMBLE
  #define OTA_LORA_FAST_PREAMBLE 6U
#endif
#ifndef OTA_LORA_FAST_SYNCWORD
  #define OTA_LORA_FAST_SYNCWORD 0x12U
#endif

void ota_lora_begin();
void ota_lora_prepare_hwinfo(hwInfoData &info);
void ota_lora_note_hwinfo_tx_started();
uint32_t ota_lora_next_hwinfo_due_ms();
void ota_lora_defer_hwinfo_retry(uint32_t delay_ms);
bool ota_lora_on_tx_complete();
// A transmission that was started but did not complete (start refused by the
// chip, or no TX-done within the timeout).
void ota_lora_note_tx_failed();
bool ota_lora_poll();
bool ota_lora_busy();
// True while an update session has the watchdog switched off. Whoever re-enables
// the watchdog (sleep(), settings writes) has to leave it off then.
bool ota_lora_wdt_paused();
// True while the station only waits for an answer to its OTA HWInfo - not during
// a running update, where the watchdog is paused and timing matters.
bool ota_lora_offer_waiting();
// Milliseconds left in that wait, 0 once the window has closed.
uint32_t ota_lora_offer_ms_left();
// Offer nonce or session START pending, with nothing to do but listen.
bool ota_lora_rx_waiting();
uint32_t ota_lora_rx_wait_ms_left();
// Milliseconds until the error LED signal changes next, 0 when none runs. The
// main loop must not go to its long sleep while this is non-zero.
uint32_t ota_lora_led_wait_ms();
