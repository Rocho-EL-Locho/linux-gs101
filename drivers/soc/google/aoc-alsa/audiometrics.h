/* SPDX-License-Identifier: GPL-2.0 */
/* Shim: Audiometrics (amplifiers/audiometrics) – auf diesem Port keine Telemetrie. */
#ifndef __SHIM_AUDIOMETRICS_H
#define __SHIM_AUDIOMETRICS_H
static inline int update_audio_share_pwr_state(int idx, bool on) { return 0; }
static inline int update_audio_mel_adc(int idx, int val) { return 0; }
/* Shim: PDM-Mik-Telemetrie */
#define pdm_callback_register(a, b, c) do { (void)(a); (void)(b); (void)(c); } while (0)
#endif
