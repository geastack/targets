// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

// Runs fn(arg) on a stack in internal RAM, which mapping and unmapping flash needs. False when
// it could not run. Without a runner a model can't be loaded.
using gea_speaker_embedding_internal_stack_fn_t = bool (*)(void (*fn)(void *), void *arg);

void gea_speaker_embedding_set_internal_stack_runner(gea_speaker_embedding_internal_stack_fn_t runner);
bool gea_speaker_embedding_running();
bool gea_speaker_embedding_start(const char *partition_label, const uint8_t *pcm_bytes, size_t pcm_len);
// 1 when a run has succeeded, -1 when one has failed, 0 otherwise. Reports each run once; the
// getters below then return its result. The next start() has to wait for that.
int gea_speaker_embedding_poll();
int gea_speaker_embedding_length();
float gea_speaker_embedding_at(int index);
std::string gea_speaker_embedding_last_error();
double gea_speaker_embedding_last_load_ms();
double gea_speaker_embedding_last_preprocess_ms();
double gea_speaker_embedding_last_infer_ms();
void gea_speaker_embedding_unload();
