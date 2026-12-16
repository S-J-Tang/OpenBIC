/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef _PLAT_VR_TEST_MODE_H_
#define _PLAT_VR_TEST_MODE_H_

#include <stdbool.h>
#include <stdint.h>
#include "plat_hook.h"

#define VR_FAST_OCP_REG 0x46
#define VR_SLOW_OCP_REG 0xEA
#define VR_UVP_REG 0x44
#define VR_OVP_REG 0x40
#define VR_VOUT_MAX_REG 0x24
#define VR_VOUT_REG 0x21
#define VR_LOOPCFG_REG 0xF0

#define VR_UVP_0_DMA_ADDR 0xEA3D
#define VR_UVP_1_DMA_ADDR 0xEABD
#define VR_OVP_0_DMA_ADDR 0xEA3E
#define VR_OVP_1_DMA_ADDR 0xEABE

#define NO_USE 0xFF //VR_UVP_THRESHOLD_GAIN_NO_USE
#define NO_ACTION 0 // ovp2 threshold no action
#define LATCH_OFF 1 // ovp2 threshold latch off
#define ENABLE 1 // divider enable
#define DISABLE 0 // divider disable

typedef struct {
	uint8_t vr_rail;
	uint16_t fast_ocp;
	uint16_t slow_ocp;
	uint16_t uvp;
	uint16_t ovp;
	uint16_t vout_max;
	uint16_t vset_min;
	uint16_t vset_max;
	uint16_t vout_default;
} vr_test_mode_setting_t;

typedef struct {
	uint8_t vr_rail;
	uint16_t total_ocp;
	uint16_t mp2971_uvp_threshold_gain;
	uint16_t uvp_threshold;
	uint16_t vset_min;
	uint16_t vset_max;
	uint16_t ovp2_threshold;
	uint16_t ovp1_threshold;
	uint16_t ovp2;
	uint16_t ovp1;
	uint16_t vout_default;
	uint16_t vout_max;
	uint16_t uvp;
} mps_vr_test_mode_setting_t;

/* VR normal-mode values, captured from the VR before entering test mode */
#define VR_TEST_MODE_RAIL_NUM VR_RAIL_E_P3V3_OSFP_VOLT_V // not include P3V3
#define VR_TEST_MODE_EEPROM_MAGIC 0x5654 // "VT"
#define VR_TEST_MODE_EEPROM_VERSION 4 // v4: MPS saves mp2971 ovp2 action and divider
#define VR_TEST_MODE_NOT_SAVED 0xFF // field not touched by test mode on this rail

typedef struct __attribute__((packed)) {
	uint16_t fast_ocp; // 0.1 A
	uint16_t slow_ocp; // 0.1 A
	uint16_t uvp; // mV
	uint16_t ovp; // mV
	uint16_t vout_max; // mV
	uint16_t vset_min; // mV
	uint16_t vset_max; // mV
	uint16_t vout; // mV, without MMC voffset
} rns_vr_normal_setting_t;

typedef struct __attribute__((packed)) {
	uint16_t total_ocp; // A
	uint16_t uvp_threshold; // mV
	uint16_t ovp1; // mV
	uint16_t vout_max; // mV
	uint16_t vset_min; // mV
	uint16_t vset_max; // mV
	uint16_t vout; // mV, without MMC voffset
	uint8_t ovp2_action; // mp2971: NO_ACTION / LATCH_OFF; NUWA (always no action): NOT_SAVED
	uint8_t div_en; // mp2971 only (not VPP): ENABLE / DISABLE, else VR_TEST_MODE_NOT_SAVED
} mps_vr_normal_setting_t;

typedef struct __attribute__((packed)) {
	uint16_t magic;
	uint8_t version;
	uint8_t test_mode_flag;
	uint8_t vr_module; // VR_MODULE_RNS / VR_MODULE_MPS
	uint8_t reserved[3];
	union {
		rns_vr_normal_setting_t rns[VR_TEST_MODE_RAIL_NUM];
		mps_vr_normal_setting_t mps[VR_TEST_MODE_RAIL_NUM];
	};
} vr_test_mode_eeprom_t;

extern const vr_test_mode_setting_t vr_test_mode_table[];
extern const uint8_t vr_test_mode_table_size;

extern const mps_vr_test_mode_setting_t vr_mps_test_mode_table[];
extern const uint8_t vr_mps_test_mode_table_size;

bool update_vr_reg(uint8_t rail, uint8_t reg, uint16_t val);
bool get_vr_test_mode_reg_value(uint8_t rail, uint8_t reg, uint16_t *val);
bool get_vr_test_mode_flag(void);
bool vr_test_mode_enable(bool onoff);
const vr_test_mode_eeprom_t *get_vr_test_mode_eeprom(void);
void init_vr_test_mode_polling(void);
bool dma_write_vr(uint8_t rail, uint16_t reg, uint8_t *data, uint8_t len);
bool dma_read_vr(uint8_t rail, uint16_t reg, uint8_t *data, uint8_t len);
bool get_vr_offset_uvp_ovp(uint8_t rail, uint16_t *uvp, uint16_t *ovp);
bool use_offset_uvp_ovp(uint8_t rail);
bool get_vr_fixed_uvp_ovp_enable(uint8_t rail);
bool set_vr_fixed_uvp_ovp_enable(uint8_t rail, uint8_t enable);
#endif /* _PLAT_VR_TEST_MODE_H_ */
