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

#ifndef PLAT_CLASS_H
#define PLAT_CLASS_H

#include "stdint.h"

enum EL_VR_VENDER_MODULE {
	DELTA_UBC_AND_MPS_VR,
	DELTA_UBC_AND_RNS_VR,
	REED_UBC_AND_MPS_VR,
	REED_UBC_AND_RNS_VR,
	FLEX_UBC_AND_MPS_VR,
	FLEX_UBC_AND_RNS_VR,
	LUXSHURE_UBC_AND_MPS_VR,
	LUXSHURE_UBC_AND_RNS_VR,
	CYNTEX_UBC_AND_MPS_VR,
	CYNTEX_UBC_AND_RNS_VR,
	LUXSHURE_6321_UBC_AND_2ND_MPS_VR = 0x0A,
	LUXSHURE_6321_UBC_AND_RNS_VR = 0x0B,
	DELTA_UBC_AND_2ND_MPS_VR = 0x0C,
	LUXSHURE_UBC_AND_2ND_MPS_VR = 0x0E,
	VENDOR_TYPE_UNKNOWN,
};

enum VR_MODULE {
	VR_MODULE_MPS,
	VR_MODULE_RNS,
	VR_MODULE_UNKNOWN,
};

enum UBC_MODULE {
	UBC_MODULE_DELTA,
	UBC_MODULE_REED,
	UBC_MODULE_FLEX,
	UBC_MODULE_LUXSHARE,
	UBC_MODULE_CYNTEX,
	UBC_MODULE_UNKNOWN,
};

enum TMP_MODULE {
	TMP_MODULE_TMP432,
	TMP_MODULE_EMC1413,
	TMP_MODULE_TYPE_UNKNOWN,
};

enum ASIC_BOARD_ID {
	ASIC_BOARD_ID_RSVD1,
	ASIC_BOARD_ID_RSVD2,
	ASIC_BOARD_ID_ELECTRA,
	ASIC_BOARD_ID_EVB,
	ASIC_BOARD_ID_UNKNOWN,
};

enum ADC_TYPE {
	ADC_TYPE_AD4058,
	ADC_TYPE_ADS7066,
	ADC_TYPE_UNKNOWN,
};

enum REV_ID {
	REV_ID_POC_FAB1,
	REV_ID_POC_FAB1_5,
	REV_ID_POC_FAB2,
	REV_ID_DVT1_FAB3,
	REV_ID_DVT2_FAB4,
	REV_ID_PVT_FAB5,
	REV_ID_MP,
	REV_ID_TBD,
	REV_ID_UNKNOWN,
};

/* ASIC_TYPE_ID1 (GPIO37), ASIC_TYPE_ID0 (GPIO80) */
enum ASIC_TYPE {
	ASIC_TYPE_DBB,
	ASIC_TYPE_QCP1,
	ASIC_TYPE_QCP2,
	ASIC_TYPE_QCP3,
	ASIC_TYPE_UNKNOWN,
};

/* CPLD 0x9F: bit1 ASIC_HBM_ID1, bit0 ASIC_HBM_ID0 */
enum HBM_TYPE {
	HBM_TYPE_MICRON,
	HBM_TYPE_SAMSUNG,
	HBM_TYPE_SK_HYNIX,
	HBM_TYPE_RSVD,
	HBM_TYPE_UNKNOWN,
};

void init_plat_config();
void init_asic_type();
uint8_t get_vr_module();
uint8_t get_vr_vendor_module();
bool is_vr_vendor_2nd_mps(void);
uint8_t get_ubc_module();
uint8_t get_tmp_module();
uint8_t get_mmc_slot();
uint8_t get_asic_board_id();
uint8_t get_board_rev_id();
uint8_t get_tray_location();
uint8_t get_asic_type();
uint8_t get_hbm_type();
bool plat_cpld_eerprom_read(uint8_t *data, uint16_t offset, uint8_t len);
#endif
