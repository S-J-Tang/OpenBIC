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

#include <stdio.h>
#include <string.h>
#include <logging/log.h>

#include "plat_class.h"
#include "plat_cpld.h"
#include "plat_pldm_sensor.h"
#include "plat_fru.h"
#include "plat_i2c.h"
#include "plat_util.h"
#include "plat_cpld.h"
#include "plat_mctp.h"
#include "plat_user_setting.h"
#include "plat_adc.h"
#include "hal_gpio.h"
#include "plat_gpio.h"
#include "plat_isr.h"
#include "plat_hook.h"

#define BOARD_TYPE_MASK (BIT(0) | BIT(1))
#define REV_ID_MASK (BIT(0) | BIT(1) | BIT(2))
#define HBM_ID_MASK (BIT(0) | BIT(1))

#define I2C_BUS_TMP I2C_BUS3

LOG_MODULE_REGISTER(plat_class);

static uint8_t vr_module = VR_MODULE_UNKNOWN;
static uint8_t ubc_module = UBC_MODULE_UNKNOWN;
static uint8_t tmp_module = TMP_MODULE_TYPE_UNKNOWN;
static uint8_t vr_vendor_module = VENDOR_TYPE_UNKNOWN;
static uint8_t asic_board_id = ASIC_BOARD_ID_UNKNOWN;
static uint8_t board_rev_id = REV_ID_UNKNOWN;
static uint8_t mmc_slot = 0;
static uint8_t tray_location = 0;
static uint8_t asic_type = ASIC_TYPE_UNKNOWN;
static uint8_t hbm_type = HBM_TYPE_UNKNOWN;

// clang-format off
const char *vr_vendor_module_name[] = {
	"DELTA_UBC_AND_MPS_VR",
	"DELTA_UBC_AND_RNS_VR",
	"REED_UBC_AND_MPS_VR",
	"REED_UBC_AND_RNS_VR",
	"FLEX_UBC_AND_MPS_VR",
	"FLEX_UBC_AND_RNS_VR",
	"LUXSHURE_UBC_AND_MPS_VR",
	"LUXSHURE_UBC_AND_RNS_VR",
	"CYNTEX_UBC_AND_MPS_VR",
	"CYNTEX_UBC_AND_RNS_VR",
	"LUXSHURE_6321_UBC_AND_MPS_VR", // 0x0A: LUXSHARE LX6321 UBC + 2nd source MPS VR (MP2971 + MP29526)
	"LUXSHURE_6321_UBC_AND_RNS_VR", // 0x0B: LUXSHARE LX6321 UBC + RNS VR
	"DELTA_UBC_AND_MPS_VR", // 0x0C: DELTA UBC + 2nd source MPS VR (MP2971 + MP29526)
	"RESERVED",
	"LUXSHURE_UBC_AND_MPS_VR", // 0x0E: LUXSHARE UBC + 2nd source MPS VR (MP2971 + MP29526)
	"VENDOR_TYPE_UNKNOWN",
};

const char *vr_module_name[] = {
	"VR_MODULE_MPS",
	"VR_MODULE_RNS",
	"VR_MODULE_UNKNOWN",
};

const char *ubc_module_name[] = {
	"UBC_MODULE_DELTA",
	"UBC_MODULE_REED",
	"UBC_MODULE_FLEX",
	"UBC_MODULE_LUXSHARE",
	"UBC_MODULE_CYNTEX",
	"UBC_MODULE_UNKNOWN",
};
// clang-format on

bool plat_cpld_eerprom_read(uint8_t *data, uint16_t offset, uint8_t len)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);

	memset(data, 0, 1);

	I2C_MSG i2c_msg = { 0 };
	uint8_t retry = 5;
	i2c_msg.bus = I2C_BUS11;
	i2c_msg.target_addr = CPLD_EEPROM_ADDR;
	i2c_msg.tx_len = 2;
	i2c_msg.rx_len = len;
	i2c_msg.data[0] = offset >> 8;
	i2c_msg.data[1] = offset & 0xFF;

	if (i2c_master_read(&i2c_msg, retry)) {
		LOG_ERR("Failed to read cpld fru offset 0");
		return false;
	}

	memcpy(data, i2c_msg.data, len);
	return true;
}

void init_board_type(void)
{
	uint8_t board_type_data = ASIC_BOARD_ID_UNKNOWN;
	//get CPLD BOARD_TYPE
	if (!plat_read_cpld(CPLD_OFFSET_ASIC_BOARD_ID, &board_type_data, 1)) {
		LOG_ERR("Failed to get CPLD BOARD_TYPE 0x%02X", CPLD_OFFSET_ASIC_BOARD_ID);
	}
	board_type_data = board_type_data & BOARD_TYPE_MASK;

	//print board type word
	switch (board_type_data) {
	case ASIC_BOARD_ID_ELECTRA:
		asic_board_id = ASIC_BOARD_ID_ELECTRA;
		LOG_INF("BOARD_TYPE(0x%02X) = ELECTRA", asic_board_id);
		break;
	case ASIC_BOARD_ID_EVB:
		asic_board_id = ASIC_BOARD_ID_EVB;
		LOG_INF("BOARD_TYPE(0x%02X) = EVB_BD", asic_board_id);
		break;
	default:
		LOG_ERR("BOARD_TYPE = 0x%02X", board_type_data);
		break;
	}
}

void init_board_stage(void)
{
	uint8_t board_stage_data = REV_ID_UNKNOWN;
	//get CPLD BOARD_STAGE
	if (!plat_read_cpld(CPLD_OFFSET_BOARD_REV_ID, &board_stage_data, 1)) {
		LOG_ERR("Failed to get CPLD BOARD_STAGE 0x%02X", CPLD_OFFSET_BOARD_REV_ID);
	}
	board_stage_data = board_stage_data & REV_ID_MASK;

	//print board stage word
	switch (board_stage_data) {
	case REV_ID_POC_FAB1:
		board_rev_id = REV_ID_POC_FAB1;
		LOG_INF("BOARD_STAGE(0x%02X) = POC(FAB1)", board_rev_id);
		break;
	case REV_ID_POC_FAB1_5:
		board_rev_id = REV_ID_POC_FAB1_5;
		LOG_INF("BOARD_STAGE(0x%02X) = POC(FAB1.5)", board_rev_id);
		break;
	case REV_ID_POC_FAB2:
		board_rev_id = REV_ID_POC_FAB2;
		LOG_INF("BOARD_STAGE(0x%02X) = POC(FAB2)", board_rev_id);
		break;
	case REV_ID_DVT1_FAB3:
		board_rev_id = REV_ID_DVT1_FAB3;
		LOG_INF("BOARD_STAGE(0x%02X) = DVT1(FAB3)", board_rev_id);
		break;
	case REV_ID_DVT2_FAB4:
		board_rev_id = REV_ID_DVT2_FAB4;
		LOG_INF("BOARD_STAGE(0x%02X) = DVT2(FAB4)", board_rev_id);
		break;
	case REV_ID_PVT_FAB5:
		board_rev_id = REV_ID_PVT_FAB5;
		LOG_INF("BOARD_STAGE(0x%02X) = PVT(FAB5)", board_rev_id);
		break;
	case REV_ID_MP:
		board_rev_id = REV_ID_MP;
		LOG_INF("BOARD_STAGE(0x%02X) = MP", board_rev_id);
		break;
	default:
		LOG_INF("BOARD_STAGE = 0x%02X", board_stage_data);
		break;
	}
}

void init_tmp_vendor_type(void)
{
	I2C_MSG i2c_msg = { 0 };
	uint8_t retry = 5;
	i2c_msg.bus = I2C_BUS_TMP;
	i2c_msg.target_addr = ASIC_NUWA0_SENSOR0_ADDR;
	i2c_msg.tx_len = 1;
	i2c_msg.rx_len = 1;
	i2c_msg.data[0] = 0xFE; //MFG ID REG

	int ret = 0;
	if (ret == i2c_master_read(&i2c_msg, retry)) {
		LOG_INF("Assume TMP is TMP432 by address check");
		tmp_module = TMP_MODULE_TMP432;
		return;
	} else {
		LOG_INF("Assume TMP is EMC1413 by register check");
		tmp_module = TMP_MODULE_EMC1413;
		return;
	}
}

void init_vr_vendor_type(void)
{
	//get CPLD VR_VENDOR_TYPE
	if (!plat_read_cpld(CPLD_OFFSET_VR_VENDER_TYPE, &vr_vendor_module, 1)) {
		LOG_ERR("Failed to get CPLD VR_VENDOR_TYPE 0x%02X", CPLD_OFFSET_VR_VENDER_TYPE);
	}

	vr_vendor_module &= 0x0F;

	if (vr_vendor_module == DELTA_UBC_AND_2ND_MPS_VR) {
		// 0x0A-0x0C/0x0E don't fit the generic (value >> 1) & 0x07 UBC decode.
		vr_module = VR_MODULE_MPS;
		ubc_module = UBC_MODULE_DELTA;
	} else if (vr_vendor_module == LUXSHURE_UBC_AND_2ND_MPS_VR ||
		   vr_vendor_module == LUXSHURE_6321_UBC_AND_2ND_MPS_VR) {
		// LX6321 shares the LX6310 driver (sensor_dev_lx6301)
		vr_module = VR_MODULE_MPS;
		ubc_module = UBC_MODULE_LUXSHARE;
	} else if (vr_vendor_module == LUXSHURE_6321_UBC_AND_RNS_VR) {
		vr_module = VR_MODULE_RNS;
		ubc_module = UBC_MODULE_LUXSHARE;
	} else {
		vr_module = (vr_vendor_module & 0x01);
		ubc_module = (vr_vendor_module >> 1) & 0x07;
		// 0x0D/0x0F (reserved or CPLD read failure) decode to 6/7, out of ubc_module_name[]
		if (ubc_module > UBC_MODULE_UNKNOWN)
			ubc_module = UBC_MODULE_UNKNOWN;
	}

	bool is_evt1a_luxshare_quirk =
		(vr_vendor_module == 0x08 && board_rev_id == REV_ID_POC_FAB1);

	if (is_evt1a_luxshare_quirk) {
		vr_module = 0x01;
		ubc_module = 0x03;
	}

	LOG_INF("vr_vendor_module=%s (ubc=%s, vr=%s)",
		is_evt1a_luxshare_quirk ? "LUXSHARE_UBC_AND_RNS_VR" :
					  vr_vendor_module_name[vr_vendor_module],
		ubc_module_name[ubc_module], vr_module_name[vr_module]);
}

/* DVT1(FAB3) boards that use DBB ASIC, identified by FRU board serial; others are QCP1 */
static const char *const dbb_board_serials[] = {
	"TW0335563900001", "TW0335563900003", "TW0335563900004", "TW0335564000001",
	"TW0345563900001", "TW0355563900001", "TW0355563900002", "TW0355563900003",
	"TW0355563900004", "TW0355563900005", "TW0355563900006", "TW0355564000001",
	"TW0355564000002", "TW0355564000003", "TW0355564000004", "TW0355564000005",
	"TW0355564000006", "TW0365564100001", "TW0365564100002", "TW0365564100003",
	"TW0365564100004", "TW0365564100005", "TW0365564100006", "TW0365564100007",
	"TW0365564100008", "TW0365564100009", "TW0365564100010", "TW0365564100011",
	"TW0365564100012", "TW0375564100001", "TW0375564100002", "TW0375564100003",
	"TW0375564100004", "TW0375564100005", "TW0375564100006", "TW0375564100007",
	"TW0375564100008", "TW0375564100009", "TW0375564100010", "TW0375564100011",
	"TW0375564100012",
};

static bool is_dbb_board_serial(const FRU_INFO *fru)
{
	const char *serial = fru->board.board_serial;
	/* Ignore trailing spaces / padding in the FRU field */
	size_t len = strnlen(serial, sizeof(fru->board.board_serial));
	while ((len > 0) && (serial[len - 1] == ' ')) {
		len--;
	}

	for (size_t i = 0; i < ARRAY_SIZE(dbb_board_serials); i++) {
		if ((strlen(dbb_board_serials[i]) == len) &&
		    !strncmp(serial, dbb_board_serials[i], len)) {
			return true;
		}
	}

	return false;
}

/* Must be called after init_fru_info(): DVT1(FAB3) uses FRU board serial */
void init_asic_type()
{
	if (board_rev_id >= REV_ID_UNKNOWN) {
		asic_type = ASIC_TYPE_UNKNOWN;
		return;
	}

	/* Before DVT1(FAB3): always DBB */
	if (board_rev_id < REV_ID_DVT1_FAB3) {
		asic_type = ASIC_TYPE_DBB;
		LOG_INF("ASIC type: 0x%x (before FAB3, default DBB)", asic_type);
		return;
	}

	/* DVT1(FAB3): DBB if board serial is in the DBB list, otherwise QCP1 */
	if (board_rev_id == REV_ID_DVT1_FAB3) {
		const FRU_INFO *fru = get_fru_info();
		if (!fru) {
			LOG_ERR("FRU info not available, can't get ASIC type by board serial");
			asic_type = ASIC_TYPE_UNKNOWN;
			return;
		}

		asic_type = is_dbb_board_serial(fru) ? ASIC_TYPE_DBB : ASIC_TYPE_QCP1;
		LOG_INF("ASIC type: 0x%x (FAB3, by board serial)", asic_type);
		return;
	}

	/* From DVT2(FAB4): ASIC_TYPE_ID1/ASIC_TYPE_ID0: 00: DBB, 01: QCP1, 10: QCP2, 11: QCP3 */
	int id0 = gpio_get(ASIC_TYPE_ID0);
	int id1 = gpio_get(ASIC_TYPE_ID1);

	if (id0 < 0 || id1 < 0) {
		LOG_ERR("Failed to get ASIC type, id1: %d, id0: %d", id1, id0);
		asic_type = ASIC_TYPE_UNKNOWN;
		return;
	}

	asic_type = (uint8_t)(((id1 & 0x1) << 1) | (id0 & 0x1));
	LOG_INF("ASIC type: 0x%x (by GPIO)", asic_type);
}

void init_hbm_type(void)
{
	uint8_t data = 0;

	if (!plat_read_cpld(CPLD_OFFSET_ASIC_HBM_ID, &data, 1)) {
		LOG_ERR("Failed to get CPLD ASIC_HBM_ID 0x%02X", CPLD_OFFSET_ASIC_HBM_ID);
		hbm_type = HBM_TYPE_UNKNOWN;
		return;
	}

	// ASIC_HBM_ID1/ASIC_HBM_ID0: 00: Micron, 01: Samsung, 10: SK Hynix, 11: RSVD
	hbm_type = data & HBM_ID_MASK;
	LOG_INF("HBM type: 0x%x", hbm_type);
}

void init_plat_config()
{
	init_board_type();
	init_board_stage();
	init_tmp_vendor_type();
	init_vr_vendor_type();
	init_hbm_type();
	// cpld fru offset 0: slot
	plat_cpld_eerprom_read(&mmc_slot, MMC_SLOT_USER_SETTING_OFFSET, 1);
	change_sensor_cfg(asic_board_id, tmp_module, vr_module, ubc_module, board_rev_id);
	// mmc slot 1-4 * 0x0A
	uint8_t init_plat_eid = ((get_mmc_slot() + 1) * MCTP_DEFAULT_ENDPOINT);
	plat_set_eid(init_plat_eid);
	// cpld fru offset 0x3FF: tray location
	plat_cpld_eerprom_read(&tray_location, 1023, 1);
	LOG_INF("init_plat_eid: 0x%x", init_plat_eid);
}

uint8_t get_vr_module()
{
	return vr_module;
}

uint8_t get_vr_vendor_module()
{
	return vr_vendor_module;
}

/* CPLD 0x0A/0x0C/0x0E, or 2nd source MPS probed at boot (FAB2 CPLD doesn't report it) */
bool is_vr_vendor_2nd_mps(void)
{
	return (vr_vendor_module == DELTA_UBC_AND_2ND_MPS_VR ||
		vr_vendor_module == LUXSHURE_UBC_AND_2ND_MPS_VR ||
		vr_vendor_module == LUXSHURE_6321_UBC_AND_2ND_MPS_VR ||
		fab2_mps_ic_second_source[VR_RAIL_E_ASIC_P0V75_NUWA0_VDD] ||
		fab2_mps_ic_second_source[VR_RAIL_E_ASIC_P0V75_NUWA1_VDD]);
}

uint8_t get_ubc_module()
{
	return ubc_module;
}

uint8_t get_tmp_module()
{
	return tmp_module;
}

uint8_t get_mmc_slot()
{
	return mmc_slot;
}

uint8_t get_asic_board_id()
{
	return asic_board_id;
}

uint8_t get_board_rev_id()
{
	return board_rev_id;
}

uint8_t get_tray_location()
{
	return tray_location;
}

uint8_t get_asic_type()
{
	return asic_type;
}

uint8_t get_hbm_type()
{
	return hbm_type;
}

// clang-format off
void pal_show_board_types(const struct shell *shell)
{
	uint8_t adc_type = 0;
	adc_type = get_adc_type();

	shell_print(shell, "* BOARD_TYPE:    (0x%02X)%s", asic_board_id,
		    (asic_board_id == ASIC_BOARD_ID_ELECTRA) ? "ELECTRA" :
		    (asic_board_id == ASIC_BOARD_ID_EVB)     ? "EVB" :
							       "not supported");

	if (asic_board_id == ASIC_BOARD_ID_EVB) {
		shell_print(shell, "* BOARD_STAGE:   (0x%02X)%s", board_rev_id,
			    (board_rev_id == REV_ID_POC_FAB1) ? "REV_ID_POC_FAB1" :
			    (board_rev_id == REV_ID_POC_FAB1_5) ? "REV_ID_POC_FAB1_5" :
			    (board_rev_id == REV_ID_POC_FAB2)  ? "REV_ID_POC_FAB2" :
			    (board_rev_id == REV_ID_DVT1_FAB3)   ? "REV_ID_DVT1_FAB3" :
			    (board_rev_id == REV_ID_DVT2_FAB4)   ? "REV_ID_DVT2_FAB4" :
			    (board_rev_id == REV_ID_PVT_FAB5)	   ? "REV_ID_PVT_FAB5" :
			    (board_rev_id == REV_ID_MP)	   ? "REV_ID_MP" :
							     "not supported");
	} else if (asic_board_id == ASIC_BOARD_ID_ELECTRA) {
		shell_print(shell, "* BOARD_STAGE:   (0x%02X)%s", board_rev_id,
			    (board_rev_id == REV_ID_POC_FAB1) ? "REV_ID_POC_FAB1" :
			    (board_rev_id == REV_ID_POC_FAB1_5) ? "REV_ID_POC_FAB1_5" :
			    (board_rev_id == REV_ID_POC_FAB2)  ? "REV_ID_POC_FAB2" :
			    (board_rev_id == REV_ID_DVT1_FAB3)   ? "REV_ID_DVT1_FAB3" :
			    (board_rev_id == REV_ID_DVT2_FAB4)   ? "REV_ID_DVT2_FAB4" :
			    (board_rev_id == REV_ID_PVT_FAB5)	   ? "REV_ID_PVT_FAB5" :
			    (board_rev_id == REV_ID_MP)	   ? "REV_ID_MP" :
							     "not supported");
	}

	shell_print(shell, "* VR_VENDOR_TYPE:(0x%02X)%s", vr_vendor_module,
		    (vr_vendor_module == DELTA_UBC_AND_MPS_VR)	  ? "DELTA_UBC_AND_MPS_VR" :
		    (vr_vendor_module == DELTA_UBC_AND_RNS_VR)	  ? "DELTA_UBC_AND_RNS_VR" :
		    (vr_vendor_module == REED_UBC_AND_MPS_VR)	  ? "REED_UBC_AND_MPS_VR" :
		    (vr_vendor_module == REED_UBC_AND_RNS_VR)	  ? "REED_UBC_AND_RNS_VR" :
			(vr_vendor_module == FLEX_UBC_AND_MPS_VR) ? "FLEX_UBC_AND_MPS_VR" :
		    (vr_vendor_module == FLEX_UBC_AND_RNS_VR) ? "FLEX_UBC_AND_RNS_VR" :
		    (vr_vendor_module == LUXSHURE_UBC_AND_MPS_VR) ? "LUXSHURE_UBC_AND_MPS_VR" :
		    (vr_vendor_module == LUXSHURE_UBC_AND_RNS_VR) ? "LUXSHURE_UBC_AND_RNS_VR" :
			(vr_vendor_module == CYNTEX_UBC_AND_MPS_VR) ?
			((board_rev_id == REV_ID_POC_FAB1) ? "LUXSHARE_UBC_AND_RNS_VR" :
							       "CYNTEX_UBC_AND_MPS_VR") :
		    (vr_vendor_module == CYNTEX_UBC_AND_RNS_VR) ? "CYNTEX_UBC_AND_RNS_VR" :
			(vr_vendor_module == LUXSHURE_6321_UBC_AND_2ND_MPS_VR) ? "LUXSHURE_6321_UBC_AND_MPS_VR" :
			(vr_vendor_module == LUXSHURE_6321_UBC_AND_RNS_VR) ? "LUXSHURE_6321_UBC_AND_RNS_VR" :
			(vr_vendor_module == DELTA_UBC_AND_2ND_MPS_VR) ? "DELTA_UBC_AND_MPS_VR" :
			(vr_vendor_module == LUXSHURE_UBC_AND_2ND_MPS_VR) ? "LUXSHURE_UBC_AND_MPS_VR" :
								    "not supported");
	bool is_lx6321 = (vr_vendor_module == LUXSHURE_6321_UBC_AND_2ND_MPS_VR ||
			  vr_vendor_module == LUXSHURE_6321_UBC_AND_RNS_VR);
	shell_print(shell, "* UBC_TYPE:      (0x%02X)%s", ubc_module,
		    (ubc_module == UBC_MODULE_DELTA)	? "UBC_DELTA_S54SS4P1A2" :
		    (ubc_module == UBC_MODULE_REED)	? "UBC_REED_RSM3514E" :
			(ubc_module == UBC_MODULE_FLEX) ? "UBC_FLEX" :
		    (ubc_module == UBC_MODULE_LUXSHARE) ?
			(is_lx6321 ? "UBC_LUXSHURE_LX6321" : "UBC_LUXSHURE_LX6310") :
			(ubc_module == UBC_MODULE_CYNTEX) ? "UBC_CYNTEX" :
							  "not supported");

	shell_print(shell, "* VR_TYPE:       (0x%02X)%s", vr_module,
		    (vr_module == VR_MODULE_MPS) ?
			(is_vr_vendor_2nd_mps() ? "VR_MPS_MP2971_MP29526" : "VR_MPS_MP2971_MP29816C") :
		    (vr_module == VR_MODULE_RNS) ? "VR_RNS_RAA229140_RAA228249" :
						   "not supported");

	shell_print(shell, "* TMP_TYPE:      (0x%02X)%s", tmp_module,
		    (tmp_module == TMP_MODULE_TMP432) ? "TMP_TMP75_TMP432" :
			(tmp_module == TMP_MODULE_EMC1413) ? "TMP_TMP75_EMC1413" :
							"not supported");

	shell_print(shell, "* ADC_TYPE:      (0x%02X)%s", adc_type,
		    (adc_type == ADI_AD4058) ? "ADI_AD4058" :
		    (adc_type == TIC_ADS7066) ? "TI_ADS7066" : "not supported");

	if (board_rev_id >= REV_ID_DVT1_FAB3) {
		shell_print(shell, "* ASIC_TYPE:     (0x%02X)%s", asic_type,
			    (asic_type == ASIC_TYPE_DBB)  ? "ASIC_TYPE_DBB" :
			    (asic_type == ASIC_TYPE_QCP1) ? "ASIC_TYPE_QCP1" :
			    (asic_type == ASIC_TYPE_QCP2) ? "ASIC_TYPE_QCP2" :
			    (asic_type == ASIC_TYPE_QCP3) ? "ASIC_TYPE_QCP3" :
							    "not supported");
	}
	shell_print(shell, "* HBM_TYPE:      (0x%02X)%s", hbm_type,
		    (hbm_type == HBM_TYPE_MICRON)    ? "HBM_TYPE_MICRON" :
		    (hbm_type == HBM_TYPE_SAMSUNG)   ? "HBM_TYPE_SAMSUNG" :
		    (hbm_type == HBM_TYPE_SK_HYNIX)  ? "HBM_TYPE_SK_HYNIX" :
		    (hbm_type == HBM_TYPE_RSVD)      ? "HBM_TYPE_RSVD" :
						       "not supported");
	if (is_mb_dc_on()) {
		uint8_t hamsa_flash_mfr_id = get_asic_flash_mfr_id(ASIC_SPI_HAMSA);
		uint8_t nuwa_flash_mfr_id = get_asic_flash_mfr_id(ASIC_SPI_NUWA0);
		shell_print(shell, "* HAMSA_FLASH_VENDOR:   (0x%02X)%s", hamsa_flash_mfr_id,
			    get_asic_flash_vendor_name(hamsa_flash_mfr_id));
		shell_print(shell, "* NUWA0/1_FLASH_VENDOR: (0x%02X)%s", nuwa_flash_mfr_id,
			    get_asic_flash_vendor_name(nuwa_flash_mfr_id));
	}
	shell_print(shell, "* I2C connection for NUWA0/1 to MMC: Enable");
	return;
}

// clang-format on

void pal_show_extra_info(const struct shell *shell)
{
	pal_show_board_types(shell);

	return;
}
