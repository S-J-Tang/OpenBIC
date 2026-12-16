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
#include <stddef.h>
#include <string.h>
#include <sys/util.h>
#include <logging/log.h>
#include "eeprom.h"
#include "plat_util.h"
#include "plat_pldm_sensor.h"
#include "plat_vr_test_mode.h"
#include "plat_hook.h"
#include "plat_class.h"
#include "plat_fru.h"
#include "plat_user_setting.h"
#include "util_sys.h"

LOG_MODULE_REGISTER(plat_vr_test_mode);

struct k_thread vr_test_mode_thread;
K_KERNEL_STACK_MEMBER(vr_test_mode_thread_stack, 512);
k_tid_t vr_test_mode_tid;
bool vr_test_mode_flag = false;

bool get_vr_test_mode_flag(void)
{
	return vr_test_mode_flag;
}
// clang-format off
const vr_test_mode_setting_t vr_test_mode_table[] = {
	// vr_rail, fast ocp: x/10(A), slow ocp: x/10(A), uvp: 1(mV), ovp: 1(mV), v max: 1(mV), vset min(mV), vset max(mV), vout_default(mV)
	{ VR_RAIL_E_ASIC_P0V75_NUWA0_VDD, 15390, 15390, 200, 1073, 975, 525, 975, 0 },
	{ VR_RAIL_E_ASIC_P0V75_NUWA1_VDD, 15390, 15390, 200, 1073, 975, 525, 975, 0 },
	{ VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD, 228, 228, 200, 1287, 1170, 630, 1170, 0 },
	{ VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD, 119, 119, 200, 1130, 1130, 525, 1130, 0 },
	{ VR_RAIL_E_ASIC_P0V75_MAX_M_VDD, 1463, 1463, 200, 1130, 1130, 525, 1130, 0 },
	{ VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357, 1900, 1900, 200, 1073, 975, 525, 975, 0 },
	{ VR_RAIL_E_ASIC_P0V75_OWL_E_VDD, 1900, 1900, 200, 1073, 975, 525, 975, 0 },
	{ VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357, 1463, 1463, 200, 800, 800, 350, 800, 0 },
	{ VR_RAIL_E_ASIC_P1V05_VDDC_HBM1357, 3420, 3420, 200, 1573, 1430, 770, 1430, 0 },
	{ VR_RAIL_E_ASIC_P1V8_VPP_HBM1357, 304, 304, 200, 2470, 2340, 1260, 2340, 0 },
	{ VR_RAIL_E_ASIC_P0V9_VDDQ_HBM1357, 1900, 1900, 200, 1430, 1300, 700, 1300, 0 },
	{ VR_RAIL_E_ASIC_P0V85_HAMSA_VDD, 1140, 1140, 200, 1216, 1105, 595, 1105, 0 },
	{ VR_RAIL_E_ASIC_P0V75_MAX_N_VDD, 1463, 1463, 200, 1130, 1130, 525, 1130, 0 },
	{ VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE, 570, 570, 200, 1187, 1130, 581, 1130, 0 },
	{ VR_RAIL_E_ASIC_P0V9_VDDQ_HBM0246, 1900, 1900, 200, 1430, 1300, 700, 1300, 0 },
	{ VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE, 119, 119, 200, 1716, 1560, 840, 1560, 0 },
	{ VR_RAIL_E_ASIC_P1V05_VDDC_HBM0246, 3420, 3420, 200, 1573, 1430, 770, 1430, 0 },
	{ VR_RAIL_E_ASIC_P1V8_VPP_HBM0246, 304, 304, 200, 2470, 2340, 1260, 2340, 0 },
	{ VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246, 1463, 1463, 200, 800, 800, 350, 800, 0 },
	{ VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246, 1900, 1900, 200, 1073, 975, 525, 975, 0 },
	{ VR_RAIL_E_ASIC_P0V75_OWL_W_VDD, 1900, 1900, 200, 1073, 975, 525, 975, 0 },
	{ VR_RAIL_E_ASIC_P0V75_MAX_S_VDD, 713, 713, 200, 1130, 1130, 525, 1130, 0 },
	{ VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD, 228, 228, 200, 1287, 1170, 630, 1170, 0 },
	{ VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD, 119, 119, 200, 1130, 1130, 525, 1130, 0 },
};
const mps_vr_test_mode_setting_t vr_mps_test_mode_table[] = {
	/*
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
	*/
	{ VR_RAIL_E_ASIC_P0V75_NUWA0_VDD, 1424, NO_USE, 500, 595, 930, NO_USE, NO_USE, NO_ACTION,
	  940, NO_USE, 930, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_NUWA1_VDD, 1424, NO_USE, 500, 595, 930, NO_USE, NO_USE, NO_ACTION,
	  940, NO_USE, 930, NO_USE },
	{ VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD, 17, 0, 400, 630, 1120, NO_USE, NO_USE, NO_ACTION, 1170,
	  NO_USE, 1120, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD, 11, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1175,
	  NO_USE, 975, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_MAX_M_VDD, 120, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1175,
	  NO_USE, 975, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357, 138, 0, 400, 525, 930, NO_USE, NO_USE, NO_ACTION,
	  980, NO_USE, 930, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_OWL_E_VDD, 159, 0, 400, 525, 930, NO_USE, NO_USE, NO_ACTION, 980,
	  NO_USE, 930, NO_USE },
	{ VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357, 53, 0, 400, 280, 520, NO_USE, NO_USE, NO_ACTION, 820,
	  NO_USE, 520, NO_USE },
	{ VR_RAIL_E_ASIC_P1V05_VDDC_HBM1357, 318, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1025,
	  NO_USE, 975, NO_USE },
	{ VR_RAIL_E_ASIC_P1V8_VPP_HBM1357, 14, 0, 400, 1260, 1970, NO_USE, NO_USE, NO_ACTION, 2020,
	  NO_USE, 1970, NO_USE },
	{ VR_RAIL_E_ASIC_P0V9_VDDQ_HBM1357, 318, 0, 400, 770, 1310, NO_USE, NO_USE, NO_ACTION, 1360,
	  NO_USE, 1310, NO_USE },
	{ VR_RAIL_E_ASIC_P0V85_HAMSA_VDD, 100, 0, 400, 595, 1055, NO_USE, NO_USE, NO_ACTION, 1105,
	  NO_USE, 1055, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_MAX_N_VDD, 67, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1175,
	  NO_USE, 975, NO_USE },
	{ VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE, 50, 0, 400, 560, 1040, NO_USE, NO_USE, NO_ACTION,
	  1140, NO_USE, 1040, NO_USE },
	{ VR_RAIL_E_ASIC_P0V9_VDDQ_HBM0246, 318, 0, 400, 770, 1310, NO_USE, NO_USE, NO_ACTION, 1360,
	  NO_USE, 1310, NO_USE },
	{ VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE, 10, 0, 400, 840, 1310, NO_USE, NO_USE, NO_ACTION,
	  1360, NO_USE, 1310, NO_USE },
	{ VR_RAIL_E_ASIC_P1V05_VDDC_HBM0246, 318, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1025,
	  NO_USE, 975, NO_USE },
	{ VR_RAIL_E_ASIC_P1V8_VPP_HBM0246, 14, 0, 400, 1260, 1970, NO_USE, NO_USE, NO_ACTION, 2020,
	  NO_USE, 1970, NO_USE },
	{ VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246, 53, 0, 400, 280, 520, NO_USE, NO_USE, NO_ACTION, 820,
	  NO_USE, 520, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246, 138, 0, 400, 525, 930, NO_USE, NO_USE, NO_ACTION,
	  980, NO_USE, 930, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_OWL_W_VDD, 159, 0, 400, 525, 930, NO_USE, NO_USE, NO_ACTION, 980,
	  NO_USE, 930, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_MAX_S_VDD, 66, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1175,
	  NO_USE, 975, NO_USE },
	{ VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD, 17, 0, 400, 630, 1120, NO_USE, NO_USE, NO_ACTION, 1170,
	  NO_USE, 1120, NO_USE },
	{ VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD, 11, 0, 400, 525, 975, NO_USE, NO_USE, NO_ACTION, 1175,
	  NO_USE, 975, NO_USE },
};
// clang-format on
const uint8_t vr_test_mode_table_size = ARRAY_SIZE(vr_test_mode_table);

const uint8_t vr_mps_test_mode_table_size = ARRAY_SIZE(vr_mps_test_mode_table);

bool update_vr_reg(uint8_t rail, uint8_t reg, uint16_t val)
{
	uint8_t data[2];
	data[0] = val & 0xFF;
	data[1] = (val >> 8) & 0xFF;

	if (!plat_set_vr_reg(rail, reg, data, 2)) {
		LOG_ERR("fail to set vr rail %x, reg 0x%02x, val: %x", rail, reg, val);
		return false;
	}
	return true;
}

static bool is_raa229140a_rail(uint8_t rail)
{
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);

	return cfg && cfg->type == sensor_dev_raa229140a;
}

static bool encode_vr_test_mode_reg(uint8_t rail, uint8_t reg, uint16_t val, uint16_t *raw)
{
	CHECK_NULL_ARG_WITH_RETURN(raw, false);

	if (!is_raa229140a_rail(rail)) {
		*raw = val;
		return true;
	}

	switch (reg) {
	case VR_FAST_OCP_REG:
	case VR_SLOW_OCP_REG:
		return linear11_from_scaled(val, 10, raw); // table unit: 0.1 A
	case VR_UVP_REG:
	case VR_OVP_REG:
	case VR_VOUT_MAX_REG:
		*raw = linear16u_from_scaled(val, 1000, 9); // table unit: mV, exponent -9
		return true;
	default:
		return false;
	}
}

bool get_vr_test_mode_reg_value(uint8_t rail, uint8_t reg, uint16_t *val)
{
	CHECK_NULL_ARG_WITH_RETURN(val, false);

	bool is_raa229140a = is_raa229140a_rail(rail);
	uint8_t data[2] = { 0 };
	if (!get_raw_data_from_sensor_id(vr_rail_table[rail].sensor_id, reg, data, sizeof(data)))
		return false;

	uint16_t raw = data[0] | (data[1] << 8);
	if (!is_raa229140a) {
		*val = raw;
		return true;
	}

	switch (reg) {
	case VR_FAST_OCP_REG:
	case VR_SLOW_OCP_REG:
		*val = linear11_to_scaled(raw, 10); // return unit: 0.1 A
		return true;
	case VR_UVP_REG:
	case VR_OVP_REG:
	case VR_VOUT_MAX_REG:
		*val = linear16u_to_scaled(raw, 1000, 9); // return unit: mV, exponent -9
		return true;
	default:
		return false;
	}
}

#define VR_DMA_DATA_REG 0xC5
#define VR_DMA_ADDR_REG 0xC7

/*
 * RNS DMA access takes two steps: set the address in 0xC7, then access the data
 * through 0xC5. Hold the VR mutex across both so no other thread can change the
 * address in between.
 */
static bool dma_access_vr(uint8_t rail, uint16_t reg, uint8_t *data, uint8_t len, bool is_write)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);

	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(vr_rail_table[rail].sensor_id);
	CHECK_NULL_ARG_WITH_RETURN(cfg, false);

	/* lock the VR mutex and set page */
	if (cfg->pre_sensor_read_hook &&
	    !cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
		LOG_ERR("VR %x dma 0x%04x lock fail", rail, reg);
		return false;
	}

	uint8_t addr[2] = { reg & 0xFF, reg >> 8 };
	bool ret = plat_i2c_write(cfg->port, cfg->target_addr, VR_DMA_ADDR_REG, addr, sizeof(addr));
	if (ret) {
		if (is_write)
			ret = plat_i2c_write(cfg->port, cfg->target_addr, VR_DMA_DATA_REG, data,
					     len);
		else
			ret = plat_i2c_read(cfg->port, cfg->target_addr, VR_DMA_DATA_REG, data,
					    len);
	}
	if (!ret)
		LOG_ERR("VR %x dma %s 0x%04x fail", rail, is_write ? "write" : "read", reg);

	/* unlock the VR mutex, must be reached even if the I2C access fails */
	if (cfg->post_sensor_read_hook &&
	    !cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL))
		LOG_ERR("VR %x dma unlock fail", rail);

	return ret;
}

bool dma_write_vr(uint8_t rail, uint16_t reg, uint8_t *data, uint8_t len)
{
	return dma_access_vr(rail, reg, data, len, true);
}

bool dma_read_vr(uint8_t rail, uint16_t reg, uint8_t *data, uint8_t len)
{
	return dma_access_vr(rail, reg, data, len, false);
}

// uvp = vout - offset uvp, uvp = vout + offset ovp,
bool get_vr_offset_uvp_ovp(uint8_t rail, uint16_t *uvp, uint16_t *ovp)
{
	CHECK_NULL_ARG_WITH_RETURN(uvp, false);
	CHECK_NULL_ARG_WITH_RETURN(ovp, false);

	uint8_t data[2];
	uint8_t sensor_num = vr_rail_table[rail].sensor_id;
	if (!get_raw_data_from_sensor_id(sensor_num, VR_VOUT_REG, data, sizeof(data))) {
		LOG_ERR("VR %x get Vout fail", rail);
		return false;
	}

	bool is_raa229140a = is_raa229140a_rail(rail);
	uint16_t vout_raw = (data[1] << 8) | data[0];
	uint16_t vout = is_raa229140a ? linear16u_to_scaled(vout_raw, 1000, 9) : vout_raw;
	uint8_t page = get_vr_page(rail);

	uint16_t reg = page ? VR_UVP_1_DMA_ADDR : VR_UVP_0_DMA_ADDR;
	if (!dma_read_vr(rail, reg, data, 2)) {
		LOG_ERR("VR %x get dma uvp fail", rail);
		return false;
	}
	uint16_t uvp_offset_raw = (data[1] << 8) | data[0];
	uint16_t uvp_offset =
		is_raa229140a ? linear16u_to_scaled(uvp_offset_raw, 1000, 9) : uvp_offset_raw;

	reg = page ? VR_OVP_1_DMA_ADDR : VR_OVP_0_DMA_ADDR;
	if (!dma_read_vr(rail, reg, data, 2)) {
		LOG_ERR("VR %x get dma ovp fail", rail);
		return false;
	}
	uint16_t ovp_offset_raw = (data[1] << 8) | data[0];
	uint16_t ovp_offset =
		is_raa229140a ? linear16u_to_scaled(ovp_offset_raw, 1000, 9) : ovp_offset_raw;

	*uvp = (vout > uvp_offset) ? (vout - uvp_offset) : 0;
	*ovp = vout + ovp_offset;

	return true;
}

// check if offset uvp/ovp is used.
bool use_offset_uvp_ovp(uint8_t rail)
{
	switch (rail) {
	case VR_RAIL_E_ASIC_P0V75_NUWA0_VDD:
	case VR_RAIL_E_ASIC_P0V75_NUWA1_VDD:
		return false;
	default:
		return true;
	}
}
bool get_vr_fixed_uvp_ovp_enable(uint8_t rail)
{
	// no offset UVP/OVP setting
	if (!use_offset_uvp_ovp(rail))
		return true;

	uint8_t data[2];
	uint8_t sensor_num = vr_rail_table[rail].sensor_id;
	if (!get_raw_data_from_sensor_id(sensor_num, VR_LOOPCFG_REG, data, sizeof(data))) {
		LOG_ERR("VR %x get loopcfg fail", rail);
		return false;
	}

	if (data[1] & BIT(6))
		return true;
	return false;
}
bool set_vr_fixed_uvp_ovp_enable(uint8_t rail, uint8_t enable)
{
	// no offset UVP/OVP setting
	if (!use_offset_uvp_ovp(rail))
		return true;

	uint8_t data[2];
	uint8_t sensor_num = vr_rail_table[rail].sensor_id;
	if (!get_raw_data_from_sensor_id(sensor_num, VR_LOOPCFG_REG, data, sizeof(data))) {
		LOG_ERR("VR %x get loopcfg fail", rail);
		return false;
	}

	WRITE_BIT(data[1], 6, enable);
	if (!plat_set_vr_reg(rail, VR_LOOPCFG_REG, data, 2)) {
		LOG_ERR("VR %x set loopcfg fail: %x %x", rail, data[0], data[1]);
		return false;
	}

	return true;
}

#define VR_TEST_MODE_EEPROM_WRITE_DELAY_MS 5 // BR24G512 max write time is 3.5 ms

BUILD_ASSERT((VR_TEST_MODE_NORMAL_SETTINGS_OFFSET % EEPROM_WRITE_SIZE) == 0,
	     "VR test mode EEPROM area must be page aligned");

static vr_test_mode_eeprom_t vr_test_mode_eeprom;
static bool vr_test_mode_eeprom_valid = false;

static bool vr_test_mode_eeprom_access(bool is_write, uint16_t len)
{
	uint8_t *buf = (uint8_t *)&vr_test_mode_eeprom;

	for (uint16_t off = 0; off < len; off += EEPROM_WRITE_SIZE) {
		uint16_t chunk = MIN(EEPROM_WRITE_SIZE, len - off);
		uint32_t addr = VR_TEST_MODE_NORMAL_SETTINGS_OFFSET + off;

		if (is_write) {
			if (!plat_eeprom_write(addr, buf + off, chunk)) {
				LOG_ERR("write vr test mode eeprom 0x%x fail", addr);
				return false;
			}
			k_msleep(VR_TEST_MODE_EEPROM_WRITE_DELAY_MS);
		} else if (!plat_eeprom_read(addr, buf + off, chunk)) {
			LOG_ERR("read vr test mode eeprom 0x%x fail", addr);
			return false;
		}
	}

	return true;
}

static void vr_test_mode_eeprom_load(void)
{
	vr_test_mode_eeprom_valid = false;
	if (!vr_test_mode_eeprom_access(false, sizeof(vr_test_mode_eeprom)))
		return;

	if (vr_test_mode_eeprom.magic != VR_TEST_MODE_EEPROM_MAGIC ||
	    vr_test_mode_eeprom.version != VR_TEST_MODE_EEPROM_VERSION ||
	    vr_test_mode_eeprom.vr_module != get_vr_module()) {
		LOG_INF("no vr normal setting saved in eeprom");
		return;
	}

	vr_test_mode_eeprom_valid = true;
}

static bool vr_test_mode_eeprom_set_flag(uint8_t flag)
{
	vr_test_mode_eeprom.test_mode_flag = flag;
	// the flag lives in the header, only rewrite the header
	return vr_test_mode_eeprom_access(true, offsetof(vr_test_mode_eeprom_t, rns));
}

static bool is_vr_normal_setting_saved(void)
{
	return vr_test_mode_eeprom_valid && vr_test_mode_eeprom.test_mode_flag;
}

const vr_test_mode_eeprom_t *get_vr_test_mode_eeprom(void)
{
	return vr_test_mode_eeprom_valid ? &vr_test_mode_eeprom : NULL;
}

static bool set_vr_protect_reg(uint8_t rail, uint16_t fast_ocp, uint16_t slow_ocp, uint16_t uvp,
			       uint16_t ovp, uint16_t vout_max)
{
	bool ret = true;
	const struct {
		uint8_t offset;
		uint16_t val;
		const char *name;
	} regs[] = {
		{ VR_FAST_OCP_REG, fast_ocp, "FAST OCP" },
		{ VR_SLOW_OCP_REG, slow_ocp, "SLOW OCP" },
		{ VR_UVP_REG, uvp, "UVP" },
		{ VR_OVP_REG, ovp, "OVP" },
		{ VR_VOUT_MAX_REG, vout_max, "VOUT MAX" },
	};

	for (size_t j = 0; j < ARRAY_SIZE(regs); j++) {
		uint16_t raw = 0;
		if (!encode_vr_test_mode_reg(rail, regs[j].offset, regs[j].val, &raw) ||
		    !update_vr_reg(rail, regs[j].offset, raw)) {
			ret = false;
			LOG_ERR("VR rail %x set %s to %d failed", rail, regs[j].name, regs[j].val);
		}
	}

	return ret;
}

static uint16_t vout_without_voffset(uint8_t rail, uint16_t vout)
{
	// plat_set_vout_command() adds the MMC voffset back when restoring
	int32_t base = (int32_t)vout - vr_voffset_mmc_command_get.voffset_mmc[rail];
	return (uint16_t)CLAMP(base, 0, UINT16_MAX);
}

// read the current (normal mode) RNS VR settings into vr_test_mode_eeprom
static bool capture_rns_normal_setting(void)
{
	for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
		rns_vr_normal_setting_t *n = &vr_test_mode_eeprom.rns[i];
		uint16_t vout = 0;

		if (!get_vr_test_mode_reg_value(i, VR_FAST_OCP_REG, &n->fast_ocp) ||
		    !get_vr_test_mode_reg_value(i, VR_SLOW_OCP_REG, &n->slow_ocp) ||
		    !get_vr_test_mode_reg_value(i, VR_UVP_REG, &n->uvp) ||
		    !get_vr_test_mode_reg_value(i, VR_OVP_REG, &n->ovp) ||
		    !get_vr_test_mode_reg_value(i, VR_VOUT_MAX_REG, &n->vout_max) ||
		    !plat_get_vout_command(i, &vout)) {
			LOG_ERR("VR rail %x read normal setting fail", i);
			return false;
		}

		n->vout = vout_without_voffset(i, vout);
		n->vset_min = vout_range_user_settings.change_vout_min[i];
		n->vset_max = vout_range_user_settings.change_vout_max[i];
	}

	return true;
}

static bool restore_rns_normal_setting(void)
{
	bool ret = true;

	for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
		const rns_vr_normal_setting_t *n = &vr_test_mode_eeprom.rns[i];
		uint16_t vout = n->vout;

		if (!plat_set_vout_command(i, &vout, false)) {
			LOG_ERR("VR rail %x restore vout %d failed", i, n->vout);
			ret = false;
		}

		if (!set_vr_protect_reg(i, n->fast_ocp, n->slow_ocp, n->uvp, n->ovp, n->vout_max))
			ret = false;

		vout_range_user_settings.change_vout_min[i] = n->vset_min;
		vout_range_user_settings.change_vout_max[i] = n->vset_max;
	}

	return ret;
}

static bool apply_rns_test_mode_table(void)
{
	bool ret = true;

	for (uint8_t i = 0; i < vr_test_mode_table_size; i++) {
		const vr_test_mode_setting_t *cfg = &vr_test_mode_table[i];

		if (!set_vr_protect_reg(cfg->vr_rail, cfg->fast_ocp, cfg->slow_ocp, cfg->uvp,
					cfg->ovp, cfg->vout_max))
			ret = false;

		vout_range_user_settings.change_vout_min[i] = cfg->vset_min;
		vout_range_user_settings.change_vout_max[i] = cfg->vset_max;
	}

	return ret;
}

// MPS: NUWA rails are mp29816a (or mp29526 second source), the others are mp2971
static bool mps_get_reg(uint8_t rail, uint16_t *val, uint8_t function)
{
	if (rail <= VR_RAIL_E_ASIC_P0V75_NUWA1_VDD) {
		if (!fab2_mps_ic_second_source[rail])
			return get_vr_mp29816a_reg(rail, val, function) == 0;
		return get_vr_mp29526_reg(rail, val, function) == 0;
	}
	return get_vr_mp2971_reg(rail, val, function) == 0;
}

static bool mps_set_reg(uint8_t rail, uint16_t val, uint8_t function)
{
	if (rail <= VR_RAIL_E_ASIC_P0V75_NUWA1_VDD) {
		if (!fab2_mps_ic_second_source[rail])
			return set_vr_mp29816a_reg(rail, &val, function) == 0;
		return set_vr_mp29526_reg(rail, &val, function) == 0;
	}
	return set_vr_mp2971_reg(rail, &val, function) == 0;
}

static bool set_mps_protect_reg(uint8_t rail, uint16_t total_ocp, uint16_t uvp_threshold,
				uint16_t vout_max, uint16_t ovp1)
{
	bool ret = true;
	// mp2971 OVP1 is relative to VOUT_MAX, so set VOUT_MAX before OVP1
	const struct {
		uint8_t function;
		uint16_t val;
		const char *name;
	} regs[] = {
		{ TOTAL_OCP, total_ocp, "TOTAL OCP" },
		{ UVP_THRESHOLD, uvp_threshold, "UVP_THRESHOLD" },
		{ VOUT_MAX, vout_max, "VOUT MAX" },
		{ OVP_1, ovp1, "OVP1" },
	};

	for (size_t j = 0; j < ARRAY_SIZE(regs); j++) {
		if (!mps_set_reg(rail, regs[j].val, regs[j].function)) {
			LOG_ERR("MPS VR rail %x set %s to %d failed", rail, regs[j].name,
				regs[j].val);
			ret = false;
		}
	}

	return ret;
}

// mp2971 rails: ovp2 action / divider are saved before test mode and restored on exit.
// NUWA (mp29816a/mp29526): ovp2 action is no action in both normal and test mode, nothing saved
static bool is_mp2971_rail(uint8_t rail)
{
	return rail > VR_RAIL_E_ASIC_P0V75_NUWA1_VDD;
}

// mp2971 rails except the HBM VPP rails, which keep the VR FW divider setting
static bool is_mps_divider_rail(uint8_t rail)
{
	return is_mp2971_rail(rail) && rail != VR_RAIL_E_ASIC_P1V8_VPP_HBM0246 &&
	       rail != VR_RAIL_E_ASIC_P1V8_VPP_HBM1357;
}

// call before changing the mp2971 divider, it scales the UVP threshold
static bool capture_mps_normal_setting(void)
{
	for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
		mps_vr_normal_setting_t *n = &vr_test_mode_eeprom.mps[i];
		uint16_t vout = 0;
		uint16_t val = 0;

		if (!mps_get_reg(i, &n->total_ocp, TOTAL_OCP) ||
		    !mps_get_reg(i, &n->uvp_threshold, UVP_THRESHOLD) ||
		    !mps_get_reg(i, &n->ovp1, OVP_1) || !mps_get_reg(i, &n->vout_max, VOUT_MAX) ||
		    !plat_get_vout_command(i, &vout)) {
			LOG_ERR("MPS VR rail %x read normal setting fail", i);
			return false;
		}

		n->vout = vout_without_voffset(i, vout);
		n->vset_min = vout_range_user_settings.change_vout_min[i];
		n->vset_max = vout_range_user_settings.change_vout_max[i];

		n->ovp2_action = VR_TEST_MODE_NOT_SAVED;
		if (is_mp2971_rail(i)) {
			if (!mps_get_reg(i, &val, OVP_2_ACTION) ||
			    (val != NO_ACTION && val != LATCH_OFF)) {
				LOG_ERR("MPS VR rail %x read ovp2 action fail (%d)", i, val);
				return false;
			}
			n->ovp2_action = (uint8_t)val;
		}

		n->div_en = VR_TEST_MODE_NOT_SAVED;
		if (is_mps_divider_rail(i)) {
			if (!mps_get_reg(i, &val, DIV_EN)) {
				LOG_ERR("MPS VR rail %x read divider fail", i);
				return false;
			}
			n->div_en = (uint8_t)val;
		}
	}

	return true;
}

static bool restore_mps_normal_setting(void)
{
	bool ret = true;

	for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
		const mps_vr_normal_setting_t *n = &vr_test_mode_eeprom.mps[i];
		uint16_t vout = n->vout;

		// the divider scales the UVP threshold, restore it before the threshold
		if (n->div_en != VR_TEST_MODE_NOT_SAVED && !mps_set_reg(i, n->div_en, DIV_EN)) {
			LOG_ERR("MPS VR rail %x restore divider %d failed", i, n->div_en);
			ret = false;
		}

		if (!plat_set_vout_command(i, &vout, false)) {
			LOG_ERR("MPS VR rail %x restore vout %d failed", i, n->vout);
			ret = false;
		}

		if (!set_mps_protect_reg(i, n->total_ocp, n->uvp_threshold, n->vout_max, n->ovp1))
			ret = false;

		// restore the ovp2 action last, once vout and the thresholds are back to normal
		uint16_t action = is_mp2971_rail(i) ? n->ovp2_action : NO_ACTION;
		if (action != VR_TEST_MODE_NOT_SAVED && !mps_set_reg(i, action, OVP_2_ACTION)) {
			LOG_ERR("MPS VR rail %x restore ovp2 action %d failed", i, action);
			ret = false;
		}

		vout_range_user_settings.change_vout_min[i] = n->vset_min;
		vout_range_user_settings.change_vout_max[i] = n->vset_max;
	}

	return ret;
}

static bool apply_mps_test_mode_table(void)
{
	bool ret = true;

	for (uint8_t i = 0; i < vr_mps_test_mode_table_size; i++) {
		const mps_vr_test_mode_setting_t *cfg = &vr_mps_test_mode_table[i];

		if (!set_mps_protect_reg(cfg->vr_rail, cfg->total_ocp, cfg->uvp_threshold,
					 cfg->vout_max, cfg->ovp1))
			ret = false;

		vout_range_user_settings.change_vout_min[i] = cfg->vset_min;
		vout_range_user_settings.change_vout_max[i] = cfg->vset_max;
	}

	return ret;
}

// test mode: ovp2 no action (all rails) and mp2971 divider disable
static void set_mps_test_ovp2_action_and_divider(void)
{
	for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
		if (!mps_set_reg(i, NO_ACTION, OVP_2_ACTION))
			LOG_ERR("set vr %d ovp2 action fail!", i);

		if (is_mps_divider_rail(i) && !mps_set_reg(i, DISABLE, DIV_EN))
			LOG_ERR("set vr %d divider disable fail!", i);
	}
}

// save the normal setting once; a second start must not overwrite it with test values
static bool save_vr_normal_setting(uint8_t vr)
{
	if (is_vr_normal_setting_saved())
		return true;

	bool ok = (vr == VR_MODULE_RNS) ? capture_rns_normal_setting() :
					  capture_mps_normal_setting();
	if (!ok)
		return false;

	vr_test_mode_eeprom.magic = VR_TEST_MODE_EEPROM_MAGIC;
	vr_test_mode_eeprom.version = VR_TEST_MODE_EEPROM_VERSION;
	vr_test_mode_eeprom.test_mode_flag = 1;
	vr_test_mode_eeprom.vr_module = vr;
	memset(vr_test_mode_eeprom.reserved, 0xFF, sizeof(vr_test_mode_eeprom.reserved));
	if (!vr_test_mode_eeprom_access(true, sizeof(vr_test_mode_eeprom))) {
		vr_test_mode_eeprom_valid = false;
		return false;
	}
	vr_test_mode_eeprom_valid = true;

	return true;
}

bool vr_test_mode_enable(bool onoff)
{
	LOG_WRN("vr_test_mode_enable: %d", onoff);
	uint8_t vr = get_vr_module();
	if (vr != VR_MODULE_RNS && vr != VR_MODULE_MPS) {
		LOG_ERR("VR module %d is not supported!", vr);
		return false;
	}

	if (onoff) {
		if (!save_vr_normal_setting(vr))
			return false;

		vr_test_mode_flag = true;
		if (vr == VR_MODULE_RNS) {
			apply_rns_test_mode_table();
		} else {
			set_mps_test_ovp2_action_and_divider();
			apply_mps_test_mode_table();
		}
	} else {
		bool saved = is_vr_normal_setting_saved();
		if (!saved)
			LOG_ERR("no vr normal setting in eeprom, skip restore");

		if (saved) {
			if (vr == VR_MODULE_RNS)
				restore_rns_normal_setting();
			else
				restore_mps_normal_setting();
		}
	}

	if (vr == VR_MODULE_RNS) {
		for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
			if (!set_vr_fixed_uvp_ovp_enable(i, (onoff ? 1 : 0)))
				LOG_ERR("set vr %d fix uvp/ovp enable fail!", i);
		}
	}

	if (!onoff) {
		if (is_vr_normal_setting_saved() && !vr_test_mode_eeprom_set_flag(0))
			LOG_ERR("clear vr test mode flag in eeprom fail");
		vr_test_mode_flag = false;
	}

	return true;
}

void vr_test_mode_handler(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	k_sleep(K_MSEC(5000)); // wait sensor thread ready

	while (1) {
		k_sleep(K_MINUTES(1));
		if (vr_test_mode_flag)
			LOG_INF("VR TEST MODE is running! vr test mode flag: %d",
				vr_test_mode_flag);
	}
}

void init_vr_test_mode_polling(void)
{
	vr_test_mode_eeprom_load();

	// the eeprom flag tells whether the MMC left the VR in test mode
	if (is_vr_normal_setting_saved()) {
		if (is_ac_lost()) {
			// VR was power cycled, its test mode values are gone
			LOG_INF("AC lost, clear vr test mode flag in eeprom");
			vr_test_mode_eeprom_set_flag(0);
		} else if (!is_mb_dc_on()) {
			// DC off event missed (e.g. MMC reboot during DC off), same as the DC off handler
			LOG_INF("DC off, exit the vr test mode");
			vr_test_mode_enable(false);
		} else {
			// MMC reboot with DC on: resume test mode, normal setting in eeprom is kept
			LOG_INF("vr test mode flag set in eeprom, resume VR TEST MODE");
			vr_test_mode_enable(true);
		}
	}

	vr_test_mode_tid = k_thread_create(&vr_test_mode_thread, vr_test_mode_thread_stack,
					   K_THREAD_STACK_SIZEOF(vr_test_mode_thread_stack),
					   vr_test_mode_handler, NULL, NULL, NULL,
					   CONFIG_MAIN_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&vr_test_mode_thread, "vr_test_mode_mode_thread");
}
