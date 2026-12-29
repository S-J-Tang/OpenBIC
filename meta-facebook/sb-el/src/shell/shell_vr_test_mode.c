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

#include <stdlib.h>
#include <shell/shell.h>

#include "plat_pldm_sensor.h"
#include "plat_vr_test_mode.h"
#include "plat_hook.h"
#include "plat_util.h"
#include "plat_class.h"
#include "shell_arke_power.h"

static bool cmd_is_dc_on(const struct shell *shell)
{
	if (!is_mb_dc_on()) {
		shell_warn(shell, "please arke power on first");
		return false;
	}

	return true;
}

static bool cmd_is_p3v3_on(const struct shell *shell)
{
	if (!check_p3v3_pwrgd()) {
		shell_warn(shell, "please P3V3 power on first");
		return false;
	}

	return true;
}

void cmd_vr_test_mode_start(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_dc_on(shell))
		return;
	if (!vr_test_mode_enable(true))
		shell_error(shell, "enter vr test mode fail");
}
void cmd_vr_test_mode_exit(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_dc_on(shell))
		return;
	if (!vr_test_mode_enable(false))
		shell_error(shell, "exit vr test mode fail");
}

void cmd_vr_test_mode_show_default(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_dc_on(shell))
		return;
	uint8_t vr = get_vr_module();
	if (vr != VR_MODULE_RNS && vr != VR_MODULE_MPS) {
		shell_error(shell, "vr module not support");
		return;
	}

	// normal values saved in eeprom before entering vr test mode
	const vr_test_mode_eeprom_t *saved = get_vr_test_mode_eeprom();
	if (!saved) {
		shell_warn(shell, "no vr normal setting in eeprom, run vr_test_mode start first");
		return;
	}

	shell_print(shell, "vr test mode flag in eeprom: %d", saved->test_mode_flag);
	if (vr == VR_MODULE_RNS) {
		shell_print(shell,
			    "%-30s | %-11s | %-11s | %-7s | %-7s | %-9s | %-12s | %-12s | %-8s ",
			    "VR RAIL NAME", "FAST OCP(A)", "SLOW OCP(A)", "UVP(mV)", "OVP(mV)",
			    "V MAX(mV)", "VSET MIN(mV)", "VSET MAX(mV)", "VOUT(mV)");
		shell_print(
			shell,
			"-----------------------------------------------------------------------------------------------------------------------------------");

		for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
			uint8_t *rail_name = NULL;
			if (vr_rail_name_get((uint8_t)i, &rail_name)) {
				const rns_vr_normal_setting_t *n = &saved->rns[i];

				// eeprom keeps the fixed UVP/OVP regs (0x44/0x40) for restore; on
				// offset rails they are inactive in normal mode, the active values
				// are vout -/+ the DMA offsets, which test mode does not touch
				uint16_t uvp = n->uvp;
				uint16_t ovp = n->ovp;
				if (use_offset_uvp_ovp(i) && !get_vr_offset_uvp_ovp(i, &uvp, &ovp))
					shell_warn(shell, "get vr %d uvp/ovp fail", i);

				shell_print(
					shell,
					"%-30s | %-11d | %-11d | %-7d | %-7d | %-9d | %-12d | %-12d | %-8d ",
					(char *)rail_name, (n->fast_ocp / 10), (n->slow_ocp / 10),
					uvp, ovp, n->vout_max, n->vset_min, n->vset_max, n->vout);
			}
		}
	} else {
		shell_print(shell, "MPS");
		shell_print(
			shell,
			"%-30s | %-12s | %-7s | %-8s | %-9s | %-12s | %-12s | %-8s | %-11s | %-7s ",
			"VR RAIL NAME", "Total OCP(A)", "UVP(mV)", "OVP1(mV)", "V MAX(mV)",
			"VSET MIN(mV)", "VSET MAX(mV)", "VOUT(mV)", "OVP2 ACTION", "DIVIDER");
		shell_print(
			shell,
			"--------------------------------------------------------------------------------------------------------------------------------------------------------");

		for (uint8_t i = 0; i < VR_TEST_MODE_RAIL_NUM; i++) {
			uint8_t *rail_name = NULL;
			if (vr_rail_name_get((uint8_t)i, &rail_name)) {
				const mps_vr_normal_setting_t *n = &saved->mps[i];
				// NUWA ovp2 is always no action; "-": not touched by test mode
				const char *action = (i <= VR_RAIL_E_ASIC_P0V75_NUWA1_VDD) ?
							     "no action" :
						     (n->ovp2_action == NO_ACTION) ? "no action" :
						     (n->ovp2_action == LATCH_OFF) ? "latch-off" :
										     "-";
				const char *div = (n->div_en == ENABLE)	 ? "enable" :
						  (n->div_en == DISABLE) ? "disable" :
									   "-";

				// eeprom keeps the UVP threshold for restore; show the absolute UVP
				// (vout - threshold) like show real / show test_mode_val
				int32_t uvp = MAX((int32_t)n->vout - (int32_t)n->uvp_threshold, 0);

				shell_print(
					shell,
					"%-30s | %-12d | %-7d | %-8d | %-9d | %-12d | %-12d | %-8d | %-11s | %-7s ",
					(char *)rail_name, n->total_ocp, uvp, n->ovp1, n->vout_max,
					n->vset_min, n->vset_max, n->vout, action, div);
			}
		}
	}
}

void cmd_vr_test_mode_show_val(const struct shell *shell, size_t argc, char **argv)
{
	uint8_t vr = get_vr_module();
	if (vr == VR_MODULE_RNS) {
		// RNS
		shell_print(shell, "%-30s | %-11s | %-11s | %-7s | %-7s | %-9s | %-12s | %-12s ",
			    "VR RAIL NAME", "FAST OCP(A)", "SLOW OCP(A)", "UVP(mV)", "OVP(mV)",
			    "V MAX(mV)", "VSET MIN(mV)", "VSET MAX(mV)");
		shell_print(
			shell,
			"--------------------------------------------------------------------------------------------------------------------------");
		for (uint8_t i = 0; i < vr_test_mode_table_size; i++) {
			uint8_t *rail_name = NULL;
			if (vr_rail_name_get((uint8_t)i, &rail_name)) {
				const vr_test_mode_setting_t *cfg = &vr_test_mode_table[i];

				shell_print(
					shell,
					"%-30s | %-11d | %-11d | %-7d | %-7d | %-9d | %-12d | %-12d ",
					(char *)rail_name, (cfg->fast_ocp / 10),
					((cfg->slow_ocp / 10)), cfg->uvp, cfg->ovp, cfg->vout_max,
					cfg->vset_min, cfg->vset_max);
			}
		}
	} else if (vr == VR_MODULE_MPS) {
		// MPS
		shell_print(shell, "MPS");
		shell_print(shell, "%-30s | %-12s | %-7s | %-8s | %-9s | %-9s | %-12s | %-12s ",
			    "VR RAIL NAME", "Total OCP(A)", "UVP(mv)", "OVP1(mV)", "OVP2(mV)",
			    "V MAX(mV)", "VSET MIN(mV)", "VSET MAX(mV)");
		shell_print(
			shell,
			"--------------------------------------------------------------------------------------------------------------------------");
		// mp29816c
		char ovp2_str[16];
		char uvp_str[16];
		snprintf(ovp2_str, sizeof(ovp2_str), "no action");
		for (uint8_t i = 0; i < vr_mps_test_mode_table_size; i++) {
			uint8_t *rail_name = NULL;
			if (vr_rail_name_get((uint8_t)i, &rail_name)) {
				const mps_vr_test_mode_setting_t *cfg = &vr_mps_test_mode_table[i];
				uint8_t rail = cfg->vr_rail;
				uint16_t vout = 0;
				/* MPS UVP is relative: uvp = vout - uvp threshold of the table */
				if (plat_get_vout_command(rail, &vout)) {
					int32_t uvp_show =
						MAX((int32_t)vout - (int32_t)cfg->uvp_threshold, 0);
					snprintf(uvp_str, sizeof(uvp_str), "%d", uvp_show);
				} else {
					snprintf(uvp_str, sizeof(uvp_str), "NA");
				}
				shell_print(
					shell,
					"%-30s | %-12d | %-7s | %-8d | %-9s | %-9d | %-12d | %-12d",
					(char *)rail_name, cfg->total_ocp, uvp_str, cfg->ovp1,
					ovp2_str, cfg->vout_max, cfg->vset_min, cfg->vset_max);
			}
		}
	} else {
		shell_error(shell, "vr module not support");
	}
}

static int get_vr_reg_to_int(uint8_t vr_rail, uint8_t reg)
{
	uint16_t val = 0;
	if (!get_vr_test_mode_reg_value(vr_rail, reg, &val))
		return -1;

	return (int)val;
}

void cmd_vr_test_mode_show_real(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_dc_on(shell))
		return;
	uint8_t vr = get_vr_module();
	if (vr == VR_MODULE_RNS) {
		// RNS
		shell_print(shell, "%-30s | %-11s | %-11s | %-7s | %-7s | %-9s | %-12s | %-12s ",
			    "VR RAIL NAME", "FAST OCP(A)", "SLOW OCP(A)", "UVP(mV)", "OVP(mV)",
			    "V MAX(mV)", "VSET MIN(mV)", "VSET MAX(mV)");
		shell_print(
			shell,
			"--------------------------------------------------------------------------------------------------------------------------");
		// not include P3V3
		for (uint8_t i = 0; i < VR_RAIL_E_P3V3_OSFP_VOLT_V; i++) {
			uint8_t *rail_name = NULL;
			if (vr_rail_name_get((uint8_t)i, &rail_name)) {
				uint16_t uvp = 0;
				uint16_t ovp = 0;
				if (get_vr_fixed_uvp_ovp_enable(i)) {
					uvp = get_vr_reg_to_int(i, VR_UVP_REG);
					ovp = get_vr_reg_to_int(i, VR_OVP_REG);
				} else if (!get_vr_offset_uvp_ovp(i, &uvp, &ovp))
					shell_error(shell, "get vr %d uvp/ovp fail", i);

				shell_print(
					shell,
					"%-30s | %-11d | %-11d | %-7d | %-7d | %-9d | %-12d | %-12d ",
					(char *)rail_name,
					(get_vr_reg_to_int(i, VR_FAST_OCP_REG) / 10),
					(get_vr_reg_to_int(i, VR_SLOW_OCP_REG) / 10), uvp, ovp,
					get_vr_reg_to_int(i, VR_VOUT_MAX_REG),
					vout_range_user_settings.change_vout_min[i],
					vout_range_user_settings.change_vout_max[i]);
			}
		}
	} else if (vr == VR_MODULE_MPS) {
		// MPS
		uint16_t uvp = 0;
		uint16_t vout_max = 0;
		uint16_t vout_command = 0;
		uint16_t vout_offset = 0;
		uint16_t total_ocp = 0;
		uint16_t ovp_1 = 0;
		uint16_t ovp_2 = 0;
		uint16_t ovp_2_action = 0;
		char ovp2_str[16];

		shell_print(shell, "MPS");
		shell_print(shell, "%-30s | %-12s | %-7s | %-8s | %-9s | %-9s | %-12s | %-12s ",
			    "VR RAIL NAME", "Total OCP(A)", "UVP(mv)", "OVP1(mV)", "OVP2(mV)",
			    "V MAX(mV)", "VSET MIN(mV)", "VSET MAX(mV)");
		shell_print(
			shell,
			"--------------------------------------------------------------------------------------------------------------------------");
		// not include P3V3
		for (uint8_t i = 0; i <= VR_RAIL_E_ASIC_P0V75_NUWA1_VDD; i++) {
			uint8_t *rail_name = NULL;
			ovp_2_action = OVP2_ACTION_UNKNOWN;
			if (!fab2_mps_ic_second_source[i]) {
				get_vr_mp29816a_reg(i, &uvp, UVP);
				get_vr_mp29816a_reg(i, &vout_max, VOUT_MAX);
				get_vr_mp29816a_reg(i, &vout_command, VOUT_COMMAND);
				get_vr_mp29816a_reg(i, &vout_offset, VOUT_OFFSET);
				get_vr_mp29816a_reg(i, &total_ocp, TOTAL_OCP);
				get_vr_mp29816a_reg(i, &ovp_1, OVP_1);
				get_vr_mp29816a_reg(i, &ovp_2, OVP_2);
				get_vr_mp29816a_reg(i, &ovp_2_action, OVP_2_ACTION);
			} else {
				get_vr_mp29526_reg(i, &uvp, UVP);
				get_vr_mp29526_reg(i, &vout_max, VOUT_MAX);
				get_vr_mp29526_reg(i, &vout_command, VOUT_COMMAND);
				get_vr_mp29526_reg(i, &vout_offset, VOUT_OFFSET);
				get_vr_mp29526_reg(i, &total_ocp, TOTAL_OCP);
				get_vr_mp29526_reg(i, &ovp_1, OVP_1);
				get_vr_mp29526_reg(i, &ovp_2, OVP_2);
				get_vr_mp29526_reg(i, &ovp_2_action, OVP_2_ACTION);
			}
			if (ovp_2_action == NO_ACTION)
				snprintf(ovp2_str, sizeof(ovp2_str), "no action");
			else
				snprintf(ovp2_str, sizeof(ovp2_str), "%d", ovp_2);
			if (vr_rail_name_get((uint8_t)i, &rail_name)) {
				shell_print(
					shell,
					"%-30s | %-12d | %-7d | %-8d | %-9s | %-9d | %-12d | %-12d",
					(char *)rail_name, total_ocp, uvp, ovp_1, ovp2_str,
					vout_max, vout_range_user_settings.change_vout_min[i],
					vout_range_user_settings.change_vout_max[i]);
			}
		}
		for (uint8_t j = VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD; j < VR_RAIL_E_P3V3_OSFP_VOLT_V;
		     j++) {
			uint8_t *rail_name = NULL;
			ovp_2_action = OVP2_ACTION_UNKNOWN;
			get_vr_mp2971_reg(j, &uvp, UVP);
			get_vr_mp2971_reg(j, &vout_max, VOUT_MAX);
			get_vr_mp2971_reg(j, &vout_command, VOUT_COMMAND);
			get_vr_mp2971_reg(j, &vout_offset, VOUT_OFFSET);
			get_vr_mp2971_reg(j, &total_ocp, TOTAL_OCP);
			get_vr_mp2971_reg(j, &ovp_1, OVP_1);
			get_vr_mp2971_reg(j, &ovp_2, OVP_2);
			get_vr_mp2971_reg(j, &ovp_2_action, OVP_2_ACTION);
			if (ovp_2_action == NO_ACTION)
				snprintf(ovp2_str, sizeof(ovp2_str), "no action");
			else
				snprintf(ovp2_str, sizeof(ovp2_str), "%d", ovp_2);
			if (vr_rail_name_get((uint8_t)j, &rail_name)) {
				shell_print(
					shell,
					"%-30s | %-12d | %-7d | %-8d | %-9s | %-9d | %-12d | %-12d",
					(char *)rail_name, total_ocp, uvp, ovp_1, ovp2_str,
					vout_max, vout_range_user_settings.change_vout_min[j],
					vout_range_user_settings.change_vout_max[j]);
			}
		}
	} else {
		// unknown
		shell_error(shell, "unknown vr module");
	}
}

void cmd_vr_test_mode_get_status(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "%s", get_vr_test_mode_flag() ? "vr test mode" : "normal mode");
}

void cmd_vr_test_mode_get_page(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_dc_on(shell))
		return;

	enum VR_RAIL_E rail;
	if (vr_rail_enum_get(argv[1], &rail) == false) {
		shell_error(shell, "Invalid rail name: %s", argv[1]);
		return;
	}

	shell_print(shell, "vr %d get page %d", rail, get_vr_page(rail));
}

void cmd_vr_dma_read(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_p3v3_on(shell))
		return;
	uint8_t vr = get_vr_module();
	if (vr != VR_MODULE_RNS) {
		shell_error(shell, "vr dma read only support RNS");
		return;
	}
	enum VR_RAIL_E rail;
	if (vr_rail_enum_get(argv[1], &rail) == false) {
		shell_error(shell, "Invalid rail name: %s", argv[1]);
		return;
	}

	uint16_t reg = strtoul(argv[2], NULL, 16);

	uint8_t data[2];
	memset(data, 0, 2);
	if (!dma_read_vr(rail, reg, data, 2)) {
		shell_warn(shell, "vr %d dma read from 0x%x fail", rail, reg);
		return;
	}

	shell_print(shell, "vr %d dma read from 0x%x:", rail, reg);
	shell_hexdump(shell, data, 2);
}
void cmd_vr_dma_write(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_p3v3_on(shell))
		return;
	uint8_t vr = get_vr_module();
	if (vr != VR_MODULE_RNS) {
		shell_error(shell, "vr dma write only support RNS");
		return;
	}
	enum VR_RAIL_E rail;
	if (vr_rail_enum_get(argv[1], &rail) == false) {
		shell_error(shell, "Invalid rail name: %s", argv[1]);
		return;
	}

	uint16_t reg = strtoul(argv[2], NULL, 16);

	uint8_t data[2];
	data[0] = strtoul(argv[3], NULL, 16);
	data[1] = strtoul(argv[4], NULL, 16);
	if (!dma_write_vr(rail, reg, data, 2)) {
		shell_warn(shell, "vr %d dma write to 0x%x fail", rail, reg);
		return;
	}

	shell_print(shell, "vr %d dma write to 0x%x:", rail, reg);
}

void cmd_vr_pmbus_read(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_p3v3_on(shell))
		return;

	enum VR_RAIL_E rail;
	if (vr_rail_enum_get(argv[1], &rail) == false) {
		shell_error(shell, "Invalid rail name: %s", argv[1]);
		return;
	}

	uint8_t reg = strtoul(argv[2], NULL, 16);

	uint8_t data[2];
	memset(data, 0, 2);
	if (!get_raw_data_from_sensor_id(vr_rail_table[rail].sensor_id, reg, data, 2)) {
		shell_warn(shell, "vr %d pmbus read %d from 0x%x fail", rail, reg);
		return;
	}

	shell_print(shell, "vr %d pmbus read from 0x%x:", rail, reg);
	shell_hexdump(shell, data, 2);
}
void cmd_vr_pmbus_write(const struct shell *shell, size_t argc, char **argv)
{
	if (!cmd_is_p3v3_on(shell))
		return;

	enum VR_RAIL_E rail;
	if (vr_rail_enum_get(argv[1], &rail) == false) {
		shell_error(shell, "Invalid rail name: %s", argv[1]);
		return;
	}

	uint8_t reg = strtoul(argv[2], NULL, 16);

	uint8_t data[2];
	data[0] = strtoul(argv[3], NULL, 16);
	data[1] = strtoul(argv[4], NULL, 16);
	if (!plat_set_vr_reg(rail, reg, data, 2)) {
		shell_warn(shell, "vr %d pmbus write to 0x%x fail", rail, reg);
		return;
	}

	shell_print(shell, "vr %d pmbus write to 0x%x:", rail, reg);
}

static void vr_rname_get_subcmds(size_t idx, struct shell_static_entry *entry)
{
	if (idx >= VR_RAIL_E_P3V3_OSFP_VOLT_V) {
		entry->syntax = NULL;
	} else {
		entry->syntax = (const char *)vr_rail_table[idx].sensor_name;
	}

	entry->handler = NULL;
	entry->help = NULL;
	entry->subcmd = NULL;
}
SHELL_DYNAMIC_CMD_CREATE(sub_vr_test_mode_rname_cmds, vr_rname_get_subcmds);

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_vr_test_mode_show_cmds,
	SHELL_CMD(default, NULL, "show  vr test mode default val", cmd_vr_test_mode_show_default),
	SHELL_CMD(test_mode_val, NULL, "show vr test mode val", cmd_vr_test_mode_show_val),
	SHELL_CMD(real, NULL, "show vr test mode real val", cmd_vr_test_mode_show_real),
	SHELL_SUBCMD_SET_END);
SHELL_STATIC_SUBCMD_SET_CREATE(sub_vr_dma_cmds,
			       SHELL_CMD(read, &sub_vr_test_mode_rname_cmds, "vr dma read",
					 cmd_vr_dma_read),
			       SHELL_CMD(write, &sub_vr_test_mode_rname_cmds, "vr dma write",
					 cmd_vr_dma_write),
			       SHELL_SUBCMD_SET_END);
SHELL_STATIC_SUBCMD_SET_CREATE(sub_vr_pmbus_cmds,
			       SHELL_CMD(read, &sub_vr_test_mode_rname_cmds, "vr pmbus read",
					 cmd_vr_pmbus_read),
			       SHELL_CMD(write, &sub_vr_test_mode_rname_cmds, "vr pmbus write",
					 cmd_vr_pmbus_write),
			       SHELL_SUBCMD_SET_END);
SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_vr_test_mode_cmds,
	SHELL_CMD(start, NULL, "vr test mode start command", cmd_vr_test_mode_start),
	SHELL_CMD(exit, NULL, "vr test mode exit command", cmd_vr_test_mode_exit),
	SHELL_CMD(show, &sub_vr_test_mode_show_cmds, "show vr test mode val command", NULL),
	SHELL_CMD(get_status, NULL, "get vr current modecommand", cmd_vr_test_mode_get_status),
	SHELL_CMD(get_page, &sub_vr_test_mode_rname_cmds, "vr get page command",
		  cmd_vr_test_mode_get_page),
	SHELL_CMD(dma, &sub_vr_dma_cmds, "vr dma command", NULL),
	SHELL_CMD(pmbus, &sub_vr_pmbus_cmds, "vr pmbus command", NULL), SHELL_SUBCMD_SET_END);

/* Root of command test */
SHELL_CMD_REGISTER(vr_test_mode, &sub_vr_test_mode_cmds, "VR test mode commands", NULL);
