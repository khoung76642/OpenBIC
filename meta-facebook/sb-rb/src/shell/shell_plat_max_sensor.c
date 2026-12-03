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
#include "plat_class.h"
#include "plat_hook.h"
#include "plat_cpld.h"
#include "plat_vr_test_mode.h"
#include "pldm_sensor.h"
#include "pldm_monitor.h"
#include "plat_pldm_sensor.h"

void cmd_max_sensor_get(const struct shell *shell, size_t argc, char **argv)
{
	if (get_vr_module() == VR_MODULE_MPS) {
		shell_print(shell, "not supportedfor MPS");
		return;
	}

	if (!(get_is_ubc_enabled() && is_ubc_enabled_delayed_enabled())) {
		shell_error(shell, "Can't get medha vi limits because VR has no power yet.");
		return;
	}

	bool use_cache = get_max_sensor_polling_status_flag();
	shell_print(shell, "max_sensor polling status: %s", use_cache ? "enable" : "disable");

	for (int i = 0; i < vr_vi_limit_rail_table_size; i++) {
		int reading = 0;
		uint16_t val;
		const vr_vi_limit_sensor *sensor = &vr_vi_limit_rail_table[i];

		if (use_cache) {
			uint8_t sensor_state = PLDM_SENSOR_STATUSUNKOWN;
			pldm_sensor_get_reading_from_cache(
				SENSOR_NUM_ASIC_P0V85_MEDHA0_VMAX_VOLT_V + i, &reading,
				&sensor_state);
		} else {
			if (!plat_get_vi_limit_value(i, &val)) {
				shell_error(shell, "Failed to dma read %s, reg: 0x%04x",
					    sensor->sensor_name, sensor->dma_reg);
				return;
			}
			reading = val;
			if (sensor->dma_reg == DMA_IOUT_MAX)
				reading *= 100;
		}

		switch (sensor->dma_reg) {
		case DMA_VOUT_MAX:
		case DMA_VOUT_MIN:
			shell_print(shell, "%s: %dmV", sensor->sensor_name, reading);
			break;
		case DMA_IOUT_MAX:
			shell_print(shell, "%s: %d.%03dA", sensor->sensor_name, reading / 1000,
				    reading % 1000);
			break;
		default:
			break;
		}
	}
}

void cmd_max_sensor_polling_status_set(const struct shell *shell, size_t argc, char **argv)
{
	if (get_vr_module() == VR_MODULE_MPS) {
		shell_print(shell, "not supportedfor MPS");
		return;
	}

	if (argc != 2) {
		shell_warn(shell, "Help: max_sensor polling set <value>");
		return;
	}
	uint8_t flag = strtoul(argv[1], NULL, 10);
	if (flag != 0 && flag != 1) {
		shell_warn(shell, "Help: max_sensor polling set value should only accept 0 or 1");
		return;
	}

	set_max_sensor_polling_status_flag(flag);

	shell_print(shell, "set max_sensor polling status: %s", flag ? "enable" : "disable");
}

void cmd_max_sensor_polling_status_get(const struct shell *shell, size_t argc, char **argv)
{
	if (get_vr_module() == VR_MODULE_MPS) {
		shell_print(shell, "not supportedfor MPS");
		return;
	}

	shell_print(shell, "max_sensor polling status: %s",
		    get_max_sensor_polling_status_flag() ? "enable" : "disable");
}

SHELL_STATIC_SUBCMD_SET_CREATE(cmd_max_sensor_polling_cmds,
			       SHELL_CMD(get, NULL, "get max_sensor polling status",
					 cmd_max_sensor_polling_status_get),
			       SHELL_CMD(set, NULL, "set max_sensor polling status 0 or 1",
					 cmd_max_sensor_polling_status_set),
			       SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_max_sensor_cmds,
			       SHELL_CMD(get, NULL, "max_sensor get command", cmd_max_sensor_get),
			       SHELL_CMD(polling, &cmd_max_sensor_polling_cmds,
					 "max_sensor polling command", NULL),
			       SHELL_SUBCMD_SET_END);

/* Root of command test */
SHELL_CMD_REGISTER(max_sensor, &sub_max_sensor_cmds, "max sensor commands", NULL);
