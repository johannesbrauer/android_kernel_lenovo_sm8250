/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * BayHub BH201 SD3.0 redriver GGC tuning support for Lenovo TB-J716F.
 * Reconstructed from stock ZUI 15 (TB_J716F_ZUI_15.0.485) kernel.
 */
#ifndef __SDHCI_BH201_H__
#define __SDHCI_BH201_H__

#include <linux/types.h>

struct sdhci_host;

#ifdef CONFIG_MMC_SDHCI_BH201

#define BH201_TUNING_PHASES	11
#define BH201_DLL_VOLT_CNT	4
#define BH201_FULL_MASK		0x7ffU
#define BH201_HOST_NAME		"8804000.sdhci"

struct gg_reg_strt {
	int ofs;
	int mask;
	int range;
};

struct ggc_tuning_table {
	u32 tx_selb_tb[BH201_TUNING_PHASES];
	u32 all_selb_tb[BH201_TUNING_PHASES];
	u32 tx_selb_failed_history;
	u32 retry_cnt;
	int *dll_voltage_unlock_cnt;
	u32 tx_selb_failed_range;
};

struct ggc_platform_t {
	struct ggc_tuning_table sdr50;
	struct ggc_tuning_table sdr104;
	struct ggc_tuning_table *cur_bus_mode;
	u8 gg_reg_buf[512];
	u8 dll_unlock_reinit_flg;
	u8 driver_strength_reinit_flg;
	u8 cmd7_timeout_reinit_flg;
	u32 cur_sela;
	u8 tuning_done;
	u32 ggc_cmd_tx_selb_failed_range;
	u32 cur_selb;
	u32 sela_tuned[BH201_TUNING_PHASES];
	int dll_voltage_scan_map[BH201_DLL_VOLT_CNT];
	int dll_voltage_idx;
	u32 sdr50_notuning_sela_inject_flag;
	u32 sdr50_notuning_crc_error_flag;
	u32 sdr50_notuning_sela_rx_inject;
};

void ggc_dll_voltage_init(struct sdhci_host *host);
void ggc_chip_init(void);
void ggc_tuning_result_reset(struct sdhci_host *host);
int sdhci_bht_execute_tuning(struct sdhci_host *host, u32 opcode);
void sdhci_bht_set_timeout(struct sdhci_host *host, struct mmc_command *cmd);

#else

static inline void ggc_dll_voltage_init(struct sdhci_host *host) {}
static inline void ggc_chip_init(void) {}
static inline void ggc_tuning_result_reset(struct sdhci_host *host) {}

#endif /* CONFIG_MMC_SDHCI_BH201 */

#endif /* __SDHCI_BH201_H__ */
