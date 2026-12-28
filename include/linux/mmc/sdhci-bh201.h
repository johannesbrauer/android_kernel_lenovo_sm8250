/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MMC_SDHCI_BH201_H
#define _LINUX_MMC_SDHCI_BH201_H

struct mmc_host;
struct mmc_card;

#ifdef CONFIG_MMC_SDHCI_BH201
int mmc_sd_get_csd(struct mmc_host *host, struct mmc_card *card);
void bht_load(struct mmc_host *mmc, struct mmc_card *card);
void bht_card_removed(struct mmc_host *mmc);
#endif

#endif /* _LINUX_MMC_SDHCI_BH201_H */
