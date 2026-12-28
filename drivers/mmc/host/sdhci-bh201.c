// SPDX-License-Identifier: GPL-2.0-only
/*
 * BayHub BH201 SD3.0 redriver GGC 2D RX/TX tuning driver.
 * Reconstructed from stock ZUI 15 (TB_J716F_ZUI_15.0.485) kernel
 * ("Load BHT patch RC8.3.1-DS=3a").
 */

#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/scatterlist.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/mmc/core.h>
#include <linux/mmc/host.h>
#include <linux/mmc/card.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/sdio.h>
#include <linux/mmc/sdhci-bh201.h>

#include "sdhci.h"
#include "sdhci-msm.h"
#include "sdhci-bh201.h"
#include "../core/core.h"

static const u8 cfg_bit_map[6][2] = {
	{ 0, 6 }, { 1, 5 }, { 2, 4 }, { 3, 2 }, { 4, 1 }, { 5, 0 },
};

static const u32 gg_sw_def[16] = {
	0x07000000, 0x07364022, 0x01015412, 0x01062400,
	0x10400076, 0x00025432, 0x01046076, 0x62011000,
	0x30503106, 0x64141711, 0x10057513, 0x00336200,
	0x00020006, 0x40000400, 0x12200310, 0x3a414177,
};

static const u32 s_dll_voltage_cfg[4][2] = {
	{ 0x30503106, 0x64141711 },
	{ 0x31503106, 0x64141711 },
	{ 0x30503106, 0x64141751 },
	{ 0x31503106, 0x64141751 },
};

static const u32 bht_tuning_block_64[] = {
	0x00FF0FFF, 0xCCC3CCFF, 0xFFCC3CC3, 0xEFFEFFFE,
	0xDDFFDFFF, 0xFBFFFBFF, 0xFF7FFFBF, 0xEFBDF777,
	0xF0FFF0FF, 0x3CCCFC0F, 0xCFCC33CC, 0xEEFFEFFF,
	0xFDFFFDFF, 0xFFBFFFDF, 0xFFF7FFBB, 0xDE7B7FF7
};

static const u32 bht_tuning_block_128[] = {
	0xFF00FFFF, 0x0000FFFF, 0xCCCCFFFF, 0xCCCC33CC,
	0xCC3333CC, 0xFFFFCCCC, 0xFFFFEEFF, 0xFFEEEEFF,
	0xFFDDFFFF, 0xDDDDFFFF, 0xBBFFFFFF, 0xBBFFFFFF,
	0xFFFFFFBB, 0xFFFFFF77, 0x77FF7777, 0xFFEEDDBB,
	0x00FFFFFF, 0x00FFFFFF, 0xCCFFFF00, 0xCC33CCCC,
	0x3333CCCC, 0xFFCCCCCC, 0xFFEEFFFF, 0xEEEEFFFF,
	0xDDFFFFFF, 0xDDFFFFFF, 0xFFFFFFDD, 0xFFFFFFBB,
	0xFFFFBBBB, 0xFFFF77FF, 0xFF7777FF, 0xEEDDBB77
};

static const struct gg_reg_strt pha_stas_rx_low32      = {  14, 0xffffffff, 0 };
static const struct gg_reg_strt pha_stas_rx_high32     = {  46, 0xffffffff, 0 };
static const struct gg_reg_strt pha_stas_tx_low32      = { 205, 0xffffffff, 0 };
static const struct gg_reg_strt pha_stas_tx_high32     = { 237, 0xffffffff, 0 };
static const struct gg_reg_strt dll_sela_after_mask    = { 141, 0x0000000f, 0 };
static const struct gg_reg_strt dll_selb_after_mask    = { 145, 0x0000000f, 0 };
static const struct gg_reg_strt dll_delay_100m_backup  = {  83, 0x00000fff, 0 };
static const struct gg_reg_strt dll_delay_200m_backup  = {  95, 0x00000fff, 0 };
static const struct gg_reg_strt dll_sela_100m_cfg      = { 126, 0x0000000f, 0 };
static const struct gg_reg_strt dll_sela_200m_cfg      = { 130, 0x0000000f, 0 };
static const struct gg_reg_strt dll_selb_100m_cfg      = { 140, 0x0000000f, 0 };
static const struct gg_reg_strt dll_selb_200m_cfg      = { 144, 0x0000000f, 0 };
static const struct gg_reg_strt dll_selb_100m_cfg_en   = { 183, 0x00000001, 0 };
static const struct gg_reg_strt dll_selb_200m_cfg_en   = { 184, 0x00000001, 0 };
static const struct gg_reg_strt internl_tuning_en_100m = { 171, 0x00000001, 0 };
static const struct gg_reg_strt internl_tuning_en_200m = { 172, 0x00000001, 0 };
static const struct gg_reg_strt cmd19_cnt_cfg          = { 173, 0x0000003f, 0 };
static const struct gg_reg_strt inject_en_cfg          = { 357, 0x00000001, 0 };
static const struct gg_reg_strt inject_200m_cfg        = {  93, 0x000007ff, 0 };
static const struct gg_reg_strt inject_100m_cfg        = {  81, 0x000007ff, 0 };
static const struct gg_reg_strt cclk_ds_18             = {   3, 0x00000007, 0 };

static const char *const op_dbg_str[] = {
	"", "", "", "", "skip", "", "",
};

static int g_def_sela_100m;
static int g_def_sela_200m;
static int g_def_selb_100m;
static int g_def_selb_200m;
static u32 g_def_delay_100m;
static u32 g_def_delay_200m;
static u32 g_def_cclk_ds_18;
static u32 g_gg_reg_cur[16];
static int g_dll_voltage_unlock_cnt_100m[BH201_DLL_VOLT_CNT];
static int g_dll_voltage_unlock_cnt_200m[BH201_DLL_VOLT_CNT];
static bool g_ggc_chip_inited;

static inline struct sdhci_msm_host *bh201_msm_host(struct sdhci_host *host)
{
	struct sdhci_pltfm_host *pltfm_host = sdhci_priv(host);

	return pltfm_host->priv;
}

static inline struct ggc_platform_t *bh201_ggc(struct sdhci_host *host)
{
	return &bh201_msm_host(host)->ggc;
}

static inline bool is_bus_mode_sdr104(struct sdhci_host *host)
{
	return host->timing == MMC_TIMING_UHS_SDR104;
}

static struct ggc_tuning_table *ggc_select_mode(struct sdhci_host *host)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);
	struct ggc_tuning_table *cur;

	cur = is_bus_mode_sdr104(host) ? &ggc->sdr104 : &ggc->sdr50;
	ggc->cur_bus_mode = cur;
	return cur;
}

static void log_bin(u32 val)
{
	char str[33];
	int i;

	memset(str, 0, sizeof(str));
	for (i = 0; i < 32; i++)
		str[i] = ((val >> i) & 1) ? '1' : '0';
	str[32] = '\0';

	pr_err("BHT MSG:bin:%s\n", str);
}

static void phase_str(char *str, u32 phase)
{
	int i;

	for (i = 0; i < BH201_TUNING_PHASES; i++)
		str[i] = ((phase >> i) & 1) ? '1' : '0';
	str[BH201_TUNING_PHASES] = '\0';
}

static int get_bit_number(u32 val)
{
	int cnt = 0;
	int i;

	for (i = 0; i < BH201_TUNING_PHASES; i++)
		cnt += (val >> i) & 1;
	return cnt;
}

static void bits_generate_array(u8 *arr, u32 bits)
{
	int i;

	for (i = 0; i < BH201_TUNING_PHASES; i++)
		arr[i] = (bits >> i) & 1;
}

static void generate_gg_reg_val(u8 *data, const struct gg_reg_strt *arr, u8 num)
{
	int i;

	for (i = 0; i < num; i++) {
		u32 mask = (u32)arr[i].mask;
		u32 val = mask & (u32)arr[i].range;
		int pos = 383 - arr[i].ofs;

		do {
			int byte_idx = pos / 6;
			int bit_idx = pos % 6;
			u8 bit = BIT(cfg_bit_map[bit_idx][1]);

			if (val & 1)
				data[byte_idx] |= bit;
			else
				data[byte_idx] &= ~bit;

			mask >>= 1;
			val >>= 1;
			pos--;
		} while (mask != 0);
	}
}

static u32 read_cfg_bits(const u8 *buf, const struct gg_reg_strt *cfg)
{
	u32 val = 0;
	u32 mask = (u32)cfg->mask;
	int bit_idx = 383 - cfg->ofs;
	int i = 0;

	do {
		int reg = bit_idx / 6;
		int idx = bit_idx % 6;
		u8 bit = cfg_bit_map[idx][1];

		if ((buf[reg] >> bit) & 1)
			val |= BIT(i);

		mask >>= 1;
		bit_idx--;
		i++;
	} while (mask != 0);

	return val;
}

static u32 read_status_bits(const u8 *buf, const struct gg_reg_strt *cfg)
{
	int ofs = cfg->ofs;
	u32 mask = (u32)cfg->mask;
	u32 val = 0;
	int j = 0;

	do {
		int bit_ofs = ofs + j;
		int byte_idx = bit_ofs / 8;
		int bit_idx = bit_ofs & 7;

		if ((buf[byte_idx] >> bit_idx) & 1)
			val |= BIT(j);
		mask >>= 1;
		j++;
	} while (mask != 0);

	return val;
}

static void set_gg_reg_cur_val(const void *data)
{
	memcpy(g_gg_reg_cur, data, sizeof(g_gg_reg_cur));
}

static void get_gg_reg_cur_val(void *data)
{
	memcpy(data, g_gg_reg_cur, sizeof(g_gg_reg_cur));
}

static int card_deselect_card(struct mmc_host *mmc)
{
	struct mmc_command cmd = { 0 };

	cmd.opcode = MMC_SELECT_CARD;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_NONE;
	return mmc_wait_for_cmd(mmc, &cmd, 3);
}

static bool _gg_emulator_read_only(struct sdhci_host *host,
				   u8 *in_data, u32 datalen)
{
	struct mmc_host *mmc = host->mmc;
	struct ggc_platform_t *ggc = bh201_ggc(host);
	struct mmc_request mrq = { 0 };
	struct mmc_command cmd = { 0 };
	struct mmc_data data = { 0 };
	struct scatterlist sg;
	u8 *rd_buf;

	rd_buf = kzalloc(SZ_4K, GFP_KERNEL);
	if (!rd_buf) {
		pr_err("BHT MSG:gg read no memory\n");
		return true;
	}

	sg_init_one(&sg, rd_buf, 512);

	cmd.opcode = MMC_READ_SINGLE_BLOCK;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;
	cmd.busy_timeout = 150;

	data.timeout_ns = 1000000000U;
	data.blksz = 512;
	data.blocks = 1;
	data.flags = MMC_DATA_READ;
	data.sg = &sg;
	data.sg_len = 1;

	mrq.cmd = &cmd;
	mrq.data = &data;
	mrq.stop = NULL;

	mmc_wait_for_req(mmc, &mrq);

	memcpy(in_data, rd_buf, datalen);
	kfree(rd_buf);

	if (cmd.error &&
	    (cmd.err_int_status & (SDHCI_INT_CRC | SDHCI_INT_INDEX))) {
		pr_err("BHT ERR:cmd error 0x%x\n", cmd.err_int_status);
		ggc->sdr50_notuning_crc_error_flag = 1;
	}

	if (data.error) {
		if (data.err_int_status & SDHCI_INT_DATA_CRC) {
			pr_err("BHT ERR:data error 0x%x\n", data.err_int_status);
			ggc->sdr50_notuning_crc_error_flag = 1;
		}
		return true;
	}

	return cmd.error != 0;
}

static int gg_select_card_spec(struct sdhci_host *host)
{
	struct mmc_command cmd = { 0 };
	struct mmc_card *card = host->mmc->card;
	int err;

	cmd.opcode = MMC_SELECT_CARD;
	cmd.busy_timeout = 150;

	if (!card) {
		pr_err("BHT ERR:%s: Card structure is a null pointer!!!\n",
		       __func__);
		cmd.arg = 0;
		cmd.flags = 0;
	} else {
		cmd.arg = card->rca << 16;
		cmd.flags = MMC_RSP_R1;
	}

	err = mmc_wait_for_cmd(host->mmc, &cmd, 0);
	if (err == -ETIMEDOUT) {
		if (cmd.err_int_status & SDHCI_INT_TIMEOUT) {
			pr_err("BHT ERR:%s: CMD7 timeout\n", __func__);
			if (host->ops->reset)
				host->ops->reset(host,
						 SDHCI_RESET_CMD |
						 SDHCI_RESET_DATA);
			return -ETIMEDOUT;
		}
	} else if (err == -EILSEQ) {
		if ((cmd.err_int_status &
		     (SDHCI_INT_CRC | SDHCI_INT_TIMEOUT)) == SDHCI_INT_CRC) {
			struct mmc_command cmd5 = { 0 };

			if (host->ops->reset)
				host->ops->reset(host,
						 SDHCI_RESET_CMD |
						 SDHCI_RESET_DATA);

			cmd5.opcode = SD_IO_SEND_OP_COND;
			cmd5.flags = MMC_RSP_SPI_R4 | MMC_RSP_R4 | MMC_CMD_BCR;
			mmc_wait_for_cmd(host->mmc, &cmd5, 0);

			pr_err("BHT ERR:%s: CMD7 CRC\n", __func__);
			if (host->ops->reset)
				host->ops->reset(host,
						 SDHCI_RESET_CMD |
						 SDHCI_RESET_DATA);
		}
	}

	return 0;
}

static bool gg_emulator_read_ext(struct sdhci_host *host, bool *card_status,
				 bool *read_status, u8 *in_data, u32 datalen)
{
	bool read_ok = false;
	bool ret = false;
	bool read_err;
	int exit_err;
	int err;

	BUG_ON(!host);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		goto out;
	}

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		goto out;
	}

	read_err = _gg_emulator_read_only(host, in_data, datalen);
	read_ok = !read_err;

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		ret = false;
		goto out;
	}

	exit_err = gg_select_card_spec(host);

	if (read_err)
		pr_err("BHT ERR:GGC read status error\n");

	if (exit_err) {
		pr_err("BHT ERR:GGC Emulator exit Fail!!\n");
		ret = false;
	} else {
		ret = true;
	}

out:
	if (card_status)
		*card_status = ret;
	if (read_status)
		*read_status = read_ok;

	if (read_ok && !ret)
		pr_err("BHT ERR:data read ok, but exit NG\n");
	else if (!read_ok && ret)
		pr_err("BHT ERR:data read NG, but exit ok\n");

	return ret;
}

static bool gg_emulator_read(struct sdhci_host *host, u8 *in_data, u32 datalen)
{
	bool read_err = false;
	bool exit_err = false;
	int err;

	BUG_ON(!host);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		pr_err("BHT ERR:GGC Emulator exit Fail!!\n");
		pr_err("BHT ERR:data read ok, but exit NG\n");
		return true;
	}

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		pr_err("BHT ERR:GGC Emulator exit Fail!!\n");
		pr_err("BHT ERR:data read ok, but exit NG\n");
		return true;
	}

	read_err = _gg_emulator_read_only(host, in_data, datalen);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		exit_err = true;
	} else {
		exit_err = (gg_select_card_spec(host) != 0);
	}

	if (read_err)
		pr_err("BHT ERR:GGC read status error\n");
	if (exit_err)
		pr_err("BHT ERR:GGC Emulator exit Fail!!\n");

	if (!read_err && exit_err) {
		pr_err("BHT ERR:data read ok, but exit NG\n");
		return true;
	}
	if (read_err && !exit_err) {
		pr_err("BHT ERR:data read NG, but exit ok\n");
		return false;
	}
	return !read_err;
}

static void _ggc_emulator_write_only(struct sdhci_host *host,
				     u8 *in_data, u32 datalen)
{
	struct mmc_host *mmc = host->mmc;
	struct ggc_platform_t *ggc = bh201_ggc(host);
	struct mmc_request mrq = { 0 };
	struct mmc_command cmd = { 0 };
	struct mmc_data data = { 0 };
	struct scatterlist sg;
	u8 *wr_buf;

	wr_buf = kzalloc(SZ_4K, GFP_KERNEL);
	if (!wr_buf) {
		pr_err("BHT MSG:gg write no memory\n");
		return;
	}

	memcpy(wr_buf, in_data, datalen);
	sg_init_one(&sg, wr_buf, 512);

	cmd.opcode = MMC_WRITE_BLOCK;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;
	cmd.busy_timeout = 150;

	data.timeout_ns = 1000000000U;
	data.blksz = 512;
	data.blocks = 1;
	data.flags = MMC_DATA_WRITE;
	data.sg = &sg;
	data.sg_len = 1;

	mrq.cmd = &cmd;
	mrq.data = &data;
	mrq.stop = NULL;

	mmc_wait_for_req(mmc, &mrq);

	if (cmd.error &&
	    (cmd.err_int_status & (SDHCI_INT_CRC | SDHCI_INT_INDEX)))
		ggc->sdr50_notuning_crc_error_flag = 1;

	kfree(wr_buf);
}

static bool gg_emulator_write(struct sdhci_host *host, u8 *in_data, u32 datalen)
{
	u32 nwords, i;
	int err;

	BUG_ON(!host);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		goto fail;
	}

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		goto fail;
	}

	pr_err("BHT MSG:%s: dump config data\n", __func__);
	nwords = datalen >> 2;
	for (i = 0; i < nwords; i++) {
		u32 val;

		memcpy(&val, &in_data[i * 4], sizeof(val));
		pr_err("BHT MSG:\tggc_reg32[%03d]=0x%08x\n", i, val);
	}

	_ggc_emulator_write_only(host, in_data, datalen);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		return true;
	}

	/* Preserve stock ZUI 15 check semantics */
	if (gg_select_card_spec(host) != 0)
		return true;

fail:
	pr_err("BHT ERR:%s: GGC Emulator Write Fail!!\n", __func__);
	return false;
}

static bool gg_emulator_write_ext(struct sdhci_host *host, bool *card_status,
				  u8 *in_data, u32 datalen)
{
	int err;

	BUG_ON(!host);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		goto fail;
	}

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		goto fail;
	}

	_ggc_emulator_write_only(host, in_data, datalen);

	err = card_deselect_card(host->mmc);
	if (err) {
		pr_err("BHT ERR:card_deselect_card: ---- CMD7 FAIL: err = %d ----\n",
		       err);
		return true;
	}

	err = gg_select_card_spec(host);
	if (card_status && err)
		*card_status = false;
	if (err)
		goto fail;

	return true;

fail:
	pr_err("BHT ERR:%s: GGC Emulator Write Fail!!\n", __func__);
	return false;
}

static bool ggc_set_output_tuning_phase_ext(struct sdhci_host *host,
					    bool *card_status,
					    int sela, int selb)
{
	u8 buf[512] = { 0 };
	struct gg_reg_strt arr[8];

	memcpy(buf, g_gg_reg_cur, sizeof(g_gg_reg_cur));

	arr[0] = dll_sela_100m_cfg;
	arr[0].range = sela;
	arr[1] = dll_sela_200m_cfg;
	arr[1].range = sela;
	arr[2] = dll_selb_100m_cfg;
	arr[2].range = selb;
	arr[3] = dll_selb_200m_cfg;
	arr[3].range = selb;
	arr[4] = dll_selb_100m_cfg_en;
	arr[4].range = 1;
	arr[5] = dll_selb_200m_cfg_en;
	arr[5].range = 1;
	arr[6] = internl_tuning_en_100m;
	arr[6].range = 1;
	arr[7] = internl_tuning_en_200m;
	arr[7].range = 1;

	if (card_status)
		*card_status = true;

	generate_gg_reg_val(buf, arr, ARRAY_SIZE(arr));
	memcpy(g_gg_reg_cur, buf, sizeof(g_gg_reg_cur));
	return gg_emulator_write_ext(host, card_status, buf, sizeof(buf));
}

static bool gg_fix_output_tuning_phase(struct sdhci_host *host,
				       int sela, int selb)
{
	u8 buf[512] = { 0 };
	struct gg_reg_strt arr[8];

	pr_err("BHT MSG:### %s - sela dll: %x, selb dll: %x\n",
	       __func__, sela, selb);

	memcpy(buf, g_gg_reg_cur, sizeof(g_gg_reg_cur));

	arr[0] = dll_sela_100m_cfg;
	arr[0].range = sela;
	arr[1] = dll_sela_200m_cfg;
	arr[1].range = sela;
	arr[2] = dll_selb_100m_cfg;
	arr[2].range = selb;
	arr[3] = dll_selb_200m_cfg;
	arr[3].range = selb;
	arr[4] = dll_selb_100m_cfg_en;
	arr[4].range = 1;
	arr[5] = dll_selb_200m_cfg_en;
	arr[5].range = 1;
	arr[6] = internl_tuning_en_100m;
	arr[6].range = 0;
	arr[7] = internl_tuning_en_200m;
	arr[7].range = 0;

	generate_gg_reg_val(buf, arr, ARRAY_SIZE(arr));
	memcpy(g_gg_reg_cur, buf, sizeof(g_gg_reg_cur));
	return gg_emulator_write(host, buf, sizeof(buf));
}

static void gen_array_data(u32 low32, u32 high32, u32 *out)
{
	u8 bits[66];
	u32 res = 0;
	int i;

	memset(bits, 1, sizeof(bits));
	for (i = 0; i < 64; i++) {
		u32 src = (i < 32) ? low32 : high32;

		bits[i] = (u8)((src >> (i & 31)) & 1);
	}

	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		if (bits[i] && bits[i + 11] && bits[i + 22] &&
		    bits[i + 33] && bits[i + 44] && bits[i + 55])
			res |= BIT(i);
		else
			res &= ~BIT(i);
	}

	if (out)
		*out = res;
}

static bool sw_calc_tuning_result(struct sdhci_host *host, u32 *tx_selb,
				  u32 *all_selb, u64 *raw_tx_selb)
{
	u8 buf[512] = { 0 };
	struct gg_reg_strt arr[6];
	int i;

	arr[0] = pha_stas_tx_low32;
	arr[1] = pha_stas_tx_high32;
	arr[2] = pha_stas_rx_low32;
	arr[3] = pha_stas_rx_high32;
	arr[4] = dll_sela_after_mask;
	arr[5] = dll_selb_after_mask;

	if (!gg_emulator_read(host, buf, sizeof(buf)))
		return false;

	for (i = 0; i < ARRAY_SIZE(arr); i++)
		arr[i].range = (int)read_status_bits(buf, &arr[i]);

	pr_err("BHT MSG:[205-236]:\n");
	log_bin((u32)arr[0].range);
	pr_err("BHT MSG:[237-268]:\n");
	log_bin((u32)arr[1].range);
	pr_err("BHT MSG:[14-45]:\n");
	log_bin((u32)arr[2].range);
	pr_err("BHT MSG:[46-77]:\n");
	log_bin((u32)arr[3].range);
	pr_err("BHT MSG:dll sela after mask=%xh\n", arr[4].range);
	pr_err("BHT MSG:dll selb after mask=%xh\n", arr[5].range);

	if (raw_tx_selb) {
		*raw_tx_selb = ((u64)(u32)arr[1].range << 32) |
			       (u32)arr[0].range;
		pr_err("BHT MSG:raw_tx_selb:%llxh\n", *raw_tx_selb);
	}
	if (tx_selb) {
		gen_array_data((u32)arr[0].range, (u32)arr[1].range, tx_selb);
		pr_err("BHT MSG:tx_selb:%xh\n", *tx_selb);
	}
	if (all_selb) {
		gen_array_data((u32)arr[2].range, (u32)arr[3].range, all_selb);
		pr_err("BHT MSG:all_selb:%xh\n", *all_selb);
	}

	return true;
}

static bool selx_failure_point_exist(u32 selx_mask)
{
	return (selx_mask & BH201_FULL_MASK) != BH201_FULL_MASK;
}

static void chk_phase_window(const u8 *tuning_win, u8 *mid_val,
			     u8 *max_pass_win)
{
	u8 range[43];
	u8 start[43];
	u8 first_0 = 0;
	u8 cur_win = 0;
	u8 i, max_len, max_idx;

	/* Match stock ZUI 15 initialization */
	memset(range, 1, sizeof(range));
	memset(start, 1, sizeof(start));

	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		if (tuning_win[i] == 0) {
			first_0 = i;
			break;
		}
	}

	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		u8 idx = (u8)((first_0 + i) % BH201_TUNING_PHASES);

		if (tuning_win[idx] == 1)
			range[cur_win]++;
		else if (range[cur_win] != 0)
			cur_win++;

		if (range[cur_win] == 1)
			start[cur_win] = idx;
	}

	max_len = 0;
	max_idx = (u8)((first_0 + 10) % BH201_TUNING_PHASES);
	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		if (range[i] > max_len) {
			max_len = range[i];
			max_idx = i;
		}
	}

	if (max_len == 0) {
		pr_err("###### Get max pass window fail, there is no any pass phase!!\n");
		*mid_val = 0;
		return;
	}

	*max_pass_win = max_len - 1;
	*mid_val = (u8)((start[max_idx] + (max_len >> 1) + (max_len & 1)) %
			BH201_TUNING_PHASES);
}

static void ggc_update_default_selb_phase_tuning_cnt(struct sdhci_host *host,
						     u32 selb, u32 tuning_cnt)
{
	u8 buf[sizeof(g_gg_reg_cur)];
	struct gg_reg_strt cfg[3];

	memcpy(buf, g_gg_reg_cur, sizeof(g_gg_reg_cur));
	pr_err("BHT MSG:%s selb:%xh,tuning_cnt:%xh\n",
	       __func__, selb, tuning_cnt);

	cfg[0] = dll_selb_100m_cfg;
	cfg[1] = dll_selb_200m_cfg;
	cfg[2] = cmd19_cnt_cfg;
	cfg[0].range = (int)selb;
	cfg[1].range = (int)selb;
	cfg[2].range = (int)tuning_cnt;

	generate_gg_reg_val(buf, cfg, ARRAY_SIZE(cfg));
	memcpy(g_gg_reg_cur, buf, sizeof(g_gg_reg_cur));
}

static int sdhci_bht_sdr104_execute_tuning(struct sdhci_host *host, u32 opcode)
{
	struct mmc_host *mmc = host->mmc;
	struct mmc_card *card = mmc->card;
	struct sdhci_msm_host *msm_host = bh201_msm_host(host);
	u8 *data_buf;
	const u32 *tuning_block_pattern;
	size_t size;
	unsigned long flags;
	u8 timing = mmc->ios.timing;
	u8 tuned_phases[16];
	u8 drv_type = 0;
	bool drv_type_changed = false;
	bool is_default_drv = true;
	int tuning_seq_cnt = 3;
	int rc = 0;

	if (host->clock <= 100000000U)
		return 0;

	if (timing != MMC_TIMING_UHS_SDR104 &&
	    timing != MMC_TIMING_MMC_HS200 &&
	    timing != MMC_TIMING_MMC_HS400)
		return 0;

	if (msm_host->tuning_done && timing == MMC_TIMING_MMC_HS400 &&
	    !msm_host->calibration_done) {
		rc = sdhci_msm_hs400_dll_calibration(host);
		spin_lock_irqsave(&host->lock, flags);
		if (!rc)
			msm_host->calibration_done = true;
		spin_unlock_irqrestore(&host->lock, flags);
		goto out_update_done;
	}

	spin_lock_irqsave(&host->lock, flags);
	tuning_block_pattern = bht_tuning_block_64;
	size = sizeof(bht_tuning_block_64);
	if (opcode == MMC_SEND_TUNING_BLOCK_HS200 &&
	    mmc->ios.bus_width == MMC_BUS_WIDTH_8) {
		tuning_block_pattern = bht_tuning_block_128;
		size = sizeof(bht_tuning_block_128);
	}
	spin_unlock_irqrestore(&host->lock, flags);

	data_buf = kmalloc(size, GFP_KERNEL);
	if (!data_buf)
		return -ENOMEM;

	do {
		u8 phase = 0;
		u8 i = 0;
		bool retry_drv = false;

		rc = msm_init_cm_dll(host, DLL_INIT_NORMAL);
		if (rc)
			goto out_free;

		while (phase < 16) {
			struct mmc_request mrq = { 0 };
			struct mmc_command cmd = { 0 };
			struct mmc_data data = { 0 };
			struct scatterlist sg;

			mrq.cmd = &cmd;
			mrq.data = &data;

			rc = msm_config_cm_dll_phase(host, phase);
			if (rc)
				goto out_free;

			cmd.opcode = opcode;
			cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;

			data.timeout_ns = 30000000;
			data.blksz = size;
			data.blocks = 1;
			data.flags = MMC_DATA_READ;
			data.sg_len = 1;
			data.sg = &sg;

			sg_init_one(&sg, data_buf, size);
			memset(data_buf, 0, size);

			mmc_wait_for_req(mmc, &mrq);
			usleep_range(1000, 1200);

			if (!cmd.error && !data.error &&
			    !memcmp(data_buf, tuning_block_pattern, size)) {
				tuned_phases[i++] = phase;
			} else {
				if (host->ops->reset)
					host->ops->reset(host,
							 SDHCI_RESET_CMD |
							 SDHCI_RESET_DATA);

				if (phase == 0 && cmd.error == -ETIMEDOUT) {
					pr_err("BHT ERR:cmd19 timeout\n");
					rc = -ETIMEDOUT;
					goto out_free;
				}
			}

			phase++;
		}

		if (card) {
			if (i == 16 && card->type == MMC_TYPE_MMC) {
				u8 raw_drv = card->ext_csd.raw_driver_strength;

				while (++drv_type < 5) {
					if ((raw_drv >> drv_type) & 1) {
						sdhci_msm_set_mmc_drv_type(
							host, opcode, drv_type);
						if (!is_default_drv)
							drv_type_changed = true;
						is_default_drv =
							!drv_type_changed;
						retry_drv = true;
						break;
					}
				}
			}
			if (retry_drv)
				continue;
			if (!is_default_drv)
				sdhci_msm_set_mmc_drv_type(host, opcode, 0);
		}

		if (i != 0) {
			int best = msm_find_most_appropriate_phase(
				host, tuned_phases, i);

			if (best < 0) {
				rc = best;
				goto out_free;
			}
			rc = msm_config_cm_dll_phase(host, (u8)best);
			if (rc)
				goto out_free;
			msm_host->saved_tuning_phase = (u8)best;
			goto out_free;
		}

		tuning_seq_cnt--;
	} while (tuning_seq_cnt != 0);

	pr_err("BHT ERR:%s: %s: no tuning point found\n",
	       mmc_hostname(mmc), __func__);
	rc = -EIO;

out_free:
	kfree(data_buf);
out_update_done:
	spin_lock_irqsave(&host->lock, flags);
	if (!rc)
		msm_host->tuning_done = true;
	spin_unlock_irqrestore(&host->lock, flags);
	return rc;
}

static int sdhci_bht_sdr50_execute_tuning(struct sdhci_host *host, u32 opcode)
{
	struct mmc_host *mmc = host->mmc;
	struct ggc_platform_t *ggc = bh201_ggc(host);
	u8 *data_buf;
	u8 i;
	int rc = 0;

	data_buf = kmalloc(64, GFP_KERNEL);
	if (!data_buf) {
		pr_err("BHT MSG:tuning no memory\n");
		return -ENOMEM;
	}

	for (i = 0; i < 16; i++) {
		struct mmc_request mrq = { 0 };
		struct mmc_command cmd = { 0 };
		struct mmc_data data = { 0 };
		struct scatterlist sg;

		mrq.cmd = &cmd;
		mrq.data = &data;

		cmd.opcode = opcode;
		cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;

		data.timeout_ns = 30000000;
		data.blksz = 64;
		data.blocks = 1;
		data.flags = MMC_DATA_READ;
		data.sg_len = 1;
		data.sg = &sg;

		sg_init_one(&sg, data_buf, 64);
		memset(data_buf, 0, 64);

		if (host->ops->reset)
			host->ops->reset(host,
					 SDHCI_RESET_CMD | SDHCI_RESET_DATA);

		mmc_wait_for_req(mmc, &mrq);

		if (cmd.error) {
			if (cmd.err_int_status &
			    (SDHCI_INT_CRC | SDHCI_INT_INDEX))
				ggc->sdr50_notuning_crc_error_flag = 1;
			if (i == 0 && cmd.error == -ETIMEDOUT) {
				pr_err("BHT ERR:cmd19 timeout\n");
				rc = -ETIMEDOUT;
				goto out_free;
			}
		}

		if (data.error && (data.err_int_status & SDHCI_INT_DATA_CRC))
			ggc->sdr50_notuning_crc_error_flag = 1;
	}

out_free:
	kfree(data_buf);
	return rc;
}

static void get_default_setting(const u8 *gg_reg_buf)
{
	/* Preserve stock ZUI 15 mapping verbatim */
	g_def_sela_100m = (int)read_cfg_bits(gg_reg_buf, &dll_sela_100m_cfg);
	g_def_sela_200m = (int)read_cfg_bits(gg_reg_buf, &dll_sela_200m_cfg);
	g_def_selb_100m = (int)read_cfg_bits(gg_reg_buf, &dll_sela_100m_cfg);
	g_def_selb_200m = (int)read_cfg_bits(gg_reg_buf, &dll_sela_200m_cfg);
	g_def_delay_100m = read_cfg_bits(gg_reg_buf, &dll_delay_100m_backup);
	g_def_delay_200m = read_cfg_bits(gg_reg_buf, &dll_delay_200m_backup);
	g_def_cclk_ds_18 = read_cfg_bits(gg_reg_buf, &cclk_ds_18);
}

struct ggc_zero_group {
	int start;
	int end;
	int len;
};

static u32 ggc_read_cmd19_cnt(void)
{
	u8 cfg_buf[sizeof(g_gg_reg_cur)];

	memcpy(cfg_buf, g_gg_reg_cur, sizeof(g_gg_reg_cur));
	return read_cfg_bits(cfg_buf, &cmd19_cnt_cfg);
}

static int find_first_zero_after_one(u32 mask)
{
	if ((mask & 0x003) == 0x002)
		return 1;
	if ((mask & 0x006) == 0x004)
		return 2;
	if ((mask & 0x00c) == 0x008)
		return 3;
	if ((mask & 0x018) == 0x010)
		return 4;
	if ((mask & 0x030) == 0x020)
		return 5;
	if ((mask & 0x060) == 0x040)
		return 6;
	if ((mask & 0x0c0) == 0x080)
		return 7;
	if ((mask & 0x180) == 0x100)
		return 8;
	if ((mask & 0x300) == 0x200)
		return 9;
	if ((mask & 0x600) == 0x400)
		return 10;
	if ((mask & 0x401) == 0x001)
		return 0;
	return -1;
}

static void tx_selb_inject_policy(struct sdhci_host *host, u32 tx_selb)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);
	struct ggc_zero_group groups[12];
	struct ggc_tuning_table *cur;
	u32 failed_range = ggc->ggc_cmd_tx_selb_failed_range;
	u32 range;
	int zero_cnt, start, group_cnt, i;

	pr_err("BHT MSG:before inject, failed ragen 0x%x, tx_selb 0x%x\n",
	       failed_range, tx_selb);

	if ((~failed_range & BH201_FULL_MASK) != 0) {
		range = failed_range & tx_selb;
		goto check_continuous;
	}

	zero_cnt = get_bit_number(~tx_selb);
	pr_err("BHT MSG:%d\n", zero_cnt);

	if (zero_cnt == 1) {
		int idx = 0;

		for (i = 0; i < BH201_TUNING_PHASES; i++) {
			if (!(tx_selb & BIT(i))) {
				idx = i;
				break;
			}
		}
		if (i == BH201_TUNING_PHASES)
			pr_err("BHT MSG:oops-not find 0 index\n");

		range = tx_selb &
			~BIT((idx + 10) % BH201_TUNING_PHASES) &
			~BIT((idx + 1) % BH201_TUNING_PHASES) &
			failed_range;
	} else if (zero_cnt == 2) {
		u32 prev_mask = 10;
		u32 tmp;
		int idx;

		for (i = 0; i < BH201_TUNING_PHASES; i++) {
			u32 prev_idx = (u32)(i + 10) % BH201_TUNING_PHASES;

			if (!((tx_selb >> i) & 1) &&
			    ((tx_selb >> prev_idx) & 1)) {
				prev_mask = ~BIT(prev_idx);
				break;
			}
		}

		tmp = prev_mask & tx_selb;
		idx = find_first_zero_after_one(tmp);
		if (idx < 0)
			idx = 0;
		range = (~BIT(idx)) & tmp & failed_range;
	} else {
		pr_err("BHT MSG:>= 3 point case\n");
		range = tx_selb & failed_range;
	}

check_continuous:
	pr_err("BHT MSG:will check continuous 0bits: 0x%x\n", range);
	memset(groups, 0, sizeof(groups));

	start = find_first_zero_after_one(range);
	if (start < 0) {
		pr_err("BHT ERR:selb 0x%x has no bit is 0\n", range);
		goto store_range;
	}

	group_cnt = 0;
	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		int len = BH201_TUNING_PHASES;
		int step = BH201_TUNING_PHASES;
		int k, j, end, next_start;
		u32 pos;
		bool dup = false;

		for (k = 1; k <= 10; k++) {
			if (!((range >> ((start + k) %
					 BH201_TUNING_PHASES)) & 1)) {
				len = k;
				break;
			}
		}

		end = (start + len - 1) % BH201_TUNING_PHASES;
		groups[group_cnt].start = start;
		groups[group_cnt].end = end;
		groups[group_cnt].len = len;
		group_cnt++;

		if (start > end)
			break;

		pos = ((u8)(start + len)) % BH201_TUNING_PHASES;
		for (k = 0; k <= 10; k++) {
			if ((range >> (((u8)(pos + k)) %
				       BH201_TUNING_PHASES)) & 1) {
				step = k;
				break;
			}
		}

		next_start = ((u8)(pos + step)) % BH201_TUNING_PHASES;
		if (!((range >> next_start) & 1))
			next_start = -1;

		for (j = 0; j < group_cnt; j++) {
			if (groups[j].start == next_start) {
				dup = true;
				break;
			}
		}
		if (dup || i > 9)
			break;

		start = next_start;
		if ((u32)next_start > 10)
			break;
	}

	if (group_cnt >= 2) {
		int max_len = 0;
		int best = 0;
		int s, e, cur_bit;

		pr_err("BHT ERR:After inject, selb 0x%x has %d continuous 0 bits\n",
		       range, group_cnt);

		for (i = 0; i < group_cnt; i++) {
			if (max_len < groups[i].len) {
				best = i;
				max_len = groups[i].len;
			}
		}

		s = groups[best].start;
		e = groups[best].end;
		cur_bit = (e + 1) % BH201_TUNING_PHASES;
		while (cur_bit != s) {
			range &= ~BIT(cur_bit);
			cur_bit = (cur_bit + 1) % BH201_TUNING_PHASES;
		}
		pr_err("BHT ERR:After merge incontious 0 group, selb changed to 0x%x\n",
		       range);
	} else if (group_cnt == 1) {
		pr_err("BHT ERR:After merge incontious 0 group, selb = 0x%x\n",
		       range);
	} else {
		pr_err("BHT ERR:selb 0x%x has no bit is 0\n", range);
	}

store_range:
	ggc->ggc_cmd_tx_selb_failed_range = range;
	cur = ggc_select_mode(host);
	cur->tx_selb_failed_history &= range;
	pr_err("BHT MSG:after inject %xh range:%xh\n",
	       tx_selb, ggc->ggc_cmd_tx_selb_failed_range);

	if (is_bus_mode_sdr104(host))
		ggc->sdr104.tx_selb_failed_range =
			ggc->ggc_cmd_tx_selb_failed_range;
	else
		ggc->sdr50.tx_selb_failed_range =
			ggc->ggc_cmd_tx_selb_failed_range;
}

static u32 get_selb_failure_point(int start, u64 raw_tx_selb, int tuning_cnt)
{
	int last = start + tuning_cnt - 1;
	int i, zero_cnt;
	u32 vct;

	pr_err("BHT MSG:%s start:%d tuning_cnt:%d\n",
	       __func__, start, tuning_cnt);

	for (i = 0; i < tuning_cnt; i++) {
		if (!((raw_tx_selb >> (last - i)) & 1))
			break;
	}
	if (i == tuning_cnt) {
		vct = (~BIT(last % BH201_TUNING_PHASES)) & BH201_FULL_MASK;
		goto out;
	}

	if (tuning_cnt < 1) {
		vct = BH201_FULL_MASK;
		goto out;
	}

	for (zero_cnt = 0; zero_cnt < tuning_cnt; zero_cnt++) {
		if ((raw_tx_selb >> (last - zero_cnt)) & 1)
			break;
	}
	if (zero_cnt >= 2) {
		int j;

		for (j = start + tuning_cnt - zero_cnt + 1;
		     j < start + tuning_cnt; j++) {
			if (j >= 0 && j < 64)
				raw_tx_selb |= BIT_ULL(j);
		}
	}

	vct = BH201_FULL_MASK;
	for (i = 0; i < tuning_cnt; i++) {
		int pos = last - i;

		if (pos >= 0 && pos < 64 && !((raw_tx_selb >> pos) & 1))
			vct &= ~BIT(pos % BH201_TUNING_PHASES);
	}

out:
	pr_err("BHT MSG:%s: after adjust raw_tx_selb: 0x%llx, vct 0x%x\n",
	       __func__, raw_tx_selb, vct);
	return vct;
}

static int _get_best_window_phase(u32 vct, int *pmax_pass_win, bool shift_left)
{
	u8 win_len[BH201_TUNING_PHASES] = { 0 };
	int win_start[BH201_TUNING_PHASES] = { 0 };
	u8 bits[BH201_TUNING_PHASES];
	int start_phase = 0;
	int grp = 0;
	int i, max_idx, best, ret;
	u8 max_win;

	for (i = 0; i < BH201_TUNING_PHASES; i++)
		bits[i] = (vct >> i) & 1;

	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		if (!bits[i]) {
			start_phase = i;
			break;
		}
	}

	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		int idx = (start_phase + i) % BH201_TUNING_PHASES;

		if (bits[idx] == 1)
			win_len[grp]++;
		else if (win_len[grp] != 0)
			grp++;

		if (win_len[grp] == 1)
			win_start[grp] = idx;
	}

	max_win = 0;
	max_idx = (start_phase + 10) % BH201_TUNING_PHASES;
	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		if (win_len[i] > max_win) {
			max_win = win_len[i];
			max_idx = i;
		}
	}

	if (max_win == 0) {
		pr_err("BHT ERR:###### Get max pass window fail, there is no any pass phase!!\n");
		return 0;
	}

	if (max_win & 1) {
		best = win_start[max_idx] + ((int)max_win - 1) / 2;
	} else {
		best = win_start[max_idx] + (max_win >> 1);
		if (shift_left) {
			best = (best + 10) % BH201_TUNING_PHASES;
			pr_err("BHT MSG:shift left index\n");
		}
	}

	ret = best % BH201_TUNING_PHASES;
	if (pmax_pass_win)
		*pmax_pass_win = max_win;
	return ret;
}

static void ggc_reset_selx_failed_tb(struct sdhci_host *host)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);

	memset(ggc->sdr104.tx_selb_tb, 0xff, sizeof(ggc->sdr104.tx_selb_tb));
	memset(ggc->sdr50.tx_selb_tb, 0xff, sizeof(ggc->sdr50.tx_selb_tb));
	memset(ggc->sdr104.all_selb_tb, 0xff, sizeof(ggc->sdr104.all_selb_tb));
	memset(ggc->sdr50.all_selb_tb, 0xff, sizeof(ggc->sdr50.all_selb_tb));
	ggc->sdr50.tx_selb_failed_history = BH201_FULL_MASK;
	ggc->sdr104.tx_selb_failed_history = BH201_FULL_MASK;
}

static void _ggc_reset_tuning_result_for_dll(struct sdhci_host *host)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);

	ggc_reset_selx_failed_tb(host);
	ggc->ggc_cmd_tx_selb_failed_range = BH201_FULL_MASK;
	ggc->tuning_done = 0;
	memset(ggc->sela_tuned, 0, sizeof(ggc->sela_tuned));
}

void ggc_dll_voltage_init(struct sdhci_host *host)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);

	ggc->sdr50.dll_voltage_unlock_cnt = g_dll_voltage_unlock_cnt_100m;
	memset(ggc->dll_voltage_scan_map, 0,
	       sizeof(ggc->dll_voltage_scan_map));
	ggc->sdr104.dll_voltage_unlock_cnt = g_dll_voltage_unlock_cnt_200m;
}

static bool ggc_hw_inject_ext(struct sdhci_host *host, bool *card_status,
			      u32 sel200, u32 sel100, bool write_to_hw)
{
	u8 data[512] = { 0 };
	struct gg_reg_strt cfgs[3];
	int i;

	pr_err("BHT MSG:%s sel200:%xh,sel100:%xh\n", __func__, sel200, sel100);

	memcpy(data, g_gg_reg_cur, sizeof(g_gg_reg_cur));
	cfgs[0] = inject_en_cfg;
	cfgs[1] = inject_200m_cfg;
	cfgs[2] = inject_100m_cfg;

	cfgs[0].range = 1;
	cfgs[1].range = (int)sel200;
	cfgs[2].range = (int)sel100;

	generate_gg_reg_val(data, cfgs, ARRAY_SIZE(cfgs));
	memcpy(g_gg_reg_cur, data, sizeof(g_gg_reg_cur));

	if (write_to_hw)
		return gg_emulator_write_ext(host, card_status, data,
					     sizeof(data));

	pr_err("BHT MSG:%s: dump config data instead write to bh201\n",
	       __func__);
	for (i = 0; i < 128; i++) {
		u32 word;

		memcpy(&word, data + i * 4, sizeof(word));
		pr_err("BHT MSG:    ggc_reg32[%03d]=0x%08x\n", i, word);
	}
	return true;
}

static void _ggc_update_cur_setting_for_sw_selb_tuning(struct sdhci_host *host,
						       u32 tx_selb)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);
	int tuning_cnt = get_bit_number(tx_selb);
	int seen_zero = 0;
	int start_phase = 0;
	int i;

	for (i = 0; i < 22; i++) {
		u32 bit = (u32)i % BH201_TUNING_PHASES;
		u32 m = BIT(bit) & tx_selb;

		if (seen_zero == 1 && m != 0) {
			start_phase = (int)bit;
			break;
		}
		if (m == 0)
			seen_zero = 1;
	}

	pr_err("BHT MSG:%s %x %x %x\n",
	       __func__, tx_selb, start_phase, tuning_cnt);
	ggc_update_default_selb_phase_tuning_cnt(host, start_phase, tuning_cnt);
	ggc->cur_selb = (u32)start_phase;
}

static bool _ggc_hw_inject_may_recursive(struct sdhci_host *host,
					 int recur_cnt, bool write_to_hw)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);
	bool card_status = true;
	bool ret;

	ret = ggc_hw_inject_ext(host, &card_status,
				ggc->ggc_cmd_tx_selb_failed_range,
				ggc->ggc_cmd_tx_selb_failed_range,
				write_to_hw);
	pr_err("BHT MSG:ret:%x\n", ret);

	if (card_status || ret)
		return true;

	pr_err("BHT MSG:inject again when hw inject\n");
	tx_selb_inject_policy(host,
			      (~BIT(ggc->cur_selb)) & BH201_FULL_MASK);
	_ggc_update_cur_setting_for_sw_selb_tuning(
		host, ggc->ggc_cmd_tx_selb_failed_range);

	if (get_bit_number(ggc->ggc_cmd_tx_selb_failed_range) <= 6) {
		pr_err("BHT ERR:pass windows too small,reinit recursive\n");
		return false;
	}
	if (recur_cnt == 0)
		return false;

	return _ggc_hw_inject_may_recursive(host, recur_cnt - 1, write_to_hw);
}

static bool get_next_dll_voltage(int cur_v, int *next_v,
				 int *dll_voltage_unlock_cnt,
				 int *dll_voltage_scan_map)
{
	int v1, v2, v3;
	int best_v, best_cnt;

	pr_err("BHT ERR:dll_voltage_unlock_cnt:%x %x %x %x\n",
	       dll_voltage_unlock_cnt[0], dll_voltage_unlock_cnt[1],
	       dll_voltage_unlock_cnt[2], dll_voltage_unlock_cnt[3]);
	pr_err("BHT ERR:dll_voltage_scan_map:%x %x %x %x\n",
	       dll_voltage_scan_map[0], dll_voltage_scan_map[1],
	       dll_voltage_scan_map[2], dll_voltage_scan_map[3]);

	v1 = (cur_v + 1) % BH201_DLL_VOLT_CNT;
	if (dll_voltage_scan_map[v1] == 0) {
		best_v = v1;
		best_cnt = dll_voltage_unlock_cnt[v1];

		v2 = (cur_v + 2) % BH201_DLL_VOLT_CNT;
		if (dll_voltage_scan_map[v2] == 0 &&
		    dll_voltage_unlock_cnt[v2] < best_cnt) {
			best_v = v2;
			best_cnt = dll_voltage_unlock_cnt[v2];
		}
	} else {
		v2 = (cur_v + 2) % BH201_DLL_VOLT_CNT;
		if (dll_voltage_scan_map[v2] == 0) {
			best_v = v2;
			best_cnt = dll_voltage_unlock_cnt[v2];
		} else {
			v3 = (cur_v + 3) % BH201_DLL_VOLT_CNT;
			if (dll_voltage_scan_map[v3] != 0) {
				pr_err("BHT ERR:no find available voltage\n");
				return false;
			}
			best_v = v3;
			goto found;
		}
	}

	v3 = (cur_v + 3) % BH201_DLL_VOLT_CNT;
	if (dll_voltage_scan_map[v3] == 0 &&
	    dll_voltage_unlock_cnt[v3] < best_cnt)
		best_v = v3;

found:
	*next_v = best_v;
	pr_err("BHT ERR:next available voltage %d\n", best_v);
	return true;
}

static bool ggc_sw_calc_tuning_result(struct sdhci_host *host,
				      bool *pcard_status, bool *pread_status,
				      u32 *ptx_selb, u32 *pall_selb,
				      u64 *praw_tx_selb)
{
	struct gg_reg_strt cfgs[8];
	struct ggc_platform_t *ggc = bh201_ggc(host);
	u8 *buf = ggc->gg_reg_buf;
	bool read_status = false;
	bool card_status = false;
	bool ret;
	int i;

	cfgs[0] = pha_stas_tx_low32;
	cfgs[1] = pha_stas_tx_high32;
	cfgs[2] = pha_stas_rx_low32;
	cfgs[3] = pha_stas_rx_high32;
	cfgs[4] = dll_sela_after_mask;
	cfgs[5] = dll_selb_after_mask;
	cfgs[6] = dll_delay_100m_backup;
	cfgs[7] = dll_delay_200m_backup;

	memset(buf, 0, sizeof(ggc->gg_reg_buf));
	ret = gg_emulator_read_ext(host, &card_status, &read_status, buf,
				   sizeof(ggc->gg_reg_buf));

	for (i = 0; i < ARRAY_SIZE(cfgs); i++)
		cfgs[i].range = (int)read_status_bits(buf, &cfgs[i]);

	if (read_status) {
		pr_err("BHT MSG:[205-236]:\n");
		log_bin((u32)cfgs[0].range);
		pr_err("BHT MSG:[237-268]:\n");
		log_bin((u32)cfgs[1].range);
		pr_err("BHT MSG:[14-45]:\n");
		log_bin((u32)cfgs[2].range);
		pr_err("BHT MSG:[46-77]:\n");
		log_bin((u32)cfgs[3].range);
		pr_err("BHT MSG:dll sela after mask=%xh\n", cfgs[4].range);
		pr_err("BHT MSG:dll selb after mask=%xh\n", cfgs[5].range);

		if (praw_tx_selb) {
			*praw_tx_selb = ((u64)(u32)cfgs[1].range << 32) |
					(u32)cfgs[0].range;
			pr_err("BHT MSG:raw_tx_selb:%llxh\n", *praw_tx_selb);
		}
		if (ptx_selb) {
			gen_array_data((u32)cfgs[0].range,
				       (u32)cfgs[1].range, ptx_selb);
			pr_err("BHT MSG:tx_selb:%xh\n", *ptx_selb);
		}
		if (pall_selb) {
			gen_array_data((u32)cfgs[2].range,
				       (u32)cfgs[3].range, pall_selb);
			pr_err("BHT MSG:all_selb:%xh\n", *pall_selb);
		}
	}

	if (pread_status)
		*pread_status = read_status;
	if (pcard_status) {
		*pcard_status = card_status;
		if (pread_status)
			pr_err("BHT MSG:card_status,read_status:%x %x\n",
			       card_status, *pread_status);
	}

	return ret;
}

static bool _ggc_calc_cur_sela_tuning_result(struct sdhci_host *host,
					     int dll_idx, int start_phase)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);
	bool card_status = false;
	bool read_status = false;
	u32 tx_selb = 0;
	u32 all_selb = 0;
	u64 raw_tx_selb = 0;
	struct ggc_tuning_table *cur;
	bool ret;
	int pass_cnt;

	ret = ggc_sw_calc_tuning_result(host, &card_status, &read_status,
					&tx_selb, &all_selb, &raw_tx_selb);

	if (!card_status) {
		if (!read_status) {
			pr_err("BHT MSG:read status failedA!!\n");
			pr_err("BHT MSG:============ %s dll:%xh failed ============\n",
			       __func__, dll_idx);
			return false;
		}
		{
			u32 tuning_cnt = ggc_read_cmd19_cnt();
			u32 inject_selb;

			pr_err("BHT MSG:tuning cnt=%d\n", tuning_cnt);
			inject_selb = get_selb_failure_point(start_phase,
							     raw_tx_selb,
							     (int)tuning_cnt);
			pr_err("BHT MSG:inject selb %03x for CMD7 read timeout\n",
			       inject_selb);
			tx_selb_inject_policy(host, inject_selb);
			return false;
		}
	}

	if (!read_status) {
		pr_err("BHT MSG:read status failed!!\n");
		ggc->sela_tuned[dll_idx] = 4;
		cur = ggc_select_mode(host);
		cur->all_selb_tb[dll_idx] = 0;
		pr_err("BHT MSG:============ %s dll:%xh failed ============\n",
		       __func__, dll_idx);
		return ret;
	}

	if (!selx_failure_point_exist(tx_selb)) {
		cur = ggc_select_mode(host);
		cur->all_selb_tb[dll_idx] &= all_selb;
		cur->tx_selb_tb[dll_idx] &= tx_selb;
		cur->tx_selb_failed_history &= tx_selb;
		goto pass;
	}

	pass_cnt = get_bit_number(tx_selb);
	if (pass_cnt >= 8) {
		tx_selb_inject_policy(host, tx_selb);
		cur = ggc_select_mode(host);
		cur->all_selb_tb[dll_idx] &= all_selb;
		cur->tx_selb_tb[dll_idx] &= tx_selb;
		cur->tx_selb_failed_history &= tx_selb;
		_ggc_update_cur_setting_for_sw_selb_tuning(
			host, ggc->ggc_cmd_tx_selb_failed_range);
		_ggc_hw_inject_may_recursive(host, 4, true);
pass:
		pr_err("BHT MSG:============ %s dll:%xh pass ============\n",
		       __func__, dll_idx);
		ggc->sela_tuned[dll_idx] = 1;
		return ret;
	}

	if (pass_cnt == 0) {
		u32 tuning_cnt = ggc_read_cmd19_cnt();
		u32 adj_selb;

		pr_err("BHT MSG:tuning cnt=%d\n", tuning_cnt);
		adj_selb = get_selb_failure_point(start_phase, raw_tx_selb,
						  (int)tuning_cnt);
		tx_selb_inject_policy(host, adj_selb);
		cur = ggc_select_mode(host);
		cur->all_selb_tb[dll_idx] &= all_selb;
		cur->tx_selb_tb[dll_idx] &= adj_selb;
		cur->tx_selb_failed_history &= adj_selb;
	} else {
		tx_selb_inject_policy(host, tx_selb);
		cur = ggc_select_mode(host);
		cur->all_selb_tb[dll_idx] &= all_selb;
		cur->tx_selb_tb[dll_idx] &= tx_selb;
		cur->tx_selb_failed_history &= tx_selb;
	}

	_ggc_update_cur_setting_for_sw_selb_tuning(
		host, ggc->ggc_cmd_tx_selb_failed_range);
	_ggc_hw_inject_may_recursive(host, 4, true);
	pr_err("BHT MSG:============ %s dll:%xh need retuning ============\n",
	       __func__, dll_idx);
	ggc->sela_tuned[dll_idx] = 6;
	return ret;
}

static bool ggc_bump_ds(struct ggc_platform_t *ggc)
{
	u32 old_ds = g_gg_reg_cur[15] >> 28;
	u32 new_ds = (old_ds >= 7) ? 7 : (old_ds + 1);

	ggc->driver_strength_reinit_flg = (u8)new_ds;
	g_gg_reg_cur[15] = (g_gg_reg_cur[15] & 0x0f0fffffU) |
			   (new_ds << 20) | (new_ds << 28);
	pr_err("BHT ERR:will change driver strength from %d to %d\n",
	       old_ds, new_ds);
	return false;
}

static bool _ggc_output_tuning(struct sdhci_host *host, u8 *out_pass)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);
	int op_dbg_idx[BH201_TUNING_PHASES] = { 0 };
	int *def_sela = is_bus_mode_sdr104(host) ?
			&g_def_sela_200m : &g_def_sela_100m;
	int *def_selb = is_bus_mode_sdr104(host) ?
			&g_def_selb_200m : &g_def_selb_100m;
	int start_sela, selb;
	int i, k, j;
	bool ret_ok = false;
	char str_all[12], str_tx[12];
	u8 bit_arr[BH201_TUNING_PHASES];
	u8 out_phase, pass_flag, best_sela, best_selb;
	u32 sw_all_selb = 0;
	u32 sw_tx_selb = 0;
	u64 sw_raw_tx_selb = 0;
	struct ggc_tuning_table *res;

	ggc->dll_unlock_reinit_flg = 0;
	ggc->driver_strength_reinit_flg = 0;

	if (ggc->cmd7_timeout_reinit_flg) {
		selb = (int)ggc->cur_selb;
		start_sela = (int)ggc->cur_sela;
		ggc->cmd7_timeout_reinit_flg = 0;
		pr_err("BHT MSG:Tuning will start from sela: 0x%x, selb: 0x%x where CMD7 timeout occur\n",
		       start_sela, selb);
	} else {
		start_sela = *def_sela;
		selb = *def_selb;
	}

	for (i = 0; i < BH201_TUNING_PHASES; i++) {
		int sela = (i + start_sela) % BH201_TUNING_PHASES;
		int retune_cnt = 0;
		int rescan_cnt = 0;
		u32 sela_bit = BIT(sela);
		int ret;
		bool card_status, set_ok, calc_ok;

		ggc->cur_sela = (u32)sela;
		pr_err("BHT MSG:============ %s select sela dll: %x, selb dll: %x ============\n",
		       __func__, sela, selb);

		if (ggc->sela_tuned[sela]) {
			pr_err("BHT MSG:sela tuning=%d already tuning,so skip it\n",
			       sela);
			continue;
		}

		if (i == 0)
			goto loop_i_zero;

loop_i_nonzero:
		if (host->ops->reset)
			host->ops->reset(host,
					 SDHCI_RESET_CMD | SDHCI_RESET_DATA);

		if (!is_bus_mode_sdr104(host) &&
		    ggc->sdr50_notuning_sela_inject_flag == 1 &&
		    !(ggc->sdr50_notuning_sela_rx_inject & sela_bit)) {
			pr_err("BHT MSG:skip %d\n", sela);
			op_dbg_idx[sela] = 4;
			pr_err("BHT MSG:read status failedB\n");
			res = ggc_select_mode(host);
			res->all_selb_tb[sela] = 0;
			pr_err("BHT MSG:===ot  sela:%xh failed ===\n", sela);
			goto check_sdr50_crc_err;
		}

		card_status = true;
		set_ok = ggc_set_output_tuning_phase_ext(host, &card_status,
							 sela, selb);
		if (!card_status || !set_ok) {
			pr_err("BHT ERR:Error when output_tuning, sd_tuning set sela,selb fail at phase %d, ret = %d, card_status=%d\n",
			       sela, set_ok, card_status);
			if (!card_status) {
				selb = (~BIT(selb)) & BH201_FULL_MASK;
				pr_err("BHT ERR:inject selb %d for update sela/selb failed\n",
				       selb);
				tx_selb_inject_policy(host, (u32)selb);
				_ggc_update_cur_setting_for_sw_selb_tuning(
					host,
					ggc->ggc_cmd_tx_selb_failed_range);
				_ggc_hw_inject_may_recursive(host, 4, true);

				if (get_bit_number(
					ggc->ggc_cmd_tx_selb_failed_range) < 7) {
					pr_err("BHT ERR:pass windows too small,reinit when set current sela & selb failed\n");
					ret_ok = ggc_bump_ds(ggc);
					goto exit_fn;
				}
				if ((~ggc->ggc_cmd_tx_selb_failed_range &
				     BH201_FULL_MASK) == 0) {
					u32 inj = is_bus_mode_sdr104(host) ?
						  0x3ff : 0x77f;

					pr_err("BHT MSG:manual inject for all pass case, inj_tx_selb=0x%x\n",
					       inj);
					selb = _get_best_window_phase(inj, NULL,
								      false);
					pr_err("BHT MSG:select selb %d for all pass case\n",
					       selb);
				} else {
					selb = (int)ggc->cur_selb;
				}
			}
			ggc->sela_tuned[sela] = 6;
			goto check_retune;
		}

		if (is_bus_mode_sdr104(host))
			ret = sdhci_bht_sdr104_execute_tuning(host, 0x13);
		else
			ret = sdhci_bht_sdr50_execute_tuning(host, 0x13);
		if (ret != 0)
			goto sd_tuning_fail;

		calc_ok = _ggc_calc_cur_sela_tuning_result(host, sela, selb);
		if (get_bit_number(ggc->ggc_cmd_tx_selb_failed_range) <= 6)
			goto pass_win_too_small;
		if (!calc_ok)
			goto cmd7_timeout_fail;

		if ((~ggc->ggc_cmd_tx_selb_failed_range &
		     BH201_FULL_MASK) == 0) {
			u32 inj = is_bus_mode_sdr104(host) ? 0x3ff : 0x77f;

			pr_err("BHT MSG:manual inject for all pass case, inj_tx_selb=0x%x\n",
			       inj);
			selb = _get_best_window_phase(inj, NULL, false);
			pr_err("BHT MSG:select selb %d for all pass case\n",
			       selb);
		} else {
			selb = (int)ggc->cur_selb;
		}
		pr_err("BHT MSG:===ot  sela:%xh pass ===\n", sela);

		rescan_cnt++;
		if (rescan_cnt <= 2 &&
		    (~ggc->ggc_cmd_tx_selb_failed_range &
		     BH201_FULL_MASK) != 0) {
			pr_err("BHT MSG:rescan cnt %d, ggc_cmd_tx_selb_failed_range=0x%x\n",
			       rescan_cnt, ggc->ggc_cmd_tx_selb_failed_range);
			goto loop_i_nonzero;
		}
		goto check_retune;

loop_i_zero:
		if (host->ops->reset)
			host->ops->reset(host,
					 SDHCI_RESET_CMD | SDHCI_RESET_DATA);

		if ((~ggc->ggc_cmd_tx_selb_failed_range &
		     BH201_FULL_MASK) == 0) {
			pr_err("BHT MSG:no need rescan case\n");
			rescan_cnt = 3;
		}

		if (is_bus_mode_sdr104(host))
			ret = sdhci_bht_sdr104_execute_tuning(host, 0x13);
		else
			ret = sdhci_bht_sdr50_execute_tuning(host, 0x13);
		if (ret == -ETIMEDOUT)
			goto first_cmd19_timeout;
		if (ret != 0)
			goto sd_tuning_fail;

		calc_ok = _ggc_calc_cur_sela_tuning_result(host, sela, selb);
		if (get_bit_number(ggc->ggc_cmd_tx_selb_failed_range) < 7)
			goto pass_win_too_small;
		if (!calc_ok)
			goto cmd7_timeout_fail;

		if ((~ggc->ggc_cmd_tx_selb_failed_range &
		     BH201_FULL_MASK) == 0) {
			u32 inj = is_bus_mode_sdr104(host) ? 0x3ff : 0x77f;

			pr_err("BHT MSG:manual inject for all pass case, inj_tx_selb=0x%x\n",
			       inj);
			selb = _get_best_window_phase(inj, NULL, false);
			pr_err("BHT MSG:select selb %d for all pass case\n",
			       selb);
		} else {
			selb = (int)ggc->cur_selb;
		}
		pr_err("BHT MSG:===ot  sela:%xh pass ===\n", sela);

		rescan_cnt++;
		if (rescan_cnt <= 2 &&
		    (~ggc->ggc_cmd_tx_selb_failed_range &
		     BH201_FULL_MASK) != 0) {
			pr_err("BHT MSG:rescan cnt %d, ggc_cmd_tx_selb_failed_range=0x%x\n",
			       rescan_cnt, ggc->ggc_cmd_tx_selb_failed_range);
			goto loop_i_zero;
		}

check_retune:
		if (ggc->sela_tuned[sela] == 6) {
			if (retune_cnt == 2) {
				ggc->sela_tuned[sela] = 2;
				res = ggc_select_mode(host);
				res->all_selb_tb[sela] = 0;
				continue;
			}
			retune_cnt++;
			pr_err("BHT MSG:retuning %d\n", 0);
			if (i != 0)
				goto loop_i_nonzero;
			else
				goto loop_i_zero;
		}

check_sdr50_crc_err:
		if (!is_bus_mode_sdr104(host) &&
		    ggc->sdr50_notuning_crc_error_flag) {
			int next = (sela + 1) % BH201_TUNING_PHASES;
			int prev = (sela + 10) % BH201_TUNING_PHASES;
			u32 clear_bits = BIT(next) | sela_bit | BIT(prev);

			ggc->sdr50_notuning_sela_inject_flag = 1;
			ggc->sdr50_notuning_sela_rx_inject &= ~clear_bits;
			pr_err("BHT MSG:sdr50_notuning_sela_rx_inject:%x\n",
			       ggc->sdr50_notuning_sela_rx_inject);
			ret_ok = false;
			goto exit_fn;
		}
		continue;

sd_tuning_fail:
		pr_err("BHT ERR:Error when output_tuning, sd_tuning fail at phase %d\n",
		       sela);
		ggc->sela_tuned[sela] = 3;
		res = ggc_select_mode(host);
		res->all_selb_tb[sela] = 0;
	}

	for (k = 0; k < BH201_TUNING_PHASES; k++) {
		res = ggc_select_mode(host);
		phase_str(str_all, res->all_selb_tb[k]);
		phase_str(str_tx, res->tx_selb_tb[k]);
		pr_err("BHT MSG:DLL sela[%x]  all selb: %s   tx selb: %s [%xh,%xh] %s\n",
		       k, str_all, str_tx,
		       res->all_selb_tb[k], res->tx_selb_tb[k],
		       op_dbg_str[op_dbg_idx[k]]);
	}

	{
		u32 arr[BH201_TUNING_PHASES];
		u32 cnt[BH201_TUNING_PHASES] = { 0 };
		int min_idx = 0;

		res = ggc_select_mode(host);
		for (k = 0; k < BH201_TUNING_PHASES; k++)
			arr[k] = res->all_selb_tb[k];

		for (j = 0; j < BH201_TUNING_PHASES; j++) {
			for (k = 0; k < BH201_TUNING_PHASES; k++)
				cnt[j] += (arr[k] >>
					   ((j + k) % BH201_TUNING_PHASES)) & 1;
			if (j == 0 || cnt[j] < cnt[min_idx])
				min_idx = j;
		}

		for (k = 0; k < BH201_TUNING_PHASES; k++) {
			arr[k] &= ~BIT((min_idx + k) % BH201_TUNING_PHASES);
			res->all_selb_tb[k] &= arr[k];
		}
	}

	{
		u32 sw_selb;

		res = ggc_select_mode(host);
		sw_selb = res->tx_selb_failed_history;
		pr_err("inject sw selb & merge tx_selb failed point to all_selb\n");
		for (k = 0; k < BH201_TUNING_PHASES; k++)
			res->all_selb_tb[k] &= sw_selb;
		pr_err("BHT MSG:inject sw sela failed point to all_selb\n");
	}

	for (k = 0; k < BH201_TUNING_PHASES; k++) {
		res = ggc_select_mode(host);
		phase_str(str_all, res->all_selb_tb[k]);
		phase_str(str_tx, res->tx_selb_tb[k]);
		pr_err("BHT MSG:DLL sela[%x]  all selb: %s   tx selb: %s [%xh,%xh] %s\n",
		       k, str_all, str_tx,
		       res->all_selb_tb[k], res->tx_selb_tb[k],
		       op_dbg_str[op_dbg_idx[k]]);
	}

	{
		u32 tx_win;

		out_phase = 0;
		pass_flag = 0;
		res = ggc_select_mode(host);
		tx_win = res->tx_selb_failed_history & BH201_FULL_MASK;
		pr_err("BHT MSG:---selb merge---\n");

		if (tx_win == 0) {
			pr_err("no valid selb window, all failed, so force fixed phase sela selb to default\n");
			best_selb = (u8)(is_bus_mode_sdr104(host) ?
					 g_def_selb_200m : g_def_selb_100m);
			best_sela = (u8)(is_bus_mode_sdr104(host) ?
					 g_def_sela_200m : g_def_sela_100m);
		} else {
			u32 selb_bit, all_sela = 0;

			if (tx_win == BH201_FULL_MASK) {
				if (is_bus_mode_sdr104(host)) {
					tx_win = 0x3ff;
					pr_err("tx selb:7ffh SDR104 inject:3ffh merge tx_selb:3ffh\n");
				} else {
					tx_win = 0x77f;
					pr_err("tx selb:7ffh SDR50 inject:77fh merge tx_selb:77fh\n");
				}
			}

			phase_str(str_all, tx_win);
			pr_err("BHT MSG:######### tx selb[%xh] 11 bit: %s\n",
			       tx_win, str_all);
			bits_generate_array(bit_arr, tx_win);
			chk_phase_window(bit_arr, &out_phase, &pass_flag);
			best_selb = out_phase;
			selb_bit = BIT(best_selb);

			for (k = 0; k < BH201_TUNING_PHASES; k++) {
				u32 val = res->all_selb_tb[k];

				phase_str(str_all, val);
				pr_err("######### all_selb[%xh] 11 bit: %s\n",
				       val, str_all);
				bits_generate_array(bit_arr, val);
				chk_phase_window(bit_arr, &out_phase,
						 &pass_flag);
				if (val & selb_bit)
					all_sela |= BIT(k);
				*out_pass = pass_flag;
			}

			phase_str(str_all, all_sela);
			pr_err("BHT MSG:######### all_sela[%xh] 11 bit: %s\n",
			       all_sela, str_all);
			bits_generate_array(bit_arr, all_sela);
			chk_phase_window(bit_arr, &out_phase, &pass_flag);
			best_sela = out_phase;
		}
	}

	{
		int ret;
		u8 best_phase_2 = 0, pass_flag_2 = 0;

		gg_fix_output_tuning_phase(host, best_sela, best_selb);
		if (is_bus_mode_sdr104(host))
			ret = sdhci_bht_sdr104_execute_tuning(host, 0x13);
		else
			ret = sdhci_bht_sdr50_execute_tuning(host, 0x13);
		if (ret == -ETIMEDOUT) {
			pr_err("Error when output_tuning, sd_tuning fail\n");
			ret_ok = false;
			goto exit_fn;
		}
		if (host->ops->reset)
			host->ops->reset(host,
					 SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		sw_calc_tuning_result(host, &sw_tx_selb, &sw_all_selb,
				      &sw_raw_tx_selb);
		if (ret != 0) {
			pr_err("Error when output_tuning, sd_tuning fail\n");
			ret_ok = false;
			goto exit_fn;
		}

		phase_str(str_all, sw_all_selb);
		pr_err("######### all_selb[%xh] 11 bit: %s\n",
		       sw_all_selb, str_all);
		bits_generate_array(bit_arr, sw_all_selb);
		chk_phase_window(bit_arr, &best_phase_2, &pass_flag_2);
		*out_pass = pass_flag_2;
		ggc->tuning_done = 1;
		ret_ok = true;
		goto exit_fn;
	}

first_cmd19_timeout:
	{
		int next_idx = 0;
		int cur_idx = ggc->dll_voltage_idx;

		res = ggc_select_mode(host);
		res->dll_voltage_unlock_cnt[cur_idx]++;
		ggc->dll_voltage_scan_map[cur_idx] = 1;
		if (get_next_dll_voltage(cur_idx, &next_idx,
					 res->dll_voltage_unlock_cnt,
					 ggc->dll_voltage_scan_map))
			ggc->dll_voltage_idx = next_idx;
		else
			ggc->dll_voltage_idx =
				(ggc->dll_voltage_idx + 1) % BH201_DLL_VOLT_CNT;

		pr_err("BHT ERR:first cmd19 timeout\n");
		ggc->dll_unlock_reinit_flg = 1;
		_ggc_reset_tuning_result_for_dll(host);
		ret_ok = false;
		goto exit_fn;
	}

pass_win_too_small:
	pr_err("BHT ERR:pass windows too small after result calculate, reinit\n");
	ret_ok = ggc_bump_ds(ggc);
	goto exit_fn;

cmd7_timeout_fail:
	pr_err("BHT ERR:cmd7 timeout fail,reinit\n");
	ggc->cmd7_timeout_reinit_flg = 1;
	_ggc_update_cur_setting_for_sw_selb_tuning(
		host, ggc->ggc_cmd_tx_selb_failed_range);
	_ggc_hw_inject_may_recursive(host, 4, false);
	if (get_bit_number(ggc->ggc_cmd_tx_selb_failed_range) <= 6) {
		pr_err("BHT ERR:pass windows too small after cmd7 timeout inject\n");
		pr_err("BHT ERR:do driver strength reinit instead cmd7 timeout reinit\n");
		ggc->cmd7_timeout_reinit_flg = 0;
		ggc_bump_ds(ggc);
	}
	ret_ok = false;

exit_fn:
	pr_err("BHT MSG:exit:%s  %d\n", __func__, ret_ok);
	return ret_ok;
}

void ggc_tuning_result_reset(struct sdhci_host *host)
{
	struct ggc_platform_t *ggc = bh201_ggc(host);

	pr_err("BHT MSG:%s: will clear all tuning results\n", __func__);

	ggc_reset_selx_failed_tb(host);
	ggc->ggc_cmd_tx_selb_failed_range = BH201_FULL_MASK;
	ggc->tuning_done = 0;
	memset(ggc->sela_tuned, 0, sizeof(ggc->sela_tuned));
	ggc->sdr50.retry_cnt = 2;
	ggc->sdr104.retry_cnt = 3;
	ggc->cur_bus_mode = NULL;
	ggc->dll_unlock_reinit_flg = 0;
	ggc->driver_strength_reinit_flg = 0;
	ggc->cmd7_timeout_reinit_flg = 0;
	ggc->cur_sela = 0;
	ggc->sdr50_notuning_sela_inject_flag = 1;
	ggc->sdr50_notuning_crc_error_flag = 0;
	ggc->sdr50_notuning_sela_rx_inject = 0x47f;
}

void ggc_chip_init(void)
{
	if (!g_ggc_chip_inited) {
		u8 buf[512] = { 0 };

		memcpy(buf, gg_sw_def, sizeof(gg_sw_def));
		get_default_setting(buf);
		memcpy(g_gg_reg_cur, buf, sizeof(g_gg_reg_cur));
		g_ggc_chip_inited = true;
	}
}

int sdhci_bht_execute_tuning(struct sdhci_host *host, u32 opcode)
{
	struct sdhci_msm_host *msm_host = bh201_msm_host(host);
	struct ggc_platform_t *ggc = &msm_host->ggc;
	u8 dummy = 0;
	int ret;

	if (strcmp(host->hw_name, BH201_HOST_NAME) != 0)
		return sdhci_msm_execute_tuning(host, opcode);

	pr_err("BHT MSG:enter bht tuning\n");
	if (host->clock <= 99999999U) {
		pr_err("BHT MSG:%d less 100Mhz,no tuning\n", host->clock);
		return 0;
	}

	if (msm_host->tuning_in_progress) {
		pr_err("BHT MSG:tuning_in_progress\n");
		return 0;
	}

	msm_host->tuning_in_progress = true;
	if (ggc->tuning_done) {
		pr_err("BHT MSG:GGC tuning is done, just do vendor host tuning\n");
		if (is_bus_mode_sdr104(host))
			ret = sdhci_bht_sdr104_execute_tuning(host, 0x13);
		else
			ret = sdhci_bht_sdr50_execute_tuning(host, 0x13);
		msm_host->tuning_in_progress = false;
		return ret;
	}

	ret = _ggc_output_tuning(host, &dummy);
	msm_host->tuning_in_progress = false;
	return ret ? 0 : 1;
}

void sdhci_bht_set_timeout(struct sdhci_host *host, struct mmc_command *cmd)
{
	(void)cmd;
	sdhci_writeb(host, 0x0e, SDHCI_TIMEOUT_CONTROL);
}

static void bht_update_cfg(struct mmc_host *mmc, struct mmc_card *card,
			   const u8 *cfg_data, int len)
{
	struct mmc_command cmd = { 0 };
	struct mmc_request mrq = { 0 };
	struct mmc_data data = { 0 };
	struct scatterlist sg;
	u8 *buf;
	int err;

	mmc_sd_get_csd(mmc, card);
	mmc_set_bus_width(mmc, MMC_BUS_WIDTH_4);
	mmc_sd_get_csd(mmc, card);

	{
		struct sdhci_host *host = mmc_priv(mmc);

		if (host->ops->reset)
			host->ops->reset(host,
					 SDHCI_RESET_CMD | SDHCI_RESET_DATA);
	}

	mmc_sd_get_csd(mmc, card);

	cmd.opcode = MMC_SELECT_CARD;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_NONE;
	err = mmc_wait_for_cmd(mmc, &cmd, 3);
	if (err) {
		pr_err("---- CMD7 FAILE0 ----\n");
		pr_err("--send cmd7 error--\n");
	}

	buf = kzalloc(SZ_4K, GFP_KERNEL);
	if (!buf)
		return;
	memcpy(buf, cfg_data, len);
	sg_init_one(&sg, buf, 512);

	memset(&cmd, 0, sizeof(cmd));
	cmd.opcode = MMC_WRITE_BLOCK;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;

	data.timeout_ns = 1000000000U;
	data.blksz = 512;
	data.blocks = 1;
	data.flags = MMC_DATA_WRITE;
	data.sg = &sg;
	data.sg_len = 1;

	mrq.cmd = &cmd;
	mrq.data = &data;
	mrq.stop = NULL;

	mmc_wait_for_req(mmc, &mrq);
	kfree(buf);

	memset(&cmd, 0, sizeof(cmd));
	cmd.opcode = MMC_SELECT_CARD;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_NONE;
	err = mmc_wait_for_cmd(mmc, &cmd, 3);
	if (err) {
		pr_err("---- CMD7 FAILE0 ----\n");
		pr_err("--send cmd7 error--\n");
	}

	mmc_set_bus_width(mmc, MMC_BUS_WIDTH_1);
}

void bht_load(struct mmc_host *mmc, struct mmc_card *card)
{
	struct sdhci_host *host = mmc_priv(mmc);
	struct ggc_platform_t *ggc = bh201_ggc(host);
	u32 def_cfg[16];
	u8 hw_buf[512] = { 0 };
	struct mmc_command cmd = { 0 };
	int err;

	if (strcmp(host->hw_name, BH201_HOST_NAME) != 0)
		return;

	memcpy(def_cfg, gg_sw_def, sizeof(def_cfg));
	pr_info("%s: Load BHT patch RC8.3.1-DS=3a\n", mmc_hostname(mmc));

	if (mmc->bht_degrade_retry)
		_ggc_reset_tuning_result_for_dll(host);

	if (ggc->dll_unlock_reinit_flg) {
		int idx = ggc->dll_voltage_idx;

		pr_info("update dll voltage cfg for dll unlock reinit flg: idx=%d\n",
			idx);
		ggc_tuning_result_reset(host);
		def_cfg[8] = s_dll_voltage_cfg[idx][0];
		def_cfg[9] = s_dll_voltage_cfg[idx][1];
	}

	if (ggc->driver_strength_reinit_flg) {
		u8 ds = ggc->driver_strength_reinit_flg;

		pr_info("%s: driver strength should be init to %d\n",
			mmc_hostname(mmc), ds);
		ggc_tuning_result_reset(host);
		if (ds <= 7) {
			def_cfg[15] = (def_cfg[15] & 0x0f0fffffU) |
				      ((u32)ds << 20) | ((u32)ds << 28);
		}
	}

	cmd.opcode = MMC_SELECT_CARD;
	cmd.arg = 0;
	cmd.flags = MMC_RSP_NONE;
	err = mmc_wait_for_cmd(mmc, &cmd, 3);
	if (err)
		pr_err("---- CMD7 FAILE0 ----\n");

	if (ggc->cmd7_timeout_reinit_flg) {
		int i;

		pr_info("%s: write previous inject results to bh201 for cmd7 timeout flag is set\n",
			mmc_hostname(mmc));
		get_gg_reg_cur_val(hw_buf);
		pr_info("%s: dump config data before write to bh201\n",
			__func__);
		for (i = 0; i < 128; i++) {
			u32 word;

			memcpy(&word, hw_buf + i * 4, sizeof(word));
			pr_info("    ggc_reg32[%03d]=0x%08x\n", i, word);
		}
		bht_update_cfg(mmc, card, hw_buf, sizeof(hw_buf));
		return;
	}

	if (ggc->tuning_done) {
		pr_info("%s: skip load default configuration for tuning done\n",
			mmc_hostname(mmc));
		return;
	}

	pr_info("gg_sw_def[8] = 0x%08x, gg_sw_def[9]=0x%08x, gg_sw_def[15]=%08x\n",
		def_cfg[8], def_cfg[9], def_cfg[15]);

	memcpy(hw_buf, gg_sw_def, sizeof(gg_sw_def));
	/* Apply stock HW-inject magic words before default table */
	{
		u32 w1 = 0x07364032;
		u32 w11 = 0x57336200;
		u32 w12 = 0x00725777;

		memcpy(hw_buf + 4, &w1, sizeof(w1));
		memcpy(hw_buf + 44, &w11, sizeof(w11));
		memcpy(hw_buf + 48, &w12, sizeof(w12));
	}
	bht_update_cfg(mmc, card, hw_buf, sizeof(def_cfg));
	bht_update_cfg(mmc, card, (const u8 *)def_cfg, sizeof(def_cfg));
	set_gg_reg_cur_val(def_cfg);
}

void bht_card_removed(struct mmc_host *mmc)
{
	struct sdhci_host *host = mmc_priv(mmc);

	if (strcmp(host->hw_name, BH201_HOST_NAME) != 0)
		return;

	pr_err("### Bayhub debug: detect card removed ###\n");
	mmc->bht_degrade_to_sd20 = 0;
	mmc->bht_card_removed = 1;
	mmc->bht_degrade_retry = 0;
	mmc->bht_degrade_cnt = 0;
	ggc_tuning_result_reset(host);
}
