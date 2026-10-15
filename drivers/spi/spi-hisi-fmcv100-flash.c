// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
/*
 * HiSilicon FMCv100 serial flash controller driver
 *
 * The FMCv100 flash controller of the HiSilicon Hi3519DV500 talks to
 * one flash die at a time in one of three mutually exclusive modes:
 * SPI NOR, SPI NAND or raw NAND.  This driver drives the serial
 * (SPI NOR and SPI NAND) modes as a spi-mem controller: the spi-nor
 * core claims "jedec,spi-nor" children and the spinand core claims
 * "spi-nand" children, and both stacks run through the same register
 * interface.
 *
 * A regular command is assembled from the FMC_CMD, FMC_ADDRL,
 * FMC_ADDRH, FMC_OP_CFG, FMC_DATA_NUM and FMC_OP registers; FMC_OP
 * carries the enable bit of every phase of the sequence (command,
 * address, dummy, data in/out) and starts it.  Data goes through
 * the beginning of the memory window.  Addresses are written as a
 * bit plane combination in the SPI NAND mode: column addresses
 * occupy FMC_ADDRL bits 15:0 while row addresses (page numbers)
 * start at bit 16 and spill into FMC_ADDRH; the SPI NOR mode takes
 * the linear flash address in FMC_ADDRL instead.
 *
 * SPI NOR data transfers with an address use the controller's
 * built-in DMA engine (FMC_DMA_LEN, FMC_DMA_SADDR_D0, FMC_OP_CTRL)
 * because the register path can only move one internal buffer
 * worth of data.  Command-only and small register operations stay
 * on the FMC_OP path.  The controller clock is the bus clock, so
 * it is rounded down to twice the maximum frequency requested by
 * the operation.  The hardware BCH ECC engine is left unused: with
 * FMC_CFG[ecc_type] zero the controller passes data through as-is,
 * and the on-die ECC of the NAND die does the error correction, as
 * in every other spinand setup.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spi/spi.h>
#include <linux/spi/spi-mem.h>

#define FMC_CFG					0x00
#define  FMC_CFG_FLASH_TYPE_SPI_NOR		0
#define  FMC_CFG_FLASH_TYPE_SPI_NAND		1
#define  FMC_CFG_FLASH_TYPE_MASK		GENMASK(2, 1)
#define  FMC_CFG_ECC_TYPE_MASK			GENMASK(7, 5)
#define  FMC_CFG_SPI_NOR_ADDR_MODE		BIT(10)
#define  FMC_CFG_OP_MODE_NORMAL			1
#define  FMC_CFG_OP_MODE_MASK			BIT(0)

#define FMC_GLOBAL_CFG				0x04
#define  FMC_GLOBAL_CFG_WP			BIT(6)
#define  FMC_GLOBAL_CFG_DTR			BIT(11)

#define FMC_SPI_TIMING_CFG			0x08
#define  FMC_SPI_TIMING_CFG_TCSH(x)		(((x) & 0xf) << 8)
#define  FMC_SPI_TIMING_CFG_TCSS(x)		(((x) & 0xf) << 4)
#define  FMC_SPI_TIMING_CFG_TSHSL(x)		((x) & 0xf)
#define FMC_SPI_TIMING_CFG_DEFAULT		(FMC_SPI_TIMING_CFG_TCSH(6) | \
						 FMC_SPI_TIMING_CFG_TCSS(6) | \
						 FMC_SPI_TIMING_CFG_TSHSL(0xf))

#define FMC_INT					0x18
#define  FMC_INT_OP_DONE			BIT(0)

#define FMC_INT_EN				0x1c
#define  FMC_INT_EN_OP_DONE			BIT(0)

#define FMC_INT_CLR				0x20
#define  FMC_INT_CLR_ALL			0xff

#define FMC_CMD					0x24
#define  FMC_CMD_CMD1(x)			((x) & 0xff)

#define FMC_ADDRH				0x28
#define FMC_ADDRL				0x2c

#define FMC_OP_CFG				0x30
#define  FMC_OP_CFG_OEN				BIT(13)
#define  FMC_OP_CFG_CS(x)			(((x) & 0x3) << 11)
#define  FMC_OP_CFG_IF_TYPE(x)			(((x) & 0x7) << 7)
#define  FMC_OP_CFG_ADDR_NUM(x)			(((x) & 0x7) << 4)
#define  FMC_OP_CFG_DUMMY(x)			((x) & 0xf)

#define FMC_DATA_NUM				0x38
#define  FMC_DATA_NUM_MAX			4096

#define FMC_OP					0x3c
#define  FMC_OP_DUMMY_EN			BIT(8)
#define  FMC_OP_CMD1_EN				BIT(7)
#define  FMC_OP_ADDR_EN				BIT(6)
#define  FMC_OP_WRITE_DATA_EN			BIT(5)
#define  FMC_OP_READ_DATA_EN			BIT(2)
#define  FMC_OP_REG_OP_START			BIT(0)

#define FMC_DMA_LEN				0x40
#define  FMC_DMA_LEN_MASK			GENMASK(27, 0)

#define FMC_DMA_SADDR_D0			0x4c

#define FMC_OP_CTRL				0x68
#define  FMC_OP_CTRL_RD_OPCODE(x)		(((x) & 0xff) << 16)
#define  FMC_OP_CTRL_WR_OPCODE(x)		(((x) & 0xff) << 8)
#define  FMC_OP_CTRL_RW_OP(x)			(((x) & 0x1) << 1)
#define  FMC_OP_CTRL_RW_READ			0
#define  FMC_OP_CTRL_RW_WRITE			1
#define  FMC_OP_CTRL_DMA_OP_READY		BIT(0)

#define FMC_DMA_MAX_LEN				4096

#define FMC_OP_TIMEOUT_US			(1000 * USEC_PER_MSEC)

enum fmcv100_if_type {
	FMCV100_IF_TYPE_STD,
	FMCV100_IF_TYPE_DUAL,
	FMCV100_IF_TYPE_DIO,
	FMCV100_IF_TYPE_QUAD,
	FMCV100_IF_TYPE_QIO,
};

struct fmcv100_flash {
	struct device *dev;
	void __iomem *regbase;
	void __iomem *iobase;
	struct clk *clk;
	unsigned long clk_rate;
	void *dma_buf;
	dma_addr_t dma_addr;
	struct completion done;
	u32 int_status;
	int irq;
	bool nand;
};

static void fmcv100_flash_select_mode(struct fmcv100_flash *host)
{
	u32 reg;

	/*
	 * Keep the controller in the normal (not boot) operation mode
	 * and in the flash type of the populated die, with the ECC type
	 * cleared: a zero ECC type makes the controller carry data
	 * as-is, which is what the on-die ECC of the NAND die requires.
	 */
	reg = readl(host->regbase + FMC_CFG);
	reg &= ~(FMC_CFG_FLASH_TYPE_MASK | FMC_CFG_ECC_TYPE_MASK |
		 FMC_CFG_OP_MODE_MASK);
	reg |= FIELD_PREP(FMC_CFG_FLASH_TYPE_MASK,
			  host->nand ? FMC_CFG_FLASH_TYPE_SPI_NAND
				     : FMC_CFG_FLASH_TYPE_SPI_NOR);
	reg |= FMC_CFG_OP_MODE_NORMAL;
	writel(reg, host->regbase + FMC_CFG);
}

static void fmcv100_flash_set_addr_mode(struct fmcv100_flash *host,
					u32 addr_nbytes)
{
	u32 reg;

	if (host->nand)
		return;

	reg = readl(host->regbase + FMC_CFG);
	if (addr_nbytes == 4)
		reg |= FMC_CFG_SPI_NOR_ADDR_MODE;
	else
		reg &= ~FMC_CFG_SPI_NOR_ADDR_MODE;
	writel(reg, host->regbase + FMC_CFG);
}

static bool fmcv100_flash_supports_op(struct spi_mem *mem,
				      const struct spi_mem_op *op)
{
	if (op->cmd.nbytes != 1 || op->cmd.buswidth != 1)
		return false;

	/* SPI NOR addresses are up to four bytes, SPI NAND ones to three. */
	if (op->addr.nbytes > 4)
		return false;

	if (op->addr.buswidth > 4)
		return false;

	/*
	 * Extended I/O protocols send the address lines with the same
	 * width as the data lines.
	 */
	if (op->addr.buswidth > 1 && op->addr.buswidth != op->data.buswidth)
		return false;

	if (op->dummy.nbytes > 15)
		return false;

	if (op->data.nbytes > FMC_DATA_NUM_MAX)
		return false;

	if (op->data.buswidth > 4)
		return false;

	return true;
}

static int fmcv100_flash_adjust_op_size(struct spi_mem *mem,
					struct spi_mem_op *op)
{
	op->data.nbytes = min_t(u32, op->data.nbytes, FMC_DATA_NUM_MAX);

	return 0;
}

static int fmcv100_flash_get_if_type(const struct spi_mem_op *op)
{
	if (op->data.buswidth == 4)
		return op->addr.buswidth == 4 ?
			FMCV100_IF_TYPE_QIO : FMCV100_IF_TYPE_QUAD;

	if (op->data.buswidth == 2)
		return op->addr.buswidth == 2 ?
			FMCV100_IF_TYPE_DIO : FMCV100_IF_TYPE_DUAL;

	return FMCV100_IF_TYPE_STD;
}

static int fmcv100_flash_set_clk(struct fmcv100_flash *host, u32 max_freq)
{
	unsigned long rate;
	int ret;

	if (!max_freq)
		return 0;

	rate = clk_round_rate(host->clk, max_freq * 2);
	if (!rate)
		return -EINVAL;

	if (rate == host->clk_rate)
		return 0;

	ret = clk_set_rate(host->clk, rate);
	if (ret)
		return ret;

	host->clk_rate = clk_get_rate(host->clk);

	return 0;
}

static irqreturn_t fmcv100_flash_irq(int irq, void *dev_id)
{
	struct fmcv100_flash *host = dev_id;
	u32 status = readl(host->regbase + FMC_INT);

	if (!status)
		return IRQ_NONE;

	writel(status, host->regbase + FMC_INT_CLR);
	host->int_status = status;
	complete(&host->done);

	return IRQ_HANDLED;
}

static int fmcv100_flash_wait_op(struct fmcv100_flash *host)
{
	unsigned long timeout =
		msecs_to_jiffies(FMC_OP_TIMEOUT_US / USEC_PER_MSEC);

	if (!wait_for_completion_timeout(&host->done, timeout))
		return -ETIMEDOUT;

	if (!(host->int_status & FMC_INT_OP_DONE))
		return -EIO;

	return 0;
}

static int fmcv100_flash_dma_xfer(struct fmcv100_flash *host,
				  const struct spi_mem_op *op, u32 cs,
				  u32 addr, size_t len, const void *out,
				  void *in)
{
	bool write = op->data.dir == SPI_MEM_DATA_OUT;
	u32 op_cfg, ctrl;
	int ret;

	if (write)
		memcpy(host->dma_buf, out, len);

	writel(FMC_INT_CLR_ALL, host->regbase + FMC_INT_CLR);
	writel(addr, host->regbase + FMC_ADDRL);
	writel(lower_32_bits(host->dma_addr),
	       host->regbase + FMC_DMA_SADDR_D0);
	writel(len & FMC_DMA_LEN_MASK, host->regbase + FMC_DMA_LEN);

	op_cfg = FMC_OP_CFG_OEN |
		 FMC_OP_CFG_CS(cs) |
		 FMC_OP_CFG_IF_TYPE(fmcv100_flash_get_if_type(op)) |
		 FMC_OP_CFG_DUMMY(op->dummy.nbytes);
	writel(op_cfg, host->regbase + FMC_OP_CFG);

	if (write)
		ctrl = FMC_OP_CTRL_WR_OPCODE(op->cmd.opcode) |
		       FMC_OP_CTRL_RW_OP(FMC_OP_CTRL_RW_WRITE);
	else
		ctrl = FMC_OP_CTRL_RD_OPCODE(op->cmd.opcode) |
		       FMC_OP_CTRL_RW_OP(FMC_OP_CTRL_RW_READ);
	ctrl |= FMC_OP_CTRL_DMA_OP_READY;

	reinit_completion(&host->done);
	host->int_status = 0;
	writel(ctrl, host->regbase + FMC_OP_CTRL);

	ret = fmcv100_flash_wait_op(host);
	if (ret) {
		writel(FMC_INT_CLR_ALL, host->regbase + FMC_INT_CLR);
		return ret;
	}

	if (!write)
		memcpy(in, host->dma_buf, len);

	return 0;
}

static int fmcv100_flash_exec_op(struct spi_mem *mem,
				 const struct spi_mem_op *op)
{
	struct fmcv100_flash *host = spi_controller_get_devdata(mem->spi->controller);
	u32 op_cfg, op_val = 0;
	u32 cs = spi_get_chipselect(mem->spi, 0);
	u32 addr_num = op->addr.nbytes;
	int ret;

	ret = fmcv100_flash_set_clk(host, op->max_freq);
	if (ret)
		return ret;

	fmcv100_flash_select_mode(host);
	fmcv100_flash_set_addr_mode(host, addr_num);

	if (!host->nand && (addr_num == 3 || addr_num == 4) &&
	    op->data.nbytes) {
		size_t done = 0;

		while (done < op->data.nbytes) {
			size_t len = min_t(size_t, op->data.nbytes - done,
					   FMC_DMA_MAX_LEN);
			const void *out = NULL;
			void *in = NULL;

			if (op->data.dir == SPI_MEM_DATA_IN)
				in = op->data.buf.in + done;
			else
				out = op->data.buf.out + done;

			ret = fmcv100_flash_dma_xfer(host, op, cs,
						     op->addr.val + done,
						     len, out, in);
			if (ret)
				return ret;

			done += len;
		}

		return 0;
	}

	writel(FMC_INT_CLR_ALL, host->regbase + FMC_INT_CLR);
	writel(FMC_CMD_CMD1(op->cmd.opcode), host->regbase + FMC_CMD);

	if (addr_num) {
		if (host->nand) {
			/*
			 * Column addresses (one or two bytes) occupy the
			 * low half of FMC_ADDRL.  Row addresses (three
			 * bytes, page numbers) start at bit 16: the low
			 * half of FMC_ADDRL carries the low half of the
			 * page number and the rest goes into FMC_ADDRH.
			 */
			if (addr_num <= 2)
				writel(op->addr.val, host->regbase + FMC_ADDRL);
			else
				writel((u32)(op->addr.val & 0xffff) << 16,
				       host->regbase + FMC_ADDRL);

			writel(op->addr.val >> 16, host->regbase + FMC_ADDRH);
		} else {
			writel(op->addr.val, host->regbase + FMC_ADDRL);
		}

		op_val |= FMC_OP_ADDR_EN;
	}

	op_cfg = FMC_OP_CFG_OEN |
		 FMC_OP_CFG_CS(cs) |
		 FMC_OP_CFG_IF_TYPE(fmcv100_flash_get_if_type(op)) |
		 FMC_OP_CFG_ADDR_NUM(addr_num) |
		 FMC_OP_CFG_DUMMY(op->dummy.nbytes);
	writel(op_cfg, host->regbase + FMC_OP_CFG);

	if (op->data.nbytes) {
		writel(op->data.nbytes, host->regbase + FMC_DATA_NUM);

		if (op->data.dir == SPI_MEM_DATA_OUT) {
			memcpy_toio(host->iobase, op->data.buf.out,
				    op->data.nbytes);
			op_val |= FMC_OP_WRITE_DATA_EN;
		} else {
			op_val |= FMC_OP_READ_DATA_EN;
		}
	}

	if (op->dummy.nbytes)
		op_val |= FMC_OP_DUMMY_EN;

	op_val |= FMC_OP_CMD1_EN | FMC_OP_REG_OP_START;

	reinit_completion(&host->done);
	host->int_status = 0;
	writel(op_val, host->regbase + FMC_OP);

	ret = fmcv100_flash_wait_op(host);
	if (ret) {
		writel(FMC_INT_CLR_ALL, host->regbase + FMC_INT_CLR);
		return ret;
	}

	if (op->data.nbytes && op->data.dir == SPI_MEM_DATA_IN)
		memcpy_fromio(op->data.buf.in, host->iobase,
			      op->data.nbytes);

	return 0;
}

static const struct spi_controller_mem_ops fmcv100_flash_mem_ops = {
	.supports_op = fmcv100_flash_supports_op,
	.adjust_op_size = fmcv100_flash_adjust_op_size,
	.exec_op = fmcv100_flash_exec_op,
};

static void fmcv100_flash_hw_init(struct fmcv100_flash *host)
{
	u32 reg;

	fmcv100_flash_select_mode(host);

	/* Stay in single transfer rate mode and drop write protection. */
	reg = readl(host->regbase + FMC_GLOBAL_CFG);
	reg &= ~(FMC_GLOBAL_CFG_DTR | FMC_GLOBAL_CFG_WP);
	writel(reg, host->regbase + FMC_GLOBAL_CFG);

	writel(FMC_SPI_TIMING_CFG_DEFAULT,
	       host->regbase + FMC_SPI_TIMING_CFG);

	writel(FMC_INT_CLR_ALL, host->regbase + FMC_INT_CLR);
	writel(FMC_INT_EN_OP_DONE, host->regbase + FMC_INT_EN);
}

static int fmcv100_flash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct fmcv100_flash *host;
	int ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*host));
	if (!ctlr)
		return -ENOMEM;

	host = spi_controller_get_devdata(ctlr);
	host->dev = dev;

	host->regbase = devm_platform_ioremap_resource_byname(pdev, "control");
	if (IS_ERR(host->regbase))
		return PTR_ERR(host->regbase);

	host->iobase = devm_platform_ioremap_resource_byname(pdev, "memory");
	if (IS_ERR(host->iobase))
		return PTR_ERR(host->iobase);

	host->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(host->clk))
		return dev_err_probe(dev, PTR_ERR(host->clk),
				     "failed to get and enable clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	host->dma_buf = dmam_alloc_coherent(dev, FMC_DMA_MAX_LEN,
					    &host->dma_addr, GFP_KERNEL);
	if (!host->dma_buf)
		return -ENOMEM;

	host->irq = platform_get_irq(pdev, 0);
	if (host->irq < 0)
		return host->irq;

	init_completion(&host->done);

	platform_set_drvdata(pdev, host);

	ret = devm_request_irq(dev, host->irq, fmcv100_flash_irq, 0,
			       dev_name(dev), host);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	/*
	 * The controller drives the single die wired in one of its serial
	 * modes; pick the flash type from the compatible of the child
	 * node before the SPI core claims the child.
	 */
	for_each_available_child_of_node_scoped(dev->of_node, child)
		if (of_device_is_compatible(child, "spi-nand")) {
			host->nand = true;
			break;
		}

	host->clk_rate = clk_get_rate(host->clk);

	fmcv100_flash_hw_init(host);

	ctlr->mode_bits = SPI_RX_DUAL | SPI_RX_QUAD |
			  SPI_TX_DUAL | SPI_TX_QUAD;
	ctlr->bus_num = -1;
	ctlr->num_chipselect = 2;
	ctlr->mem_ops = &fmcv100_flash_mem_ops;

	ret = devm_spi_register_controller(dev, ctlr);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register controller\n");

	return 0;
}

static int fmcv100_flash_suspend(struct device *dev)
{
	struct fmcv100_flash *host = dev_get_drvdata(dev);

	clk_disable_unprepare(host->clk);

	return 0;
}

static int fmcv100_flash_resume(struct device *dev)
{
	struct fmcv100_flash *host = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(host->clk);
	if (ret)
		return ret;

	fmcv100_flash_hw_init(host);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fmcv100_flash_pm_ops,
				fmcv100_flash_suspend, fmcv100_flash_resume);

static const struct of_device_id fmcv100_flash_match[] = {
	{ .compatible = "hisilicon,fmcv100-spi-flash" },
	{}
};
MODULE_DEVICE_TABLE(of, fmcv100_flash_match);

static struct platform_driver fmcv100_flash_driver = {
	.probe = fmcv100_flash_probe,
	.driver = {
		.name = "fmcv100-spi-flash",
		.of_match_table = fmcv100_flash_match,
		.pm = pm_ptr(&fmcv100_flash_pm_ops),
	},
};
module_platform_driver(fmcv100_flash_driver);

MODULE_DESCRIPTION("HiSilicon FMCv100 serial flash controller driver");
MODULE_AUTHOR("Jun Yan <jerrysteve1101@gmail.com>");
MODULE_LICENSE("GPL");
