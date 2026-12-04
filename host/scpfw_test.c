// SPDX-License-Identifier: GPL-2.0-only
/*
 * Test loader for a free MT6785 SCP firmware.
 *
 * Takes the SCP while the mtk_scp remoteproc is detached (core in reset),
 * copies a raw firmware image to SRAM 0x800 with a two-word boot vector at
 * SRAM 0, releases the core reset and talks to the firmware through the IPI
 * share objects of mtk_scp (IPI id 0x40).
 *
 * debugfs scpfw/:
 *   image   write the raw image (binary, replaces the previous one)
 *   ctl     "boot" or "halt"
 *   cmd     write hex words (command, arguments; the sequence number is
 *           inserted), read the last reply
 *   status  loader state, firmware status block, HELLO message
 *   samples last periodic samples
 */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>

#include "mtk_common.h"
#include "../fw/proto.h"

#define SCPFW_MAX_IMAGE		0x8000
#define SCPFW_SAMPLES		32
#define SCPFW_MSG_WORDS		SCPFW_PAYLOAD_WORDS

struct scpfw_msg {
	u32 len;
	u32 w[SCPFW_MSG_WORDS];
};

static struct {
	struct platform_device *pdev;
	struct mtk_scp *scp;
	struct dentry *dir;
	struct mutex lock;		/* image, boot state, commands */
	u8 *image;
	size_t image_len;
	bool clk_on;
	bool booted;
	u32 seq;

	spinlock_t msg_lock;		/* everything below */
	struct completion hello_done;
	struct completion reply_done;
	struct scpfw_msg hello;
	struct scpfw_msg reply;
	struct scpfw_msg fault;
	struct scpfw_msg samples[SCPFW_SAMPLES];
	unsigned int sample_count;
	unsigned int msg_count;
	ktime_t hello_time;
	ktime_t sample_time[SCPFW_SAMPLES];
} fw;

static void __iomem *cfg(u32 off)
{
	return fw.scp->cluster->reg_base + off;
}

static void scpfw_ipi(void *data, unsigned int len, void *priv)
{
	struct scpfw_msg m = { .len = min_t(u32, len, sizeof(m.w)) };
	unsigned long flags;

	memcpy(m.w, data, m.len);
	if (m.len < 8)
		return;

	spin_lock_irqsave(&fw.msg_lock, flags);
	fw.msg_count++;
	switch (m.w[0]) {
	case SCPFW_MSG_HELLO:
		fw.hello = m;
		fw.hello_time = ktime_get();
		complete(&fw.hello_done);
		break;
	case SCPFW_MSG_REPLY:
		fw.reply = m;
		complete(&fw.reply_done);
		break;
	case SCPFW_MSG_SAMPLE:
		fw.sample_time[fw.sample_count % SCPFW_SAMPLES] = ktime_get();
		fw.samples[fw.sample_count++ % SCPFW_SAMPLES] = m;
		break;
	case SCPFW_MSG_FAULT:
		fw.fault = m;
		break;
	}
	spin_unlock_irqrestore(&fw.msg_lock, flags);

	if (m.w[0] == SCPFW_MSG_FAULT)
		dev_err(fw.scp->dev, "scpfw: fault pc %#x cfsr %#x hfsr %#x bfar %#x\n",
			m.w[2], m.w[3], m.w[4], m.w[5]);
}

static void scpfw_halt(void)
{
	u32 val;

	if (!fw.clk_on)
		return;
	val = readl(cfg(MT8183_SW_RSTN));
	writel(val & ~MT8183_SW_RSTN_BIT, cfg(MT8183_SW_RSTN));
	writel(MT8183_SCP_IPC_INT_BIT | MT8183_SCP_WDT_INT_BIT,
	       cfg(MT8183_SCP_TO_HOST));
	clk_disable_unprepare(fw.scp->clk);
	fw.clk_on = false;
	fw.booted = false;
	dev_info(fw.scp->dev, "scpfw: core in reset\n");
}

static int scpfw_boot(void)
{
	struct mtk_scp *scp = fw.scp;
	void __iomem *sram = scp->sram_base;
	const u32 *img = (const u32 *)fw.image;
	size_t i, words;
	long left;
	int ret;

	if (!fw.image_len || fw.image_len % 4 || fw.image_len > SCPFW_MAX_IMAGE)
		return -EINVAL;
	if (fw.booted)
		return -EBUSY;
	if (scp->running || scp->rproc->state == RPROC_ATTACHED ||
	    scp->rproc->state == RPROC_RUNNING) {
		dev_err(scp->dev, "scpfw: remoteproc still owns the SCP\n");
		return -EBUSY;
	}
	if (scp->recv_buf != sram + SCPFW_RECV_OBJ ||
	    scp->send_buf != sram + SCPFW_SEND_OBJ) {
		dev_err(scp->dev, "scpfw: IPI objects not at %#x/%#x\n",
			SCPFW_RECV_OBJ, SCPFW_SEND_OBJ);
		return -ENODEV;
	}

	ret = clk_prepare_enable(scp->clk);
	if (ret)
		return ret;
	fw.clk_on = true;

	if (readl(cfg(MT8183_SW_RSTN)) & MT8183_SW_RSTN_BIT) {
		dev_err(scp->dev, "scpfw: core not in reset\n");
		ret = -EBUSY;
		goto err;
	}

	words = fw.image_len / 4;
	for (i = 0; i < words; i++)
		writel(img[i], sram + SCPFW_LOAD_ADDR + 4 * i);
	for (i = 0; i < words; i++) {
		u32 v = readl(sram + SCPFW_LOAD_ADDR + 4 * i);

		if (v != img[i]) {
			dev_err(scp->dev, "scpfw: SRAM %#zx reads %#x, wrote %#x\n",
				SCPFW_LOAD_ADDR + 4 * i, v, img[i]);
			ret = -EIO;
			goto err;
		}
	}
	/* boot vector: initial stack pointer and reset handler of the image */
	writel(img[0], sram);
	writel(img[1], sram + 4);
	if (readl(sram) != img[0] || readl(sram + 4) != img[1]) {
		dev_err(scp->dev, "scpfw: boot vector does not read back\n");
		ret = -EIO;
		goto err;
	}
	memset_io(sram + SCPFW_RECV_OBJ, 0, SCPFW_SEND_OBJ - SCPFW_RECV_OBJ);
	memset_io(sram + SCPFW_SEND_OBJ, 0, SCPFW_LOAD_ADDR - SCPFW_SEND_OBJ);
	writel(MT8183_SCP_IPC_INT_BIT | MT8183_SCP_WDT_INT_BIT,
	       cfg(MT8183_SCP_TO_HOST));

	reinit_completion(&fw.hello_done);
	fw.sample_count = 0;
	fw.booted = true;
	writel(readl(cfg(MT8183_SW_RSTN)) | MT8183_SW_RSTN_BIT,
	       cfg(MT8183_SW_RSTN));

	left = wait_for_completion_timeout(&fw.hello_done, msecs_to_jiffies(1000));
	if (!left) {
		dev_err(scp->dev, "scpfw: no HELLO (pc %#x, to_host %#x, status magic %#x)\n",
			readl(cfg(MT6785_SCP_DEBUG_PC)),
			readl(cfg(MT8183_SCP_TO_HOST)),
			readl(sram + SCPFW_STATUS_ADDR));
		return -ETIMEDOUT;
	}
	dev_info(scp->dev, "scpfw: firmware %u running, HELLO received\n",
		 fw.hello.w[1]);
	return 0;

err:
	clk_disable_unprepare(scp->clk);
	fw.clk_on = false;
	return ret;
}

static int scpfw_command(const u32 *w, unsigned int n)
{
	void __iomem *obj = fw.scp->sram_base + SCPFW_SEND_OBJ;
	unsigned int i;
	long left;
	u32 val;
	int ret;

	if (!fw.booted)
		return -ENODEV;

	ret = readl_poll_timeout(cfg(MT8183_HOST_TO_SCP), val,
				 !(val & MT8183_HOST_IPC_INT_BIT), 100, 100000);
	if (ret)
		return ret;

	reinit_completion(&fw.reply_done);
	for (i = 0; i < n; i++)
		writel(w[i], obj + SCPFW_OBJ_PAYLOAD + 4 * i);
	writel(n * 4, obj + 4);
	writel(SCPFW_IPI_ID, obj);
	wmb();
	writel(MT8183_HOST_IPC_INT_BIT, cfg(MT8183_HOST_TO_SCP));

	left = wait_for_completion_timeout(&fw.reply_done, msecs_to_jiffies(2000));
	return left ? 0 : -ETIMEDOUT;
}

static ssize_t image_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *ppos)
{
	ssize_t ret;

	mutex_lock(&fw.lock);
	if (*ppos == 0)
		fw.image_len = 0;
	if (*ppos != fw.image_len || *ppos + count > SCPFW_MAX_IMAGE) {
		ret = -EFBIG;
		goto out;
	}
	if (copy_from_user(fw.image + *ppos, buf, count)) {
		ret = -EFAULT;
		goto out;
	}
	*ppos += count;
	fw.image_len = *ppos;
	ret = count;
out:
	mutex_unlock(&fw.lock);
	return ret;
}

static const struct file_operations image_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = image_write,
};

static ssize_t ctl_write(struct file *file, const char __user *ubuf,
			 size_t count, loff_t *ppos)
{
	char buf[16];
	int ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = 0;

	mutex_lock(&fw.lock);
	if (sysfs_streq(buf, "boot")) {
		ret = scpfw_boot();
	} else if (sysfs_streq(buf, "halt")) {
		scpfw_halt();
		ret = 0;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&fw.lock);

	return ret ? ret : count;
}

static const struct file_operations ctl_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = ctl_write,
};

static ssize_t cmd_write(struct file *file, const char __user *ubuf,
			 size_t count, loff_t *ppos)
{
	u32 w[SCPFW_MSG_WORDS];
	char *buf, *p, *tok;
	unsigned int n = 0;
	int ret;

	buf = memdup_user_nul(ubuf, min_t(size_t, count, 1024));
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	p = buf;
	while ((tok = strsep(&p, " \t\n")) && n < SCPFW_MSG_WORDS) {
		if (!*tok)
			continue;
		ret = kstrtou32(tok, 16, &w[n]);
		if (ret)
			goto out;
		/* word 1 is the sequence number */
		n += n == 0 ? 2 : 1;
	}
	if (!n) {
		ret = -EINVAL;
		goto out;
	}

	mutex_lock(&fw.lock);
	w[1] = ++fw.seq;
	ret = scpfw_command(w, max(n, 2u));
	mutex_unlock(&fw.lock);
out:
	kfree(buf);
	return ret ? ret : count;
}

static void print_msg(struct seq_file *s, const struct scpfw_msg *m)
{
	unsigned int i;

	for (i = 0; i < m->len / 4; i++)
		seq_printf(s, " %08x", m->w[i]);
	seq_putc(s, '\n');
}

static int cmd_show(struct seq_file *s, void *unused)
{
	struct scpfw_msg m;
	unsigned long flags;

	spin_lock_irqsave(&fw.msg_lock, flags);
	m = fw.reply;
	spin_unlock_irqrestore(&fw.msg_lock, flags);
	seq_puts(s, "reply:");
	print_msg(s, &m);
	return 0;
}

static int cmd_open(struct inode *inode, struct file *file)
{
	return single_open(file, cmd_show, NULL);
}

static const struct file_operations cmd_fops = {
	.owner = THIS_MODULE,
	.open = cmd_open,
	.read = seq_read,
	.write = cmd_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int status_show(struct seq_file *s, void *unused)
{
	struct scpfw_status st = { 0 };
	struct scpfw_msg hello, fault;
	unsigned long flags;
	unsigned int count;

	mutex_lock(&fw.lock);
	seq_printf(s, "image %zu bytes, booted %d, rproc state %d\n",
		   fw.image_len, fw.booted, fw.scp->rproc->state);
	if (fw.clk_on) {
		memcpy_fromio(&st, fw.scp->sram_base + SCPFW_STATUS_ADDR, sizeof(st));
		seq_printf(s, "sw_rstn %#x pc %#x to_host %#x to_scp %#x\n",
			   readl(cfg(MT8183_SW_RSTN)),
			   readl(cfg(MT6785_SCP_DEBUG_PC)),
			   readl(cfg(MT8183_SCP_TO_HOST)),
			   readl(cfg(MT8183_HOST_TO_SCP)));
	}
	mutex_unlock(&fw.lock);

	seq_printf(s, "magic %#x version %u heartbeat %u cyccnt %u commands %u messages %u send_timeouts %u\n",
		   st.magic, st.version, st.heartbeat, st.cyccnt, st.commands,
		   st.messages, st.send_timeouts);
	seq_printf(s, "faults %u pc %#x cfsr %#x hfsr %#x bfar %#x\n",
		   st.fault_count, st.fault_pc, st.fault_cfsr, st.fault_hfsr,
		   st.fault_bfar);
	seq_printf(s, "boot regs %*ph\n", (int)sizeof(st.boot_regs), st.boot_regs);

	spin_lock_irqsave(&fw.msg_lock, flags);
	hello = fw.hello;
	fault = fw.fault;
	count = fw.msg_count;
	spin_unlock_irqrestore(&fw.msg_lock, flags);
	seq_printf(s, "messages received %u\nhello:", count);
	print_msg(s, &hello);
	seq_puts(s, "fault:");
	print_msg(s, &fault);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(status);

static int samples_show(struct seq_file *s, void *unused)
{
	unsigned long flags;
	unsigned int i, first, count;
	struct scpfw_msg *m;
	ktime_t *t;

	m = kmalloc_array(SCPFW_SAMPLES, sizeof(*m), GFP_KERNEL);
	t = kmalloc_array(SCPFW_SAMPLES, sizeof(*t), GFP_KERNEL);
	if (!m || !t) {
		kfree(m);
		kfree(t);
		return -ENOMEM;
	}

	spin_lock_irqsave(&fw.msg_lock, flags);
	count = fw.sample_count;
	memcpy(m, fw.samples, SCPFW_SAMPLES * sizeof(*m));
	memcpy(t, fw.sample_time, SCPFW_SAMPLES * sizeof(*t));
	spin_unlock_irqrestore(&fw.msg_lock, flags);

	seq_printf(s, "samples %u\n", count);
	first = count > SCPFW_SAMPLES ? count - SCPFW_SAMPLES : 0;
	for (i = first; i < count; i++) {
		seq_printf(s, "%lld:", ktime_to_us(t[i % SCPFW_SAMPLES]));
		print_msg(s, &m[i % SCPFW_SAMPLES]);
	}
	kfree(m);
	kfree(t);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(samples);

static int __init scpfw_init(void)
{
	struct device_node *np;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-scp");
	if (!np)
		return -ENODEV;
	fw.pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!fw.pdev)
		return -ENODEV;
	fw.scp = platform_get_drvdata(fw.pdev);
	if (!fw.scp) {
		ret = -EPROBE_DEFER;
		goto put;
	}

	fw.image = vzalloc(SCPFW_MAX_IMAGE);
	if (!fw.image) {
		ret = -ENOMEM;
		goto put;
	}
	mutex_init(&fw.lock);
	spin_lock_init(&fw.msg_lock);
	init_completion(&fw.hello_done);
	init_completion(&fw.reply_done);

	ret = scp_ipi_register(fw.scp, SCPFW_IPI_ID, scpfw_ipi, NULL);
	if (ret)
		goto free;

	fw.dir = debugfs_create_dir("scpfw", NULL);
	debugfs_create_file("image", 0200, fw.dir, NULL, &image_fops);
	debugfs_create_file("ctl", 0200, fw.dir, NULL, &ctl_fops);
	debugfs_create_file("cmd", 0600, fw.dir, NULL, &cmd_fops);
	debugfs_create_file("status", 0400, fw.dir, NULL, &status_fops);
	debugfs_create_file("samples", 0400, fw.dir, NULL, &samples_fops);
	return 0;

free:
	vfree(fw.image);
put:
	put_device(&fw.pdev->dev);
	return ret;
}

static void __exit scpfw_exit(void)
{
	debugfs_remove_recursive(fw.dir);
	mutex_lock(&fw.lock);
	scpfw_halt();
	mutex_unlock(&fw.lock);
	scp_ipi_unregister(fw.scp, SCPFW_IPI_ID);
	vfree(fw.image);
	put_device(&fw.pdev->dev);
}

module_init(scpfw_init);
module_exit(scpfw_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Test loader for a free MT6785 SCP firmware");
