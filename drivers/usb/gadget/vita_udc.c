// SPDX-License-Identifier: GPL-2.0+
/*
 * The PlayStation Vita's USB device controller, polled. A port of Linux's vita_udc
 * (LineageOS kernel/sony/vita, drivers/usb/gadget/udc/vita_udc.c), which follows Sony's
 * udcd.skprx, as the boot loader before U-Boot polls it (device/sony/vita bootloader,
 * src/usbdev.c).
 *
 * A Toshiba UDC2 core at +0x200 behind Kermit's bridge (+0x000) and per-endpoint DMA
 * blocks (+0x400 + ep * 0x100). Endpoint 0 moves data through its FIFO, the others only
 * through their DMA blocks; IN endpoints are odd, OUT endpoints even, as udcd numbers
 * them. The PHY, its clock gate and resets are in Pervasive; PHY ready and VBUS in
 * Pervasive2. Every wait is bounded: udcd's 1 ms for a command, 10 ms for the PHY.
 *
 * VBUS is Pervasive2's bit alone, as on the DevKit: the GPIOs the PCH-1000 and PCH-2000
 * add (VBUS on GPIO0 port 5, the PCH-1000's switch on port 24) are not driven here.
 */

#include <cpu_func.h>
#include <dm.h>
#include <log.h>
#include <malloc.h>
#include <time.h>
#include <asm/cache.h>
#include <asm/io.h>
#include <asm/system.h>
#include <asm/unaligned.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/usb/ch9.h>
#include <linux/usb/gadget.h>

#define VITA_UDC_EPS		8
#define EP0_MAXP		64

/* Kermit bridge */
#define BR_DMA_INT		0x004	/* bit n: endpoint n's DMA block has status */
#define BR_INT_MASK		0x010
#define BR_INT_CTRL		0x014
#define BR_INT_STATUS		0x024	/* bits 0-7 mirror UD2INT; write 1 to clear 16-21 */
#define BR_INT_SELECT		0x028
#define BR_UNK_2C		0x02c
#define BR_UNK_30		0x030
#define BR_POWER		0x034	/* 2 on suspend, 4 on resume */
#define BR_STATE		0x038

#define BR_INT_RESET_START	BIT(16)
#define BR_INT_RESET_END	BIT(17)
#define BR_INT_SUSPEND		BIT(18)
#define BR_INT_OTHER		GENMASK(21, 19)
#define BR_STATE_SUSPENDED	BIT(1)
#define BR_STATE_LINK		GENMASK(1, 0)
#define BR_STATE_FIFO_CLEAR	BIT(2)

/* Kermit DMA block of endpoints 1-7 */
#define DMA_BLOCK(n)		(0x400 + (n) * 0x100)
#define DMA_MAXP		0x00
#define DMA_BUSY		0x04
#define DMA_CONTROL		0x08
#define DMA_STATUS		0x0c	/* write 1 to clear */
#define DMA_CONFIG		0x10
#define DMA_DESC		0x18
#define DMA_ACTUAL		0x28

#define DMA_CONTROL_RUN		1
#define DMA_CONTROL_CANCEL	2
#define DMA_ST_DONE		BIT(0)
#define DMA_ST_2		BIT(1)
#define DMA_ST_4		BIT(2)
#define DMA_ST_8		BIT(3)
#define DMA_ST_10		BIT(4)
#define DMA_ST_20		BIT(5)
#define DMA_ST_STOP		BIT(6)
#define DMA_ST_80		BIT(7)
#define DMA_ST_ABORT		BIT(8)
#define DMA_ST_20000		BIT(17)
#define DMA_ST_RESET		BIT(18)

/* DMA descriptor controls built by udcd (0x81006094) */
#define DESC_IN			0x2c
#define DESC_IN_MORE		0x20	/* a zero-length descriptor follows */
#define DESC_OUT		0x0d
#define DESC_END		0xffffffff

/* Toshiba UDC2 core */
#define UD2ADR			0x200
#define UD2TMD			0x208
#define UD2CMD			0x20c
#define UD2BRQ			0x210
#define UD2WVL			0x214
#define UD2WIDX			0x218
#define UD2WLGTH		0x21c
#define UD2INT			0x220
#define UD2INTEPMSK		0x228
#define UD2EPMSZ(n)		(0x230 + (n) * 0x10)
#define UD2EPSTS(n)		(0x234 + (n) * 0x10)
#define UD2EPDSZ(n)		(0x238 + (n) * 0x10)
#define UD2EPFIFO(n)		(0x23c + (n) * 0x10)

#define ADR_DEFAULT		BIT(8)
#define ADR_ADDRESSED		BIT(9)
#define ADR_CONFIGURED		BIT(10)
#define ADR_SPEED		GENMASK(13, 12)
#define ADR_SPEED_HIGH		2

#define CMD_SETUP_FIN		0x1
#define CMD_EP_RESET		0x3
#define CMD_EP_STALL		0x4
#define CMD_EP_INVALID		0x5
#define CMD_EP_DISABLE		0x7
#define CMD_ALL_EP_INVALID	0x9
#define CMD_USB_READY		0xa
#define CMD_SETUP_RECEIVED	0xb
#define CMD_EP_EOP		0xc
#define CMD_EP_FIFO_CLEAR	0xd
#define CMD_EP_TX_0DATA		0xe

#define INT_SETUP		BIT(0)
#define INT_STATUS_NAK		BIT(1)
#define INT_STATUS		BIT(2)
#define INT_RX_ZERO		BIT(3)
#define INT_SOF			BIT(4)
#define INT_EP0			BIT(5)
#define INT_NAK			BIT(7)
#define INT_M_SOF		BIT(12)
/* udcd's mask: NAK, EP, SOF and RX_ZERO off (0x81006a94) */
#define INT_MASK_DEFAULT	0xd800

#define MSZ_DSET		BIT(12)
#define MSZ_TX_0DATA		BIT(15)

#define STS_PKT_DUAL		BIT(15)
#define STS_DIRECT		BIT(14)
#define STS_STATUS		GENMASK(11, 9)
#define STS_STATUS_STALL	(3 << 9)
#define STS_DISABLE		BIT(8)
#define STS_DIR_IN		BIT(7)
#define STS_TYPE_BULK		(2 << 2)
#define STS_TYPE_INT		(3 << 2)

/* Pervasive */
#define MISC_USB_MODE(bus)	(0x84 + (bus) * 4)	/* 1: device */
#define MISC_USB_POWER		0x17c			/* two bits per bus */
#define PERV_USB(bus)		(0x90 + (bus) * 4)	/* reset and gate words */
#define PERV_USB_HOST		BIT(0)
#define PERV_USB_DEVICE		BIT(1)
#define PERV_USB_PHY		BIT(3)
#define PERV2_PHY_READY		0xf30
#define PERV2_PHY_IRQ		0xf34
#define PERV2_VBUS		0xf50
#define PERV2_VBUS_IRQ		0xf54			/* insertion bit 4n, removal 4n+1 */
#define PERV2_F58		0xf58

#define CMD_TIMEOUT_US		1000
#define PHY_TIMEOUT_US		10000
/* The host takes the last IN packet (a reply before a restart) */
#define DRAIN_TIMEOUT_US	200000

struct vita_udc_desc {
	u32 control;
	u32 addr;
	u32 length;
	u32 next;
};

struct vita_udc_req {
	struct usb_request req;
	struct list_head queue;
};

struct vita_udc;

struct vita_udc_ep {
	struct usb_ep ep;
	struct vita_udc *udc;
	struct list_head queue;
	unsigned int num;
	bool in;
	bool enabled;
	bool busy;		/* the head request is in the DMA block */
	bool halted;
	struct vita_udc_desc *desc;	/* two, on a cache line of their own */
	char name[8];
};

enum vita_udc_ep0_state {
	EP0_IDLE,
	EP0_IN_DATA,		/* Control-RD data stage */
	EP0_IN_STATUS,		/* Control-RD data sent, Setup_Fin on the status NAK */
	EP0_OUT_DATA,		/* Control-WR data stage */
	EP0_NODATA,		/* waiting for the gadget's zero-length status request */
	EP0_STATUS,		/* Setup_Fin given, waiting for the status stage */
};

struct vita_udc {
	struct usb_gadget gadget;
	struct usb_gadget_driver *driver;

	void __iomem *regs;
	void __iomem *misc;
	void __iomem *reset;
	void __iomem *gate;
	void __iomem *perv2;
	unsigned int bus;

	struct vita_udc_ep ep[VITA_UDC_EPS];
	struct vita_udc_desc *descs;

	enum vita_udc_ep0_state ep0_state;
	struct usb_ctrlrequest ctrl;
	unsigned int ep0_sent;		/* bytes of the IN request written to the FIFO */
	bool ep0_zlp;			/* a zero-length packet ends the IN data stage */
	u8 ep0_buf[2];
	struct usb_request *ep0_req;	/* GET_STATUS answers */

	u32 int_mask;
	u8 address;
	u8 test_mode;
	bool running;			/* controller started, USB_Ready given */
	bool pullup;
	bool vbus;
	bool failed;			/* the PHY did not come up: no more starts */
	bool selfpowered;
	bool suspended;

	/* The bus's Pervasive words as the probe found them: Linux's vita_udc expects them */
	u32 found_mode, found_reset, found_gate, found_power, found_f58;
};

static inline struct vita_udc_ep *to_vita_ep(struct usb_ep *ep)
{
	return container_of(ep, struct vita_udc_ep, ep);
}

static inline struct vita_udc_req *to_vita_req(struct usb_request *req)
{
	return container_of(req, struct vita_udc_req, req);
}

static inline struct vita_udc *to_vita_udc(struct usb_gadget *gadget)
{
	return container_of(gadget, struct vita_udc, gadget);
}

static inline u32 udc_read(struct vita_udc *udc, u32 reg)
{
	return readl(udc->regs + reg);
}

static inline void udc_write(struct vita_udc *udc, u32 reg, u32 val)
{
	writel(val, udc->regs + reg);
}

static inline u32 dma_read(struct vita_udc_ep *ep, u32 reg)
{
	return readl(ep->udc->regs + DMA_BLOCK(ep->num) + reg);
}

static inline void dma_write(struct vita_udc_ep *ep, u32 reg, u32 val)
{
	writel(val, ep->udc->regs + DMA_BLOCK(ep->num) + reg);
}

static void perv_update(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
	dsb();
}

static void udc_int_ack(struct vita_udc *udc, u32 bits)
{
	udc_write(udc, UD2INT, udc->int_mask | bits);
}

/*
 * A UDC2 command and udcd's wait for it to take effect (0x81005b8c): a command given
 * during a transfer is held until it ends, and a second one for the endpoint would
 * overwrite it.
 */
static void udc_cmd(struct vita_udc *udc, unsigned int ep, unsigned int cmd)
{
	void __iomem *sts = udc->regs + UD2EPSTS(ep);
	u32 val;

	udc_write(udc, UD2CMD, ep << 4 | cmd);

	switch (cmd) {
	case CMD_EP_RESET:
		readl_poll_timeout(sts, val, !(val & GENMASK(11, 8)), CMD_TIMEOUT_US);
		break;
	case CMD_EP_STALL:
		readl_poll_timeout(sts, val, (val & STS_STATUS) == STS_STATUS_STALL,
				   CMD_TIMEOUT_US);
		break;
	case CMD_EP_INVALID:
		readl_poll_timeout(sts, val, (val & STS_STATUS) == STS_STATUS, CMD_TIMEOUT_US);
		break;
	case CMD_EP_DISABLE:
		readl_poll_timeout(sts, val, val & STS_DISABLE, CMD_TIMEOUT_US);
		break;
	case CMD_EP_FIFO_CLEAR:
		readl_poll_timeout(udc->regs + UD2EPDSZ(ep), val,
				   !val && !(udc_read(udc, UD2EPMSZ(ep)) & MSZ_DSET),
				   CMD_TIMEOUT_US);
		break;
	case CMD_EP_TX_0DATA:
		readl_poll_timeout(udc->regs + UD2EPMSZ(ep), val, val & MSZ_TX_0DATA,
				   CMD_TIMEOUT_US);
		break;
	default:
		break;
	}
}

/* PHY and controller power, after SceUsbServ and udcd */

static bool vita_udc_vbus_present(struct vita_udc *udc)
{
	return readl(udc->perv2 + PERV2_VBUS) & BIT(udc->bus);
}

static int vita_udc_wait_phy(struct vita_udc *udc, unsigned int timeout_us)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(udc->perv2 + PERV2_PHY_READY, val, val & BIT(udc->bus),
				 timeout_us);
	writel(BIT(udc->bus), udc->perv2 + PERV2_PHY_IRQ);
	if (ret)
		log_err("USB PHY %u did not become ready\n", udc->bus);
	return ret;
}

/* Device mode, as SceUsbServ selects it (usbserv.skprx 0x81000d48) */
static int vita_udc_select_device_mode(struct vita_udc *udc)
{
	void __iomem *reset = udc->reset + PERV_USB(udc->bus);
	void __iomem *gate = udc->gate + PERV_USB(udc->bus);
	u32 all = PERV_USB_HOST | PERV_USB_DEVICE | PERV_USB_PHY;
	u32 device = PERV_USB_DEVICE | PERV_USB_PHY;

	perv_update(reset, 0, all);
	perv_update(gate, all, 0);
	writel(1, udc->misc + MISC_USB_MODE(udc->bus));
	dsb();
	perv_update(gate, 0, device);
	perv_update(reset, device, 0);
	return vita_udc_wait_phy(udc, PHY_TIMEOUT_US);
}

/* ScePervasiveForDriver_4F64DEF6: all in reset and unclocked, the PHY out of reset, power 2 */
static void vita_udc_quiesce(struct vita_udc *udc)
{
	void __iomem *reset = udc->reset + PERV_USB(udc->bus);
	void __iomem *gate = udc->gate + PERV_USB(udc->bus);
	u32 all = PERV_USB_HOST | PERV_USB_DEVICE | PERV_USB_PHY;

	perv_update(reset, 0, all);
	perv_update(gate, all, 0);
	writel(1, udc->misc + MISC_USB_MODE(udc->bus));
	dsb();
	perv_update(reset, PERV_USB_PHY, 0);
	perv_update(udc->misc + MISC_USB_POWER, 3 << (udc->bus * 2), 2 << (udc->bus * 2));
}

static void vita_udc_ep_reset_state(struct vita_udc *udc)
{
	for (unsigned int n = 1; n < VITA_UDC_EPS; n++) {
		udc->ep[n].enabled = false;
		udc->ep[n].halted = false;
		udc->ep[n].busy = false;
		udc->ep[n].ep.desc = NULL;
	}
}

/* udcd's start on VBUS (0x8100671c); USB_Ready pulls D+ up */
static int vita_udc_start_controller(struct vita_udc *udc)
{
	void __iomem *reset = udc->reset + PERV_USB(udc->bus);
	void __iomem *gate = udc->gate + PERV_USB(udc->bus);
	u32 device = PERV_USB_DEVICE | PERV_USB_PHY;
	int ret;

	perv_update(reset, 0, PERV_USB_PHY);
	perv_update(udc->misc + MISC_USB_POWER, 3 << (udc->bus * 2), 0);
	perv_update(gate, 0, device);
	perv_update(reset, device, 0);
	perv_update(udc->perv2 + PERV2_F58, 3 << (udc->bus * 4), 0);

	udc_write(udc, BR_UNK_2C, 0);
	udc_write(udc, BR_UNK_30, 0);
	ret = vita_udc_wait_phy(udc, PHY_TIMEOUT_US);
	if (ret)
		return ret;

	udc->int_mask = INT_MASK_DEFAULT;
	udc_write(udc, BR_INT_MASK, 0xfffffffe);
	udc_write(udc, BR_INT_CTRL, 1);
	udc_write(udc, BR_INT_SELECT, 0x00380000);
	udc_int_ack(udc, INT_SOF);
	udc->address = 0;
	udc->ep0_state = EP0_IDLE;
	udc->suspended = false;
	udc->gadget.speed = USB_SPEED_UNKNOWN;
	vita_udc_ep_reset_state(udc);
	udc->running = true;
	udc_write(udc, UD2EPMSZ(0), EP0_MAXP);
	udc_cmd(udc, 0, CMD_USB_READY);
	return 0;
}

static void vita_udc_nuke_all(struct vita_udc *udc, int status);

/* The IN FIFOs empty: the host has read the last reply */
static void vita_udc_drain(struct vita_udc *udc)
{
	ulong start = timer_get_us();

	for (unsigned int n = 0; n < VITA_UDC_EPS; n += n ? 2 : 1) {
		while ((udc_read(udc, UD2EPDSZ(n)) ||
			(udc_read(udc, UD2EPMSZ(n)) & MSZ_DSET)) &&
		       timer_get_us() - start < DRAIN_TIMEOUT_US)
			;
	}
}

/* udcd's VBUS removal (0x81005d40) */
static void vita_udc_stop_controller(struct vita_udc *udc, bool drain)
{
	if (drain)
		vita_udc_drain(udc);
	udc->running = false;
	vita_udc_nuke_all(udc, -ESHUTDOWN);
	vita_udc_ep_reset_state(udc);
	udc->gadget.speed = USB_SPEED_UNKNOWN;
	vita_udc_quiesce(udc);
}

/* Requests */

static void vita_udc_done(struct vita_udc_ep *ep, struct vita_udc_req *req, int status)
{
	list_del_init(&req->queue);
	if (req->req.status == -EINPROGRESS)
		req->req.status = status;
	if (ep->num)
		usb_gadget_unmap_request(&ep->udc->gadget, &req->req, ep->in);
	usb_gadget_giveback_request(&ep->ep, &req->req);
}

/*
 * Stops the endpoint's DMA, awaiting the stop udcd leaves to its stop interrupt
 * (0x81006260, 0x81006f90); returns the OUT byte count it had reached.
 */
static u32 vita_udc_dma_stop(struct vita_udc_ep *ep)
{
	struct vita_udc *udc = ep->udc;
	void __iomem *dma = udc->regs + DMA_BLOCK(ep->num);
	u32 val, actual;

	if (readl(dma + DMA_BUSY) & 1) {
		writel(readl(dma + DMA_CONTROL) & ~DMA_CONTROL_RUN, dma + DMA_CONTROL);
		readl_poll_timeout(dma + DMA_STATUS, val,
				   (val & (DMA_ST_STOP | DMA_ST_ABORT)) ||
				   !(readl(dma + DMA_BUSY) & 1) ||
				   (udc_read(udc, BR_STATE) & BR_STATE_LINK),
				   CMD_TIMEOUT_US);
	}
	actual = readl(dma + DMA_ACTUAL);
	writel(DMA_CONTROL_CANCEL, dma + DMA_CONTROL);
	readl_poll_timeout(dma + DMA_CONTROL, val,
			   val == DMA_CONTROL_CANCEL ||
			   (udc_read(udc, BR_STATE) & BR_STATE_LINK),
			   CMD_TIMEOUT_US);
	writel(0, dma + DMA_CONTROL);
	writel(readl(dma + DMA_STATUS), dma + DMA_STATUS);
	ep->busy = false;
	return actual;
}

/* udcd's abort: the DMA stopped, the FIFO cleared if the bridge lets it */
static u32 vita_udc_dma_abort(struct vita_udc_ep *ep)
{
	u32 actual = vita_udc_dma_stop(ep);

	if (udc_read(ep->udc, BR_STATE) & BR_STATE_FIFO_CLEAR)
		udc_cmd(ep->udc, ep->num, CMD_EP_FIFO_CLEAR);
	return actual;
}

/*
 * After a stop the head request could only start over: an OUT transfer that had not
 * received a byte stays queued, any other goes back with what is known of it.
 */
static void vita_udc_give_back_stopped(struct vita_udc_ep *ep, u32 actual, int status)
{
	struct vita_udc_req *req;

	if (list_empty(&ep->queue))
		return;
	req = list_first_entry(&ep->queue, struct vita_udc_req, queue);
	actual = ep->in ? 0 : min(actual, req->req.length);
	if (!ep->in && !actual)
		return;
	req->req.actual = actual;
	vita_udc_done(ep, req, status);
}

static void vita_udc_nuke(struct vita_udc_ep *ep, int status)
{
	if (ep->num && ep->busy)
		vita_udc_dma_abort(ep);
	ep->busy = false;
	while (!list_empty(&ep->queue))
		vita_udc_done(ep, list_first_entry(&ep->queue, struct vita_udc_req, queue),
			      status);
}

static void vita_udc_nuke_all(struct vita_udc *udc, int status)
{
	for (unsigned int n = 0; n < VITA_UDC_EPS; n++)
		vita_udc_nuke(&udc->ep[n], status);
	udc->ep0_state = EP0_IDLE;
}

/*
 * The head request to the endpoint's DMA block: one descriptor for the whole buffer,
 * and for an IN transfer of whole packets that wants one, a chained zero-length
 * descriptor (udcd 0x81006094, 0x81006158).
 */
static void vita_udc_dma_kick(struct vita_udc_ep *ep)
{
	struct vita_udc_desc *d = ep->desc;
	struct vita_udc_req *req;
	unsigned int len;

	if (ep->busy || ep->halted || list_empty(&ep->queue) || !ep->udc->running ||
	    ep->udc->suspended)
		return;
	req = list_first_entry(&ep->queue, struct vita_udc_req, queue);
	len = req->req.length;

	d[0].addr = len ? req->req.dma : 0;
	d[0].length = len;
	d[0].next = DESC_END;
	if (!ep->in) {
		d[0].control = DESC_OUT;
	} else if (req->req.zero && len && !(len % usb_endpoint_maxp(ep->ep.desc))) {
		d[0].control = DESC_IN_MORE;
		d[0].next = (ulong)&d[1];
		d[1].control = DESC_IN;
		d[1].addr = 0;
		d[1].length = 0;
		d[1].next = DESC_END;
	} else {
		d[0].control = DESC_IN;
	}
	flush_dcache_range((ulong)d, (ulong)d + ARCH_DMA_MINALIGN);

	ep->busy = true;
	dma_write(ep, DMA_DESC, (ulong)d);
	dma_write(ep, DMA_CONTROL, DMA_CONTROL_RUN);
}

/* Endpoint 0 */

static void vita_udc_ep0_stall(struct vita_udc *udc)
{
	udc_cmd(udc, 0, CMD_EP_STALL);
	udc->ep0_state = EP0_IDLE;
}

static void vita_udc_ep0_setup_fin(struct vita_udc *udc)
{
	udc_cmd(udc, 0, CMD_SETUP_FIN);
	udc->ep0_state = EP0_STATUS;
}

/*
 * The next packet of the IN data stage (udcd 0x81007ebc): 16 bits per FIFO write, an
 * odd last byte as a byte write, EP_EOP for a short packet, EP_TX_0DATA after a whole
 * number of packets shorter than the host asked for.
 */
static void vita_udc_ep0_write(struct vita_udc *udc)
{
	struct vita_udc_ep *ep = &udc->ep[0];
	struct vita_udc_req *req;
	unsigned int left, count, n;
	u8 *buf;

	if (list_empty(&ep->queue))
		return;
	req = list_first_entry(&ep->queue, struct vita_udc_req, queue);

	if (udc_read(udc, UD2EPDSZ(0)) ||
	    (udc_read(udc, UD2EPMSZ(0)) & (MSZ_DSET | MSZ_TX_0DATA)))
		return;		/* the last packet has not gone yet */

	left = req->req.length - udc->ep0_sent;
	if (!left) {
		if (udc->ep0_zlp) {
			udc->ep0_zlp = false;
			udc_cmd(udc, 0, CMD_EP_TX_0DATA);
			return;
		}
		req->req.actual = req->req.length;
		udc->ep0_state = EP0_IN_STATUS;
		vita_udc_done(ep, req, 0);
		return;
	}

	count = min(left, (unsigned int)EP0_MAXP);
	buf = (u8 *)req->req.buf + udc->ep0_sent;
	for (n = 0; n + 1 < count; n += 2)
		udc_write(udc, UD2EPFIFO(0), buf[n] | buf[n + 1] << 8);
	if (n < count)
		writeb(buf[n], udc->regs + UD2EPFIFO(0));
	udc->ep0_sent += count;
	if (count < EP0_MAXP)
		udc_cmd(udc, 0, CMD_EP_EOP);
}

/* What the FIFO holds of the OUT data stage (udcd 0x810076d0) */
static void vita_udc_ep0_read(struct vita_udc *udc)
{
	struct vita_udc_ep *ep = &udc->ep[0];
	struct vita_udc_req *req;
	unsigned int size, n, room;
	u8 *buf;
	u32 val;

	if (list_empty(&ep->queue))
		return;		/* the FIFO keeps the packet until a request comes */
	req = list_first_entry(&ep->queue, struct vita_udc_req, queue);

	size = udc_read(udc, UD2EPDSZ(0)) & 0x7f;
	room = req->req.length - req->req.actual;
	buf = (u8 *)req->req.buf + req->req.actual;
	for (n = 0; n < size; n += 2) {
		val = udc_read(udc, UD2EPFIFO(0));
		if (n < room)
			buf[n] = val;
		if (n + 1 < size && n + 1 < room)
			buf[n + 1] = val >> 8;
	}
	req->req.actual += min(size, room);

	if (size < EP0_MAXP || req->req.actual >= req->req.length ||
	    req->req.actual >= le16_to_cpu(udc->ctrl.wLength)) {
		vita_udc_done(ep, req, size > room ? -EOVERFLOW : 0);
		vita_udc_ep0_setup_fin(udc);
	}
}

static int vita_udc_ep0_queue(struct vita_udc *udc, struct vita_udc_req *req)
{
	struct vita_udc_ep *ep = &udc->ep[0];

	if (!list_empty(&ep->queue))
		return -EBUSY;

	switch (udc->ep0_state) {
	case EP0_IN_DATA:
		list_add_tail(&req->queue, &ep->queue);
		udc->ep0_sent = 0;
		/* a data stage shorter than asked for ends with a short packet */
		udc->ep0_zlp = req->req.length < le16_to_cpu(udc->ctrl.wLength) &&
			       !(req->req.length % EP0_MAXP);
		vita_udc_ep0_write(udc);
		return 0;
	case EP0_OUT_DATA:
		list_add_tail(&req->queue, &ep->queue);
		if (udc_read(udc, UD2EPDSZ(0)))
			vita_udc_ep0_read(udc);
		return 0;
	case EP0_NODATA:
		/* the status stage of a request without data */
		if (req->req.length)
			return -EINVAL;
		list_add_tail(&req->queue, &ep->queue);
		vita_udc_ep0_setup_fin(udc);
		vita_udc_done(ep, req, 0);
		return 0;
	default:
		return -EL2HLT;
	}
}

static void vita_udc_ep0_reply_done(struct usb_ep *ep, struct usb_request *req)
{
}

static void vita_udc_ep0_reply(struct vita_udc *udc, u16 value)
{
	struct usb_request *req = udc->ep0_req;

	put_unaligned_le16(value, udc->ep0_buf);
	req->buf = udc->ep0_buf;
	req->length = min_t(u16, 2, le16_to_cpu(udc->ctrl.wLength));
	req->zero = 0;
	req->status = -EINPROGRESS;
	req->actual = 0;
	req->complete = vita_udc_ep0_reply_done;
	udc->ep0_state = EP0_IN_DATA;
	vita_udc_ep0_queue(udc, to_vita_req(req));
}

static struct vita_udc_ep *vita_udc_find_ep(struct vita_udc *udc, u16 windex)
{
	unsigned int num = windex & USB_ENDPOINT_NUMBER_MASK;
	struct vita_udc_ep *ep;

	if (num >= VITA_UDC_EPS)
		return NULL;
	ep = &udc->ep[num];
	if (num && (!ep->enabled || ep->in != !!(windex & USB_DIR_IN)))
		return NULL;
	return ep;
}

static void vita_udc_ep_stall(struct vita_udc_ep *ep);
static void vita_udc_ep_clear_halt(struct vita_udc_ep *ep);

/* The standard requests answered here; true if this one was */
static bool vita_udc_std_request(struct vita_udc *udc)
{
	struct usb_ctrlrequest *ctrl = &udc->ctrl;
	u16 value = le16_to_cpu(ctrl->wValue);
	u16 index = le16_to_cpu(ctrl->wIndex);
	u8 recip = ctrl->bRequestType & USB_RECIP_MASK;
	struct vita_udc_ep *ep;

	if ((ctrl->bRequestType & USB_TYPE_MASK) != USB_TYPE_STANDARD)
		return false;

	switch (ctrl->bRequest) {
	case USB_REQ_SET_ADDRESS:
		/* udcd sets the address in the SETUP handler (0x81007294) */
		udc->address = value & 0x7f;
		udc_write(udc, UD2ADR, udc->address |
			  (udc->address ? ADR_ADDRESSED : ADR_DEFAULT));
		usb_gadget_set_state(&udc->gadget, udc->address ?
				     USB_STATE_ADDRESS : USB_STATE_DEFAULT);
		vita_udc_ep0_setup_fin(udc);
		return true;

	case USB_REQ_GET_STATUS:
		if (!(ctrl->bRequestType & USB_DIR_IN))
			return false;
		if (recip == USB_RECIP_DEVICE) {
			vita_udc_ep0_reply(udc, udc->selfpowered << USB_DEVICE_SELF_POWERED);
			return true;
		}
		if (recip == USB_RECIP_ENDPOINT) {
			ep = vita_udc_find_ep(udc, index);
			if (!ep)
				vita_udc_ep0_stall(udc);
			else
				vita_udc_ep0_reply(udc, ep->halted);
			return true;
		}
		return false;

	case USB_REQ_CLEAR_FEATURE:
	case USB_REQ_SET_FEATURE:
		if (recip == USB_RECIP_ENDPOINT && value == USB_ENDPOINT_HALT) {
			ep = vita_udc_find_ep(udc, index);
			if (!ep || !ep->num) {
				vita_udc_ep0_stall(udc);
				return true;
			}
			if (ctrl->bRequest == USB_REQ_SET_FEATURE)
				vita_udc_ep_stall(ep);
			else
				vita_udc_ep_clear_halt(ep);
			vita_udc_ep0_setup_fin(udc);
			return true;
		}
		if (recip == USB_RECIP_DEVICE && ctrl->bRequest == USB_REQ_SET_FEATURE &&
		    value == USB_DEVICE_TEST_MODE) {
			/* entered after the status stage */
			udc->test_mode = index >> 8;
			vita_udc_ep0_setup_fin(udc);
			return true;
		}
		if (recip == USB_RECIP_DEVICE && value == USB_DEVICE_REMOTE_WAKEUP) {
			vita_udc_ep0_setup_fin(udc);
			return true;
		}
		return false;

	default:
		return false;
	}
}

static void vita_udc_handle_setup(struct vita_udc *udc)
{
	struct usb_ctrlrequest *ctrl = &udc->ctrl;
	bool set_config;
	u32 brq;
	int ret;

	brq = udc_read(udc, UD2BRQ);
	ctrl->bRequestType = brq & 0xff;
	ctrl->bRequest = brq >> 8;
	ctrl->wValue = cpu_to_le16(udc_read(udc, UD2WVL));
	ctrl->wIndex = cpu_to_le16(udc_read(udc, UD2WIDX));
	ctrl->wLength = cpu_to_le16(udc_read(udc, UD2WLGTH));

	/* a new SETUP ends whatever the last control transfer left */
	vita_udc_nuke(&udc->ep[0], -ECONNRESET);
	udc_cmd(udc, 0, CMD_SETUP_RECEIVED);

	if (!ctrl->wLength)
		udc->ep0_state = EP0_NODATA;
	else if (ctrl->bRequestType & USB_DIR_IN)
		udc->ep0_state = EP0_IN_DATA;
	else
		udc->ep0_state = EP0_OUT_DATA;

	if (vita_udc_std_request(udc))
		return;

	if (!udc->driver) {
		vita_udc_ep0_stall(udc);
		return;
	}

	set_config = (ctrl->bRequestType & USB_TYPE_MASK) == USB_TYPE_STANDARD &&
		     ctrl->bRequest == USB_REQ_SET_CONFIGURATION;
	if (set_config) {
		/* udcd sets the device state before the status stage (0x81007294) */
		if (le16_to_cpu(ctrl->wValue)) {
			udc_write(udc, UD2ADR, udc->address | ADR_CONFIGURED);
		} else {
			udc_write(udc, UD2ADR, udc->address | ADR_ADDRESSED);
			udc_cmd(udc, 0, CMD_ALL_EP_INVALID);
		}
	}

	ret = udc->driver->setup(&udc->gadget, ctrl);
	if (ret < 0) {
		if (set_config)
			udc_write(udc, UD2ADR, udc->address | ADR_ADDRESSED);
		vita_udc_ep0_stall(udc);
	}
}

/* Bus events */

static void vita_udc_bus_reset(struct vita_udc *udc)
{
	vita_udc_nuke_all(udc, -ESHUTDOWN);
	udc->address = 0;
	udc->suspended = false;
	if (udc->driver && udc->gadget.speed != USB_SPEED_UNKNOWN)
		usb_gadget_udc_reset(&udc->gadget, udc->driver);
	udc->gadget.speed = USB_SPEED_UNKNOWN;
}

static void vita_udc_bus_reset_end(struct vita_udc *udc)
{
	u32 adr = udc_read(udc, UD2ADR);

	udc->gadget.speed = FIELD_GET(ADR_SPEED, adr) == ADR_SPEED_HIGH ?
			    USB_SPEED_HIGH : USB_SPEED_FULL;
	/* the data endpoints report through the DMA blocks */
	udc_write(udc, UD2INTEPMSK, 0xff);
	usb_gadget_set_state(&udc->gadget, USB_STATE_DEFAULT);
}

/*
 * Suspend and resume (udcd 0x810076d0, bridge bit 18): no transfer starts while the bus
 * is suspended, and one the suspend stopped goes back only if it cannot start over.
 */
static void vita_udc_suspend_change(struct vita_udc *udc)
{
	struct usb_gadget_driver *driver = udc->driver;
	struct vita_udc_ep *ep;
	unsigned int n;

	if (udc_read(udc, BR_STATE) & BR_STATE_SUSPENDED) {
		if (udc->suspended)
			return;
		udc->suspended = true;
		udc_write(udc, BR_POWER, 2);
		for (n = 1; n < VITA_UDC_EPS; n++) {
			ep = &udc->ep[n];
			if (ep->busy)
				vita_udc_give_back_stopped(ep, vita_udc_dma_abort(ep),
							   -ECONNRESET);
		}
		if (driver && driver->suspend)
			driver->suspend(&udc->gadget);
	} else {
		udc_write(udc, BR_POWER, 4);
		vita_udc_wait_phy(udc, CMD_TIMEOUT_US);
		/* one SOF confirms the bus is back */
		udc->int_mask &= ~INT_M_SOF;
		udc_int_ack(udc, INT_SOF);
		if (!udc->suspended)
			return;
		udc->suspended = false;
		for (n = 1; n < VITA_UDC_EPS; n++) {
			ep = &udc->ep[n];
			if (list_empty(&ep->queue))
				continue;
			vita_udc_dma_abort(ep);
			vita_udc_dma_kick(ep);
		}
		if (driver && driver->resume)
			driver->resume(&udc->gadget);
	}
}

/* Linux's vita_udc_irq */
static void vita_udc_events(struct vita_udc *udc)
{
	u32 status, flags;

	status = udc_read(udc, BR_INT_STATUS);
	flags = status & 0xff & ~(udc->int_mask >> 8);
	status &= BR_INT_RESET_START | BR_INT_RESET_END | BR_INT_SUSPEND | BR_INT_OTHER;

	if (flags & INT_NAK)
		udc_int_ack(udc, INT_NAK);

	if (flags & INT_EP0) {
		udc_int_ack(udc, INT_EP0);
		if (udc->ep0_state == EP0_IN_DATA)
			vita_udc_ep0_write(udc);
		else if (udc->ep0_state == EP0_OUT_DATA)
			vita_udc_ep0_read(udc);
	}

	if (flags & INT_RX_ZERO)
		udc_int_ack(udc, INT_RX_ZERO);

	if (flags & INT_SETUP) {
		udc_int_ack(udc, INT_SETUP);
		vita_udc_handle_setup(udc);
	}

	if (flags & INT_STATUS_NAK) {
		udc_int_ack(udc, INT_STATUS_NAK);
		/* the host is in the status stage: the data stage is over */
		if (udc->ep0_state == EP0_IN_STATUS ||
		    (udc->ep0_state == EP0_IN_DATA && list_empty(&udc->ep[0].queue)))
			vita_udc_ep0_setup_fin(udc);
	}

	if (flags & INT_STATUS) {
		udc_int_ack(udc, INT_STATUS);
		if (udc->ep0_state == EP0_STATUS)
			udc->ep0_state = EP0_IDLE;
		if (udc->test_mode) {
			udc_write(udc, UD2TMD, udc->test_mode);
			udc->test_mode = 0;
		}
	}

	if (flags & INT_SOF) {
		udc->int_mask |= INT_M_SOF;
		udc_int_ack(udc, INT_SOF);
	}

	if (status & BR_INT_RESET_START) {
		udc_write(udc, BR_INT_STATUS, BR_INT_RESET_START);
		vita_udc_bus_reset(udc);
	}
	if (status & BR_INT_RESET_END) {
		udc_write(udc, BR_INT_STATUS, BR_INT_RESET_END);
		vita_udc_bus_reset_end(udc);
	}
	if (status & BR_INT_SUSPEND) {
		udc_write(udc, BR_INT_STATUS, BR_INT_SUSPEND);
		vita_udc_suspend_change(udc);
	}
	if (status & BR_INT_OTHER)
		udc_write(udc, BR_INT_STATUS, status & BR_INT_OTHER);
}

/* One endpoint's DMA status (udcd 0x81006f90) */
static void vita_udc_dma_ep_event(struct vita_udc_ep *ep)
{
	struct vita_udc_req *req = NULL;
	u32 st = dma_read(ep, DMA_STATUS);
	bool busy = ep->busy, done = false, count = false;
	int status = 0;

	if (!list_empty(&ep->queue))
		req = list_first_entry(&ep->queue, struct vita_udc_req, queue);

	if (st & DMA_ST_DONE) {
		dma_write(ep, DMA_STATUS, st & (DMA_ST_DONE | DMA_ST_4 | DMA_ST_8));
		done = true;
	} else if (st & (DMA_ST_4 | DMA_ST_8)) {
		dma_write(ep, DMA_STATUS, st & (DMA_ST_4 | DMA_ST_8));
		done = !ep->in;
	} else if (st & DMA_ST_10) {
		/* udcd ends an OUT transfer with its count and error -4 (0x81005a1c) */
		dma_write(ep, DMA_STATUS, DMA_ST_10);
		done = !ep->in;
		status = -EOVERFLOW;
		count = true;
	} else if (st & DMA_ST_STOP) {
		dma_write(ep, DMA_STATUS, DMA_ST_STOP);
		vita_udc_dma_abort(ep);
		done = true;
		status = -EIO;
	} else if (st & DMA_ST_ABORT) {
		dma_write(ep, DMA_STATUS, DMA_ST_ABORT);
		vita_udc_dma_abort(ep);
		done = true;
		status = -ECONNRESET;
	} else {
		dma_write(ep, DMA_STATUS, st & (DMA_ST_2 | DMA_ST_20 | DMA_ST_80 |
						DMA_ST_20000 | DMA_ST_RESET));
		if (st & DMA_ST_RESET) {
			done = true;
			status = -ESHUTDOWN;
		}
	}

	if (!done || !req || !busy)
		return;
	ep->busy = false;
	if (!status || count)
		req->req.actual = ep->in ? req->req.length :
				  min(dma_read(ep, DMA_ACTUAL), req->req.length);
	vita_udc_done(ep, req, status);
	vita_udc_dma_kick(ep);
}

static void vita_udc_dma_events(struct vita_udc *udc)
{
	u32 pending = udc_read(udc, BR_DMA_INT) & GENMASK(VITA_UDC_EPS - 1, 1);

	for (unsigned int n = 1; n < VITA_UDC_EPS; n++)
		if (pending & BIT(n))
			vita_udc_dma_ep_event(&udc->ep[n]);
}

/* VBUS from its latches and state (udcd 0x81006870), then the controller's events */
static int vita_udc_handle_interrupts(struct udevice *dev)
{
	struct vita_udc *udc = dev_get_priv(dev);
	u32 latched = readl(udc->perv2 + PERV2_VBUS_IRQ) & 3 << (udc->bus * 4);
	bool vbus;

	if (latched)
		writel(latched, udc->perv2 + PERV2_VBUS_IRQ);
	vbus = vita_udc_vbus_present(udc);
	if (vbus != udc->vbus) {
		udc->vbus = vbus;
		if (vbus && udc->pullup && !udc->failed) {
			udc->failed = vita_udc_start_controller(udc);
		} else if (!vbus && udc->running) {
			vita_udc_stop_controller(udc, false);
			if (udc->driver)
				udc->driver->disconnect(&udc->gadget);
		}
	}
	if (!udc->running)
		return udc->failed ? -EIO : 0;

	vita_udc_events(udc);
	vita_udc_dma_events(udc);
	return 0;
}

/* Endpoint operations */

/* udcd 0x81006de0: the DMA stopped, the FIFO cleared, EP_Stall */
static void vita_udc_ep_stall(struct vita_udc_ep *ep)
{
	struct vita_udc *udc = ep->udc;
	bool busy = ep->busy;
	u32 actual;

	ep->halted = true;
	actual = vita_udc_dma_stop(ep);
	udc_cmd(udc, ep->num, CMD_EP_FIFO_CLEAR);
	udc_cmd(udc, ep->num, CMD_EP_STALL);
	if (busy)
		vita_udc_give_back_stopped(ep, actual, -ECONNRESET);
}

/* EP_Reset clears the stall and the data toggle (udcd 0x81007294) */
static void vita_udc_ep_clear_halt(struct vita_udc_ep *ep)
{
	if (ep->busy)
		vita_udc_dma_abort(ep);
	udc_cmd(ep->udc, ep->num, CMD_EP_RESET);
	ep->halted = false;
	vita_udc_dma_kick(ep);
}

/* udcd 0x81006370 */
static int vita_udc_ep_enable(struct usb_ep *_ep, const struct usb_endpoint_descriptor *desc)
{
	struct vita_udc_ep *ep = to_vita_ep(_ep);
	struct vita_udc *udc = ep->udc;
	u32 maxp, sts;

	if (!ep->num || !desc || desc->bDescriptorType != USB_DT_ENDPOINT ||
	    usb_endpoint_dir_in(desc) != ep->in)
		return -EINVAL;
	maxp = usb_endpoint_maxp(desc);
	if (!maxp || maxp > ep->ep.maxpacket_limit)
		return -ERANGE;

	sts = STS_DIRECT | (ep->in ? STS_DIR_IN : 0);
	if ((ep->num <= 2 && maxp <= 1024) || (ep->num > 2 && maxp <= 512))
		sts |= STS_PKT_DUAL;
	switch (usb_endpoint_type(desc)) {
	case USB_ENDPOINT_XFER_BULK:
		sts |= STS_TYPE_BULK;
		break;
	case USB_ENDPOINT_XFER_INT:
		sts |= STS_TYPE_INT;
		break;
	default:
		return -EINVAL;
	}

	ep->ep.desc = desc;
	ep->ep.maxpacket = maxp;
	ep->halted = false;
	ep->busy = false;

	udc_write(udc, UD2EPMSZ(ep->num), maxp + (maxp & 1));
	udc_write(udc, UD2EPSTS(ep->num), sts);
	dma_write(ep, DMA_MAXP, maxp);
	udc_cmd(udc, ep->num, CMD_EP_DISABLE);
	udc_cmd(udc, ep->num, CMD_EP_RESET);
	dma_write(ep, DMA_CONFIG, 0x10000);
	ep->enabled = true;
	return 0;
}

static int vita_udc_ep_disable(struct usb_ep *_ep)
{
	struct vita_udc_ep *ep = to_vita_ep(_ep);

	if (!ep->num)
		return -EINVAL;
	vita_udc_nuke(ep, -ESHUTDOWN);
	if (ep->udc->running)
		udc_cmd(ep->udc, ep->num, CMD_EP_INVALID);
	ep->enabled = false;
	ep->ep.desc = NULL;
	return 0;
}

static struct usb_request *vita_udc_alloc_request(struct usb_ep *_ep, gfp_t gfp)
{
	struct vita_udc_req *req = calloc(1, sizeof(*req));

	if (!req)
		return NULL;
	INIT_LIST_HEAD(&req->queue);
	return &req->req;
}

static void vita_udc_free_request(struct usb_ep *_ep, struct usb_request *req)
{
	free(to_vita_req(req));
}

static int vita_udc_ep_queue(struct usb_ep *_ep, struct usb_request *_req, gfp_t gfp)
{
	struct vita_udc_ep *ep = to_vita_ep(_ep);
	struct vita_udc_req *req = to_vita_req(_req);
	struct vita_udc *udc = ep->udc;
	int ret;

	if (!_req->buf || !list_empty(&req->queue))
		return -EINVAL;
	_req->status = -EINPROGRESS;
	_req->actual = 0;

	if (!udc->running || udc->gadget.speed == USB_SPEED_UNKNOWN)
		return -ESHUTDOWN;
	if (!ep->num)
		return vita_udc_ep0_queue(udc, req);
	if (!ep->enabled)
		return -ESHUTDOWN;
	/* the DMA block's buffer: whole cache lines, which the maintenance needs */
	if ((ulong)_req->buf % ARCH_DMA_MINALIGN) {
		log_err("%s: buffer %p is not %u-byte aligned\n", ep->name, _req->buf,
			ARCH_DMA_MINALIGN);
		return -EINVAL;
	}
	ret = usb_gadget_map_request(&udc->gadget, _req, ep->in);
	if (ret)
		return ret;
	list_add_tail(&req->queue, &ep->queue);
	vita_udc_dma_kick(ep);
	return 0;
}

static int vita_udc_ep_dequeue(struct usb_ep *_ep, struct usb_request *_req)
{
	struct vita_udc_ep *ep = to_vita_ep(_ep);
	struct vita_udc_req *req = NULL, *iter;
	bool head;
	u32 actual;

	list_for_each_entry(iter, &ep->queue, queue) {
		if (&iter->req == _req) {
			req = iter;
			break;
		}
	}
	if (!req)
		return -EINVAL;

	head = req == list_first_entry(&ep->queue, struct vita_udc_req, queue);
	if (head && ep->num && ep->busy) {
		actual = vita_udc_dma_abort(ep);
		req->req.actual = ep->in ? 0 : min(actual, req->req.length);
	}
	vita_udc_done(ep, req, -ECONNRESET);
	if (head && ep->num)
		vita_udc_dma_kick(ep);
	return 0;
}

static int vita_udc_ep_set_halt(struct usb_ep *_ep, int value)
{
	struct vita_udc_ep *ep = to_vita_ep(_ep);
	struct vita_udc *udc = ep->udc;

	if (!udc->running)
		return -ESHUTDOWN;
	if (!ep->num) {
		if (value)
			vita_udc_ep0_stall(udc);
	} else if (value) {
		if (ep->in && !list_empty(&ep->queue))
			return -EAGAIN;
		vita_udc_ep_stall(ep);
	} else {
		vita_udc_ep_clear_halt(ep);
	}
	return 0;
}

static const struct usb_ep_ops vita_udc_ep_ops = {
	.enable		= vita_udc_ep_enable,
	.disable	= vita_udc_ep_disable,
	.alloc_request	= vita_udc_alloc_request,
	.free_request	= vita_udc_free_request,
	.queue		= vita_udc_ep_queue,
	.dequeue	= vita_udc_ep_dequeue,
	.set_halt	= vita_udc_ep_set_halt,
};

/* Gadget operations */

static int vita_udc_set_selfpowered(struct usb_gadget *gadget, int value)
{
	to_vita_udc(gadget)->selfpowered = value;
	return 0;
}

/* The controller runs while the pullup is asked for and VBUS is there */
static int vita_udc_pullup(struct usb_gadget *gadget, int is_on)
{
	struct vita_udc *udc = to_vita_udc(gadget);

	if (!!is_on == udc->pullup)
		return 0;
	udc->pullup = is_on;
	if (!is_on) {
		if (udc->running)
			vita_udc_stop_controller(udc, true);
		return 0;
	}
	udc->vbus = vita_udc_vbus_present(udc);
	if (!udc->vbus || udc->failed)
		return 0;
	udc->failed = vita_udc_start_controller(udc);
	return udc->failed ? -EIO : 0;
}

static int vita_udc_start(struct usb_gadget *gadget, struct usb_gadget_driver *driver)
{
	to_vita_udc(gadget)->driver = driver;
	return 0;
}

static int vita_udc_stop(struct usb_gadget *gadget)
{
	struct vita_udc *udc = to_vita_udc(gadget);

	vita_udc_nuke_all(udc, -ESHUTDOWN);
	udc->driver = NULL;
	return 0;
}

static const struct usb_gadget_ops vita_udc_gadget_ops = {
	.set_selfpowered	= vita_udc_set_selfpowered,
	.pullup			= vita_udc_pullup,
	.udc_start		= vita_udc_start,
	.udc_stop		= vita_udc_stop,
};

static void vita_udc_init_eps(struct vita_udc *udc)
{
	INIT_LIST_HEAD(&udc->gadget.ep_list);
	for (unsigned int n = 0; n < VITA_UDC_EPS; n++) {
		struct vita_udc_ep *ep = &udc->ep[n];

		ep->udc = udc;
		ep->num = n;
		ep->in = n & 1;
		INIT_LIST_HEAD(&ep->queue);
		ep->desc = (void *)udc->descs + n * ARCH_DMA_MINALIGN;
		ep->ep.ops = &vita_udc_ep_ops;
		ep->ep.name = ep->name;
		if (!n) {
			strcpy(ep->name, "ep0");
			usb_ep_set_maxpacket_limit(&ep->ep, EP0_MAXP);
			udc->gadget.ep0 = &ep->ep;
			continue;
		}
		snprintf(ep->name, sizeof(ep->name), "ep%u%s", n, ep->in ? "in" : "out");
		usb_ep_set_maxpacket_limit(&ep->ep, n <= 2 ? 1024 : 512);
		list_add_tail(&ep->ep.ep_list, &udc->gadget.ep_list);
	}
}

static int vita_udc_probe(struct udevice *dev)
{
	struct vita_udc *udc = dev_get_priv(dev);
	int ret;

	udc->bus = dev_read_u32_default(dev, "vita,usb-bus", 0);
	if (udc->bus < 1 || udc->bus > 2) {
		log_err("%s: vita,usb-bus must be 1 or 2\n", dev->name);
		return -EINVAL;
	}
	udc->regs = dev_read_addr_name_ptr(dev, "udc");
	udc->misc = dev_read_addr_name_ptr(dev, "misc");
	udc->reset = dev_read_addr_name_ptr(dev, "reset");
	udc->gate = dev_read_addr_name_ptr(dev, "gate");
	udc->perv2 = dev_read_addr_name_ptr(dev, "pervasive2");
	if (!udc->regs || !udc->misc || !udc->reset || !udc->gate || !udc->perv2) {
		log_err("%s: reg needs udc, misc, reset, gate and pervasive2\n", dev->name);
		return -EINVAL;
	}

	udc->descs = memalign(ARCH_DMA_MINALIGN, VITA_UDC_EPS * ARCH_DMA_MINALIGN);
	udc->ep0_req = vita_udc_alloc_request(NULL, 0);
	if (!udc->descs || !udc->ep0_req) {
		free(udc->descs);
		free(udc->ep0_req);
		return -ENOMEM;
	}

	udc->gadget.ops = &vita_udc_gadget_ops;
	udc->gadget.name = "vita-udc";
	udc->gadget.is_dualspeed = 1;
	udc->gadget.max_speed = USB_SPEED_HIGH;
	udc->gadget.speed = USB_SPEED_UNKNOWN;
	udc->gadget.quirk_ep_out_aligned_size = 1;
	vita_udc_init_eps(udc);

	udc->found_mode = readl(udc->misc + MISC_USB_MODE(udc->bus));
	udc->found_reset = readl(udc->reset + PERV_USB(udc->bus));
	udc->found_gate = readl(udc->gate + PERV_USB(udc->bus));
	udc->found_power = readl(udc->misc + MISC_USB_POWER) & 3 << (udc->bus * 2);
	udc->found_f58 = readl(udc->perv2 + PERV2_F58) & 3 << (udc->bus * 4);

	ret = vita_udc_select_device_mode(udc);
	if (!ret) {
		vita_udc_quiesce(udc);
		udc->vbus = vita_udc_vbus_present(udc);
		ret = usb_add_gadget_udc((struct device *)dev, &udc->gadget);
	}
	if (ret) {
		free(udc->descs);
		free(udc->ep0_req);
	}
	return ret;
}

/* The bus as the probe found it, as Linux's vita_udc finds it after the Vita OS */
static int vita_udc_remove(struct udevice *dev)
{
	struct vita_udc *udc = dev_get_priv(dev);
	u32 bus = udc->bus;

	usb_del_gadget_udc(&udc->gadget);
	if (udc->running)
		vita_udc_stop_controller(udc, true);
	else
		vita_udc_quiesce(udc);
	/* the clocks as they were, everything still in reset; then the resets */
	writel(udc->found_mode, udc->misc + MISC_USB_MODE(bus));
	perv_update(udc->misc + MISC_USB_POWER, 3 << (bus * 2), udc->found_power);
	perv_update(udc->perv2 + PERV2_F58, 3 << (bus * 4), udc->found_f58);
	writel(udc->found_gate, udc->gate + PERV_USB(bus));
	dsb();
	writel(udc->found_reset, udc->reset + PERV_USB(bus));
	dsb();
	writel(3 << (bus * 4), udc->perv2 + PERV2_VBUS_IRQ);
	writel(BIT(bus), udc->perv2 + PERV2_PHY_IRQ);

	free(udc->descs);
	free(udc->ep0_req);
	return 0;
}

static const struct usb_gadget_generic_ops vita_udc_generic_ops = {
	.handle_interrupts	= vita_udc_handle_interrupts,
};

static const struct udevice_id vita_udc_ids[] = {
	{ .compatible = "vita,udc" },
	{ }
};

U_BOOT_DRIVER(vita_udc) = {
	.name		= "vita_udc",
	.id		= UCLASS_USB_GADGET_GENERIC,
	.of_match	= vita_udc_ids,
	.ops		= &vita_udc_generic_ops,
	.probe		= vita_udc_probe,
	.remove		= vita_udc_remove,
	.priv_auto	= sizeof(struct vita_udc),
	.flags		= DM_FLAG_OS_PREPARE,
};
