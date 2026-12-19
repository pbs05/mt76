// SPDX-License-Identifier: GPL-2.0-only
/* Airoha legacy NPU receive transport for PCIe MT7915/MT7916 radios. */
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/seq_file.h>
#include <linux/pci.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include "mt7915.h"
#include "mac.h"

#define MT7915_NPU_DESC_NUM	512
#define MT7915_NPU_BUF_SIZE	4096
#define MT7915_NPU_BA_SIZE	SZ_2M
#define MT7915_NPU_RX_DONE	NPU_RX_DMA_DESC_DONE_MASK
/* Clanker stores the total in the low field and the fragment in the high field. */
#define MT7915_NPU_RX_CUR_LEN	NPU_RX_DMA_DESC_LEN_MASK
#define MT7915_NPU_RX_LEN	NPU_RX_DMA_DESC_CUR_LEN_MASK
#define MT7915_NPU_RX_LAST	NPU_RX_DMA_DESC_LAST_MASK
#define MT7915_NPU_RX_PART	GENMASK(28, 26)
#define MT7915_NPU_RX_PARTS	GENMASK(31, 29)
#define MT7915_NPU_RX_REORDERED	BIT(31)
#define MT7915_NPU_RX_PN_VALID	BIT(30)
#define MT7915_NPU_RX_BYPASS_BA	BIT(29)
#define MT7915_NPU_RX_PPE		BIT(28)
#define MT7915_NPU_STA_MAX	150
/* EN7523 can return a slot index before SRAM auto-learning reaches 0x0f. */
#define MT7915_NPU_PPE_FOE_UNHIT	0x0d
#define MT7915_NPU_PPE_HIT_UNBIND	0x0e
#define MT7915_NPU_PPE_HIT_FIN	0x10
#define MT7916_NPU_98K_DRIVER_MODEL	2

/* ClankerNPU host receive descriptor, 24 bytes on the wire. */
struct mt7915_npu_desc {
	u32 ctrl;
	u32 info;
	u32 vendor;
	u32 addr;
	u64 cookie;
} __packed;

struct mt7915_npu_queue {
	struct mt7915_dev *dev;
	struct napi_struct napi;
	struct mt7915_npu_desc *desc;
	dma_addr_t desc_dma;
	struct page *buf_pages[MT7915_NPU_DESC_NUM];
	dma_addr_t page_dma[MT7915_NPU_DESC_NUM];
	void *buf;
	dma_addr_t buf_dma;
	struct sk_buff *partial;
	u32 regs;
	u32 radio_regs;
	u32 radio_desc;
	u16 head;
	u16 total;
	u8 part;
	u8 band;
	u8 local_band;
	int irq;
	bool napi_added;
	bool irq_added;
	bool napi_enabled;
	bool shared_desc;
	atomic64_t interrupts;
	atomic64_t descriptors;
	atomic64_t packets;
	/* Host-adaptor RX diagnostics. Counters are cumulative and lockless. */
	atomic64_t napi_polls;
	atomic64_t napi_budget_full;
	atomic64_t napi_max_batch;
	atomic64_t invalid_desc;
	atomic64_t alloc_fail;
	atomic64_t short_frame;
	atomic64_t reassembled;
};

struct mt7915_npu {
	struct list_head intra_node;
	struct mt7915_dev *dev;
	bool intra_blocked;
	struct airoha_npu *npu;
	struct airoha_ppe_dev *ppe;
	struct net_device *napi_dev;
	struct mt7915_npu_queue q[2];
	void *ba;
	dma_addr_t ba_dma;
	bool published;
	bool started;
	bool retired;
	bool direct;
	bool fast_pipeline;
	u8 band_mask;
	u8 queue_mask;
	u8 port;
	u8 model;
	u8 last_crsn;
	atomic64_t ppe_learn;
	atomic64_t ppe_reason[32];
	atomic64_t ppe_watch_reason[32];
	u32 ppe_watch_hash;
	atomic64_t ppe_no_sta;
	atomic64_t ppe_unauthorized;
	atomic64_t ppe_no_vif;
	atomic64_t ppe_no_backend;
	atomic64_t ppe_fin_submit;
	atomic64_t ppe_fin_unsupported;
};

/* A DBDC radio needs both channels; independent radios need one each. */
static DEFINE_MUTEX(mt7915_npu_lock);
static DEFINE_SPINLOCK(mt7915_intra_lock);
static LIST_HEAD(mt7915_intra_devices);
static atomic64_t mt7915_intra_generation = ATOMIC64_INIT(0);
static bool npu_intra_bss_offload = true;

static int mt7915_intra_set(const char *value, const struct kernel_param *param)
{
	struct mt7915_npu *priv;
	bool enabled;
	int err;

	err = kstrtobool(value, &enabled);
	if (err)
		return err;
	spin_lock_bh(&mt7915_intra_lock);
	WRITE_ONCE(npu_intra_bss_offload, enabled);
	if (!enabled)
		list_for_each_entry(priv, &mt7915_intra_devices, intra_node)
			airoha_ppe_intra_flush_wed(priv->ppe,
						   priv->dev->mt76.mmio.wed.wdma_idx);
	spin_unlock_bh(&mt7915_intra_lock);
	return 0;
}

static const struct kernel_param_ops mt7915_intra_param_ops = {
	.set = mt7915_intra_set,
	.get = param_get_bool,
};
module_param_cb(npu_intra_bss_offload, &mt7915_intra_param_ops,
		&npu_intra_bss_offload, 0644);
MODULE_PARM_DESC(npu_intra_bss_offload, "Enable direct intra-BSS PPE offload");

void mt7915_intra_flush(struct mt7915_dev *dev)
{
	spin_lock_bh(&mt7915_intra_lock);
	if (dev->npu) {
		dev->npu->intra_blocked = true;
		airoha_ppe_intra_flush_wed(dev->npu->ppe, dev->mt76.mmio.wed.wdma_idx);
	}
	spin_unlock_bh(&mt7915_intra_lock);
}

void mt7915_intra_sta(struct mt7915_dev *dev, struct ieee80211_sta *sta,
		      bool authorized)
{
	struct mt7915_sta *msta = (struct mt7915_sta *)sta->drv_priv;

	spin_lock_bh(&mt7915_intra_lock);
	WRITE_ONCE(msta->npu_authorized, authorized);
	msta->intra_gen = atomic64_inc_return(&mt7915_intra_generation);
	if (dev->npu)
		airoha_ppe_intra_flush_sta(dev->npu->ppe,
					   dev->mt76.mmio.wed.wdma_idx,
					   msta->wcid.idx, sta->addr);
	spin_unlock_bh(&mt7915_intra_lock);
}

void mt7915_intra_isolate(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  bool isolate)
{
	struct mt7915_dev *dev = mt7915_hw_dev(hw);
	struct mt7915_vif *mvif = (struct mt7915_vif *)vif->drv_priv;

	spin_lock_bh(&mt7915_intra_lock);
	WRITE_ONCE(mvif->intra_isolated, true);
	WRITE_ONCE(mvif->intra_epoch,
		   atomic64_inc_return(&mt7915_intra_generation));
	if (dev->npu)
		airoha_ppe_intra_flush_bss(dev->npu->ppe,
					   dev->mt76.mmio.wed.wdma_idx,
					   mvif->mt76.idx);
	WRITE_ONCE(mvif->intra_isolated, isolate);
	spin_unlock_bh(&mt7915_intra_lock);
}

void mt7915_intra_bss_active(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif, bool active)
{
	struct mt7915_dev *dev = mt7915_hw_dev(hw);
	struct mt7915_vif *mvif = (struct mt7915_vif *)vif->drv_priv;

	spin_lock_bh(&mt7915_intra_lock);
	mvif->intra_stopped = !active;
	mvif->intra_epoch = atomic64_inc_return(&mt7915_intra_generation);
	if (dev->npu)
		airoha_ppe_intra_flush_bss(dev->npu->ppe,
					   dev->mt76.mmio.wed.wdma_idx,
					   mvif->mt76.idx);
	spin_unlock_bh(&mt7915_intra_lock);
}

void mt7915_intra_observe(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct sk_buff *skb, struct ieee80211_sta *ssta,
			  struct ieee80211_sta *dsta)
{
	struct mt7915_dev *dev = mt7915_hw_dev(hw);
	struct mt7915_vif *mvif = (struct mt7915_vif *)vif->drv_priv;
	struct mt7915_sta *source = (struct mt7915_sta *)ssta->drv_priv;
	struct mt7915_sta *dest = (struct mt7915_sta *)dsta->drv_priv;
	struct airoha_intra_meta meta = {};
	struct mtk_wed_device *wed = &dev->mt76.mmio.wed;
	struct mt7915_npu *priv;

	spin_lock_bh(&mt7915_intra_lock);
	priv = dev->npu;
	if (!npu_intra_bss_offload || !priv || priv->intra_blocked ||
	    !priv->started || !priv->direct || !priv->ppe ||
	    !airoha_npu_is_mt7916_rx_only(priv->npu) ||
	    !mtk_wed_device_active(wed) || !wed->running ||
	    vif->type != NL80211_IFTYPE_AP || vif->p2p ||
	    mvif->intra_isolated || mvif->intra_stopped ||
	    source->vif != mvif || dest->vif != mvif ||
	    !source->npu_authorized || !dest->npu_authorized ||
	    test_bit(MT_WCID_FLAG_4ADDR, &source->wcid.flags) ||
	    test_bit(MT_WCID_FLAG_4ADDR, &dest->wcid.flags))
		goto unlock;
	meta.wed_id = wed->wdma_idx;
	meta.band = mvif->phy->mt76->band_idx;
	meta.bss_idx = mvif->mt76.idx;
	meta.wcid[0] = source->wcid.idx;
	meta.wcid[1] = dest->wcid.idx;
	meta.sta_gen[0] = source->intra_gen;
	meta.sta_gen[1] = dest->intra_gen;
	meta.policy_epoch = mvif->intra_epoch;
	ether_addr_copy(meta.mac[0], ssta->addr);
	ether_addr_copy(meta.mac[1], dsta->addr);
	airoha_ppe_intra_observe(priv->ppe, skb, &meta);
unlock:
	spin_unlock_bh(&mt7915_intra_lock);
}
static unsigned long mt7915_npu_queues;
/* The legacy firmware exposes one BA spill pool for both channels. */
static void *mt7915_npu_ba_pool;
static dma_addr_t mt7915_npu_ba_dma;
static unsigned int mt7915_npu_ba_users;
static bool mt7915_npu_memory_initialized;

static int mt7915_npu_send_data(struct mt7915_dev *dev, unsigned int band,
			       enum airoha_npu_wlan_set_cmd cmd,
			       void *data, size_t len)
{
	if (band >= ARRAY_SIZE(dev->npu->q) ||
	    !(dev->npu->band_mask & BIT(band)))
		return -EINVAL;

	return airoha_npu_wlan_send_msg(dev->npu->npu,
				      dev->npu->q[band].band, cmd,
				      data, len, GFP_KERNEL);
}

bool mt7915_npu_active(struct mt7915_dev *dev)
{
	return !!dev->npu;
}

bool mt7915_npu_is_98k(struct mt7915_dev *dev)
{
	return dev->npu && airoha_npu_is_mt7916_rx_only(dev->npu->npu);
}

static int mt7915_npu_send(struct mt7915_dev *dev, unsigned int band,
			   enum airoha_npu_wlan_set_cmd cmd, u32 val,
			   gfp_t gfp)
{
	if (band >= ARRAY_SIZE(dev->npu->q) ||
	    !(dev->npu->band_mask & BIT(band)))
		return -EINVAL;
	return airoha_npu_wlan_send_msg(dev->npu->npu,
				      dev->npu->q[band].band, cmd,
				      &val, sizeof(val), gfp);
}

static void mt7915_npu_drop_partial(struct mt7915_npu_queue *q)
{
	dev_kfree_skb_any(q->partial);
	q->partial = NULL;
	q->part = 0;
	q->total = 0;
}

/* Normal packets may be interleaved between the fragments of a large packet. */
static struct sk_buff *mt7915_npu_rx(struct mt7915_npu_queue *q, u32 ctrl,
				      u32 info, void *data)
{
	bool is_98k = airoha_npu_is_mt7916_rx_only(q->dev->npu->npu);
	unsigned int len = is_98k ? FIELD_GET(NPU_RX_DMA_DESC_LEN_MASK, ctrl) :
				    FIELD_GET(MT7915_NPU_RX_LEN, ctrl);
	unsigned int cur = is_98k ? FIELD_GET(NPU_RX_DMA_DESC_CUR_LEN_MASK, ctrl) :
				    FIELD_GET(MT7915_NPU_RX_CUR_LEN, ctrl);
	unsigned int part = FIELD_GET(MT7915_NPU_RX_PART, info);
	unsigned int parts = FIELD_GET(MT7915_NPU_RX_PARTS, info);
	struct sk_buff *skb;

	if (!cur || cur > MT7915_NPU_BUF_SIZE || cur > len)
		goto invalid;

	if (cur == len) {
		skb = napi_alloc_skb(&q->napi, len);
		if (skb)
			skb_put_data(skb, data, len);
		else
			atomic64_inc(&q->alloc_fail);
		return skb;
	}

	if (part == 1) {
		mt7915_npu_drop_partial(q);
		q->partial = napi_alloc_skb(&q->napi, len);
		if (!q->partial)
			atomic64_inc(&q->alloc_fail);
		q->total = len;
	}

	if (!q->partial || part != q->part + 1U || q->total != len ||
	    cur > len - q->partial->len || cur > skb_tailroom(q->partial))
		goto invalid;

	skb_put_data(q->partial, data, cur);
	q->part = part;
	if (!(ctrl & MT7915_NPU_RX_LAST))
		return NULL;

	if (q->partial->len != len || part != parts)
		goto invalid;

	skb = q->partial;
	q->partial = NULL;
	q->part = 0;
	q->total = 0;
	atomic64_inc(&q->reassembled);
	return skb;

invalid:
	atomic64_inc(&q->invalid_desc);
	mt7915_npu_drop_partial(q);
	return NULL;
}

static int mt7915_npu_poll(struct napi_struct *napi, int budget)
{
	struct mt7915_npu_queue *q = container_of(napi, typeof(*q), napi);
	struct mt7915_dev *dev = q->dev;
	struct airoha_npu *npu = dev->npu->npu;
	enum mt76_rxq_id qid = MT_RXQ_NPU0 + q->local_band;
	bool is_98k = airoha_npu_is_mt7916_rx_only(npu);
	int done = 0;
	s64 max;

	atomic64_inc(&q->napi_polls);
	rcu_read_lock();
	while (done < budget) {
		struct mt7915_npu_desc *desc = &q->desc[q->head];
		struct sk_buff *skb;
		u32 ctrl = READ_ONCE(desc->ctrl);
		u32 info, vendor;

		if (!(ctrl & MT7915_NPU_RX_DONE))
			break;

		dma_rmb();
		{
			unsigned int cur = is_98k ?
				FIELD_GET(NPU_RX_DMA_DESC_CUR_LEN_MASK, ctrl) :
				FIELD_GET(MT7915_NPU_RX_CUR_LEN, ctrl);
			unsigned int sync_len = min_t(unsigned int, cur,
						      MT7915_NPU_BUF_SIZE);

			info = READ_ONCE(desc->info);
			vendor = READ_ONCE(desc->vendor);
			if (sync_len && !q->shared_desc)
				dma_sync_single_for_cpu(npu->dev,
							q->page_dma[q->head],
							sync_len,
							DMA_FROM_DEVICE);
			skb = mt7915_npu_rx(q, ctrl, info,
					    q->shared_desc ?
					    q->buf + q->head * MT7915_NPU_BUF_SIZE :
					    page_address(q->buf_pages[q->head]));
			if (skb && skb->len >= MT_TXD_SIZE) {
				u32 rx_info = is_98k ? info : vendor;

				memset(skb->cb, 0, sizeof(skb->cb));
				atomic64_inc(&q->packets);
				mt7915_queue_rx_skb(&dev->mt76, qid, skb, &rx_info);
			} else {
				if (skb)
					atomic64_inc(&q->short_frame);
				dev_kfree_skb_any(skb);
			}

			if (sync_len && !q->shared_desc)
				dma_sync_single_for_device(npu->dev,
							   q->page_dma[q->head],
							   sync_len,
							   DMA_FROM_DEVICE);
		}
		desc->info = 0;
		desc->vendor = 0;
		dma_wmb();
		WRITE_ONCE(desc->ctrl, 0);
		q->head = (q->head + 1) % MT7915_NPU_DESC_NUM;
		atomic64_inc(&q->descriptors);
		done++;
	}

	if (done == budget)
		atomic64_inc(&q->napi_budget_full);
	max = atomic64_read(&q->napi_max_batch);
	while (done > max) {
		s64 prev = atomic64_cmpxchg(&q->napi_max_batch, max, done);

		if (prev == max)
			break;
		max = prev;
	}

	/* Return descriptors only after all packet bytes have been copied. */
	dma_wmb();
	regmap_write(npu->regmap, q->regs + 0xc, q->head);
	mt76_rx_poll_complete(&dev->mt76, qid, napi);
	if (done < budget && napi_complete_done(napi, done))
		airoha_npu_wlan_enable_irq(npu, q->band);
	rcu_read_unlock();

	return done;
}

static irqreturn_t mt7915_npu_irq(int irq, void *data)
{
	struct mt7915_npu_queue *q = data;
	struct airoha_npu *npu = q->dev->npu->npu;
	u32 status = airoha_npu_wlan_get_irq_status(npu, q->band);
	u32 mask = BIT(16 + q->band);

	if (!(status & mask))
		return IRQ_NONE;

	atomic64_inc(&q->interrupts);
	airoha_npu_wlan_disable_irq(npu, q->band);
	airoha_npu_wlan_set_irq_status(npu, mask);
	napi_schedule_irqoff(&q->napi);
	return IRQ_HANDLED;
}

int mt7915_npu_stop(struct mt7915_dev *dev)
{
	struct mt7915_npu *priv = dev->npu;
	int i, err = 0;

	if (!priv)
		return 0;
	mt7915_intra_flush(dev);

	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		struct mt7915_npu_queue *q = &priv->q[i];
		int ret;

		if (!(priv->band_mask & BIT(i)))
			continue;
		airoha_npu_wlan_disable_irq(priv->npu, q->band);
		if (q->irq_added)
			synchronize_irq(q->irq);
		if (q->napi_enabled) {
			napi_disable(&q->napi);
			q->napi_enabled = false;
		}
		/* A poll completing concurrently with stop must leave IRQs masked. */
		airoha_npu_wlan_disable_irq(priv->npu, q->band);
		if (!priv->published)
			continue;
		if (airoha_npu_is_mt7916_rx_only(priv->npu))
			ret = mt7915_npu_send(dev, i,
					      WLAN_FUNC_SET_WAIT_IS_FORCE_TO_CPU,
					      1, GFP_KERNEL);
		else
			ret = mt7915_npu_send(dev, i,
					      WLAN_FUNC_SET_WAIT_NPU_INIT_DONE,
					      0, GFP_KERNEL);
		if (ret && !err)
			err = ret;
	}
	priv->started = false;
	priv->direct = false;
	if (priv->published && !airoha_npu_is_mt7916_rx_only(priv->npu))
		priv->retired = true;
	return err;
}

void mt7915_npu_cleanup(struct mt7915_dev *dev)
{
	struct mt7915_npu *priv = dev->npu;
	bool retain;
	int i, j;

	if (!priv)
		return;

	/* The legacy ABI has no documented DMA-drain acknowledgment. */
	if (mt7915_npu_stop(dev))
		dev_err(dev->mt76.dev, "NPU stop request failed\n");
	spin_lock_bh(&mt7915_intra_lock);
	list_del_init(&priv->intra_node);
	spin_unlock_bh(&mt7915_intra_lock);
	retain = priv->published && !airoha_npu_is_mt7916_rx_only(priv->npu);
	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		struct mt7915_npu_queue *q = &priv->q[i];

		if (!(priv->band_mask & BIT(i)))
			continue;
		if (q->irq_added)
			free_irq(q->irq, q);
		if (q->napi_added)
			netif_napi_del(&q->napi);
		mt7915_npu_drop_partial(q);
		if (retain)
			continue;
		if (priv->published && !q->shared_desc) {
			regmap_write(priv->npu->regmap, q->regs + 4, 0);
			regmap_write(priv->npu->regmap, q->regs, 0);
		}
		if (q->desc && !q->shared_desc)
			dma_free_coherent(priv->npu->dev,
					  sizeof(*q->desc) * MT7915_NPU_DESC_NUM,
					  q->desc, q->desc_dma);
		for (j = 0; j < MT7915_NPU_DESC_NUM; j++) {
			if (!q->buf_pages[j])
				continue;
			dma_unmap_page(priv->npu->dev, q->page_dma[j],
				       MT7915_NPU_BUF_SIZE, DMA_FROM_DEVICE);
			__free_page(q->buf_pages[j]);
			q->buf_pages[j] = NULL;
		}
	}

	/* The transport owns this device, independently of mt76 DMA setup. */
	if (priv->napi_dev)
		free_netdev(priv->napi_dev);
	priv->napi_dev = NULL;

	if (retain) {
		/* A mailbox ACK alone does not prove that all DMA writes are drained. */
		spin_lock_bh(&mt7915_intra_lock);
		dev->npu = NULL;
		spin_unlock_bh(&mt7915_intra_lock);
		return;
	}

	mutex_lock(&mt7915_npu_lock);
	if (priv->ba && !--mt7915_npu_ba_users) {
		dma_free_coherent(priv->npu->dev, MT7915_NPU_BA_SIZE,
				  mt7915_npu_ba_pool, mt7915_npu_ba_dma);
		mt7915_npu_ba_pool = NULL;
	}
	mt7915_npu_queues &= ~priv->queue_mask;
	mutex_unlock(&mt7915_npu_lock);
	spin_lock_bh(&mt7915_intra_lock);
	dev->npu = NULL;
	spin_unlock_bh(&mt7915_intra_lock);
	airoha_npu_put(priv->npu);
	if (priv->ppe)
		airoha_ppe_put_dev(priv->ppe);
	kvfree(priv);
	dev->npu = NULL;
}

static bool npu_enable = true;
module_param(npu_enable, bool, 0644);
MODULE_PARM_DESC(npu_enable,
		 "Enable the Airoha NPU Wi-Fi RX offload path (default: 1)");

static bool npu_fast_flag = true;
module_param(npu_fast_flag, bool, 0644);
MODULE_PARM_DESC(npu_fast_flag,
		 "Enable 98K NPU 5GHz dual-core fast pipeline (default: 1)");

static bool npu_fin_relearn;
module_param(npu_fin_relearn, bool, 0644);
MODULE_PARM_DESC(npu_fin_relearn, "Revalidate FIN TCP payload with a reason-aware PPE backend");

int mt7915_npu_init(struct mt7915_dev *dev)
{
	struct device *device = dev->mt76.dev;
	struct mt7915_npu *priv;
	struct airoha_npu *npu;
	struct pci_host_bridge *bridge;
	struct resource res;
	enum airoha_npu_wlan_chip model;
	bool is_98k;
	u8 queue;
	int i, j, err;

	if (!npu_enable || !mt7915_has_airoha_offload(dev))
		return -EOPNOTSUPP;

	bridge = pci_find_host_bridge(to_pci_dev(device)->bus);
	err = of_address_to_resource(bridge->dev.parent->of_node, 0, &res);
	if (err)
		return err;
	/* PonWrt: an7581 boards describe the two PCIe host bridges at
	 * 0x1fc00000 (pcie0) and 0x1fc20000 (pcie1). The vendor tree uses
	 * 0x1fa91000/0x1fa92000 for the same blocks in its own DTS, so accept
	 * both layouts.
	 */
	if (res.start != 0x1fa91000 && res.start != 0x1fa92000 &&
	    res.start != 0x1fc00000 && res.start != 0x1fc20000)
		return -EOPNOTSUPP;

	npu = airoha_npu_get(device);
	if (IS_ERR(npu))
		return PTR_ERR(npu);
	is_98k = airoha_npu_is_mt7916_rx_only(npu);
	model = is_98k ? MT7916_NPU_98K_DRIVER_MODEL :
		is_mt7916(&dev->mt76) ? AIROHA_NPU_WLAN_MT7916 :
		    (dev->dbdc_support ? AIROHA_NPU_WLAN_MT7915_DBDC : AIROHA_NPU_WLAN_MT7915);

	priv = kvzalloc(sizeof(*priv), GFP_KERNEL);
	if (priv) {
		INIT_LIST_HEAD(&priv->intra_node);
		priv->dev = dev;
	}
	if (!priv) {
		err = -ENOMEM;
		goto put_npu;
	}
	priv->ppe_watch_hash = 0xffff;
	/* The vendor mailbox uses P0 = 0 and P1 = 1, and 2/3 on dual-PCIe 98K. */
	priv->port = res.start == 0x1fa92000 || res.start == 0x1fc20000;
	if (is_98k && dev->hif2)
		priv->port = priv->port ? 3 : 2;
	priv->model = model;
	dev_info(device, "npu: host bridge %pR port %u model %d\n",
		 &res, priv->port, model);
	priv->band_mask = dev->dbdc_support ? GENMASK(1, 0) :
			  BIT(dev->phy.mt76->band_idx);
	mutex_lock(&mt7915_npu_lock);
	queue = ffz(mt7915_npu_queues);
	priv->queue_mask = dev->dbdc_support ? GENMASK(1, 0) : BIT(queue);
	if (queue >= 2 || (mt7915_npu_queues & priv->queue_mask)) {
		mutex_unlock(&mt7915_npu_lock);
		kvfree(priv);
		err = -EBUSY;
		goto put_npu;
	}
	mt7915_npu_queues |= priv->queue_mask;
	mutex_unlock(&mt7915_npu_lock);
	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		priv->q[i].local_band = i;
		priv->q[i].band = dev->dbdc_support ? i : queue;
	}
	priv->npu = npu;
	dev->npu = priv;
	priv->ppe = airoha_ppe_get_dev(device);
	if (IS_ERR(priv->ppe)) {
		err = PTR_ERR(priv->ppe);
		priv->ppe = NULL;
		goto cleanup;
	}

	/* Refuse an already configured host adapter, including a Wi-Fi 7 consumer. */
	if (!is_98k) {
		for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
			u32 base, count;
			u32 regs;

			if (!(priv->band_mask & BIT(i)))
				continue;
			regs = airoha_npu_wlan_get_queue_addr(npu, priv->q[i].band, false);

			err = regmap_read(npu->regmap, regs, &base);
			if (err)
				goto cleanup;
			err = regmap_read(npu->regmap, regs + 4, &count);
			if (err)
				goto cleanup;
			if (base || count) {
				err = -EBUSY;
				goto cleanup;
			}
		}
	}

	/* mt76 creates its napi_dev later, in mt76_init_queues(). */
	priv->napi_dev = alloc_netdev_dummy(0);
	if (!priv->napi_dev) {
		err = -ENOMEM;
		goto cleanup;
	}

	if (!is_98k) {
		mutex_lock(&mt7915_npu_lock);
		if (!mt7915_npu_ba_pool)
			mt7915_npu_ba_pool = dma_alloc_coherent(npu->dev,
								MT7915_NPU_BA_SIZE,
								&mt7915_npu_ba_dma,
								GFP_KERNEL);
		priv->ba = mt7915_npu_ba_pool;
		priv->ba_dma = mt7915_npu_ba_dma;
		if (priv->ba)
			mt7915_npu_ba_users++;
		mutex_unlock(&mt7915_npu_lock);
		if (!priv->ba) {
			err = -ENOMEM;
			goto cleanup;
		}
		if (upper_32_bits(priv->ba_dma)) {
			err = -EOVERFLOW;
			goto cleanup;
		}
	}
	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		struct mt7915_npu_queue *q = &priv->q[i];

		if (!(priv->band_mask & BIT(i)))
			continue;
		q->dev = dev;
		q->regs = airoha_npu_wlan_get_queue_addr(npu, q->band, false);
		q->irq = npu->irqs[q->band];
		airoha_npu_wlan_disable_irq(npu, q->band);
		if (is_98k) {
			if (!npu->hostadpt_desc ||
			    !npu->hostadpt_buf[q->band]) {
				err = -ENODEV;
				goto cleanup;
			}
			q->desc = npu->hostadpt_desc +
				  q->band * AIROHA_NPU_HOSTADPT_RING_BYTES;
			q->desc_dma = npu->hostadpt_desc_dma +
				      q->band * AIROHA_NPU_HOSTADPT_RING_BYTES;
			q->buf = npu->hostadpt_buf[q->band];
			q->buf_dma = npu->hostadpt_buf_dma[q->band];
			q->shared_desc = true;
		} else {
			q->desc = dma_alloc_coherent(npu->dev,
						     sizeof(*q->desc) * MT7915_NPU_DESC_NUM,
						     &q->desc_dma, GFP_KERNEL);
		}
		if (!q->desc) {
			err = -ENOMEM;
			goto cleanup;
		}
		if (upper_32_bits(q->desc_dma) ||
		    (q->shared_desc &&
		     upper_32_bits(q->buf_dma + MT7915_NPU_BUF_SIZE *
				   MT7915_NPU_DESC_NUM - 1))) {
			err = -EOVERFLOW;
			goto cleanup;
		}
		for (j = 0; j < MT7915_NPU_DESC_NUM; j++) {
			struct page *page;
			dma_addr_t dma;

			if (q->shared_desc) {
				q->desc[j].addr = lower_32_bits(q->buf_dma +
							j * MT7915_NPU_BUF_SIZE);
				continue;
			}
			page = alloc_page(GFP_KERNEL | GFP_DMA32);
			if (!page) {
				err = -ENOMEM;
				goto cleanup;
			}
			dma = dma_map_page(npu->dev, page, 0,
					   MT7915_NPU_BUF_SIZE, DMA_FROM_DEVICE);
			if (dma_mapping_error(npu->dev, dma)) {
				__free_page(page);
				err = -ENOMEM;
				goto cleanup;
			}
			q->buf_pages[j] = page;
			q->page_dma[j] = dma;
			if (upper_32_bits(dma + MT7915_NPU_BUF_SIZE - 1)) {
				err = -EOVERFLOW;
				goto cleanup;
			}
			q->desc[j].addr = lower_32_bits(dma);
		}

		netif_napi_add(priv->napi_dev, &q->napi, mt7915_npu_poll);
		q->napi_added = true;
		err = request_irq(q->irq, mt7915_npu_irq, IRQF_SHARED,
				  "mt7915-npu-rx", q);
		if (err)
			goto cleanup;
		q->irq_added = true;
	}

	/* Reinitialization also changes band 0's force-to-CPU policy. */
	mutex_lock(&mt7915_npu_lock);
	err = 0;
	if (!mt7915_npu_memory_initialized) {
		err = airoha_npu_wlan_init_reserved_memory(npu);
		if (!err)
			mt7915_npu_memory_initialized = true;
	}
	mutex_unlock(&mt7915_npu_lock);
	if (err)
		goto cleanup;
	if (!is_98k) {
		err = mt7915_npu_send(dev, __ffs(priv->band_mask),
				      WLAN_FUNC_SET_WAIT_HWNAT_INIT, 1, GFP_KERNEL);
		if (err)
			goto cleanup;
	}
	/* Only authorized open-network BA sessions are admitted to the PPE. */
	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		if (!(priv->band_mask & BIT(i)))
			continue;
		err = mt7915_npu_send(dev, i, WLAN_FUNC_SET_WAIT_IS_FORCE_TO_CPU,
				      0, GFP_KERNEL);
		if (err)
			goto cleanup;
		err = mt7915_npu_send(dev, i, WLAN_FUNC_SET_WAIT_PCIE_PORT_TYPE,
				      priv->port, GFP_KERNEL);
		if (err)
			goto cleanup;
		err = mt7915_npu_send(dev, i, WLAN_FUNC_SET_WAIT_DRIVER_MODEL,
				      model, GFP_KERNEL);
		if (err)
			goto cleanup;
		if (!is_98k) {
			err = mt7915_npu_send(dev, i,
					      WLAN_FUNC_SET_WAIT_DRAM_BA_NODE_ADDR,
					      lower_32_bits(priv->ba_dma),
					      GFP_KERNEL);
			if (err)
				goto cleanup;
		}
	}
	if (is_98k) {
		u32 flag = npu_fast_flag ? 1 : 0;

		err = mt7915_npu_send(dev, __ffs(priv->band_mask),
				      WLAN_FUNC_SET_WAIT_FAST_FLAG, flag,
				      GFP_KERNEL);
		if (err)
			goto cleanup;
		priv->fast_pipeline = !!flag;
	}
	priv->direct = true;
	spin_lock_bh(&mt7915_intra_lock);
	list_add_tail(&priv->intra_node, &mt7915_intra_devices);
	spin_unlock_bh(&mt7915_intra_lock);
	dev_info(device, "NPU RX%s: model %u, port %u, fast_pipeline=%u\n",
		 is_98k ? " (98K)" : "", model, priv->port,
		 priv->fast_pipeline);
	return 0;

cleanup:
	mt7915_npu_cleanup(dev);
	return err;
put_npu:
	airoha_npu_put(npu);
	return err;
}

int mt7915_npu_rx_ring(struct mt7915_dev *dev, enum mt76_rxq_id qid,
			unsigned int count, u32 regs)
{
	struct mt7915_npu_queue *q;
	unsigned int band = qid == MT_RXQ_BAND1;
	struct pci_dev *pdev = to_pci_dev(dev->mt76.dev);
	phys_addr_t pcie_addr = pci_resource_start(pdev, 0) + regs;
	u32 desc;
	int err;

	if (mt7915_npu_is_98k(dev) && band == 1 && dev->hif2) {
		struct pci_dev *hif2_pdev = to_pci_dev(dev->hif2->dev);

		pcie_addr = pci_resource_start(hif2_pdev, 0) + regs;
	}

	if (upper_32_bits(pcie_addr))
		return -EOVERFLOW;
	q = &dev->npu->q[band];
	if (!(dev->npu->band_mask & BIT(band)))
		return -EINVAL;
	q->radio_regs = regs;
	err = mt7915_npu_send(dev, band, WLAN_FUNC_SET_WAIT_PCIE_ADDR,
			      lower_32_bits(pcie_addr), GFP_KERNEL);
	if (err)
		return err;
	err = mt7915_npu_send(dev, band, WLAN_FUNC_SET_WAIT_DESC, count, GFP_KERNEL);
	if (err)
		return err;
	err = airoha_npu_wlan_get_msg(dev->npu->npu, q->band,
				     WLAN_FUNC_GET_WAIT_RXDESC_BASE,
				     &desc, sizeof(desc), GFP_KERNEL);
	if (err)
		return err;
	if (!desc || !IS_ALIGNED(desc, 16))
		return -EINVAL;

	q->radio_desc = desc;
	mt76_wr(dev, regs, desc);
	mt76_wr(dev, regs + 4, count);
	mt76_wr(dev, regs + 8, count - 1);
	mt76_wr(dev, regs + 0xc, 0);
	dev_info(dev->mt76.dev,
		 "NPU band%u RX ring programmed (reg=0x%08x, rxd=0x%08x, ndesc=%u)\n",
		 band, lower_32_bits(pcie_addr), desc, count);
	return 0;
}

int mt7915_npu_start(struct mt7915_dev *dev)
{
	struct mt7915_npu *priv = dev->npu;
	int i, err;

	if (!priv)
		return 0;
	if (priv->started)
		return 0;
	if (priv->retired)
		return -ESHUTDOWN;

	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		struct mt7915_npu_queue *q = &priv->q[i];
		bool is_98k = airoha_npu_is_mt7916_rx_only(priv->npu);
		u32 producer = 0;

		if (!(priv->band_mask & BIT(i)))
			continue;
		if (!q->radio_desc)
			return -EINVAL;
		if (is_98k)
			regmap_read(priv->npu->regmap, q->regs + 8, &producer);
		q->head = producer % MT7915_NPU_DESC_NUM;
		mt7915_npu_drop_partial(q);
		for (int j = 0; j < MT7915_NPU_DESC_NUM; j++) {
			q->desc[j].ctrl = 0;
			q->desc[j].info = 0;
			q->desc[j].vendor = 0;
		}
		if (is_98k) {
			u32 base = 0;

			regmap_read(priv->npu->regmap, q->regs, &base);
			if (!base) {
				regmap_write(priv->npu->regmap, q->regs + 4, MT7915_NPU_DESC_NUM);
				regmap_write(priv->npu->regmap, q->regs + 8, 0);
				regmap_write(priv->npu->regmap, q->regs + 0xc, 0);
				dma_wmb();
				regmap_write(priv->npu->regmap, q->regs, lower_32_bits(q->desc_dma));
			} else {
				regmap_write(priv->npu->regmap, q->regs + 0xc, q->head);
			}
		} else {
			regmap_write(priv->npu->regmap, q->regs + 4, MT7915_NPU_DESC_NUM);
			regmap_write(priv->npu->regmap, q->regs + 8, 0);
			regmap_write(priv->npu->regmap, q->regs + 0xc, 0);
			dma_wmb();
			regmap_write(priv->npu->regmap, q->regs, lower_32_bits(q->desc_dma));
		}
	}

	/* Publish both hostadpt ring bases before sending NPU_INIT_DONE so
	 * 98K core0 exits its REG_RX_BASE(1) barrier cleanly first.
	 */
	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		struct mt7915_npu_queue *q = &priv->q[i];

		if (!(priv->band_mask & BIT(i)))
			continue;
		priv->published = true;
		napi_enable(&q->napi);
		q->napi_enabled = true;
		if (airoha_npu_is_mt7916_rx_only(priv->npu)) {
			err = mt7915_npu_send(dev, i,
					      WLAN_FUNC_SET_WAIT_IS_FORCE_TO_CPU,
					      0, GFP_KERNEL);
			if (err) {
				mt7915_npu_stop(dev);
				return err;
			}
		}
		err = mt7915_npu_send(dev, i, WLAN_FUNC_SET_WAIT_NPU_INIT_DONE, 1, GFP_KERNEL);
		if (err) {
			mt7915_npu_stop(dev);
			return err;
		}
		airoha_npu_wlan_enable_irq(priv->npu, q->band);
	}
	priv->direct = true;
	spin_lock_bh(&mt7915_intra_lock);
	priv->intra_blocked = false;
	priv->started = true;
	spin_unlock_bh(&mt7915_intra_lock);
	return 0;
}

int mt7915_npu_ba(struct mt7915_dev *dev, unsigned int band, u16 wcid,
		  u8 tid, u16 ssn, u16 size)
{
	u32 packed;

	if (!dev->npu)
		return 0;
	if (!wcid || wcid > MT7915_NPU_STA_MAX || tid > 7)
		return 0;
	if (size > 256)
		return -EOPNOTSUPP;

	/* ClankerNPU expects one packed u32, not an array of fields:
	 * [31:20] SSN, [19:11] BA window, [10:3] WCID, [2:0] TID.
	 */
	packed = ((u32)(ssn & 0xfff) << 20) |
		 ((u32)size << 11) | ((u32)wcid << 3) | tid;

	return mt7915_npu_send_data(dev, band, WLAN_FUNC_SET_WAIT_BA_WIN_SIZE,
				    &packed, sizeof(packed));
}

int mt7915_npu_bar(struct mt7915_dev *dev, unsigned int band, u16 wcid,
		   u8 tid, u16 ssn)
{
	u32 packed;

	if (!dev->npu)
		return 0;
	if (!wcid || wcid > MT7915_NPU_STA_MAX || tid > 7)
		return 0;

	packed = (tid & 0x7) | ((wcid & 0xff) << 3) | ((u32)(ssn & 0xfff) << 11);

	return mt7915_npu_send(dev, band, WLAN_FUNC_SET_WAIT_BAR_INFO,
			       packed, GFP_ATOMIC);
}

int mt7915_npu_sta_clear(struct mt7915_dev *dev, unsigned int band, u16 wcid)
{
	if (!dev->npu || !wcid || wcid > MT7915_NPU_STA_MAX)
		return 0;

	return mt7915_npu_send(dev, band, WLAN_FUNC_SET_WAIT_DEL_STA,
			      wcid, GFP_KERNEL);
}

void mt7915_npu_rx_status(struct mt7915_dev *dev, struct sk_buff *skb, u32 info)
{
	struct mt76_rx_status *status = (void *)skb->cb;
	struct airoha_ppe_dev *ppe;
	struct mt7915_sta *msta;
	struct ieee80211_vif *vif;
	u8 reason = (info >> 16) & 31;

	if (airoha_npu_is_mt7916_rx_only(dev->npu->npu)) {
		u16 hash = FIELD_GET(NPU_RX_DMA_FOE_ID_MASK, info);

		reason = FIELD_GET(NPU_RX_DMA_CRSN_MASK, info);
		if (status->flag & RX_FLAG_8023) {
			atomic64_inc(&dev->npu->ppe_reason[reason]);
			if (hash == READ_ONCE(dev->npu->ppe_watch_hash))
				atomic64_inc(&dev->npu->ppe_watch_reason[reason]);
			/* 98K NPU owns RX BA reordering and duplicate filtering
			 * for offloaded 802.3 frames; A-MSDU subframes also
			 * arrive as separate skbs sharing one CCMP PN, and
			 * PPE-return vs direct NPU queues are not strictly
			 * PN-ordered relative to each other.
			 */
			status->aggr = false;
			status->flag |= RX_FLAG_DUP_VALIDATED |
					RX_FLAG_PN_VALIDATED;
			if (reason)
				dev->npu->last_crsn = reason;
			if (reason == PPE_CPU_REASON_HIT_UNBIND_RATE_REACHED &&
			    (!status->wcid || !status->wcid->sta))
				atomic64_inc(&dev->npu->ppe_no_sta);
			if (reason == MT7915_NPU_PPE_HIT_FIN &&
			    airoha_ppe_intra_check_reason(dev->npu->ppe, skb, hash, reason))
				return;
			if (reason == MT7915_NPU_PPE_HIT_FIN && READ_ONCE(npu_fin_relearn) &&
			    status->wcid && status->wcid->sta) {
				msta = container_of(status->wcid,
						    struct mt7915_sta, wcid);
				ppe = dev->npu->ppe;
				if (msta->npu_authorized && msta->vif && ppe) {
					vif = container_of((void *)msta->vif,
							   struct ieee80211_vif,
							   drv_priv);
					if (vif->type != NL80211_IFTYPE_AP)
						return;
					if (!ppe->ops.check_skb_reason) {
						atomic64_inc(&dev->npu->ppe_fin_unsupported);
						return;
					}
					skb->dev = ieee80211_vif_to_wdev(vif)->netdev;
					skb_reset_mac_header(skb);
					skb_set_hash(skb, hash, PKT_HASH_TYPE_L4);
					atomic64_inc(&dev->npu->ppe_fin_submit);
					airoha_ppe_dev_check_skb_reason(ppe, skb,
									hash, reason,
									AIROHA_PPE_RX_GEM_NONE);
				}
			}
			if (reason == PPE_CPU_REASON_HIT_UNBIND_RATE_REACHED &&
			    status->wcid && status->wcid->sta) {
				msta = container_of(status->wcid,
						    struct mt7915_sta, wcid);
				if (!msta->npu_authorized)
					atomic64_inc(&dev->npu->ppe_unauthorized);
				else if (!msta->vif)
					atomic64_inc(&dev->npu->ppe_no_vif);
				else if (!dev->npu->ppe)
					atomic64_inc(&dev->npu->ppe_no_backend);
				if (msta->npu_authorized && msta->vif &&
				    dev->npu->ppe) {
					vif = container_of((void *)msta->vif,
							   struct ieee80211_vif,
							   drv_priv);
					skb->dev = ieee80211_vif_to_wdev(vif)->netdev;
					skb_reset_mac_header(skb);
					skb_set_hash(skb, hash, PKT_HASH_TYPE_L4);
					atomic64_inc(&dev->npu->ppe_learn);
					airoha_ppe_dev_check_skb(dev->npu->ppe,
								 skb, hash, true);
				}
			}
		}
		return;
	}

	/* Only trust reorder and replay checks explicitly reported by Clanker. */
	if (info & MT7915_NPU_RX_PN_VALID)
		status->flag |= RX_FLAG_PN_VALIDATED;
	if (info & MT7915_NPU_RX_REORDERED) {
		status->aggr = false;
		status->flag |= RX_FLAG_DUP_VALIDATED;
	}
	if (info & MT7915_NPU_RX_BYPASS_BA)
		status->aggr = false;
	if ((info & MT7915_NPU_RX_PPE) && (status->flag & RX_FLAG_8023) &&
	    status->wcid && status->wcid->sta) {
		msta = container_of(status->wcid, struct mt7915_sta, wcid);
		if (!msta->npu_authorized || !msta->vif)
			return;
		vif = container_of((void *)msta->vif, struct ieee80211_vif, drv_priv);
		skb->dev = ieee80211_vif_to_wdev(vif)->netdev;
		skb_reset_mac_header(skb);
		ppe = dev->npu->ppe;
		if (ppe && ppe->ops.check_skb_reason)
			airoha_ppe_dev_check_skb_reason(ppe, skb, info & 0x7fff,
						      reason, AIROHA_PPE_RX_GEM_NONE);
		/* The EN7523 V2 backend exposes check_skb, without the
		 * reason-aware callback. Like its Ethernet RX path, learn from
		 * FOE_UNHIT and HIT_UNBIND as well as the rate-reached case.
		 */
		else if (ppe &&
			 (reason == MT7915_NPU_PPE_FOE_UNHIT ||
			  reason == MT7915_NPU_PPE_HIT_UNBIND ||
			  reason == PPE_CPU_REASON_HIT_UNBIND_RATE_REACHED))
			airoha_ppe_dev_check_skb(ppe, skb, info & 0x7fff, true);
	}
}

static int mt7915_npu_status_show(struct seq_file *s, void *data)
{
	struct mt7915_dev *dev = s->private;
	struct mt7915_npu *priv = dev->npu;
	int i;

	if (!priv) {
		seq_puts(s, "inactive\n");
		return 0;
	}

	seq_printf(s, "model: %u\nport: %u\nstarted: %u\ndirect: %u\nfast_pipeline: %u\nppe_learn: %lld\nlast_crsn: 0x%02x\n",
		   priv->model, priv->port, priv->started, priv->direct,
		   priv->fast_pipeline,
		   atomic64_read(&priv->ppe_learn), priv->last_crsn);
	for (i = 0; i < ARRAY_SIZE(priv->q); i++) {
		struct mt7915_npu_queue *q = &priv->q[i];

		u32 producer, consumer;

		if (!(priv->band_mask & BIT(i)))
			continue;
		seq_printf(s, "band%d: channel=%u irq=%d interrupts=%lld descriptors=%lld packets=%lld\n",
			   i, q->band, q->irq, atomic64_read(&q->interrupts),
			   atomic64_read(&q->descriptors), atomic64_read(&q->packets));
		seq_printf(s, "band%d: napi_polls=%lld budget_full=%lld max_batch=%lld invalid_desc=%lld alloc_fail=%lld short_frame=%lld reassembled=%lld\n",
			   i, atomic64_read(&q->napi_polls),
			   atomic64_read(&q->napi_budget_full),
			   atomic64_read(&q->napi_max_batch),
			   atomic64_read(&q->invalid_desc),
			   atomic64_read(&q->alloc_fail),
			   atomic64_read(&q->short_frame),
			   atomic64_read(&q->reassembled));
		/* Read-only: the NPU owns producer; Linux returns the consumer. */
		if (!regmap_read(priv->npu->regmap, q->regs + 8, &producer) &&
		    !regmap_read(priv->npu->regmap, q->regs + 0xc, &consumer))
			seq_printf(s, "band%d: host_ring_head=%u producer=%u consumer=%u size=%u\n",
				   i, READ_ONCE(q->head), producer, consumer,
				   MT7915_NPU_DESC_NUM);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7915_npu_status);

static int mt7915_npu_ppe_show(struct seq_file *s, void *data)
{
	struct mt7915_dev *dev = s->private;
	struct mt7915_npu *priv = dev->npu;
	unsigned int reason;

	if (!priv) {
		seq_puts(s, "inactive\n");
		return 0;
	}
	seq_printf(s, "learn=%lld no_sta=%lld unauthorized=%lld no_vif=%lld no_backend=%lld\n",
		   atomic64_read(&priv->ppe_learn),
		   atomic64_read(&priv->ppe_no_sta),
		   atomic64_read(&priv->ppe_unauthorized),
		   atomic64_read(&priv->ppe_no_vif),
		   atomic64_read(&priv->ppe_no_backend));
	for (reason = 0; reason < ARRAY_SIZE(priv->ppe_reason); reason++)
		seq_printf(s, "reason_%02x=%lld\n", reason,
			   atomic64_read(&priv->ppe_reason[reason]));
	seq_printf(s, "fin_relearn=%u fin_supported=%u fin_submit=%lld fin_unsupported=%lld\n",
		   READ_ONCE(npu_fin_relearn),
		   !!(priv->ppe && priv->ppe->ops.check_skb_reason),
		   atomic64_read(&priv->ppe_fin_submit),
		   atomic64_read(&priv->ppe_fin_unsupported));
	seq_printf(s, "watch_hash=0x%x\n", READ_ONCE(priv->ppe_watch_hash));
	for (reason = 0; reason < ARRAY_SIZE(priv->ppe_watch_reason); reason++)
		seq_printf(s, "watch_reason_%02x=%lld\n", reason,
			   atomic64_read(&priv->ppe_watch_reason[reason]));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt7915_npu_ppe);

void mt7915_npu_debugfs(struct mt7915_dev *dev, struct dentry *dir)
{
	if (dev->npu) {
		debugfs_create_file("npu_rx", 0400, dir, dev, &mt7915_npu_status_fops);
		debugfs_create_file("npu_ppe", 0400, dir, dev, &mt7915_npu_ppe_fops);
		debugfs_create_u32("npu_ppe_watch_hash", 0600, dir,
				   &dev->npu->ppe_watch_hash);
	}
}
