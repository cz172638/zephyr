/*
 * Copyright (c) 2026 Jiri Kastner
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Key value store of the NVMe endpoint function.
 *
 * RAM: a hash index of every key and a write-back cache of values in a
 * sys_heap. A put completes once the value is in the cache; values are
 * written to the disk when idle (after wb_delay_ms), when the cache needs
 * room and on kv_flush(). Values of the int6 key space are fp16 vectors
 * kept quantized, in RAM and on the disk, and expanded to fp16 on get.
 *
 * Disk: a GPT partition split into segments used as a circular log. A
 * segment starts with a header sector (magic, sequence number), records
 * follow back to back, each a 64 B header (key, sizes, CRCs, segment
 * sequence) and the value padded to a sector. A delete of a key that is
 * on the disk writes a tombstone. The index is rebuilt at open by
 * replaying the segments in sequence order. When only the reserve of free
 * segments is left the oldest segment is cleaned: records the index still
 * points to are copied to the head, its header is cleared.
 *
 * Not thread safe: the NVMe function calls it from its one thread.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

#include "pcie_epf_nvme_kv.h"

LOG_MODULE_REGISTER(pcie_epf_nvme_kv, CONFIG_PCIE_EP_LOG_LEVEL);

#define SEG_MAGIC  0x3130474553564b5aULL /* "ZKVSEG01" */
#define REC_MAGIC  0x3152564bU /* "KVR1" */
#define REC_TOMB   BIT(0)
#define REC_Q6     BIT(1)

#define E_USED   BIT(0)
#define E_TOMB   BIT(1)
#define E_DIRTY  BIT(2)
#define E_CACHED BIT(3)

/* free segments kept for cleaning */
#define SEG_RESERVE 1U
/* write-back slice of kv_idle() */
#define WB_SLICE    8U

static int gc_one(struct kv_store *s);

static inline uint32_t rec_secs(const struct kv_store *s, uint32_t vlen)
{
	return DIV_ROUND_UP(KV_REC_HDR + vlen, s->ss);
}

static inline uint32_t seg_lba(const struct kv_store *s, uint32_t seg, uint32_t off)
{
	return s->part_lba + seg * s->seg_secs + off;
}

/*
 * Disk
 */
static int disk_rd(struct kv_store *s, uint8_t *buf, uint32_t lba, uint32_t n)
{
	int ret = disk_access_read(s->disk, buf, lba, n);

	if (ret != 0) {
		s->st.io_errors++;
		LOG_WRN("%s: read %u +%u: %d", s->disk, lba, n, ret);
		return -EIO;
	}
	return 0;
}

static int disk_wr(struct kv_store *s, const uint8_t *buf, uint32_t lba, uint32_t n)
{
	int ret = disk_access_write(s->disk, buf, lba, n);

	if (ret != 0) {
		s->st.io_errors++;
		LOG_WRN("%s: write %u +%u: %d", s->disk, lba, n, ret);
		return -EIO;
	}
	return 0;
}

static int disk_sync(struct kv_store *s)
{
	if (disk_access_ioctl(s->disk, DISK_IOCTL_CTRL_SYNC, NULL) != 0) {
		s->st.io_errors++;
		return -EIO;
	}
	return 0;
}

/*
 * fp16 <-> int6, integer arithmetic only (no FPU in the kernel threads
 * of every target).
 */

/* magnitude bits -> m * 2^e, subnormals included */
static void f16_dec(uint16_t mag, uint32_t *m, int32_t *e)
{
	uint32_t ex = (mag >> 10) & 0x1fU;
	uint32_t f = mag & 0x3ffU;

	if (ex == 0U) {
		*m = f;
		*e = -24;
	} else {
		*m = f | 0x400U;
		*e = (int32_t)ex - 25;
	}
}

/* m * 2^e -> fp16 magnitude bits, round to nearest even, saturating */
static uint16_t f16_enc(uint64_t m, int32_t e)
{
	int32_t p, sh, ex;
	uint64_t q;

	if (m == 0U) {
		return 0;
	}
	p = 63 - (int32_t)__builtin_clzll(m);
	ex = e + p + 15;
	sh = p - 10;
	if (ex < 1) {
		/* subnormal: value = q * 2^-24 */
		sh += 1 - ex;
		ex = 0;
	}
	if (sh > 0) {
		uint64_t r, half;

		if (sh >= 64) {
			return 0;
		}
		q = m >> sh;
		r = m & ((1ULL << sh) - 1U);
		half = 1ULL << (sh - 1);
		if (r > half || (r == half && (q & 1U) != 0U)) {
			q++;
		}
	} else {
		q = m << -sh;
	}
	if (ex == 0) {
		/* 1024 after rounding is the smallest normal, same bits */
		return (uint16_t)q;
	}
	if (q == 0x800U) {
		q = 0x400U;
		ex++;
	}
	if (ex >= 31) {
		return 0x7bffU;
	}
	return (uint16_t)(((uint32_t)ex << 10) | ((uint32_t)q & 0x3ffU));
}

/* NaN as 0, infinity as the largest finite value */
static inline uint16_t f16_mag(uint16_t h)
{
	uint16_t mag = h & 0x7fffU;

	if (mag > 0x7c00U) {
		return 0;
	}
	return mag == 0x7c00U ? 0x7bffU : mag;
}

uint32_t kv_q6_size(uint32_t len)
{
	return DIV_ROUND_UP(len / 2U, KV_Q6_BLOCK) * KV_Q6_BLOCK_BYTES;
}

void kv_q6_encode(const uint8_t *in, uint32_t len, uint8_t *out)
{
	uint32_t n = len / 2U;

	for (uint32_t b = 0; b < n; b += KV_Q6_BLOCK, out += KV_Q6_BLOCK_BYTES) {
		uint32_t cnt = MIN(KV_Q6_BLOCK, n - b);
		uint8_t q[KV_Q6_BLOCK] = {0};
		uint16_t max = 0;
		uint32_t mm = 0;
		int32_t em = 0;

		for (uint32_t i = 0; i < cnt; i++) {
			max = MAX(max, f16_mag(sys_get_le16(&in[2U * (b + i)])));
		}
		sys_put_le16(max, out);
		if (max != 0U) {
			f16_dec(max, &mm, &em);
		}
		for (uint32_t i = 0; max != 0U && i < cnt; i++) {
			uint16_t h = sys_get_le16(&in[2U * (b + i)]);
			uint32_t mx;
			int32_t ex;
			uint64_t t, den;
			uint32_t v;

			f16_dec(f16_mag(h), &mx, &ex);
			if (mx == 0U || em - ex > 24) {
				continue;
			}
			/* round(31 * |x| / max) */
			t = ((uint64_t)31U * mx << 24) >> (em - ex);
			den = (uint64_t)mm << 24;
			v = (uint32_t)((t + den / 2U) / den);
			v = MIN(v, 31U);
			q[i] = (uint8_t)(((h & 0x8000U) != 0U) ? (64U - v) & 0x3fU : v);
		}
		for (uint32_t g = 0; g < KV_Q6_BLOCK / 4U; g++) {
			const uint8_t *v = &q[4U * g];
			uint32_t w = v[0] | ((uint32_t)v[1] << 6) | ((uint32_t)v[2] << 12) |
				     ((uint32_t)v[3] << 18);

			out[2U + 3U * g] = (uint8_t)w;
			out[3U + 3U * g] = (uint8_t)(w >> 8);
			out[4U + 3U * g] = (uint8_t)(w >> 16);
		}
	}
}

/* @len: fp16 bytes the block data stands for; at most @size bytes out */
void kv_q6_decode(const uint8_t *in, uint32_t len, uint8_t *out, uint32_t size)
{
	uint32_t n = len / 2U;
	uint32_t pos = 0;

	size = MIN(size, len);
	for (uint32_t b = 0; b < n && pos < size; b += KV_Q6_BLOCK, in += KV_Q6_BLOCK_BYTES) {
		uint16_t max = sys_get_le16(in);
		uint32_t mm = 0;
		int32_t em = 0;

		if (max != 0U) {
			f16_dec(max, &mm, &em);
		}
		for (uint32_t i = 0; i < KV_Q6_BLOCK && b + i < n && pos < size; i++) {
			uint32_t g = i / 4U;
			uint32_t w = in[2U + 3U * g] | ((uint32_t)in[3U + 3U * g] << 8) |
				     ((uint32_t)in[4U + 3U * g] << 16);
			uint32_t q = (w >> (6U * (i % 4U))) & 0x3fU;
			bool neg = q >= 32U;
			uint32_t a = neg ? 64U - q : q;
			uint16_t h = 0;
			uint8_t le[2];

			if (a != 0U && mm != 0U) {
				/* a * max / 31 */
				uint64_t m = (((uint64_t)a * mm << 20) + 15U) / 31U;

				h = f16_enc(m, em - 20);
				if (neg) {
					h |= 0x8000U;
				}
			}
			sys_put_le16(h, le);
			out[pos++] = le[0];
			if (pos < size) {
				out[pos++] = le[1];
			}
		}
	}
}

/*
 * Index
 */
static uint32_t key_hash(const struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen)
{
	uint32_t h = 2166136261U;

	h = (h ^ ns) * 16777619U;
	h = (h ^ klen) * 16777619U;
	for (uint8_t i = 0; i < klen; i++) {
		h = (h ^ key[i]) * 16777619U;
	}
	return h & (s->m.max_keys - 1U);
}

static uint32_t ent_find(const struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen)
{
	for (uint32_t i = s->bucket[key_hash(s, ns, key, klen)]; i != KV_NONE;
	     i = s->ent[i].hnext) {
		const struct kv_ent *e = &s->ent[i];

		if (e->ns == ns && e->klen == klen && memcmp(e->key, key, klen) == 0) {
			return i;
		}
	}
	return KV_NONE;
}

static uint32_t ent_alloc(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen)
{
	uint32_t i = s->free_ent;
	uint32_t h = key_hash(s, ns, key, klen);
	struct kv_ent *e;

	if (i == KV_NONE) {
		return KV_NONE;
	}
	e = &s->ent[i];
	s->free_ent = e->hnext;
	*e = (struct kv_ent){
		.hnext = s->bucket[h],
		.seg = KV_NONE,
		.klen = klen,
		.ns = ns,
		.flags = E_USED,
	};
	memcpy(e->key, key, klen);
	sys_dnode_init(&e->node);
	s->bucket[h] = i;
	s->nent++;
	return i;
}

static inline bool ent_live(const struct kv_ent *e)
{
	return (e->flags & (E_USED | E_TOMB)) == E_USED;
}

static void ent_drop_val(struct kv_store *s, struct kv_ent *e)
{
	if ((e->flags & E_CACHED) != 0U) {
		sys_heap_free(&s->heap, e->val);
		s->cached_bytes -= e->vlen;
		e->val = NULL;
		e->flags &= ~E_CACHED;
	}
	if (sys_dnode_is_linked(&e->node)) {
		sys_dlist_remove(&e->node);
	}
}

static void ent_undirty(struct kv_store *s, struct kv_ent *e)
{
	if ((e->flags & E_DIRTY) != 0U) {
		s->dirty_secs -= rec_secs(s, (e->flags & E_TOMB) != 0U ? 0U : e->vlen);
		s->repl_secs -= e->rsecs;
		e->rsecs = 0;
		e->flags &= ~E_DIRTY;
	}
}

/* a dirty value's old record is cleaned away: no more to replace */
static void ent_forget_old(struct kv_store *s, struct kv_ent *e)
{
	s->m.segs[e->seg].live -= e->dsecs;
	s->live_secs -= e->dsecs;
	s->repl_secs -= e->rsecs;
	e->rsecs = 0;
	e->seg = KV_NONE;
}

static void ent_free(struct kv_store *s, uint32_t i)
{
	struct kv_ent *e = &s->ent[i];
	uint32_t *p = &s->bucket[key_hash(s, e->ns, e->key, e->klen)];

	if (ent_live(e)) {
		s->nkeys[e->ns]--;
	}
	if (e->seg != KV_NONE) {
		s->m.segs[e->seg].live -= e->dsecs;
		s->live_secs -= e->dsecs;
		e->seg = KV_NONE;
	}
	ent_undirty(s, e);
	ent_drop_val(s, e);
	while (*p != i) {
		p = &s->ent[*p].hnext;
	}
	*p = e->hnext;
	e->flags = 0;
	e->hnext = s->free_ent;
	s->free_ent = i;
	s->nent--;
}

static void index_reset(struct kv_store *s)
{
	size_t bsz = (size_t)s->m.max_keys * sizeof(uint32_t);
	size_t esz = (size_t)s->m.max_keys * sizeof(struct kv_ent);
	uint8_t *a = s->m.arena;

	s->bucket = (uint32_t *)a;
	s->ent = (struct kv_ent *)(a + ROUND_UP(bsz, 8));
	for (uint32_t i = 0; i < s->m.max_keys; i++) {
		s->bucket[i] = KV_NONE;
		s->ent[i].flags = 0;
		s->ent[i].hnext = i + 1U < s->m.max_keys ? i + 1U : KV_NONE;
	}
	s->free_ent = 0;
	s->nent = 0;
	memset(s->nkeys, 0, sizeof(s->nkeys));

	s->heap_size = s->m.arena_size - ROUND_UP(bsz, 8) - esz;
	sys_heap_init(&s->heap, a + ROUND_UP(bsz, 8) + esz, s->heap_size);
	sys_dlist_init(&s->lru);
	sys_dlist_init(&s->dirty);
	s->cached_bytes = 0;
	s->dirty_secs = 0;
	s->live_secs = 0;
	s->repl_secs = 0;
}

/*
 * Log
 */
static int stage_flush(struct kv_store *s)
{
	int ret = 0;

	if (s->stage_len != 0U) {
		ret = disk_wr(s, s->m.wbuf, seg_lba(s, s->head, s->stage_off),
			      s->stage_len / s->ss);
	}
	s->stage_off = s->head != KV_NONE ? s->m.segs[s->head].used : 0U;
	s->stage_len = 0;
	return ret;
}

static void seg_hdr(const struct kv_store *s, uint32_t seg, uint8_t *p)
{
	memset(p, 0, s->ss);
	sys_put_le64(SEG_MAGIC, &p[0]);
	sys_put_le64(s->m.segs[seg].seq, &p[8]);
	sys_put_le32(seg, &p[16]);
	sys_put_le32(s->seg_secs, &p[20]);
	sys_put_le32(crc32_ieee(p, 24), &p[24]);
}

static bool seg_hdr_ok(const struct kv_store *s, uint32_t seg, const uint8_t *p)
{
	return sys_get_le64(&p[0]) == SEG_MAGIC && sys_get_le32(&p[16]) == seg &&
	       sys_get_le32(&p[20]) == s->seg_secs && sys_get_le32(&p[24]) == crc32_ieee(p, 24) &&
	       sys_get_le64(&p[8]) != 0U;
}

/* Room for @secs sectors at the head, opening (and cleaning for) a segment */
static int seg_room(struct kv_store *s, uint32_t secs, bool gc)
{
	uint32_t next;
	int ret;

	if (s->head != KV_NONE && s->m.segs[s->head].used + secs <= s->seg_secs) {
		return 0;
	}
	ret = stage_flush(s);
	if (ret != 0) {
		return ret;
	}
	for (uint32_t n = 0; gc && s->nfree <= SEG_RESERVE && n < s->nseg; n++) {
		ret = gc_one(s);
		if (ret != 0) {
			return ret;
		}
		/* cleaning may have left room at the head */
		if (s->m.segs[s->head].used + secs <= s->seg_secs) {
			return 0;
		}
	}
	if (s->nfree == 0U || (gc && s->nfree <= SEG_RESERVE)) {
		return -ENOSPC;
	}
	next = s->head == KV_NONE ? 0U : (s->head + 1U) % s->nseg;
	while (s->m.segs[next].seq != 0U) {
		next = (next + 1U) % s->nseg;
	}
	s->nfree--;
	s->head = next;
	s->m.segs[next] = (struct kv_seg){.seq = ++s->max_seq, .used = 1};
	s->stage_off = 0;
	s->stage_len = s->ss;
	seg_hdr(s, next, s->m.wbuf);
	return 0;
}

/* header of a record, hcrc over the 64 B with the field zero */
static void rec_hdr(const struct kv_store *s, const struct kv_ent *e, uint8_t *p, uint32_t dcrc)
{
	memset(p, 0, KV_REC_HDR);
	sys_put_le32(REC_MAGIC, &p[0]);
	sys_put_le32(e->vlen, &p[8]);
	sys_put_le32(e->olen, &p[12]);
	sys_put_le32(dcrc, &p[16]);
	p[20] = e->ns;
	p[21] = e->klen;
	p[22] = (uint8_t)(((e->flags & E_TOMB) != 0U ? REC_TOMB : 0U) |
			  (e->ns == KV_NS_INT6 ? REC_Q6 : 0U));
	memcpy(&p[24], e->key, e->klen);
	sys_put_le64(s->m.segs[s->head].seq, &p[40]);
	sys_put_le32(crc32_ieee(p, KV_REC_HDR), &p[4]);
}

static bool rec_hdr_ok(const struct kv_store *s, const uint8_t *p, uint64_t seq)
{
	uint8_t h[KV_REC_HDR];

	if (sys_get_le32(&p[0]) != REC_MAGIC || sys_get_le64(&p[40]) != seq ||
	    p[21] == 0U || p[21] > KV_KEY_MAX || p[20] >= KV_NS_COUNT ||
	    sys_get_le32(&p[8]) > s->m.max_value) {
		return false;
	}
	memcpy(h, p, sizeof(h));
	sys_put_le32(0, &h[4]);
	return crc32_ieee(h, sizeof(h)) == sys_get_le32(&p[4]);
}

/* append @secs sectors of a record image to the staging buffer */
static int stage_add(struct kv_store *s, const uint8_t *img, uint32_t secs)
{
	uint32_t bytes = secs * s->ss;

	if (s->stage_len + bytes > s->m.iobuf_size) {
		int ret = stage_flush(s);

		if (ret != 0) {
			return ret;
		}
	}
	if (img != NULL) {
		memcpy(&s->m.wbuf[s->stage_len], img, bytes);
	}
	s->stage_len += bytes;
	s->m.segs[s->head].used += secs;
	return 0;
}

/* point @e at the record just staged at @off of the head */
static void ent_relocate(struct kv_store *s, struct kv_ent *e, uint32_t off, uint32_t secs)
{
	if (e->seg != KV_NONE) {
		s->m.segs[e->seg].live -= e->dsecs;
		s->live_secs -= e->dsecs;
	}
	e->seg = s->head;
	e->off = off;
	e->dsecs = secs;
	s->m.segs[s->head].live += secs;
	s->live_secs += secs;
}

/* Write the dirty value (or tombstone) of entry @i */
static int ent_writeback(struct kv_store *s, uint32_t i)
{
	struct kv_ent *e = &s->ent[i];
	bool tomb = (e->flags & E_TOMB) != 0U;
	uint32_t vlen = tomb ? 0U : e->vlen;
	uint32_t secs = rec_secs(s, vlen);
	uint32_t bytes = secs * s->ss;
	uint32_t off;
	uint8_t *p;
	int ret;

	ret = seg_room(s, secs, true);
	if (ret != 0) {
		return ret;
	}
	/* cleaning may have retired the entry (a tombstone over the oldest) */
	if ((e->flags & (E_USED | E_DIRTY)) != (E_USED | E_DIRTY)) {
		return 0;
	}
	if (s->stage_len + bytes > s->m.iobuf_size) {
		ret = stage_flush(s);
		if (ret != 0) {
			return ret;
		}
	}
	off = s->m.segs[s->head].used;
	p = &s->m.wbuf[s->stage_len];
	if (!tomb) {
		memcpy(p + KV_REC_HDR, e->val, vlen);
	}
	memset(p + KV_REC_HDR + vlen, 0, bytes - KV_REC_HDR - vlen);
	rec_hdr(s, e, p, crc32_ieee(p + KV_REC_HDR, vlen));
	(void)stage_add(s, NULL, secs);

	ent_relocate(s, e, off, secs);
	ent_undirty(s, e);
	if (sys_dnode_is_linked(&e->node)) {
		sys_dlist_remove(&e->node);
	}
	if (!tomb) {
		sys_dlist_append(&s->lru, &e->node);
	}
	s->st.wb_records++;
	s->st.wb_bytes += bytes;
	return 0;
}

/*
 * Clean the oldest segment: the records the index points to go to the
 * head, the rest is dropped. A tombstone there is the oldest record of
 * its key, nothing older can come back: dropped with its index entry.
 */
static int gc_one(struct kv_store *s)
{
	uint32_t old = KV_NONE;
	uint32_t off;
	uint64_t seq;
	int ret;

	for (uint32_t i = 0; i < s->nseg; i++) {
		if (s->m.segs[i].seq != 0U && i != s->head &&
		    (old == KV_NONE || s->m.segs[i].seq < s->m.segs[old].seq)) {
			old = i;
		}
	}
	if (old == KV_NONE) {
		return -ENOSPC;
	}
	seq = s->m.segs[old].seq;
	s->st.gc_runs++;
	LOG_DBG("cleaning segment %u (seq %llu, %u/%u live)", old, (unsigned long long)seq,
		s->m.segs[old].live, s->m.segs[old].used);

	for (off = 1; off < s->m.segs[old].used;) {
		uint8_t *p = s->m.rbuf;
		uint32_t vlen, secs, i, at;
		struct kv_ent *e;

		ret = disk_rd(s, p, seg_lba(s, old, off), 1);
		if (ret != 0) {
			return ret;
		}
		if (!rec_hdr_ok(s, p, seq)) {
			break;
		}
		vlen = sys_get_le32(&p[8]);
		secs = rec_secs(s, vlen);
		i = ent_find(s, p[20], &p[24], p[21]);
		e = i != KV_NONE ? &s->ent[i] : NULL;
		if (e == NULL || e->seg != old || e->off != off) {
			off += secs;
			continue;
		}
		if ((e->flags & (E_DIRTY | E_TOMB)) != 0U) {
			/*
			 * An old version under a dirty value: just gone. A
			 * tombstone, written or pending: nothing older left.
			 */
			if ((e->flags & E_TOMB) != 0U) {
				ent_free(s, i);
			} else {
				ent_forget_old(s, e);
			}
			s->st.gc_dropped++;
			off += secs;
			continue;
		}
		/* live value: copy as it is, under the head's sequence */
		ret = disk_rd(s, p, seg_lba(s, old, off), secs);
		if (ret != 0) {
			return ret;
		}
		ret = seg_room(s, secs, false);
		if (ret != 0) {
			return ret;
		}
		sys_put_le64(s->m.segs[s->head].seq, &p[40]);
		sys_put_le32(0, &p[4]);
		sys_put_le32(crc32_ieee(p, KV_REC_HDR), &p[4]);
		at = s->m.segs[s->head].used;
		ret = stage_add(s, p, secs);
		if (ret != 0) {
			return ret;
		}
		ent_relocate(s, e, at, secs);
		s->st.gc_copied++;
		off += secs;
	}

	/* the copies are on the disk before the old header goes */
	ret = stage_flush(s);
	if (ret == 0) {
		ret = disk_sync(s);
	}
	if (ret != 0) {
		return ret;
	}
	memset(s->m.rbuf, 0, s->ss);
	ret = disk_wr(s, s->m.rbuf, seg_lba(s, old, 0), 1);
	if (ret != 0) {
		return ret;
	}
	/* records past a damaged header: what pointed there is gone */
	for (uint32_t i = 0; s->m.segs[old].live != 0U && i < s->m.max_keys; i++) {
		struct kv_ent *e = &s->ent[i];

		if ((e->flags & E_USED) == 0U || e->seg != old) {
			continue;
		}
		if ((e->flags & (E_DIRTY | E_TOMB)) == E_DIRTY) {
			ent_forget_old(s, e);
		} else {
			if ((e->flags & E_TOMB) == 0U) {
				LOG_ERR("segment %u: record at %u lost", old, e->off);
			}
			ent_free(s, i);
		}
	}
	s->m.segs[old] = (struct kv_seg){0};
	s->nfree++;
	return 0;
}

/*
 * Cache
 */
static void *cache_alloc(struct kv_store *s, uint32_t size)
{
	size = MAX(size, 1U);
	for (;;) {
		void *p = sys_heap_alloc(&s->heap, size);
		sys_dnode_t *n;

		if (p != NULL) {
			return p;
		}
		n = sys_dlist_peek_head(&s->lru);
		if (n != NULL) {
			struct kv_ent *e = CONTAINER_OF(n, struct kv_ent, node);

			ent_drop_val(s, e);
			s->st.evictions++;
			continue;
		}
		n = sys_dlist_peek_head(&s->dirty);
		if (n == NULL) {
			return NULL;
		}
		if (ent_writeback(s, (uint32_t)(CONTAINER_OF(n, struct kv_ent, node) - s->ent)) !=
		    0) {
			return NULL;
		}
	}
}

static void mark_dirty(struct kv_store *s, struct kv_ent *e)
{
	if (sys_dnode_is_linked(&e->node)) {
		sys_dlist_remove(&e->node);
	}
	e->flags |= E_DIRTY;
	e->dirty_ms = k_uptime_get_32();
	s->dirty_secs += rec_secs(s, (e->flags & E_TOMB) != 0U ? 0U : e->vlen);
	/* the record on the disk goes when this one is written */
	e->rsecs = e->seg != KV_NONE ? e->dsecs : 0U;
	s->repl_secs += e->rsecs;
	sys_dlist_append(&s->dirty, &e->node);
}

static inline bool key_ok(uint8_t ns, uint8_t klen)
{
	return ns < KV_NS_COUNT && klen != 0U && klen <= KV_KEY_MAX;
}

void kv_init(struct kv_store *s, const struct kv_mem *m)
{
	memset(s, 0, sizeof(*s));
	s->m = *m;
	s->head = KV_NONE;
}

/*
 * Segments less the free reserve and the head, each less what the largest
 * record may leave unused at its end: what is accepted always fits.
 */
static uint64_t cap_secs(const struct kv_store *s)
{
	return (uint64_t)(s->nseg - SEG_RESERVE - 1U) *
	       (s->seg_secs - 1U - (rec_secs(s, s->m.max_value) - 1U));
}

uint64_t kv_capacity(const struct kv_store *s)
{
	return s->open ? cap_secs(s) * s->ss : 0U;
}

/* sectors in use once every dirty value is written */
static inline uint64_t used_secs(const struct kv_store *s)
{
	return s->live_secs + s->dirty_secs - s->repl_secs;
}

/* what @e adds to used_secs(): a pending record, or the one on the disk */
static inline uint32_t ent_used(const struct kv_store *s, const struct kv_ent *e)
{
	if ((e->flags & E_DIRTY) != 0U) {
		return rec_secs(s, (e->flags & E_TOMB) != 0U ? 0U : e->vlen);
	}
	return e->seg != KV_NONE ? e->dsecs : 0U;
}

uint64_t kv_used(const struct kv_store *s)
{
	return used_secs(s) * s->ss;
}

int kv_put(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen,
	   const uint8_t *val, uint32_t len, uint32_t opts)
{
	uint32_t i, vlen;
	struct kv_ent *e;
	uint8_t *p;

	if (!key_ok(ns, klen)) {
		return -EINVAL;
	}
	if (len > s->m.max_value || (ns == KV_NS_INT6 && (len & 1U) != 0U)) {
		return -EMSGSIZE;
	}
	vlen = ns == KV_NS_INT6 ? kv_q6_size(len) : len;
	i = ent_find(s, ns, key, klen);
	if (i != KV_NONE && !ent_live(&s->ent[i])) {
		if ((opts & KV_PUT_MUST_EXIST) != 0U) {
			return -ENOENT;
		}
	} else if (i == KV_NONE && (opts & KV_PUT_MUST_EXIST) != 0U) {
		return -ENOENT;
	} else if (i != KV_NONE && (opts & KV_PUT_MUST_NOT_EXIST) != 0U) {
		return -EEXIST;
	}
	/* an overwrite gives back what the key holds now */
	if (used_secs(s) - (i != KV_NONE ? ent_used(s, &s->ent[i]) : 0U) + rec_secs(s, vlen) >
	    cap_secs(s)) {
		return -ENOSPC;
	}

	p = cache_alloc(s, vlen);
	if (p == NULL) {
		return -ENOMEM;
	}
	if (ns == KV_NS_INT6) {
		kv_q6_encode(val, len, p);
	} else {
		memcpy(p, val, len);
	}
	/* the allocation may have cleaned a segment: look again */
	i = ent_find(s, ns, key, klen);
	if (i == KV_NONE) {
		i = ent_alloc(s, ns, key, klen);
		if (i == KV_NONE) {
			sys_heap_free(&s->heap, p);
			return -ENOMEM;
		}
	}
	e = &s->ent[i];
	if (!ent_live(e)) {
		s->nkeys[ns]++;
	}
	ent_undirty(s, e);
	ent_drop_val(s, e);
	e->flags = (uint8_t)((e->flags & ~E_TOMB) | E_CACHED);
	e->val = p;
	e->vlen = vlen;
	e->olen = len;
	s->cached_bytes += vlen;
	s->st.puts++;
	s->st.in_bytes += len;
	s->st.stored_bytes += vlen;
	mark_dirty(s, e);
	return 0;
}

int kv_get(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen, uint8_t *out,
	   uint32_t size, uint32_t *len)
{
	uint32_t i;
	struct kv_ent *e;

	if (!key_ok(ns, klen)) {
		return -EINVAL;
	}
	i = ent_find(s, ns, key, klen);
	if (i == KV_NONE || !ent_live(&s->ent[i])) {
		return -ENOENT;
	}
	e = &s->ent[i];
	s->st.gets++;
	if ((e->flags & E_CACHED) == 0U) {
		uint32_t secs = rec_secs(s, e->vlen);
		uint8_t *rec = s->m.rbuf;
		uint8_t *p;
		int ret;

		s->st.misses++;
		/* room first: making it may write and clean, through rbuf */
		p = cache_alloc(s, e->vlen);
		if (p == NULL) {
			return -ENOMEM;
		}
		ret = disk_rd(s, rec, seg_lba(s, e->seg, e->off), secs);
		if (ret == 0 && (!rec_hdr_ok(s, rec, s->m.segs[e->seg].seq) ||
				 sys_get_le32(&rec[16]) != crc32_ieee(rec + KV_REC_HDR, e->vlen))) {
			s->st.crc_errors++;
			ret = -EBADMSG;
		}
		if (ret != 0) {
			sys_heap_free(&s->heap, p);
			return ret;
		}
		memcpy(p, rec + KV_REC_HDR, e->vlen);
		e->val = p;
		e->flags |= E_CACHED;
		s->cached_bytes += e->vlen;
		sys_dlist_append(&s->lru, &e->node);
	} else {
		s->st.hits++;
		if ((e->flags & E_DIRTY) == 0U) {
			/* most recently used to the tail */
			sys_dlist_remove(&e->node);
			sys_dlist_append(&s->lru, &e->node);
		}
	}
	if (ns == KV_NS_INT6) {
		kv_q6_decode(e->val, e->olen, out, size);
	} else {
		memcpy(out, e->val, MIN(size, e->olen));
	}
	*len = e->olen;
	return 0;
}

int kv_del(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen, bool must_exist)
{
	uint32_t i;
	struct kv_ent *e;

	if (!key_ok(ns, klen)) {
		return -EINVAL;
	}
	i = ent_find(s, ns, key, klen);
	if (i == KV_NONE || !ent_live(&s->ent[i])) {
		return must_exist ? -ENOENT : 0;
	}
	e = &s->ent[i];
	s->st.dels++;
	if (e->seg == KV_NONE) {
		/* never written: forget it */
		ent_free(s, i);
		return 0;
	}
	s->nkeys[ns]--;
	ent_undirty(s, e);
	ent_drop_val(s, e);
	e->flags |= E_TOMB;
	e->vlen = 0;
	e->olen = 0;
	mark_dirty(s, e);
	return 0;
}

int kv_exist(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen)
{
	uint32_t i;

	if (!key_ok(ns, klen)) {
		return -EINVAL;
	}
	i = ent_find(s, ns, key, klen);
	return i != KV_NONE && ent_live(&s->ent[i]) ? 0 : -ENOENT;
}

uint32_t kv_list(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen,
		 uint8_t *out, uint32_t size)
{
	uint32_t start = 0, pos = 4, nrk = 0;

	if (size < 4U) {
		return 0;
	}
	if (klen != 0U && key_ok(ns, klen)) {
		uint32_t i = ent_find(s, ns, key, klen);

		if (i != KV_NONE) {
			start = i;
		}
	}
	for (uint32_t i = start; i < s->m.max_keys; i++) {
		const struct kv_ent *e = &s->ent[i];
		uint32_t need;

		if (!ent_live(e) || e->ns != ns) {
			continue;
		}
		need = ROUND_UP(2U + e->klen, 4U);
		if (pos + need > size) {
			break;
		}
		memset(&out[pos], 0, need);
		sys_put_le16(e->klen, &out[pos]);
		memcpy(&out[pos + 2U], e->key, e->klen);
		pos += need;
		nrk++;
	}
	sys_put_le32(nrk, out);
	return pos;
}

static int wb_some(struct kv_store *s, uint32_t max, bool all)
{
	uint32_t now = k_uptime_get_32();
	bool pressure = s->cached_bytes > s->heap_size / 2U;
	uint32_t n = 0;
	int ret = 0;

	while (all || n < max) {
		sys_dnode_t *d = sys_dlist_peek_head(&s->dirty);
		struct kv_ent *e;

		if (d == NULL) {
			break;
		}
		e = CONTAINER_OF(d, struct kv_ent, node);
		if (!all && !pressure && (int32_t)(now - e->dirty_ms) < (int32_t)s->m.wb_delay_ms) {
			break;
		}
		ret = ent_writeback(s, (uint32_t)(e - s->ent));
		if (ret != 0) {
			break;
		}
		n++;
	}
	if (n != 0U || all) {
		int r = stage_flush(s);

		if (ret == 0) {
			ret = r;
		}
	}
	return ret;
}

void kv_idle(struct kv_store *s)
{
	if (s->open && !sys_dlist_is_empty(&s->dirty)) {
		(void)wb_some(s, WB_SLICE, false);
	}
}

int kv_flush(struct kv_store *s)
{
	int ret;

	if (!s->open) {
		return 0;
	}
	ret = wb_some(s, 0, true);
	if (ret == 0) {
		ret = disk_sync(s);
	}
	return ret;
}

/*
 * Open: GPT, segment headers, replay
 */
static int gpt_find(struct kv_store *s, uint32_t count)
{
	uint8_t *p = s->m.rbuf;
	uint64_t ent_lba, first, last;
	uint32_t n, esz, off;
	int ret;

	ret = disk_rd(s, p, 1, 1);
	if (ret != 0) {
		return ret;
	}
	if (memcmp(p, "EFI PART", 8) != 0) {
		LOG_ERR("%s: no GPT", s->disk);
		return -ENOENT;
	}
	ent_lba = sys_get_le64(&p[72]);
	n = sys_get_le32(&p[80]);
	esz = sys_get_le32(&p[84]);
	if (s->part == 0U || s->part > n || esz < 128U || esz > s->ss || (s->ss % esz) != 0U) {
		LOG_ERR("%s: GPT has no partition %u", s->disk, s->part);
		return -ENOENT;
	}
	off = (s->part - 1U) * esz;
	ret = disk_rd(s, p, (uint32_t)(ent_lba + off / s->ss), 1);
	if (ret != 0) {
		return ret;
	}
	p += off % s->ss;
	first = sys_get_le64(&p[32]);
	last = sys_get_le64(&p[40]);
	if (sys_get_le64(&p[0]) == 0U && sys_get_le64(&p[8]) == 0U) {
		LOG_ERR("%s: GPT partition %u unused", s->disk, s->part);
		return -ENOENT;
	}
	if (first == 0U || last < first || last >= count) {
		LOG_ERR("%s: partition %u: LBA %llu-%llu", s->disk, s->part,
			(unsigned long long)first, (unsigned long long)last);
		return -EINVAL;
	}
	s->part_lba = (uint32_t)first;
	s->part_secs = (uint32_t)(last - first + 1U);
	return 0;
}

static void replay_rec(struct kv_store *s, uint32_t seg, uint32_t off, const uint8_t *p,
		       uint32_t secs)
{
	uint8_t ns = p[20], klen = p[21];
	bool tomb = (p[22] & REC_TOMB) != 0U;
	uint32_t i = ent_find(s, ns, &p[24], klen);
	struct kv_ent *e;

	if (i == KV_NONE) {
		if (tomb) {
			/* nothing older of the key: a dead record */
			return;
		}
		i = ent_alloc(s, ns, &p[24], klen);
		if (i == KV_NONE) {
			LOG_ERR("more keys on the disk than the index holds (%u)", s->m.max_keys);
			return;
		}
	}
	e = &s->ent[i];
	if (e->seg != KV_NONE) {
		s->m.segs[e->seg].live -= e->dsecs;
		s->live_secs -= e->dsecs;
	}
	if (ent_live(e) && tomb) {
		s->nkeys[ns]--;
	} else if (!ent_live(e) && !tomb) {
		s->nkeys[ns]++;
	}
	e->flags = (uint8_t)(E_USED | (tomb ? E_TOMB : 0U));
	e->vlen = tomb ? 0U : sys_get_le32(&p[8]);
	e->olen = tomb ? 0U : sys_get_le32(&p[12]);
	e->seg = seg;
	e->off = off;
	e->dsecs = secs;
	s->m.segs[seg].live += secs;
	s->live_secs += secs;
}

static int replay_seg(struct kv_store *s, uint32_t seg, bool newest)
{
	uint64_t seq = s->m.segs[seg].seq;
	uint32_t off = 1;

	while (off < s->seg_secs) {
		uint8_t *p = s->m.rbuf;
		uint32_t vlen, secs;
		int ret;

		ret = disk_rd(s, p, seg_lba(s, seg, off), 1);
		if (ret != 0) {
			return ret;
		}
		if (!rec_hdr_ok(s, p, seq)) {
			break;
		}
		vlen = sys_get_le32(&p[8]);
		secs = rec_secs(s, vlen);
		if (off + secs > s->seg_secs) {
			break;
		}
		if (newest && vlen != 0U) {
			/* a write torn by a power cut is at the head */
			ret = disk_rd(s, p, seg_lba(s, seg, off), secs);
			if (ret != 0) {
				return ret;
			}
			if (sys_get_le32(&p[16]) != crc32_ieee(p + KV_REC_HDR, vlen)) {
				LOG_WRN("segment %u: torn record at %u, log ends there", seg, off);
				break;
			}
		}
		replay_rec(s, seg, off, p, secs);
		off += secs;
	}
	s->m.segs[seg].used = off;
	return 0;
}

int kv_open(struct kv_store *s, const char *disk, uint8_t part)
{
	uint32_t count = 0, ss = 0, nvalid = 0;
	uint64_t last_seq = 0;
	int ret;

	s->disk = disk;
	s->part = part;
	s->open = false;

	ret = disk_access_init(disk);
	if (ret == 0) {
		ret = disk_access_ioctl(disk, DISK_IOCTL_GET_SECTOR_COUNT, &count);
	}
	if (ret == 0) {
		ret = disk_access_ioctl(disk, DISK_IOCTL_GET_SECTOR_SIZE, &ss);
	}
	if (ret != 0 || count == 0U) {
		return -ENODEV;
	}
	if (ss < 512U || ss > 4096U || !IS_POWER_OF_TWO(ss) || (s->m.seg_bytes % ss) != 0U ||
	    s->m.iobuf_size < KV_IOBUF_SIZE(s->m.max_value)) {
		LOG_ERR("%s: %u B sectors, segment %u B: unusable", disk, ss, s->m.seg_bytes);
		return -EINVAL;
	}
	if (!IS_POWER_OF_TWO(s->m.max_keys) ||
	    s->m.arena_size < ROUND_UP((size_t)s->m.max_keys * sizeof(uint32_t), 8) +
				      (size_t)s->m.max_keys * sizeof(struct kv_ent) + 65536U) {
		LOG_ERR("arena of %zu B too small for %u keys", s->m.arena_size, s->m.max_keys);
		return -EINVAL;
	}
	s->ss = ss;
	ret = gpt_find(s, count);
	if (ret != 0) {
		return ret;
	}
	s->seg_secs = s->m.seg_bytes / ss;
	if (rec_secs(s, s->m.max_value) + 1U > s->seg_secs) {
		LOG_ERR("segment of %u B too small for %u B values", s->m.seg_bytes,
			s->m.max_value);
		return -EINVAL;
	}
	s->nseg = MIN(s->part_secs / s->seg_secs, s->m.max_segs);
	if (s->nseg < SEG_RESERVE + 2U) {
		LOG_ERR("%s: partition %u too small (%u segments)", disk, part, s->nseg);
		return -EINVAL;
	}

	index_reset(s);
	s->head = KV_NONE;
	s->max_seq = 0;
	s->nfree = 0;
	for (uint32_t i = 0; i < s->nseg; i++) {
		ret = disk_rd(s, s->m.rbuf, seg_lba(s, i, 0), 1);
		if (ret != 0) {
			return ret;
		}
		s->m.segs[i] = (struct kv_seg){0};
		if (seg_hdr_ok(s, i, s->m.rbuf)) {
			s->m.segs[i].seq = sys_get_le64(&s->m.rbuf[8]);
			s->max_seq = MAX(s->max_seq, s->m.segs[i].seq);
			nvalid++;
		} else {
			s->nfree++;
		}
	}

	/* replay oldest first: the later record of a key wins */
	for (uint32_t k = 0; k < nvalid; k++) {
		uint32_t pick = KV_NONE;

		for (uint32_t i = 0; i < s->nseg; i++) {
			uint64_t q = s->m.segs[i].seq;

			if (q > last_seq && (pick == KV_NONE || q < s->m.segs[pick].seq)) {
				pick = i;
			}
		}
		if (pick == KV_NONE) {
			break;
		}
		last_seq = s->m.segs[pick].seq;
		ret = replay_seg(s, pick, k + 1U == nvalid);
		if (ret != 0) {
			return ret;
		}
		s->head = pick;
	}
	s->stage_off = s->head != KV_NONE ? s->m.segs[s->head].used : 0U;
	s->stage_len = 0;
	s->open = true;

	LOG_INF("%s partition %u: %u segments x %u KiB, %u in use, %u keys + %u int6 keys "
		"(%llu KiB), index %u keys, cache %zu KiB",
		disk, part, s->nseg, s->m.seg_bytes / 1024U, nvalid, s->nkeys[KV_NS_PLAIN],
		s->nkeys[KV_NS_INT6], (unsigned long long)(s->live_secs * ss / 1024U),
		s->m.max_keys, s->heap_size / 1024U);
	return 0;
}

int kv_format(struct kv_store *s)
{
	int ret = 0;

	if (s->ss == 0U || s->nseg == 0U) {
		return -ENODEV;
	}
	memset(s->m.rbuf, 0, s->ss);
	for (uint32_t i = 0; i < s->nseg && ret == 0; i++) {
		ret = disk_wr(s, s->m.rbuf, seg_lba(s, i, 0), 1);
	}
	if (ret == 0) {
		ret = disk_sync(s);
	}
	index_reset(s);
	for (uint32_t i = 0; i < s->nseg; i++) {
		s->m.segs[i] = (struct kv_seg){0};
	}
	s->nfree = s->nseg;
	s->head = KV_NONE;
	s->max_seq = 0;
	s->stage_off = 0;
	s->stage_len = 0;
	memset(&s->st, 0, sizeof(s->st));
	return ret;
}
