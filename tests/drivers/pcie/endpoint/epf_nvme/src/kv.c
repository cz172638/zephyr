/*
 * Copyright (c) 2026 Jiri Kastner
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Key Value command set namespaces (4: values as given, 5: fp16 as int6)
 * on a RAM disk with a GPT, as a host that enabled the I/O command sets
 * sees them; the store itself reopened from the disk.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/sys/byteorder.h>

#include "host.h"
#include "pcie_epf_nvme_kv.h"

#define NS_KV  4
#define NS_Q6  5
#define MDTS   (CONFIG_PCIE_EPF_NVME_MDTS_KB * 1024U)

#define PART_LBA  2048U
#define PART_SECS 6144U
/* 24 segments of 255 + 1 sectors; values of 32 KiB take 65 */
#define SEG_SECS  256U
#define CAPACITY  (22U * (SEG_SECS - 1U - 64U) * 512U)

void kv_disk_prepare(void)
{
	static uint8_t sec[512];
	static bool done;

	if (done) {
		return;
	}
	done = true;
	zassert_ok(disk_access_init("KVD"));
	/* old segment headers from an earlier run of the RAM disk: none */
	memset(sec, 0, sizeof(sec));
	for (uint32_t lba = 0; lba < 8192U; lba += 128U) {
		zassert_ok(disk_access_write("KVD", sec, lba, 1));
	}
	/* only what the store reads: header, entry 2 */
	memcpy(sec, "EFI PART", 8);
	sys_put_le32(0x00010000, &sec[8]);
	sys_put_le32(92, &sec[12]);
	sys_put_le64(1, &sec[24]);
	sys_put_le64(8191, &sec[32]);
	sys_put_le64(34, &sec[40]);
	sys_put_le64(8158, &sec[48]);
	sys_put_le64(2, &sec[72]);
	sys_put_le32(128, &sec[80]);
	sys_put_le32(128, &sec[84]);
	zassert_ok(disk_access_write("KVD", sec, 1, 1));
	memset(sec, 0, sizeof(sec));
	/* basic data partition type, first and last LBA */
	memcpy(&sec[128], "\xa2\xa0\xd0\xeb\xe5\xb9\x33\x44\x87\xc0\x68\xb6\xb7\x26\x99\xc7", 16);
	sec[128 + 16] = 1;
	sys_put_le64(PART_LBA, &sec[128 + 32]);
	sys_put_le64(PART_LBA + PART_SECS - 1U, &sec[128 + 40]);
	zassert_ok(disk_access_write("KVD", sec, 2, 1));
}

/* PRP1/PRP2 or a PRP list for @len bytes of the contiguous host buffer @pci */
static void set_buf(struct nvme_sqe *e, uint64_t pci, uint32_t len)
{
	uint64_t *l = host_ptr(PRPL);
	uint32_t pages = DIV_ROUND_UP((uint32_t)(pci & 0xfffU) + len, 4096U);

	if (pages <= 1U) {
		set_prp(e, pci, 0);
	} else if (pages == 2U) {
		set_prp(e, pci, (pci & ~0xfffULL) + 4096U);
	} else {
		for (uint32_t i = 1; i < pages; i++) {
			l[i - 1U] = (pci & ~0xfffULL) + 4096U * i;
		}
		set_prp(e, pci, PRPL);
	}
}

static void set_key(struct nvme_sqe *e, const char *key)
{
	uint8_t k[16] = {0};
	size_t n = strlen(key);

	memcpy(k, key, n);
	e->dw[2] = sys_get_le32(&k[0]);
	e->dw[3] = sys_get_le32(&k[4]);
	e->dw[14] = sys_get_le32(&k[8]);
	e->dw[15] = sys_get_le32(&k[12]);
	e->dw[11] = (e->dw[11] & ~0xffU) | (uint32_t)n;
}

static int kv_store_cmd(uint32_t nsid, const char *key, const void *val, uint32_t len,
			uint32_t opts)
{
	struct nvme_sqe e = cmd(NVME_KV_STORE, nsid);

	memcpy(host_ptr(DATA), val, len);
	set_buf(&e, DATA, len);
	e.dw[10] = len;
	e.dw[11] = opts;
	set_key(&e, key);
	return io(&e);
}

static int kv_retrieve_cmd(uint32_t nsid, const char *key, uint32_t size, uint32_t *len)
{
	struct nvme_sqe e = cmd(NVME_KV_RETRIEVE, nsid);

	memset(host_ptr(DATA2), 0xee, MDTS);
	set_buf(&e, DATA2, size);
	e.dw[10] = size;
	set_key(&e, key);
	return io_dw0(&e, len);
}

static int kv_simple(uint8_t opc, uint32_t nsid, const char *key)
{
	struct nvme_sqe e = cmd(opc, nsid);

	set_key(&e, key);
	return io(&e);
}

static int kv_flush_cmd(uint32_t nsid)
{
	struct nvme_sqe e = cmd(NVME_CMD_FLUSH, nsid);

	return io(&e);
}

static void fill(uint8_t *p, size_t len, uint32_t seed)
{
	for (size_t i = 0; i < len; i++) {
		p[i] = (uint8_t)(seed * 13U + i * 7U + (i >> 8));
	}
}

static void before(void *f)
{
	ARG_UNUSED(f);
	fake_bme = true;
	ctrl_on_css(NVME_CC_CSS_IOCS);
	io_queues_up();
}

ZTEST(epf_nvme_kv, test_identify_kv)
{
	uint8_t *p = host_ptr(IDBUF);
	uint32_t *list = host_ptr(IDBUF);
	struct nvme_sqe e;

	/* every active namespace with CC.CSS 110b */
	e = cmd(NVME_ADM_IDENTIFY, 0);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_NS_ACTIVE_LIST;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(list[0], 1);
	zassert_equal(list[1], 2);
	zassert_equal(list[2], NS_KV);
	zassert_equal(list[3], NS_Q6);
	zassert_equal(list[4], 0);

	/* the ones of the KV command set */
	e = cmd(NVME_ADM_IDENTIFY, 0);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_CS_NS_ACTIVE;
	e.dw[11] = (uint32_t)NVME_CSI_KV << 24;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(list[0], NS_KV);
	zassert_equal(list[1], NS_Q6);
	zassert_equal(list[2], 0);

	e = cmd(NVME_ADM_IDENTIFY, NS_Q6);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_NS_DESC_LIST;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(p[20], NVME_NIDT_CSI);
	zassert_equal(p[24], NVME_CSI_KV);

	/* command set independent: ready */
	e = cmd(NVME_ADM_IDENTIFY, NS_KV);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_CSI_NS;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(p[NVME_IDCSI_NSTAT], 1);

	/* KV namespace structure: 24 segments less 2, less packing loss */
	e = cmd(NVME_ADM_IDENTIFY, NS_KV);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_CS_NS;
	e.dw[11] = (uint32_t)NVME_CSI_KV << 24;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(sys_get_le64(&p[NVME_IDKV_NSZE]), CAPACITY);
	zassert_equal(p[NVME_IDKV_NKVF], 0);
	zassert_equal(sys_get_le16(&p[NVME_IDKV_KVF0 + NVME_KVF_KML]), 16);
	zassert_equal(sys_get_le32(&p[NVME_IDKV_KVF0 + NVME_KVF_VML]), MDTS);
	zassert_equal(sys_get_le32(&p[NVME_IDKV_KVF0 + NVME_KVF_MNK]), 256);

	/* NVM structure of a KV namespace: no */
	e.dw[11] = 0;
	zassert_equal(admin(&e, NULL), NVME_SC_INVALID_FIELD | NVME_STATUS_DNR);

	e = cmd(NVME_ADM_IDENTIFY, 0);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_IOCS;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(sys_get_le64(p), 0x3);

	/* effects of the KV command set (Linux reads it per namespace CSI) */
	e = cmd(NVME_ADM_GET_LOG, 0);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = ((4096U / 4U - 1U) << 16) | NVME_LOG_EFFECTS;
	e.dw[14] = (uint32_t)NVME_CSI_KV << 24;
	zassert_equal(admin(&e, NULL), 0);
	zassert_true(sys_get_le32(&p[NVME_EFFECTS_IOCS + 4U * NVME_KV_STORE]) &
		     NVME_EFFECTS_CSUPP);
	zassert_true(sys_get_le32(&p[NVME_EFFECTS_IOCS + 4U * NVME_KV_EXIST]) &
		     NVME_EFFECTS_CSUPP);
	zassert_equal(sys_get_le32(&p[NVME_EFFECTS_IOCS + 4U * NVME_CMD_WRITE_ZEROES]), 0);

	e = cmd(NVME_ADM_SET_FEAT, 0);
	e.dw[10] = NVME_FEAT_IOCS_PROFILE;
	e.dw[11] = 1;
	zassert_equal(admin(&e, NULL), NVME_SC_IOCS_COMBINATION | NVME_STATUS_DNR);
}

ZTEST(epf_nvme_kv, test_store_retrieve)
{
	static uint8_t val[8192];
	uint8_t *got = host_ptr(DATA2);
	uint32_t len = 0;

	fill(val, sizeof(val), 1);
	zassert_equal(kv_store_cmd(NS_KV, "alpha", val, sizeof(val), 0), 0);
	zassert_equal(kv_retrieve_cmd(NS_KV, "alpha", MDTS, &len), 0);
	zassert_equal(len, sizeof(val));
	zassert_mem_equal(got, val, sizeof(val));

	/* a smaller buffer: the start of the value, DW0 the whole size */
	zassert_equal(kv_retrieve_cmd(NS_KV, "alpha", 100, &len), 0);
	zassert_equal(len, sizeof(val));
	zassert_mem_equal(got, val, 100);
	zassert_equal(got[100], 0xee);

	/* key spaces are separate; keys of every length */
	zassert_equal(kv_simple(NVME_KV_EXIST, NS_KV, "alpha"), 0);
	zassert_equal(kv_simple(NVME_KV_EXIST, NS_Q6, "alpha"),
		      NVME_SC_KV_NO_KEY | NVME_STATUS_DNR);
	zassert_equal(kv_store_cmd(NS_KV, "a", "1", 1, 0), 0);
	zassert_equal(kv_store_cmd(NS_KV, "0123456789abcdef", "16", 2, 0), 0);
	zassert_equal(kv_retrieve_cmd(NS_KV, "0123456789abcdef", 16, &len), 0);
	zassert_equal(len, 2);
	zassert_mem_equal(got, "16", 2);
	zassert_equal(kv_retrieve_cmd(NS_KV, "0123456789abcde", 16, &len),
		      NVME_SC_KV_NO_KEY | NVME_STATUS_DNR);

	/* empty value */
	zassert_equal(kv_store_cmd(NS_KV, "empty", NULL, 0, 0), 0);
	zassert_equal(kv_retrieve_cmd(NS_KV, "empty", 16, &len), 0);
	zassert_equal(len, 0);

	/* overwrite with a different size */
	zassert_equal(kv_store_cmd(NS_KV, "alpha", "short", 5, 0), 0);
	zassert_equal(kv_retrieve_cmd(NS_KV, "alpha", MDTS, &len), 0);
	zassert_equal(len, 5);
	zassert_mem_equal(got, "short", 5);
}

ZTEST(epf_nvme_kv, test_options_and_errors)
{
	struct nvme_sqe e;
	uint32_t len;

	zassert_equal(kv_store_cmd(NS_KV, "opt", "x", 1, NVME_KV_STORE_MUST_EXIST),
		      NVME_SC_KV_NO_KEY | NVME_STATUS_DNR);
	zassert_equal(kv_store_cmd(NS_KV, "opt", "x", 1, NVME_KV_STORE_MUST_NOT_EXIST), 0);
	zassert_equal(kv_store_cmd(NS_KV, "opt", "y", 1, NVME_KV_STORE_MUST_NOT_EXIST),
		      NVME_SC_KV_KEY_EXISTS | NVME_STATUS_DNR);
	zassert_equal(kv_store_cmd(NS_KV, "opt", "z", 1, NVME_KV_STORE_MUST_EXIST), 0);
	zassert_equal(kv_retrieve_cmd(NS_KV, "opt", 4, &len), 0);
	zassert_equal(*(uint8_t *)host_ptr(DATA2), 'z');

	/* key size 0 */
	zassert_equal(kv_store_cmd(NS_KV, "", "x", 1, 0), NVME_SC_KV_KEY_SIZE | NVME_STATUS_DNR);
	/* larger than the MDTS */
	e = cmd(NVME_KV_STORE, NS_KV);
	set_key(&e, "big");
	e.dw[10] = MDTS + 1U;
	zassert_equal(io(&e), NVME_SC_KV_VALUE_SIZE | NVME_STATUS_DNR);
	/* fp16 is two bytes */
	zassert_equal(kv_store_cmd(NS_Q6, "odd", "abc", 3, 0),
		      NVME_SC_KV_VALUE_SIZE | NVME_STATUS_DNR);

	/* delete: of a missing key fine unless the KV config feature says so */
	zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, "opt"), 0);
	zassert_equal(kv_simple(NVME_KV_EXIST, NS_KV, "opt"), NVME_SC_KV_NO_KEY | NVME_STATUS_DNR);
	zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, "opt"), 0);
	e = cmd(NVME_ADM_SET_FEAT, 0);
	e.dw[10] = NVME_FEAT_KV_CONFIG;
	e.dw[11] = 1;
	zassert_equal(admin(&e, NULL), 0);
	zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, "opt"), NVME_SC_KV_NO_KEY | NVME_STATUS_DNR);

	/* NVM commands on a KV namespace */
	e = cmd(NVME_CMD_READ, NS_KV);
	set_prp(&e, DATA, 0);
	/* the Read opcode is Retrieve here: no key */
	zassert_equal(io(&e), NVME_SC_KV_KEY_SIZE | NVME_STATUS_DNR);
	e = cmd(NVME_CMD_WRITE_ZEROES, NS_KV);
	zassert_equal(io(&e), NVME_SC_INVALID_OPCODE | NVME_STATUS_DNR);
}

ZTEST(epf_nvme_kv, test_list)
{
	uint8_t *p = host_ptr(DATA2);
	struct nvme_sqe e;
	char key[8];
	uint32_t n, pos, found = 0, fit20 = 0;

	for (int i = 0; i < 5; i++) {
		snprintf(key, sizeof(key), "ls%d", i);
		zassert_equal(kv_store_cmd(NS_Q6, key, "\0\0", 2, 0), 0);
	}
	e = cmd(NVME_KV_LIST, NS_Q6);
	set_prp(&e, DATA2, 0);
	e.dw[10] = 4096;
	zassert_equal(io(&e), 0);
	n = sys_get_le32(p);
	zassert_true(n >= 5, "%u keys", n);
	pos = 4;
	for (uint32_t i = 0; i < n; i++) {
		uint16_t kl = sys_get_le16(&p[pos]);

		if (kl == 3 && memcmp(&p[pos + 2], "ls", 2) == 0) {
			found |= BIT(p[pos + 4] - '0');
		}
		pos += ROUND_UP(2U + kl, 4U);
		if (pos <= 20U) {
			fit20++;
		}
	}
	zassert_equal(found, 0x1f);

	/* complete keys only: as many as fit in 20 B */
	e.dw[10] = 20;
	memset(p, 0, 64);
	zassert_equal(io(&e), 0);
	zassert_equal(sys_get_le32(p), fit20);

	/* from a given key on */
	e.dw[10] = 4096;
	set_key(&e, "ls4");
	zassert_equal(io(&e), 0);
	zassert_mem_equal(&p[6], "ls4", 3);

	for (int i = 0; i < 5; i++) {
		snprintf(key, sizeof(key), "ls%d", i);
		zassert_equal(kv_simple(NVME_KV_DELETE, NS_Q6, key), 0);
	}
}

/* float <-> fp16 for the test only, normal range */
static uint16_t f2h(float f)
{
	uint32_t x, m, h;
	int32_t ex;

	memcpy(&x, &f, 4);
	ex = (int32_t)((x >> 23) & 0xffU) - 127 + 15;
	m = x & 0x7fffffU;
	if (ex <= 0) {
		return (uint16_t)((x >> 16) & 0x8000U);
	}
	h = ((uint32_t)ex << 10) | (m >> 13);
	if ((m & 0x1000U) != 0U) {
		h++;
	}
	return (uint16_t)(((x >> 16) & 0x8000U) | h);
}

static float h2f(uint16_t h)
{
	uint32_t ex = (h >> 10) & 0x1fU;
	float v = (float)((h & 0x3ffU) | (ex != 0U ? 0x400U : 0U));
	int32_t e = ex != 0U ? (int32_t)ex - 25 : -24;

	for (; e > 0; e--) {
		v *= 2.0f;
	}
	for (; e < 0; e++) {
		v *= 0.5f;
	}
	return (h & 0x8000U) != 0U ? -v : v;
}

ZTEST(epf_nvme_kv, test_int6)
{
	/* 1000 values: 31 full blocks and one of 8 */
	static uint16_t in[1000];
	uint8_t *got = host_ptr(DATA2);
	uint32_t len;
	float worst = 0.0f;


	for (int i = 0; i < 1000; i++) {
		/* blocks of different scale, signs, zeros, one infinity */
		float scale = (float)(1 + (i / 32) % 7) * ((i / 32) % 3 == 0 ? 0.01f : 3.0f);
		float v = scale * (float)((i * 37) % 63 - 31) / 31.0f;

		in[i] = f2h(v);
	}
	in[500] = 0x7c00; /* +inf: the largest finite value */
	in[501] = 0x7e00; /* NaN: 0 */

	zassert_equal(kv_store_cmd(NS_Q6, "layer0.k", in, sizeof(in), 0), 0);
	zassert_equal(kv_retrieve_cmd(NS_Q6, "layer0.k", MDTS, &len), 0);
	zassert_equal(len, sizeof(in), "fp16 size comes back");
	zassert_equal(kv_q6_size(sizeof(in)), 32U * 26U);

	for (int b = 0; b < 1000; b += 32) {
		float max = 0.0f;

		for (int i = b; i < MIN(b + 32, 1000); i++) {
			float a = (i == 501) ? 0.0f : h2f(in[i] == 0x7c00 ? 0x7bff : in[i]);

			max = MAX(max, a < 0.0f ? -a : a);
		}
		for (int i = b; i < MIN(b + 32, 1000); i++) {
			float want = (i == 501) ? 0.0f : h2f(in[i] == 0x7c00 ? 0x7bff : in[i]);
			float have = h2f(sys_get_le16(&got[2 * i]));
			float err = have > want ? have - want : want - have;

			/* half a step of max / 31, and the fp16 rounding */
			zassert_true(err <= max / 62.0f * 1.01f + max / 1024.0f,
				     "value %d: %f -> %f (max %f)", i, (double)want, (double)have,
				     (double)max);
			if (max > 0.0f) {
				worst = MAX(worst, err / max);
			}
		}
	}
	TC_PRINT("int6: worst error %u/10000 of the block maximum\n",
		 (unsigned int)(worst * 10000.0f));
	zassert_equal(got[2000], 0xee);
}

ZTEST(epf_nvme_kv, test_writeback_reopen)
{
	static struct kv_store s2;
	static uint8_t arena[160 * 1024] __aligned(8);
	static uint8_t rbuf[KV_IOBUF_SIZE(MDTS)], wbuf[KV_IOBUF_SIZE(MDTS)];
	static struct kv_seg segs[CONFIG_PCIE_EPF_NVME_KV_MAX_SEGMENTS];
	static uint8_t val[MDTS], out[MDTS];
	static uint16_t vec[256];
	const struct kv_mem m = {
		.arena = arena,
		.arena_size = sizeof(arena),
		.rbuf = rbuf,
		.wbuf = wbuf,
		.iobuf_size = sizeof(rbuf),
		.segs = segs,
		.max_segs = CONFIG_PCIE_EPF_NVME_KV_MAX_SEGMENTS,
		.max_keys = 256,
		.seg_bytes = CONFIG_PCIE_EPF_NVME_KV_SEGMENT_KB * 1024,
		.max_value = MDTS,
		.wb_delay_ms = 20,
	};
	char key[16];
	uint32_t len;

	/* 12 x 32 KiB through a 160 KiB arena: written back to make room */
	for (int i = 0; i < 12; i++) {
		snprintf(key, sizeof(key), "wb%d", i);
		fill(val, MDTS, 100 + i);
		zassert_equal(kv_store_cmd(NS_KV, key, val, MDTS, 0), 0, "store %d", i);
	}
	for (int i = 0; i < 12; i++) {
		snprintf(key, sizeof(key), "wb%d", i);
		fill(val, MDTS, 100 + i);
		zassert_equal(kv_retrieve_cmd(NS_KV, key, MDTS, &len), 0, "retrieve %d", i);
		zassert_equal(len, MDTS);
		zassert_mem_equal(host_ptr(DATA2), val, MDTS, "value %d", i);
	}
	for (int i = 0; i < 256; i++) {
		vec[i] = f2h((float)(i - 128) / 16.0f);
	}
	zassert_equal(kv_store_cmd(NS_Q6, "vec", vec, sizeof(vec), 0), 0);
	zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, "wb3"), 0);

	/* written by idle write-back after the delay, or by Flush */
	k_sleep(K_MSEC(100));
	zassert_equal(kv_flush_cmd(NS_KV), 0);

	/* what a reboot sees: the index rebuilt from the log */
	kv_init(&s2, &m);
	zassert_ok(kv_open(&s2, "KVD", 2));
	for (int i = 0; i < 12; i++) {
		int ret;

		snprintf(key, sizeof(key), "wb%d", i);
		fill(val, MDTS, 100 + i);
		ret = kv_get(&s2, KV_NS_PLAIN, (uint8_t *)key, strlen(key), out, MDTS, &len);
		if (i == 3) {
			zassert_equal(ret, -ENOENT, "deleted key back");
			continue;
		}
		zassert_ok(ret, "key %d after reopen", i);
		zassert_mem_equal(out, val, MDTS, "value %d after reopen", i);
	}
	zassert_ok(kv_get(&s2, KV_NS_INT6, "vec", 3, out, sizeof(out), &len));
	zassert_equal(len, sizeof(vec));
	for (int i = 0; i < 256; i++) {
		/* blocks of 2 units around max 8: half a step is 0.13 */
		float d = h2f(sys_get_le16(&out[2 * i])) - h2f(vec[i]);

		zassert_true(d < 0.14f && d > -0.14f, "vec %d", i);
	}

	for (int i = 0; i < 12; i++) {
		snprintf(key, sizeof(key), "wb%d", i);
		zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, key), 0);
	}
	zassert_equal(kv_simple(NVME_KV_DELETE, NS_Q6, "vec"), 0);
	zassert_equal(kv_flush_cmd(UINT32_MAX), 0);
}

ZTEST(epf_nvme_kv, test_zz_capacity_and_cleaning)
{
	static uint8_t val[16384];
	char key[16];
	uint32_t len;
	int stored = 0, ret = 0;

	/* 33 sectors a value: 126 in the capacity, minus what earlier tests left */
	for (int i = 0; i < 200; i++) {
		snprintf(key, sizeof(key), "cap%d", i);
		fill(val, sizeof(val), i);
		ret = kv_store_cmd(NS_KV, key, val, sizeof(val), 0);
		if (ret != 0) {
			break;
		}
		stored++;
	}
	zassert_equal(ret, NVME_SC_KV_CAPACITY | NVME_STATUS_DNR, "status 0x%x", ret);
	zassert_true(stored >= 115 && stored <= CAPACITY / (33 * 512), "%d stored", stored);
	zassert_equal(kv_flush_cmd(NS_KV), 0);

	/* overwrite one key over and over: the log wraps, cleaning keeps up */
	for (int i = 0; i < 40; i++) {
		fill(val, sizeof(val), 1000 + i);
		zassert_equal(kv_store_cmd(NS_KV, "cap0", val, sizeof(val), 0), 0, "round %d", i);
		zassert_equal(kv_flush_cmd(NS_KV), 0);
	}
	zassert_equal(kv_retrieve_cmd(NS_KV, "cap0", sizeof(val), &len), 0);
	zassert_mem_equal(host_ptr(DATA2), val, sizeof(val));
	for (int i = 1; i < stored; i++) {
		snprintf(key, sizeof(key), "cap%d", i);
		fill(val, sizeof(val), i);
		zassert_equal(kv_retrieve_cmd(NS_KV, key, sizeof(val), &len), 0, "key %d", i);
		zassert_mem_equal(host_ptr(DATA2), val, sizeof(val), "key %d", i);
	}

	/*
	 * everything deleted: room for nearly as many again, the tombstones
	 * keep a sector each until their segment is cleaned
	 */
	for (int i = 0; i < stored; i++) {
		snprintf(key, sizeof(key), "cap%d", i);
		zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, key), 0);
	}
	zassert_equal(kv_flush_cmd(NS_KV), 0);
	for (int i = 0; i < stored - 8; i++) {
		snprintf(key, sizeof(key), "again%d", i);
		ret = kv_store_cmd(NS_KV, key, val, sizeof(val), 0);
		zassert_equal(ret, 0, "again %d: 0x%x", i, ret);
		zassert_equal(kv_flush_cmd(NS_KV), 0);
	}
	for (int i = 0; i < stored - 8; i++) {
		snprintf(key, sizeof(key), "again%d", i);
		zassert_equal(kv_simple(NVME_KV_DELETE, NS_KV, key), 0);
	}
	zassert_equal(kv_flush_cmd(NS_KV), 0);
}

ZTEST(epf_nvme_kv, test_hidden_without_iocs)
{
	struct nvme_sqe e;

	/* a host that selects the NVM command set only */
	ctrl_on_css(NVME_CC_CSS_NVM);
	io_queues_up();
	zassert_equal(kv_simple(NVME_KV_EXIST, NS_KV, "x"), NVME_SC_INVALID_NS | NVME_STATUS_DNR);
	e = cmd(NVME_ADM_IDENTIFY, NS_KV);
	set_prp(&e, IDBUF, 0);
	e.dw[10] = NVME_CNS_NS_DESC_LIST;
	zassert_equal(admin(&e, NULL), NVME_SC_INVALID_NS | NVME_STATUS_DNR);
}

static void *setup(void)
{
	/* when run alone */
	kv_disk_prepare();
	return NULL;
}

ZTEST_SUITE(epf_nvme_kv, NULL, setup, before, NULL, NULL);
