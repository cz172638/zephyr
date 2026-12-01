/*
 * Copyright (c) 2026 Jiri Kastner
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Key value store behind the NVMe Key Value command set namespaces of the
 * NVMe endpoint function: a RAM index and write-back value cache over a
 * log of segments in a GPT partition of a disk_access disk.
 */

#ifndef ZEPHYR_DRIVERS_PCIE_ENDPOINT_FUNCTIONS_PCIE_EPF_NVME_KV_H_
#define ZEPHYR_DRIVERS_PCIE_ENDPOINT_FUNCTIONS_PCIE_EPF_NVME_KV_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <zephyr/sys/dlist.h>
#include <zephyr/sys/sys_heap.h>
#include <zephyr/sys/util.h>

#define KV_KEY_MAX 16U

/* key spaces: values as given, and fp16 values kept as int6 */
#define KV_NS_PLAIN 0U
#define KV_NS_INT6  1U
#define KV_NS_COUNT 2U

/* kv_put() options */
#define KV_PUT_MUST_EXIST     BIT(0)
#define KV_PUT_MUST_NOT_EXIST BIT(1)

/* fp16 -> int6: blocks of 32 values, fp16 max magnitude + 32 x 6 bit */
#define KV_Q6_BLOCK       32U
#define KV_Q6_BLOCK_BYTES 26U

/* on-disk record header, followed by the value, padded to a sector */
#define KV_REC_HDR 64U

struct kv_seg {
	uint64_t seq;	/* 0: free */
	uint32_t used;	/* sectors, header sector included */
	uint32_t live;	/* sectors of records the index points to */
};

struct kv_ent {
	sys_dnode_t node;	/* clean LRU or dirty FIFO while cached */
	uint32_t hnext;
	uint32_t seg;		/* record on disk, KV_NONE: none */
	uint32_t off;
	uint32_t dsecs;		/* its size in sectors */
	uint32_t rsecs;		/* dirty: sectors of the record it replaces */
	uint32_t vlen;		/* stored size */
	uint32_t olen;		/* size as given (fp16 bytes for KV_NS_INT6) */
	uint32_t dirty_ms;
	uint8_t *val;
	uint8_t key[KV_KEY_MAX];
	uint8_t klen;
	uint8_t ns;
	uint8_t flags;
};

struct kv_stats {
	uint64_t puts;
	uint64_t gets;
	uint64_t dels;
	uint64_t hits;
	uint64_t misses;
	uint64_t evictions;
	uint64_t wb_records;
	uint64_t wb_bytes;
	uint64_t in_bytes;	/* values as given */
	uint64_t stored_bytes;	/* values as kept */
	uint32_t gc_runs;
	uint32_t gc_copied;
	uint32_t gc_dropped;
	uint32_t io_errors;
	uint32_t crc_errors;
};

/* memory handed to kv_init(), sized by the caller */
struct kv_mem {
	/* index (buckets, entries) and value cache */
	void *arena;
	size_t arena_size;
	/* record read and staging buffers, at least kv_iobuf_size() */
	uint8_t *rbuf;
	uint8_t *wbuf;
	size_t iobuf_size;
	struct kv_seg *segs;
	uint32_t max_segs;
	uint32_t max_keys;	/* power of two */
	uint32_t seg_bytes;
	uint32_t max_value;
	uint32_t wb_delay_ms;
};

struct kv_store {
	struct kv_mem m;
	const char *disk;
	uint8_t part;
	bool open;

	uint32_t ss;		/* sector size */
	uint32_t part_lba;
	uint32_t part_secs;
	uint32_t seg_secs;
	uint32_t nseg;
	uint32_t nfree;
	uint32_t head;
	uint64_t max_seq;
	/* staging: wbuf holds head sectors stage_off.. not yet written */
	uint32_t stage_off;
	uint32_t stage_len;

	uint32_t *bucket;
	struct kv_ent *ent;
	uint32_t free_ent;
	uint32_t nent;
	uint32_t nkeys[KV_NS_COUNT];
	struct sys_heap heap;
	size_t heap_size;
	sys_dlist_t lru;
	sys_dlist_t dirty;
	uint64_t cached_bytes;
	uint64_t dirty_secs;
	uint64_t live_secs;
	/* of live_secs, records dirty values and tombstones replace */
	uint64_t repl_secs;

	struct kv_stats st;
};

#define KV_NONE UINT32_MAX

/* read and staging buffer size for values up to @max_value */
#define KV_IOBUF_SIZE(max_value) ROUND_UP(KV_REC_HDR + (max_value), 4096U)

void kv_init(struct kv_store *s, const struct kv_mem *m);

/*
 * Open the log on partition @part (1-based) of the GPT on @disk and
 * rebuild the index. Returns 0, -ENODEV (disk), -ENOENT (no GPT or
 * partition), -EINVAL (geometry), -ENOMEM (more keys than the index).
 */
int kv_open(struct kv_store *s, const char *disk, uint8_t part);

/*
 * Returns 0, -ENOENT (KV_PUT_MUST_EXIST), -EEXIST (KV_PUT_MUST_NOT_EXIST),
 * -EINVAL (key size), -EMSGSIZE (value size), -ENOSPC (log full),
 * -ENOMEM (index or cache full), -EIO.
 */
int kv_put(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen,
	   const uint8_t *val, uint32_t len, uint32_t opts);

/*
 * Copy up to @size bytes of the value to @out (int6 values come back as
 * fp16), its full size to @len. Returns 0, -ENOENT, -EINVAL, -EBADMSG
 * (CRC), -ENOMEM, -EIO.
 */
int kv_get(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen, uint8_t *out,
	   uint32_t size, uint32_t *len);

/* Returns 0, -ENOENT (with @must_exist), -EINVAL */
int kv_del(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen, bool must_exist);

/* Returns 0 (exists), -ENOENT, -EINVAL */
int kv_exist(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen);

/*
 * NVMe KV List data: number of keys, then per key its length (16 bit),
 * the key and padding to 4 bytes, from @key (or the first key, @klen 0)
 * in index order. Returns the bytes used of @out.
 */
uint32_t kv_list(struct kv_store *s, uint8_t ns, const uint8_t *key, uint8_t klen,
		 uint8_t *out, uint32_t size);

/* Write every dirty value and sync the disk */
int kv_flush(struct kv_store *s);

/* Background write-back, a slice at a time; call when idle */
void kv_idle(struct kv_store *s);

/* Drop everything: empty index and cache, every segment header cleared */
int kv_format(struct kv_store *s);

/* Value bytes the log can hold */
uint64_t kv_capacity(const struct kv_store *s);
uint64_t kv_used(const struct kv_store *s);

uint32_t kv_q6_size(uint32_t len);
void kv_q6_encode(const uint8_t *in, uint32_t len, uint8_t *out);
void kv_q6_decode(const uint8_t *in, uint32_t len, uint8_t *out, uint32_t size);

#endif /* ZEPHYR_DRIVERS_PCIE_ENDPOINT_FUNCTIONS_PCIE_EPF_NVME_KV_H_ */
