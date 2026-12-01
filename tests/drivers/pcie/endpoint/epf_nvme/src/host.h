/*
 * Copyright (c) 2026 Jiri Kastner
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef HOST_H_
#define HOST_H_

#include <stdint.h>

#include "fake_epc.h"
#include "pcie_epf_nvme.h"

/* host memory layout */
#define ASQ    (HOST_BASE + 0x0000)
#define ACQ    (HOST_BASE + 0x1000)
#define IOSQ1  (HOST_BASE + 0x2000)
#define IOCQ1  (HOST_BASE + 0x3000)
#define IDBUF  (HOST_BASE + 0x4000)
#define PRPL   (HOST_BASE + 0x5000)
#define PRPL2  (HOST_BASE + 0x6000)
#define DATA   (HOST_BASE + 0x10000)
#define DATA2  (HOST_BASE + 0x30000)

uint32_t rd(uint32_t off);
void wr(uint32_t off, uint32_t v);
int admin(struct nvme_sqe *e, uint32_t *dw0);
int io(struct nvme_sqe *e);
int io_dw0(struct nvme_sqe *e, uint32_t *dw0);
void ctrl_off(void);
void ctrl_on_css(uint32_t css);
struct nvme_sqe cmd(uint8_t opc, uint32_t nsid);
void set_prp(struct nvme_sqe *e, uint64_t prp1, uint64_t prp2);
void io_queues_up(void);

/* kv.c: GPT on the KV disk before the function looks at it */
void kv_disk_prepare(void);

#endif
