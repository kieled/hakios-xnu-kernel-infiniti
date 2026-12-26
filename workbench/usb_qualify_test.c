/* SPDX-License-Identifier: MIT */
/*
 * Host unit test for SM8850 USB inherited-state qualification and SMMU SID 0x40 lease logic
 * (drivers/board/usbcdc/soc/{QcomUsbQualify.c,QcomUsbBypass.c,QcomUsbDmaDomain.c} with Sm8850.h).
 *
 * Verifies:
 *   - Read-only qualification (zero GCC/PMIC/SMMU writes during QcomUsbInspectInherited and
 *     QcomUsbQualifyIdentityDma) and clean refusal on power-off, reset, clock-off, bad DWC3 ID,
 *     faulting/missing/shared/multiple SMMU streams.
 *   - Exact SID 0x40 SMMU identity lease acquisition + write-policy enforcement + exact restore.
 *   - SM8850 bypass-bank planning, entry, write-policy enforcement, and restore.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#include "board/usbcdc/soc/QcomUsbQualify.c"
#include "board/usbcdc/soc/QcomUsbBypass.c"
#pragma GCC diagnostic pop

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

struct reg_slot {
	QUSB_U64 addr;
	QUSB_U32 val;
	bool present;
};

struct fake_mmio {
	struct reg_slot slots[512];
	unsigned count;
	unsigned writes;
	const QUSB_DMA_LEASE *dma_policy;
	const QUSB_BYPASS_LEASE *bypass_policy;
	unsigned policy_violations;
};

static void
reg_set(struct fake_mmio *m, QUSB_U64 addr, QUSB_U32 val)
{
	for (unsigned i = 0; i < m->count; i++) {
		if (m->slots[i].addr == addr) {
			m->slots[i].val = val;
			m->slots[i].present = true;
			return;
		}
	}
	if (m->count < 512) {
		m->slots[m->count].addr = addr;
		m->slots[m->count].val = val;
		m->slots[m->count].present = true;
		m->count++;
	}
}

static QUSB_U32
reg_get(const struct fake_mmio *m, QUSB_U64 addr)
{
	for (unsigned i = 0; i < m->count; i++) {
		if (m->slots[i].addr == addr) {
			return m->slots[i].val;
		}
	}
	return 0;
}

static int
fake_read32(void *cookie, QUSB_U64 addr, QUSB_U32 *val)
{
	struct fake_mmio *m = (struct fake_mmio *)cookie;
	for (unsigned i = 0; i < m->count; i++) {
		if (m->slots[i].addr == addr && m->slots[i].present) {
			*val = m->slots[i].val;
			return 1;
		}
	}
	*val = 0;
	return 1;
}

static int
fake_write32(void *cookie, QUSB_U64 addr, QUSB_U32 val)
{
	struct fake_mmio *m = (struct fake_mmio *)cookie;
	if (m->dma_policy != NULL && !QcomUsbDmaWriteAllowed(m->dma_policy, addr, val)) {
		m->policy_violations++;
		return 0;
	}
	if (m->bypass_policy != NULL && !QcomUsbBypassWriteAllowed(m->bypass_policy, addr, val)) {
		m->policy_violations++;
		return 0;
	}
	m->writes++;
	reg_set(m, addr, val);
	return 1;
}

static void
fake_barrier(void *cookie)
{
	(void)cookie;
}

static void
setup_sm8850_inherited(struct fake_mmio *m)
{
	static const QUSB_U32 cbcr[] = QUD_GCC_CBCR_OFFSETS;

	memset(m, 0, sizeof(*m));
	for (unsigned i = 0; i < 5; i++) {
		reg_set(m, QUSB_GCC_BASE + cbcr[i], 0x00000001u);  /* CLK_OFF (bit 31) clear */
	}
	reg_set(m, QUSB_GCC_BASE + QUD_GCC_BCR_OFFSET, 0u);
	reg_set(m, QUSB_GCC_BASE + QUD_GCC_GDSCR_OFFSET, 0u);
	reg_set(m, QUSB_GCC_BASE + QUD_GCC_CFG_GDSCR_OFFSET, 1u << 16); /* POWER_UP_COMPLETE */
	/* DWC31 in halted device mode */
	reg_set(m, QUSB_DWC3_BASE + 0xc120u, 0x33313830u); /* GSNPSID = DWC31 */
	reg_set(m, QUSB_DWC3_BASE + 0xc110u, (2u << 12));  /* GCTL.PRTCAPDIR = DEVICE (2) */
	reg_set(m, QUSB_DWC3_BASE + 0xc200u, 0u);
	reg_set(m, QUSB_DWC3_BASE + 0xc700u, 0u);
	reg_set(m, QUSB_DWC3_BASE + 0xc704u, 0u);          /* DCTL.RUN_STOP = 0 */
	reg_set(m, QUSB_DWC3_BASE + 0xc70cu, (1u << 22));  /* DSTS.DEVCTRLHLT = 1 */
}

static void
setup_sm8850_smmu(struct fake_mmio *m, QUSB_U32 scr0)
{
	/* ID0: S1TS|S2TS (bits 30:29), SMS (bit 27), EXIDS (bit 8), NUMSMRG = 64 */
	reg_set(m, QUSB_SMMU_BASE + 0x20u, 0x68000140u);
	/* ID1: PAGESIZE=4K (bit31=0), NUMPAGENDXB=3 (16 pages -> CB0 @ 0x10000), NUMCB=32 */
	reg_set(m, QUSB_SMMU_BASE + 0x24u, (3u << 28) | 32u);
	/* ID2: PTFS_AArch64_4K (bit 12), UBS=42b (3<<8), OAS=42b (3<<4), IAS=42b (3) */
	reg_set(m, QUSB_SMMU_BASE + 0x28u, (1u << 12) | (3u << 8) | (3u << 4) | 3u);
	reg_set(m, QUSB_SMMU_BASE + 0x3cu, 0x00000022u);
	reg_set(m, QUSB_SMMU_BASE + 0x00u, scr0);
}

static void
inherited_inspect_ok_and_refusals(void)
{
	struct fake_mmio m;
	QUSB_INHERITED st;
	static const QUSB_U32 cbcr[] = QUD_GCC_CBCR_OFFSETS;

	/* Verify SM8850 profile addresses */
	CHECK(QUSB_GCC_BASE == 0x00100000ULL, "SM8850 GCC base");
	CHECK(QUSB_DWC3_BASE == 0x0a600000ULL, "SM8850 DWC3 base");
	CHECK(QUSB_SMMU_BASE == 0x15000000ULL, "SM8850 APPS SMMU base");
	CHECK(QUSB_STREAM_ID == 0x40u, "SM8850 USB SID 0x40");
	CHECK(QUD_SM8750_PHY_WAKE == 0 && QUD_PSCI_SMC_RESET == 0, "SM8850 inherited-only profile flags");

	setup_sm8850_inherited(&m);
	CHECK(QcomUsbInspectInherited(fake_read32, &m, &st) == QusbQualified, "valid SM8850 inherited state qualifies");
	CHECK(m.writes == 0, "read-only inspection performs zero MMIO writes (%u)", m.writes);
	CHECK(st.gsnpsid == 0x33313830u, "DWC31 GSNPSID captured");

	setup_sm8850_inherited(&m);
	reg_set(&m, QUSB_GCC_BASE + QUD_GCC_CFG_GDSCR_OFFSET, 0u);
	CHECK(QcomUsbInspectInherited(fake_read32, &m, &st) == QusbPowerDomainOff, "refuses powered-off GDSC");

	setup_sm8850_inherited(&m);
	reg_set(&m, QUSB_GCC_BASE + QUD_GCC_BCR_OFFSET, 1u);
	CHECK(QcomUsbInspectInherited(fake_read32, &m, &st) == QusbResetAsserted, "refuses asserted BCR reset");

	setup_sm8850_inherited(&m);
	reg_set(&m, QUSB_GCC_BASE + cbcr[2], 0x80000000u);
	CHECK(QcomUsbInspectInherited(fake_read32, &m, &st) == QusbClockOff, "refuses halted branch clock");

	setup_sm8850_inherited(&m);
	reg_set(&m, QUSB_DWC3_BASE + 0xc120u, 0xdeadbeefu);
	CHECK(QcomUsbInspectInherited(fake_read32, &m, &st) == QusbUnknownDwc3, "refuses unknown DWC3 core ID");
	CHECK(m.writes == 0, "all refusal checks perform zero writes");
}

static void
smmu_sid40_qualify_modes(void)
{
	struct fake_mmio m;
	QUSB_SMMU_STATE st;

	/* 1. CLIENTPD=1 global bypass */
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u);
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbQualified &&
	    st.mode == QusbDmaInheritedGlobalBypass, "CLIENTPD global bypass");

	/* 2. Unmatched stream with USFCFG=0 -> inherited unmatched bypass */
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 0u);
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbQualified &&
	    st.mode == QusbDmaInheritedUnmatchedBypass, "USFCFG=0 unmatched bypass");

	/* 3. Unmatched stream with USFCFG=1 -> QusbNoExplicitStream */
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbNoExplicitStream, "USFCFG=1 unmatched refused");

	/* 4. Exact SID 0x40 with S2CR TYPE=BYPASS (1<<16) */
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 7u, 0x80000000u | QUSB_STREAM_ID);
	reg_set(&m, QUSB_SMMU_BASE + 0xc00u + 4u * 7u, (1u << 16));
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbQualified &&
	    st.mode == QusbDmaExactStreamBypass && st.index == 7u, "exact SID 0x40 bypass");

	/* 5. Exact SID 0x40 with S2CR TYPE=FAULT (2<<16) */
	reg_set(&m, QUSB_SMMU_BASE + 0xc00u + 4u * 7u, (2u << 16));
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbStreamFaulting, "faulting SID 0x40 refused");

	/* 6. Exact SID 0x40 with S2CR TYPE=TRANSLATE (0<<16) -> read-only diagnostic refusal */
	reg_set(&m, QUSB_SMMU_BASE + 0xc00u + 4u * 7u, 3u); /* CB 3 */
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbStreamTranslated &&
	    st.context_bank == 3u, "translated SID 0x40 reported without mutating");

	/* 7. Multiple matching streams -> refused */
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 9u, 0x80000000u | QUSB_STREAM_ID);
	reg_set(&m, QUSB_SMMU_BASE + 0xc00u + 4u * 9u, (1u << 16));
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbMultipleStreams, "duplicate SID 0x40 refused");

	/* 8. Shared-mask translated stream -> refused */
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 2u, 0x80000000u | (0x00ffu << 16) | 0x00u);
	reg_set(&m, QUSB_SMMU_BASE + 0xc00u + 4u * 2u, 1u);
	CHECK(QcomUsbQualifyIdentityDma(fake_read32, &m, &st) == QusbSharedStream, "shared translated stream refused");
	CHECK(m.writes == 0, "SMMU qualification performed zero writes");
}

static void
dma_lease_enter_and_restore(void)
{
	struct fake_mmio m;
	QUSB_DMA_LEASE lease;
	QUSB_SMMU_STATE st;
	const QUSB_U64 s2cr_addr = QUSB_SMMU_BASE + 0xc00u + 4u * 5u;
	const QUSB_U32 orig_s2cr = 0x00000004u; /* TYPE=TRANSLATE, CB=4 */

	/* Refuse lease if DWC3 is still running */
	memset(&lease, 0, sizeof(lease));
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	reg_set(&m, QUSB_DWC3_BASE + 0xc704u, 1u << 31); /* RUN_STOP=1 */
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 5u, 0x80000000u | QUSB_STREAM_ID);
	reg_set(&m, s2cr_addr, orig_s2cr);
	CHECK(QcomUsbEnterIdentityDma(fake_read32, fake_write32, fake_barrier, &m, &lease, &st) == QusbCoreRunning,
	    "refuses lease while DWC3 RUN_STOP is set");
	CHECK(m.writes == 0, "no writes when DWC3 running");

	/* Refuse lease if DWC3 is in HOST role */
	memset(&lease, 0, sizeof(lease));
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	reg_set(&m, QUSB_DWC3_BASE + 0xc110u, (1u << 12)); /* PRTCAPDIR=HOST */
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 5u, 0x80000000u | QUSB_STREAM_ID);
	reg_set(&m, s2cr_addr, orig_s2cr);
	CHECK(QcomUsbEnterIdentityDma(fake_read32, fake_write32, fake_barrier, &m, &lease, &st) == QusbWrongCoreRole,
	    "refuses lease in HOST role");
	CHECK(m.writes == 0, "no writes in HOST role");

	/* Valid halted DEVICE mode: acquire lease with policy check, then restore */
	memset(&lease, 0, sizeof(lease));
	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 5u, 0x80000000u | QUSB_STREAM_ID);
	reg_set(&m, s2cr_addr, orig_s2cr);
	m.dma_policy = &lease;
	CHECK(QcomUsbEnterIdentityDma(fake_read32, fake_write32, fake_barrier, &m, &lease, &st) == QusbQualified,
	    "identity DMA lease acquired");
	CHECK(lease.active == 1u && reg_get(&m, s2cr_addr) == (orig_s2cr | (1u << 16)),
	    "S2CR switched to TYPE=BYPASS");
	CHECK(!QcomUsbDmaWriteAllowed(&lease, QUSB_SMMU_BASE + 0xc00u, 0u),
	    "write policy rejects unrelated SMMU slot");
	CHECK(QcomUsbRestoreDma(fake_read32, fake_write32, fake_barrier, &m, &lease) == QusbQualified,
	    "identity DMA lease restored");
	CHECK(lease.active == 0u && reg_get(&m, s2cr_addr) == orig_s2cr,
	    "original S2CR restored bit-exact");
	CHECK(m.policy_violations == 0, "zero write policy violations");
}

static void
bypass_bank_plan_enter_restore(void)
{
	struct fake_mmio m;
	QUSB_BYPASS_LEASE lease;
	const QUSB_U64 s2cr_addr = QUSB_SMMU_BASE + 0xc00u + 4u * 6u;
	const QUSB_U32 orig_s2cr = 0x00000002u; /* TYPE=TRANSLATE, CB=2 */
	const QUSB_U64 cb2_base = QUSB_SMMU_BASE + (16u + 2u) * 4096ULL;
	const QUSB_U64 gr1_base = QUSB_SMMU_BASE + 4096ULL;

	setup_sm8850_inherited(&m);
	setup_sm8850_smmu(&m, 1u << 10);
	reg_set(&m, QUSB_SMMU_BASE + 0x800u + 4u * 6u, 0x80000000u | QUSB_STREAM_ID);
	reg_set(&m, s2cr_addr, orig_s2cr);
	reg_set(&m, cb2_base + 0x00u, 0x00000020u);         /* idle bank (SCTLR.M=0), CFRE set */
	reg_set(&m, gr1_base + 4u * 2u, 0x00030000u);       /* CBAR TYPE=3 (non-zero, restorable) */
	reg_set(&m, gr1_base + 0x800u + 4u * 2u, 0u);       /* CBA2R */

	CHECK(QcomUsbBypassPlan(fake_read32, &m, 0x80000000ULL, 0x40000u, &lease) == QusbQualified,
	    "bypass bank planned");
	CHECK(m.writes == 0, "plan is strictly read-only");
	CHECK(lease.slot == 6u && lease.bank == 2u, "selected slot 6 / CB 2");

	m.bypass_policy = &lease;
	CHECK(QcomUsbBypassEnter(fake_read32, fake_write32, fake_barrier, &m, &lease) == QusbQualified,
	    "bypass bank entered");
	CHECK(lease.active == 1u && reg_get(&m, cb2_base) == 0u &&
	    reg_get(&m, gr1_base + 4u * 2u) == 0x00010000u &&
	    reg_get(&m, gr1_base + 0x800u + 4u * 2u) == 1u,
	    "CB2 configured for bypass");
	CHECK(QcomUsbBypassRestore(fake_read32, fake_write32, fake_barrier, &m, &lease) == QusbQualified,
	    "bypass bank restored");
	CHECK(lease.active == 0u && reg_get(&m, cb2_base) == 0x00000020u &&
	    reg_get(&m, gr1_base + 4u * 2u) == 0x00030000u &&
	    reg_get(&m, gr1_base + 0x800u + 4u * 2u) == 0u &&
	    reg_get(&m, s2cr_addr) == orig_s2cr,
	    "CB2 SCTLR, CBAR, CBA2R and S2CR restored bit-exact");
	CHECK(m.policy_violations == 0, "zero bypass write policy violations");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "inherited_inspect_ok_and_refusals", inherited_inspect_ok_and_refusals },
		{ "smmu_sid40_qualify_modes", smmu_sid40_qualify_modes },
		{ "dma_lease_enter_and_restore", dma_lease_enter_and_restore },
		{ "bypass_bank_plan_enter_restore", bypass_bank_plan_enter_restore },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-36s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
