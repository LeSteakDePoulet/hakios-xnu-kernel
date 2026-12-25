/*
 * SM8250 (kona) Qualcomm Venus / IRIS2 (VPU 6.1.10) hardware video decoder driver.
 *
 * Brings up:
 *   1. VideoCC (0x0abf0000) Lucid PLL0 (720 MHz) + MVS0C/MVS0 GDSCs + clocks
 *   2. TrustZone PAS_ID=9 authentication of /fw/venus.mdt + venus.b00..b19 at
 *      pil_video_region (0x8d900000, 5 MiB)
 *   3. Apps SMMU (0x15000000) Stage-1 CB for venus_ns (SID 0x2100, mask 0x400)
 *      with 1 MiB HFI shared queue/SFR at 0x25800000 + dynamic video buffer window
 *      at 0x25900000..0x35900000 (256 MiB)
 *   4. IRIS2 (V6) HFI boot + SYS_INIT + SYS_IMAGE_VERSION
 *   5. Full H.264 & HEVC hardware decode sessions + SweetVenus IOKit UserClient
 *      backend (wire-compatible with ExampleIPB.videodecoder / vtvenus.c).
 *
 * Gated behind boot-arg `venus=1`.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "board.h"
#include "cmd_db.h"
#include "log.h"
#include "mdt.h"
static inline uint32_t rd(vm_offset_t a) {
	uint32_t v = *(volatile uint32_t *)a;
	__builtin_arm_dsb(0xf);
	return v;
}
static inline void wr(vm_offset_t a, uint32_t v) {
	*(volatile uint32_t *)a = v;
	__builtin_arm_dsb(0xf);
}
#include "rpmh.h"
#include "scm.h"
#include "smmu.h"
#include "sweet_venus_abi.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern addr64_t kvtophys(vm_offset_t addr);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void hakios_rpmh_lock(void);
extern void hakios_rpmh_unlock(void);
extern kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
extern void thread_deallocate(thread_t);

/* ---- SM8250 (kona) hardware map ---- */
#define VENUS_GCC_PA            0x00100000ULL
#define VENUS_GCC_SZ            0x00010000ULL
#define GCC_VIDEO_AHB_CBCR      0x0b004u
#define GCC_VIDEO_AXI0_CBCR     0x0b024u
#define GCC_VIDEO_AXI1_CBCR     0x0b028u
#define GCC_VIDEO_XO_CBCR       0x0b03cu

#define VENUS_VCC_PA            0x0abf0000ULL
#define VENUS_VCC_SZ            0x00002000ULL
#define VCC_PLL0                0x042cu
#define VCC_PLL_MODE            (VCC_PLL0 + 0x00u)
#define VCC_PLL_L               (VCC_PLL0 + 0x04u)
#define VCC_PLL_CAL_L           (VCC_PLL0 + 0x08u)
#define VCC_PLL_USER_CTL        (VCC_PLL0 + 0x0cu)
#define VCC_PLL_USER_CTL_U      (VCC_PLL0 + 0x10u)
#define VCC_PLL_USER_CTL_U1     (VCC_PLL0 + 0x14u)
#define VCC_PLL_CONFIG_CTL      (VCC_PLL0 + 0x18u)
#define VCC_PLL_CONFIG_CTL_U    (VCC_PLL0 + 0x1cu)
#define VCC_PLL_CONFIG_CTL_U1   (VCC_PLL0 + 0x20u)
#define VCC_PLL_OPMODE          (VCC_PLL0 + 0x38u)
#define VCC_PLL_ALPHA           (VCC_PLL0 + 0x40u)

#define VCC_MVS0_CMD_RCGR       0x0b94u
#define VCC_MVS0_CFG_RCGR       0x0b98u
#define VCC_MVS0C_GDSCR         0x0bf8u
#define VCC_MVS0C_CBCR          0x0c34u
#define VCC_MVS0_GDSCR          0x0d18u
#define VCC_MVS0_CBCR           0x0d34u
#define VCC_AHB_CBCR            0x0e58u
#define VCC_XO_CBCR             0x0eecu

#define VENUS_CORE_PA           0x0aa00000ULL
#define VENUS_CORE_SZ           0x000f0000ULL
#define CPU_CS_V6               0x0a0000u
#define CPU_CS_A2HSOFTINTCLR    (CPU_CS_V6 + 0x1cu)
#define VIDC_CTRL_INIT          (CPU_CS_V6 + 0x48u)
#define VIDC_CTRL_STATUS        (CPU_CS_V6 + 0x4cu)
#define VIDC_QTBL_INFO          (CPU_CS_V6 + 0x50u)
#define VIDC_QTBL_ADDR          (CPU_CS_V6 + 0x54u)
#define VIDC_SFR_ADDR           (CPU_CS_V6 + 0x5cu)
#define VIDC_UC_REGION_ADDR     (CPU_CS_V6 + 0x64u)
#define VIDC_UC_REGION_SIZE     (CPU_CS_V6 + 0x68u)
#define CPU_CS_H2XSOFTINTEN_V6  (CPU_CS_V6 + 0x148u)
#define CPU_IC_SOFTINT_V6       (CPU_CS_V6 + 0x150u)
#define CPU_CS_X2RPMH_V6        (CPU_CS_V6 + 0x168u)

#define WRAPPER_V6              0x0b0000u
#define WRAPPER_HW_VERSION      (WRAPPER_V6 + 0x00u)
#define WRAPPER_INTR_STATUS     (WRAPPER_V6 + 0x0cu)
#define WRAPPER_INTR_MASK       (WRAPPER_V6 + 0x10u)
#define WRAPPER_INTR_CLEAR      (WRAPPER_V6 + 0x14u)
#define WRAPPER_TZ_CPU_STATUS   (0x0c0000u + 0x10u)

#define VENUS_PAS_ID            9u
#define VENUS_PIL_PA            0x8d900000ULL
#define VENUS_PIL_SZ            0x00500000ULL

#define VENUS_SMMU_PA           0x15000000ULL
#define VENUS_SMMU_SID          0x2100u
#define VENUS_SMMU_MASK         0x0400u
#define VENUS_IOVA_BASE         0x25800000u     /* 1 MiB HFI shared queue + SFR */
#define VENUS_BUF_IOVA_BASE     0x25a00000u     /* 2 MiB-aligned dynamic decode buffer window */
#define VENUS_BUF_IOVA_LIMIT    0x35a00000u     /* 256 MiB window (128 L3 tables max) */
#define VENUS_PT_MAX            136u            /* 1 L1 + 1 L2 + 1 HFI L3 + up to 128 dynamic L3s */

#define VENUS_QSHARED_SZ        0x100000u       /* 1 MiB */
#define VENUS_Q_OFF_CMD         0x001000u
#define VENUS_Q_OFF_MSG         0x011000u
#define VENUS_Q_OFF_DBG         0x021000u
#define VENUS_Q_SIZE            0x010000u       /* 64 KiB per queue */
#define VENUS_SFR_OFF           0x0fe000u
#define VENUS_SFR_SZ            0x001000u       /* 4 KiB */

#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define VENUS_PTE_NC_RW         (3ULL | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11))

/* ---- HFI v4/v6 packet / property / event IDs ---- */
#define V_SESSION_ID            0x76656e75u     /* "venu" */
#define HFI_CMD_SYS_INIT                0x10001u
#define HFI_CMD_SYS_SET_PROPERTY        0x10005u
#define HFI_CMD_SYS_GET_PROPERTY        0x10006u
#define HFI_CMD_SYS_SESSION_INIT        0x10007u
#define HFI_CMD_SYS_SESSION_END         0x10008u
#define HFI_MSG_SYS_INIT                0x20001u
#define HFI_MSG_SYS_SESSION_INIT        0x20006u
#define HFI_MSG_SYS_SESSION_END         0x20007u
#define HFI_MSG_SYS_PROPERTY_INFO       0x2000au
#define HFI_PROPERTY_SYS_IMAGE_VERSION  0x00006u

#define HFI_CMD_S_SET_PROP      0x11001u
#define HFI_CMD_S_SET_BUFS      0x11002u
#define HFI_CMD_S_ABORT         0x210001u
#define HFI_MSG_S_ABORT         0x220004u
#define HFI_CMD_S_LOAD          0x211001u
#define HFI_CMD_S_START         0x211002u
#define HFI_CMD_S_STOP          0x211003u
#define HFI_CMD_S_ETB           0x211004u
#define HFI_CMD_S_FTB           0x211005u
#define HFI_CMD_S_FLUSH         0x211008u
#define HFI_CMD_S_GET_PROP      0x211009u
#define HFI_CMD_S_REL_BUFS      0x21100bu
#define HFI_CMD_S_REL_RES       0x21100cu
#define HFI_CMD_S_CONTINUE      0x21100du

#define HFI_MSG_EVENT           0x21001u
#define HFI_MSG_S_LOAD          0x221001u
#define HFI_MSG_S_START         0x221002u
#define HFI_MSG_S_STOP          0x221003u
#define HFI_MSG_S_FLUSH         0x221006u
#define HFI_MSG_S_EBD           0x221007u
#define HFI_MSG_S_FBD           0x221008u
#define HFI_MSG_S_PROP          0x221009u
#define HFI_MSG_S_RELRES        0x22100au
#define HFI_MSG_S_RELBUF        0x22100cu

#define HFI_P_FRAME_SIZE        0x1001u
#define HFI_P_FMT_SEL           0x1003u
#define HFI_P_PROFILE           0x1005u
#define HFI_P_WORK_MODE         0x1015u
#define HFI_P_WORK_ROUTE        0x1017u
#define HFI_P_MULTI_STREAM      0x1003001u
#define HFI_P_BITDEPTH          0x1003007u
#define HFI_P_PICSTRUCT         0x1003009u
#define HFI_P_COLOUR            0x100300au
#define HFI_P_DPB_COUNTS        0x100300bu
#define HFI_P_ENTROPY           0x1204004u
#define HFI_P_BUF_COUNT         0x201001u
#define HFI_P_BUF_SIZE_MIN      0x20100cu
#define HFI_P_BUF_REQ           0x202001u
#define HFI_P_CROP              0x0700000eu

#define HFI_DOMAIN_DEC          2u
#define HFI_CODEC_H264          2u
#define HFI_CODEC_HEVC          0x2000u

#define HFI_EV_SESS_ERR         2u
#define HFI_EV_SEQ_CHG          0x1000003u
#define HFI_EV_INSUFF           0x1000002u
#define HFI_EV_REL_REF          0x1000006u

#define HFI_B_INPUT             1u
#define HFI_B_OUTPUT            2u
#define HFI_B_OUTPUT2           3u

#define HFI_F_EOS               0x1u
#define HFI_F_EOF               0x10u
#define HFI_F_READONLY          0x200u
#define HFI_F_DROP              0x20000000u
#define HFI_FLUSH_OUT           0x1000002u
#define HFI_FLUSH_ALL           0x1000004u
#define HFI_CF_NV12             2u
#define HFI_CF_NV12_UBWC        0x8002u
#define HFI_ERR_SCALE           0x1012u
#define HFI_ERR_UPSCALE         0x1013u

struct hfi_qtbl_hdr {
	uint32_t version;
	uint32_t size;
	uint32_t qhdr0_offset;
	uint32_t qhdr_size;
	uint32_t num_q;
	uint32_t num_active_q;
};

struct hfi_qhdr {
	uint32_t status;
	uint32_t start_addr;
	uint32_t type;
	uint32_t q_size;
	uint32_t pkt_size;
	uint32_t pkt_drop_cnt;
	uint32_t rx_wm;
	uint32_t tx_wm;
	uint32_t rx_req;
	uint32_t tx_req;
	uint32_t rx_irq_status;
	uint32_t tx_irq_status;
	uint32_t read_idx;
	uint32_t write_idx;
};

static inline uint32_t vrd(vm_offset_t base, uint32_t off) {
	uint32_t v = *(volatile uint32_t *)(base + off);
	__builtin_arm_dsb(0xf);
	return v;
}
static inline void vwr(vm_offset_t base, uint32_t off, uint32_t val) {
	*(volatile uint32_t *)(base + off) = val;
	__builtin_arm_dsb(0xf);
}
static void vsleep_ms(unsigned ms) {
	delay_for_interval((uint32_t)ms, NSEC_PER_MSEC);
}
static uint64_t vnow_us(void) {
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000ULL;
}
static uint64_t vnow_ms(void) {
	return vnow_us() / 1000ULL;
}
static inline uint32_t valign_up(uint32_t v, uint32_t a) {
	return (v + a - 1u) & ~(a - 1u);
}
static void vclean_dcache(const void *addr, size_t len) {
	uintptr_t p = (uintptr_t)addr & ~63ULL;
	uintptr_t end = (uintptr_t)addr + len;
	for (; p < end; p += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
	}
	__builtin_arm_dsb(0xf);
}

/* ---- Status strings & sysctl ---- */
static char venus_auth_err[64] = "ok";
static char venus_fw_ver[132] = "";
static char venus_hfi_err[128] = "not run";
static char venus_status_str[384] = "not started";

static int sweet_venus_on_flag = 1;
static int sweet_venus_hevc_flag = 1;
static int sweet_venus_kernel_flag = 1;
static char venus_debug_str[256] = "idle";
static char venus_sfr_str[1024] = "";
SYSCTL_INT(_kern, OID_AUTO, sweet_venus_on, CTLFLAG_RW | CTLFLAG_LOCKED,
    &sweet_venus_on_flag, 0, "Enable SweetVenus hardware video decoder");
SYSCTL_INT(_kern, OID_AUTO, sweet_venus_hevc, CTLFLAG_RW | CTLFLAG_LOCKED,
    &sweet_venus_hevc_flag, 0, "Enable SweetVenus HEVC hardware video decoder");
SYSCTL_INT(_kern, OID_AUTO, sweet_venus_kernel, CTLFLAG_RW | CTLFLAG_LOCKED,
    &sweet_venus_kernel_flag, 0, "Enable in-kernel SweetVenus IOKit transport");

SYSCTL_DECL(_kern_hakios);
SYSCTL_STRING(_kern_hakios, OID_AUTO, venus_status, CTLFLAG_RD | CTLFLAG_LOCKED,
    venus_status_str, sizeof(venus_status_str), "SM8250 IRIS2 Venus bring-up status");
SYSCTL_STRING(_kern_hakios, OID_AUTO, venus_debug, CTLFLAG_RD | CTLFLAG_LOCKED,
    venus_debug_str, sizeof(venus_debug_str), "SM8250 IRIS2 Venus last session debug");
SYSCTL_STRING(_kern_hakios, OID_AUTO, venus_sfr, CTLFLAG_RD | CTLFLAG_LOCKED,
    venus_sfr_str, sizeof(venus_sfr_str), "SM8250 IRIS2 Venus firmware SFR buffer");

/* ---- Clocks, GDSCs & PIL ---- */
static bool vclock_on(vm_offset_t base, uint32_t off, const char *name) {
	vwr(base, off, vrd(base, off) | 1u);
	for (unsigned i = 0; i < 100; i++) {
		if ((vrd(base, off) & (1u << 31)) == 0) return true;
		delay_for_interval(50, NSEC_PER_USEC);
	}
	printf("venus: clock %s (%#x) stayed off (%#x)\n", name, off, vrd(base, off));
	return false;
}

static bool vgdsc_on(vm_offset_t base, uint32_t off, const char *name) {
	uint32_t v = vrd(base, off);
	vwr(base, off, v & ~1u);
	for (unsigned i = 0; i < 200; i++) {
		if (vrd(base, off) & (1u << 31)) return true;
		delay_for_interval(100, NSEC_PER_USEC);
	}
	printf("venus: gdsc %s (%#x) stayed off (%#x)\n", name, off, vrd(base, off));
	return false;
}

static bool venus_vote_mmcx(const struct hakios_board *board) {
	if (board->rpmh.rsc == 0 || board->rpmh.cmd_db == 0) return false;
	vm_offset_t cmd_db = ml_io_map_unmappable(board->rpmh.cmd_db, board->rpmh.cmd_db_size, VM_WIMG_WCOMB);
	vm_offset_t rsc = ml_io_map_unmappable(board->rpmh.rsc, 0x10000, VM_WIMG_IO);
	if (!cmd_db || !rsc) return false;
	uint16_t levels[16];
	unsigned count = 0;
	uint32_t addr = hakios_cmd_db_levels((const struct cmd_db_header *)cmd_db, board->rpmh.cmd_db_size, "mmcx.lvl", levels, 16, &count);
	bool ok = false;
	if (addr != 0 && count > 0) {
		uint32_t idx = count > 2 ? count - 2 : count - 1;
		for (unsigned i = 0; i < count; i++) {
			if (levels[i] >= 128) { idx = i; break; }
		}
		uint32_t a[1] = { addr }, d[1] = { idx };
		hakios_rpmh_lock();
		ok = hakios_rpmh_send_rsc(rsc, board->rpmh.tcs_offset, a, d, 1);
		hakios_rpmh_unlock();
	}
	return ok;
}

static bool venus_clocks_on(vm_offset_t gcc, vm_offset_t vcc) {
	vclock_on(gcc, GCC_VIDEO_AHB_CBCR, "gcc_video_ahb");
	vclock_on(gcc, GCC_VIDEO_AXI0_CBCR, "gcc_video_axi0");
	vclock_on(gcc, GCC_VIDEO_AXI1_CBCR, "gcc_video_axi1");
	vclock_on(gcc, GCC_VIDEO_XO_CBCR, "gcc_video_xo");
	vclock_on(vcc, VCC_AHB_CBCR, "vcc_ahb");
	vclock_on(vcc, VCC_XO_CBCR, "vcc_xo");

	/* Program VideoCC Lucid PLL0 to 720 MHz (L = 0x25 = 37, alpha = 0x8000 -> 37.5 * 19.2) */
	uint32_t mode = vrd(vcc, VCC_PLL_MODE);
	if ((mode & (1u << 31)) == 0) {
		vwr(vcc, VCC_PLL_OPMODE, 0);
		vwr(vcc, VCC_PLL_MODE, mode & ~1u);
		vwr(vcc, VCC_PLL_L, 0x25u);
		vwr(vcc, VCC_PLL_CAL_L, 0x44u);
		vwr(vcc, VCC_PLL_ALPHA, 0x8000u);
		vwr(vcc, VCC_PLL_CONFIG_CTL, 0x20485699u);
		vwr(vcc, VCC_PLL_CONFIG_CTL_U, 0x00002261u);
		vwr(vcc, VCC_PLL_CONFIG_CTL_U1, 0x329a299cu);
		vwr(vcc, VCC_PLL_USER_CTL, 0x00000001u);
		vwr(vcc, VCC_PLL_USER_CTL_U, 0x00000805u);
		vwr(vcc, VCC_PLL_USER_CTL_U1, 0x00000000u);
		vwr(vcc, VCC_PLL_MODE, vrd(vcc, VCC_PLL_MODE) | (1u << 2));
		vwr(vcc, VCC_PLL_OPMODE, 1u);
		for (unsigned i = 0; i < 200; i++) {
			if (vrd(vcc, VCC_PLL_MODE) & (1u << 31)) break;
			delay_for_interval(50, NSEC_PER_USEC);
		}
		vwr(vcc, VCC_PLL_MODE, vrd(vcc, VCC_PLL_MODE) | 1u);
	}
	vwr(vcc, VCC_MVS0_CFG_RCGR, (1u << 8) | 1u);
	vwr(vcc, VCC_MVS0_CMD_RCGR, vrd(vcc, VCC_MVS0_CMD_RCGR) | 1u);
	for (unsigned i = 0; i < 100 && (vrd(vcc, VCC_MVS0_CMD_RCGR) & 1u); i++) {
		delay_for_interval(20, NSEC_PER_USEC);
	}
	if (!vgdsc_on(vcc, VCC_MVS0C_GDSCR, "mvs0c_gdsc")) return false;
	vclock_on(vcc, VCC_MVS0C_CBCR, "mvs0c_clk");
	if (!vgdsc_on(vcc, VCC_MVS0_GDSCR, "mvs0_gdsc")) return false;
	vclock_on(vcc, VCC_MVS0_CBCR, "mvs0_clk");
	/* Keep MVS0_GDSC powered ON in SW mode so VCODEC0 stays clocked for ResetCore */
	return true;
}

static bool venus_load_and_auth_fw(void) {
	uint64_t mdt_sz = 0;
	int disk = 0;
	const uint8_t *mdt = hakios_image_file("fw", "venus.mdt", &mdt_sz, &disk);
	if (!mdt || mdt_sz == 0) {
		snprintf(venus_auth_err, sizeof(venus_auth_err), "no venus.mdt");
		return false;
	}
	uint32_t phnum = mdt_segment_count(mdt, mdt_sz, 32, 64 * 1024);
	if (phnum == 0) {
		snprintf(venus_auth_err, sizeof(venus_auth_err), "bad mdt");
		return false;
	}
	uint32_t min_pa = 0xffffffffu;
	for (uint32_t i = 0; i < phnum; i++) {
		struct elf_segment seg;
		mdt_segment(mdt, i, &seg);
		if (mdt_loaded(&seg) && seg.paddr < min_pa) min_pa = seg.paddr;
	}
	if (min_pa == 0xffffffffu) return false;

	static uint8_t mdt_buf[16384] __attribute__((aligned(16384)));
	if (mdt_sz > sizeof(mdt_buf)) return false;
	memcpy(mdt_buf, mdt, (size_t)mdt_sz);
	vclean_dcache(mdt_buf, (size_t)mdt_sz);
	uint64_t mdt_pa = kvtophys((vm_offset_t)mdt_buf);

	uint64_t ans = 0;
	int64_t rc = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER,
	    VENUS_PAS_ID, mdt_pa, 0, &ans);
	if (rc != 0 || ans != 0) {
		snprintf(venus_auth_err, sizeof(venus_auth_err), "init_img rc=%lld ans=%#llx", (long long)rc, (unsigned long long)ans);
		return false;
	}
	rc = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES,
	    VENUS_PAS_ID, VENUS_PIL_PA, VENUS_PIL_SZ, &ans);
	if (rc != 0 || ans != 0) {
		snprintf(venus_auth_err, sizeof(venus_auth_err), "mem_setup rc=%lld ans=%#llx", (long long)rc, (unsigned long long)ans);
		return false;
	}

	static vm_offset_t pil_va = 0;
	if (!pil_va) pil_va = ml_io_map_wcomb(VENUS_PIL_PA, VENUS_PIL_SZ);
	if (!pil_va) return false;

	volatile uint64_t *pil64 = (volatile uint64_t *)pil_va;
	for (size_t q = 0; q < VENUS_PIL_SZ / 8; q++) pil64[q] = 0;

	unsigned loaded = 0;
	for (uint32_t i = 0; i < phnum; i++) {
		struct elf_segment seg;
		mdt_segment(mdt, i, &seg);
		if (!mdt_loaded(&seg)) continue;
		uint64_t off = (uint64_t)seg.paddr - min_pa;
		if (off + seg.memory_size > VENUS_PIL_SZ) return false;
		if (seg.file_size > 0) {
			char bname[32];
			snprintf(bname, sizeof(bname), "venus.b%02u", i);
			uint64_t bsz = 0;
			const uint8_t *bdata = hakios_image_file("fw", bname, &bsz, &disk);
			if (!bdata || bsz < seg.file_size) return false;
			volatile uint8_t *dst = (volatile uint8_t *)(pil_va + off);
			for (uint32_t k = 0; k < seg.file_size; k++) dst[k] = bdata[k];
		}
		loaded++;
	}
	__builtin_arm_dsb(0xf);

	rc = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE,
	    VENUS_PAS_ID, 0, 0, &ans);
	if (rc != 0 || ans != 0) {
		snprintf(venus_auth_err, sizeof(venus_auth_err), "auth_reset rc=%lld ans=%#llx", (long long)rc, (unsigned long long)ans);
		return false;
	}
	snprintf(venus_auth_err, sizeof(venus_auth_err), "ok(%u segs)", loaded);
	return true;
}

/* ---- Apps SMMU (0x15000000) Stage-1 CB + dynamic video buffer allocator ---- */
#define VENUS_MAX_MAPPINGS      96

struct venus_map {
	uint32_t iova;
	uint32_t size;
	vm_offset_t kva;
	bool used;
};

static struct {
	vm_offset_t smmu_g0;
	vm_offset_t smmu_g1;
	vm_offset_t smmu_cb;
	vm_offset_t pt_kva;     /* VENUS_PT_MAX x 4K pages: [0]=L1, [1]=L2, [2]=HFI L3, [3..]=dyn L3 */
	uint32_t pt_used;
	vm_offset_t q_kva;      /* 1 MiB shared HFI queue + SFR mapped at VENUS_IOVA_BASE */
	uint32_t next_iova;
	struct venus_map maps[VENUS_MAX_MAPPINGS];
	uint32_t match;
	uint32_t cb;
	bool ok;
} vsmmu;

static void vsmmu_tlb_inv(void) {
	vwr(vsmmu.smmu_cb, SMMU_CB_TLBIASID, vsmmu.cb);
	vwr(vsmmu.smmu_cb, SMMU_CB_TLBSYNC, 1);
	for (unsigned i = 0; i < 100 && (vrd(vsmmu.smmu_cb, SMMU_CB_TLBSTATUS) & 1u); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
}

static uint64_t *vsmmu_pt(uint32_t idx) {
	return (uint64_t *)(vsmmu.pt_kva + (vm_offset_t)idx * 4096u);
}

static uint64_t *vsmmu_get_l3(uint32_t iova) {
	uint64_t *l2 = vsmmu_pt(1);
	uint32_t l2_idx = (iova >> 21) & 0x1ffu;
	if (l2[l2_idx] & 1ULL) {
		uint64_t pa = l2[l2_idx] & 0x0000fffffffff000ULL;
		for (uint32_t i = 2; i < vsmmu.pt_used; i++) {
			if (kvtophys((vm_offset_t)vsmmu_pt(i)) == pa) return vsmmu_pt(i);
		}
		return NULL;
	}
	if (vsmmu.pt_used >= VENUS_PT_MAX) return NULL;
	uint32_t idx = vsmmu.pt_used++;
	uint64_t *l3 = vsmmu_pt(idx);
	bzero(l3, 4096);
	l2[l2_idx] = kvtophys((vm_offset_t)l3) | 3ULL;
	vclean_dcache(&l2[l2_idx], 64);
	return l3;
}

static bool venus_smmu_init(const struct hakios_board *board) {
	uint64_t smmu_pa = board->smmu.apps ? board->smmu.apps : VENUS_SMMU_PA;
	vm_offset_t g0 = ml_io_map_unmappable(smmu_pa, 0x2000, VM_WIMG_IO);
	if (!g0) {
		snprintf(venus_hfi_err, sizeof(venus_hfi_err), "smmu_g0 map fail");
		return false;
	}
	uint32_t idr0 = vrd(g0, SMMU_IDR0);
	uint32_t idr1 = vrd(g0, SMMU_IDR1);
	uint32_t page_sz = (idr1 >> 31) ? 0x10000u : 0x1000u;
	uint32_t num_pages = 2u << ((idr1 >> 28) & 7u);
	uint32_t matches = idr0 & 0xffu;
	uint32_t contexts = idr1 & 0xffu;
	uint32_t sees = (1u << 31) | (VENUS_SMMU_MASK << 16) | VENUS_SMMU_SID;

	bool used_cb[256] = { false };
	uint32_t match = ~0u, covering = ~0u, left_cb = ~0u;
	for (uint32_t n = 0; n < matches && SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr = vrd(g0, SMMU_SMR(n));
		uint32_t s2cr = vrd(g0, SMMU_S2CR(n));
		if (smr >> 31) {
			used_cb[s2cr & 0xffu] = true;
			if (((smr ^ VENUS_SMMU_SID) & ~((smr >> 16) | VENUS_SMMU_MASK) & 0x7fffu) == 0 && covering == ~0u) {
				covering = n;
				if (((s2cr >> 16) & 3u) == 0 && (s2cr & 0xffu) < contexts) left_cb = s2cr & 0xffu;
			}
		} else if (match == ~0u) {
			match = n;
		}
	}
	if (covering != ~0u) {
		match = covering;
		vwr(g0, SMMU_S2CR(match), 2u << 16);
	}
	uint32_t cb = left_cb;
	if (cb == ~0u) {
		for (uint32_t c = 0; c < contexts; c++) {
			if (!used_cb[c]) {
				vm_offset_t probe = ml_io_map_unmappable(smmu_pa + (uint64_t)(num_pages + c) * page_sz, 0x1000, VM_WIMG_IO);
				if (probe && (vrd(probe, SMMU_CB_SCTLR) & 1u) == 0) {
					cb = c;
					vsmmu.smmu_cb = probe;
					break;
				}
			}
		}
	} else {
		vsmmu.smmu_cb = ml_io_map_unmappable(smmu_pa + (uint64_t)(num_pages + cb) * page_sz, 0x1000, VM_WIMG_IO);
	}
	if (match == ~0u || cb >= contexts || !vsmmu.smmu_cb) {
		snprintf(venus_hfi_err, sizeof(venus_hfi_err), "smmu no free smr/cb");
		return false;
	}
	vm_offset_t g1 = ml_io_map_unmappable(smmu_pa + page_sz, 0x1000, VM_WIMG_IO);
	if (!g1) return false;

	if (kmem_alloc(kernel_map, &vsmmu.pt_kva, VENUS_PT_MAX * 4096u, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS ||
	    kmem_alloc(kernel_map, &vsmmu.q_kva, VENUS_QSHARED_SZ, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		snprintf(venus_hfi_err, sizeof(venus_hfi_err), "kmem_alloc fail");
		return false;
	}
	vsmmu.pt_used = 3;

	uint64_t *l1 = vsmmu_pt(0);
	uint64_t *l2 = vsmmu_pt(1);
	uint64_t *l3 = vsmmu_pt(2);
	uint64_t l1_pa = kvtophys((vm_offset_t)l1);
	l1[(VENUS_IOVA_BASE >> 30) & 0x1ffu] = kvtophys((vm_offset_t)l2) | 3ULL;
	l2[(VENUS_IOVA_BASE >> 21) & 0x1ffu] = kvtophys((vm_offset_t)l3) | 3ULL;
	for (uint32_t off = 0; off < VENUS_QSHARED_SZ; off += 4096) {
		l3[((VENUS_IOVA_BASE + off) >> 12) & 0x1ffu] = kvtophys(vsmmu.q_kva + off) | VENUS_PTE_NC_RW;
	}
	vclean_dcache((const void *)vsmmu.pt_kva, 3 * 4096u);
	vclean_dcache((const void *)vsmmu.q_kva, VENUS_QSHARED_SZ);

	uint64_t ttbr0 = l1_pa | ((uint64_t)cb << 48);
	vm_offset_t cbr = vsmmu.smmu_cb;
	vwr(cbr, SMMU_CB_SCTLR, 0);
	vwr(g1, SMMU_CBA2R(cb), SMMU_CBA2R_64_BIT);
	vwr(g1, SMMU_CBAR(cb), SMMU_CBAR_STAGE_1);
	vwr(cbr, SMMU_CB_TCR2, SMMU_TCR2);
	vwr(cbr, SMMU_CB_TCR, SMMU_TCR_39_BITS);
	vwr(cbr, SMMU_CB_TTBR0, (uint32_t)ttbr0);
	vwr(cbr, SMMU_CB_TTBR0 + 4, (uint32_t)(ttbr0 >> 32));
	vwr(cbr, SMMU_CB_TTBR1, 0);
	vwr(cbr, SMMU_CB_TTBR1 + 4, 0);
	vwr(cbr, SMMU_CB_MAIR0, SMMU_MAIR0);
	vwr(cbr, SMMU_CB_MAIR1, 0);
	vwr(cbr, SMMU_CB_FSR, SMMU_FSR_ALL);
	vsmmu.cb = cb;
	vsmmu_tlb_inv();
	vwr(cbr, SMMU_CB_SCTLR, SMMU_SCTLR_ON);
	vwr(g0, SMMU_S2CR(match), cb);
	vwr(g0, SMMU_SMR(match), sees);

	if (vrd(g0, SMMU_SMR(match)) != sees || (vrd(g0, SMMU_S2CR(match)) & 0x300ffu) != cb ||
	    !(vrd(cbr, SMMU_CB_SCTLR) & 1u)) {
		snprintf(venus_hfi_err, sizeof(venus_hfi_err), "smmu write rejected");
		return false;
	}
	vsmmu.smmu_g0 = g0;
	vsmmu.smmu_g1 = g1;
	vsmmu.match = match;
	vsmmu.next_iova = VENUS_BUF_IOVA_BASE;
	vsmmu.ok = true;
	return true;
}

static uint32_t vsmmu_alloc_buf(uint32_t size, uint8_t **kva_out, uint32_t *plen_out) {
	uint32_t sz = valign_up(size, 4096u);
	if (sz == 0 || vsmmu.next_iova + sz > VENUS_BUF_IOVA_LIMIT) return 0;
	int slot = -1;
	for (int i = 0; i < VENUS_MAX_MAPPINGS; i++) {
		if (!vsmmu.maps[i].used) { slot = i; break; }
	}
	if (slot < 0) return 0;
	vm_offset_t kva = 0;
	if (kmem_alloc(kernel_map, &kva, sz, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	uint32_t iova = vsmmu.next_iova;
	for (uint32_t off = 0; off < sz; off += 4096u) {
		uint64_t *l3 = vsmmu_get_l3(iova + off);
		if (!l3) {
			kmem_free(kernel_map, kva, sz);
			return 0;
		}
		l3[((iova + off) >> 12) & 0x1ffu] = kvtophys(kva + off) | VENUS_PTE_NC_RW;
	}
	vclean_dcache((const void *)vsmmu.pt_kva, vsmmu.pt_used * 4096u);
	vclean_dcache((const void *)kva, sz);
	vsmmu_tlb_inv();

	vsmmu.maps[slot].iova = iova;
	vsmmu.maps[slot].size = sz;
	vsmmu.maps[slot].kva = kva;
	vsmmu.maps[slot].used = true;
	vsmmu.next_iova = valign_up(iova + sz + 4096u, 4096u); /* 4K guard page */
	if (kva_out) *kva_out = (uint8_t *)kva;
	if (plen_out) *plen_out = sz;
	return iova;
}

static void vsmmu_unmap_buf(uint32_t iova) {
	for (int i = 0; i < VENUS_MAX_MAPPINGS; i++) {
		if (vsmmu.maps[i].used && vsmmu.maps[i].iova == iova) {
			uint32_t sz = vsmmu.maps[i].size;
			for (uint32_t off = 0; off < sz; off += 4096u) {
				uint64_t *l3 = vsmmu_get_l3(iova + off);
				if (l3) l3[((iova + off) >> 12) & 0x1ffu] = 0;
			}
			vclean_dcache((const void *)vsmmu.pt_kva, vsmmu.pt_used * 4096u);
			vsmmu_tlb_inv();
			kmem_free(kernel_map, vsmmu.maps[i].kva, sz);
			vsmmu.maps[i].used = false;
			return;
		}
	}
}

static void vsmmu_reset_session(void) {
	for (int i = 0; i < VENUS_MAX_MAPPINGS; i++) {
		if (vsmmu.maps[i].used) {
			uint32_t iova = vsmmu.maps[i].iova;
			uint32_t sz = vsmmu.maps[i].size;
			for (uint32_t off = 0; off < sz; off += 4096u) {
				uint64_t *l3 = vsmmu_get_l3(iova + off);
				if (l3) l3[((iova + off) >> 12) & 0x1ffu] = 0;
			}
			kmem_free(kernel_map, vsmmu.maps[i].kva, sz);
			vsmmu.maps[i].used = false;
		}
	}
	vclean_dcache((const void *)vsmmu.pt_kva, vsmmu.pt_used * 4096u);
	vsmmu_tlb_inv();
	vsmmu.next_iova = VENUS_BUF_IOVA_BASE;
}

/* ---- HFI transport ---- */
static vm_offset_t venus_core_va = 0;
static uint32_t hfi_pkt[2048]; /* 8 KiB (HFI_MSG_SYS_INIT on SM8250 is 3192 bytes) */

static struct hfi_qhdr *venus_qhdr(unsigned idx) {
	return (struct hfi_qhdr *)(vsmmu.q_kva + sizeof(struct hfi_qtbl_hdr) + idx * sizeof(struct hfi_qhdr));
}

static int vhfi_write(const uint32_t *pkt) {
	uint32_t bytes = pkt[0];
	uint32_t dwords = bytes >> 2;
	struct hfi_qhdr *qh = venus_qhdr(0);
	vclean_dcache(qh, sizeof(*qh));
	uint32_t wr_idx = qh->write_idx;
	uint32_t rd_idx = qh->read_idx;
	uint32_t qsize = qh->q_size;
	if (!dwords || !qsize || wr_idx >= qsize) return -EINVAL;
	uint32_t empty = (wr_idx >= rd_idx) ? (qsize - (wr_idx - rd_idx)) : (rd_idx - wr_idx);
	if (empty <= dwords) return -ENOSPC;
	uint32_t *qbase = (uint32_t *)(vsmmu.q_kva + VENUS_Q_OFF_CMD);
	for (uint32_t i = 0; i < dwords; i++) {
		qbase[(wr_idx + i) % qsize] = pkt[i];
	}
	vclean_dcache(qbase, VENUS_Q_SIZE);
	qh->write_idx = (wr_idx + dwords) % qsize;
	qh->tx_req = 0;
	vclean_dcache(qh, sizeof(*qh));
	vwr(venus_core_va, CPU_IC_SOFTINT_V6, 1u);
	return 0;
}

static int vhfi_read_one(void) {
	struct hfi_qhdr *qh = venus_qhdr(1);
	uint32_t *qbase = (uint32_t *)(vsmmu.q_kva + VENUS_Q_OFF_MSG);
	vclean_dcache(qh, sizeof(*qh));
	uint32_t rd_idx = qh->read_idx;
	uint32_t wr_idx = qh->write_idx;
	uint32_t qsize = qh->q_size;
	if (rd_idx == wr_idx || !qsize) return 0;
	vclean_dcache(qbase, VENUS_Q_SIZE);
	uint32_t sz = qbase[rd_idx];
	uint32_t dwords = sz >> 2;
	if (dwords == 0 || dwords > 2048u) {
		qh->read_idx = wr_idx;
		vclean_dcache(qh, sizeof(*qh));
		return -EIO;
	}
	for (uint32_t i = 0; i < dwords; i++) {
		hfi_pkt[i] = qbase[(rd_idx + i) % qsize];
	}
	qh->read_idx = (rd_idx + dwords) % qsize;
	vclean_dcache(qh, sizeof(*qh));
	if (vrd(venus_core_va, WRAPPER_INTR_STATUS) & 0x4u) {
		vwr(venus_core_va, CPU_CS_A2HSOFTINTCLR, 1u);
		vwr(venus_core_va, WRAPPER_INTR_CLEAR, 0x4u);
	}
	return (int)dwords;
}

/* ---- Decode session & SweetVenusUserClient state ---- */
#define V_MAXCL         4
#define V_RXQ_MAX       32

struct v_vbuf {
	uint32_t iova;
	uint32_t size;
	uint8_t *kva;
	int fw;
};

struct v_rx_item {
	struct sweet_venus_msg msg;
	uint8_t *data;
	uint32_t data_len;
};

struct v_client {
	bool used;
	bool closing;
	bool owner_drop_pending;
	int active_calls;
	bool tx_pending;
	struct sweet_venus_msg tx_msg;
	uint8_t *tx_data;
	uint32_t tx_data_len;
	struct v_rx_item rxq[V_RXQ_MAX];
	uint32_t rx_head, rx_tail, rx_count;
};

static LCK_GRP_DECLARE(v_lck_grp, "hakios_venus");
static LCK_MTX_DECLARE(v_lock, &v_lck_grp);
static struct v_client v_cl[V_MAXCL];
static int v_worker_wq;
static bool v_worker_started = false;

static struct {
	bool hw_up;
	bool hfi_open;
	int owner;
	bool sess_hevc;
	uint32_t hint_w, hint_h;
	int w, h, cx, cy, cw, ch;
	int rw, rh, rcount;
	uint32_t ystride, yscan;
	int nin, ndpb, nopb, nintl, nreq;
	uint32_t req[16][8];
	struct v_vbuf in[8], dpb[32], opb[32], intl[16];
	uint32_t intl_type[16];
	int started, stopping, hold, reconfig, eos, err;
	uint32_t frames, frames_total, sessions_total;
	uint32_t ebds, fbds, fbd_st0, fbd_st1, evs, last_ev, reconf_cnt;
} vs;

static void (*v_on_pkt)(int nwords) = NULL;

static int vhfi_wait(uint32_t want, uint32_t timeout_ms) {
	uint64_t t0 = vnow_ms();
	for (;;) {
		int n = vhfi_read_one();
		if (n > 0) {
			if (v_on_pkt) v_on_pkt(n);
			if (want && hfi_pkt[1] == want) return 0;
			continue;
		}
		if (n < 0) return -EIO;
		if (want == 0 && vnow_ms() - t0 >= timeout_ms) return 0;
		if (vnow_ms() - t0 >= timeout_ms) return -ETIMEDOUT;
		vsleep_ms(1);
	}
}

/* ---- Minimal H.264 / HEVC SPS parser for initial frame dimensions & crop ---- */
struct v_bits { const uint8_t *p; size_t n, i; };
static uint32_t vgb(struct v_bits *b, int k) {
	uint32_t v = 0;
	while (k-- > 0 && b->i < b->n * 8) {
		v = (v << 1) | ((b->p[b->i >> 3] >> (7 - (b->i & 7))) & 1u);
		b->i++;
	}
	return v;
}
static uint32_t vue(struct v_bits *b) {
	int z = 0;
	while (b->i < b->n * 8 && !vgb(b, 1) && z < 31) z++;
	return z ? ((1u << z) - 1u + vgb(b, z)) : 0u;
}
static void vse(struct v_bits *b) { (void)vue(b); }

static bool v_parse_h264_sps(const uint8_t *nal, size_t len, int *w, int *h, int *cx, int *cy, int *cw, int *ch) {
	uint8_t rbsp[256];
	size_t r = 0;
	for (size_t i = 1; i < len && r < sizeof(rbsp); i++) {
		if (i + 2 < len && nal[i] == 0 && nal[i + 1] == 0 && nal[i + 2] == 3) {
			rbsp[r++] = 0;
			if (r < sizeof(rbsp)) rbsp[r++] = 0;
			i += 2;
		} else {
			rbsp[r++] = nal[i];
		}
	}
	if (r < 4) return false;
	struct v_bits b = { rbsp, r, 0 };
	uint32_t prof = vgb(&b, 8);
	(void)vgb(&b, 16);
	(void)vue(&b);
	uint32_t chroma = 1;
	if (prof == 100 || prof == 110 || prof == 122 || prof == 244 || prof == 44 || prof == 83 || prof == 86 || prof == 118 || prof == 128) {
		chroma = vue(&b);
		if (chroma == 3) (void)vgb(&b, 1);
		(void)vue(&b); (void)vue(&b); (void)vgb(&b, 1);
		if (vgb(&b, 1)) {
			int cnt = (chroma != 3) ? 8 : 12;
			for (int i = 0; i < cnt; i++) {
				if (vgb(&b, 1)) {
					int sz = (i < 6) ? 16 : 64, last = 8, next = 8;
					for (int j = 0; j < sz; j++) {
						if (next) {
							uint32_t u = vue(&b);
							int32_t d = (u & 1) ? (int32_t)((u + 1) >> 1) : -(int32_t)(u >> 1);
							next = (last + d + 256) & 255;
						}
						last = next ? next : last;
					}
				}
			}
		}
	}
	(void)vue(&b);
	uint32_t poc = vue(&b);
	if (poc == 0) (void)vue(&b);
	else if (poc == 1) {
		(void)vgb(&b, 1); vse(&b); vse(&b);
		uint32_t n = vue(&b);
		for (uint32_t i = 0; i < n && i < 256; i++) vse(&b);
	}
	(void)vue(&b); (void)vgb(&b, 1);
	uint32_t mw = vue(&b) + 1u;
	uint32_t mh = vue(&b) + 1u;
	uint32_t fm = vgb(&b, 1);
	if (!fm) (void)vgb(&b, 1);
	(void)vgb(&b, 1);
	uint32_t cl = 0, cr = 0, ct = 0, cb = 0;
	if (vgb(&b, 1)) { cl = vue(&b); cr = vue(&b); ct = vue(&b); cb = vue(&b); }
	int W = (int)(mw * 16u), H = (int)((2u - fm) * mh * 16u);
	if (W < 16 || H < 16 || W > 8192 || H > 8192) return false;
	int ux = (chroma == 1 || chroma == 2) ? 2 : 1;
	int uy = (chroma == 1 ? 2 : 1) * (int)(2u - fm);
	*w = W; *h = H;
	*cx = (int)cl * ux; *cy = (int)ct * uy;
	*cw = W - (int)(cl + cr) * ux; *ch = H - (int)(ct + cb) * uy;
	if (*cw <= 0 || *ch <= 0) { *cx = *cy = 0; *cw = W; *ch = H; }
	return true;
}

static bool v_parse_hevc_sps(const uint8_t *nal, size_t len, int *w, int *h, int *cx, int *cy, int *cw, int *ch) {
	uint8_t rbsp[256];
	size_t r = 0;
	for (size_t i = 2; i < len && r < sizeof(rbsp); i++) {
		if (i + 2 < len && nal[i] == 0 && nal[i + 1] == 0 && nal[i + 2] == 3) {
			rbsp[r++] = 0;
			if (r < sizeof(rbsp)) rbsp[r++] = 0;
			i += 2;
		} else {
			rbsp[r++] = nal[i];
		}
	}
	if (r < 16) return false;
	struct v_bits b = { rbsp, r, 0 };
	(void)vgb(&b, 4);
	uint32_t max_sub = vgb(&b, 3);
	(void)vgb(&b, 1);
	/* profile_tier_level(1, max_sub) */
	(void)vgb(&b, 8 + 32 + 48 + 8);
	uint32_t sub_p[8] = { 0 }, sub_l[8] = { 0 };
	for (uint32_t i = 0; i < max_sub && i < 8; i++) { sub_p[i] = vgb(&b, 1); sub_l[i] = vgb(&b, 1); }
	if (max_sub > 0) for (uint32_t i = max_sub; i < 8; i++) (void)vgb(&b, 2);
	for (uint32_t i = 0; i < max_sub && i < 8; i++) {
		if (sub_p[i]) (void)vgb(&b, 8 + 32 + 48);
		if (sub_l[i]) (void)vgb(&b, 8);
	}
	(void)vue(&b);
	uint32_t chroma = vue(&b);
	if (chroma == 3) (void)vgb(&b, 1);
	uint32_t W = vue(&b), H = vue(&b);
	if (W < 16 || H < 16 || W > 8192 || H > 8192) return false;
	uint32_t cl = 0, cr = 0, ct = 0, cb = 0;
	if (vgb(&b, 1)) { cl = vue(&b); cr = vue(&b); ct = vue(&b); cb = vue(&b); }
	int ux = (chroma == 1 || chroma == 2) ? 2 : 1;
	int uy = (chroma == 1) ? 2 : 1;
	*w = (int)valign_up(W, 16u); *h = (int)valign_up(H, 16u);
	*cx = (int)cl * ux; *cy = (int)ct * uy;
	*cw = (int)W - (int)(cl + cr) * ux; *ch = (int)H - (int)(ct + cb) * uy;
	if (*cw <= 0 || *ch <= 0) { *cx = *cy = 0; *cw = (int)W; *ch = (int)H; }
	return true;
}

static bool v_find_sps(const uint8_t *s, size_t len, bool hevc, int *w, int *h, int *cx, int *cy, int *cw, int *ch) {
	for (size_t i = 0; i + 4 < len; i++) {
		size_t sc = 0;
		if (s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 1) sc = 3;
		else if (s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 0 && s[i + 3] == 1) sc = 4;
		if (!sc) continue;
		size_t ns = i + sc;
		size_t ne = len;
		for (size_t j = ns; j + 3 < len; j++) {
			if (s[j] == 0 && s[j + 1] == 0 && (s[j + 2] == 1 || (s[j + 2] == 0 && s[j + 3] == 1))) { ne = j; break; }
		}
		if (!hevc && (s[ns] & 0x1fu) == 7u && v_parse_h264_sps(s + ns, ne - ns, w, h, cx, cy, cw, ch)) return true;
		if (hevc && ((s[ns] >> 1) & 0x3fu) == 33u && v_parse_hevc_sps(s + ns, ne - ns, w, h, cx, cy, cw, ch)) return true;
		i = ne > 0 ? ne - 1 : i;
	}
	return false;
}

/* ---- Client RX queue helper ---- */
static void v_send_msg(int cid, struct sweet_venus_msg *m, uint8_t *payload, uint32_t plen) {
	if (cid < 0 || cid >= V_MAXCL) {
		if (payload && plen) kfree_data(payload, plen);
		return;
	}
	m->magic = SV_MAGIC;
	m->version = SV_PROTO_VERSION;
	m->len = plen;
	lck_mtx_lock(&v_lock);
	struct v_client *c = &v_cl[cid];
	if (!c->used || c->closing || c->rx_count >= V_RXQ_MAX) {
		lck_mtx_unlock(&v_lock);
		if (payload && plen) kfree_data(payload, plen);
		return;
	}
	struct v_rx_item *it = &c->rxq[c->rx_tail];
	it->msg = *m;
	it->data = payload;
	it->data_len = plen;
	c->rx_tail = (c->rx_tail + 1u) % V_RXQ_MAX;
	c->rx_count++;
	wakeup(&c->rxq);
	lck_mtx_unlock(&v_lock);
}

static void v_reply(int cid, uint16_t type, int32_t status, uint32_t seq) {
	struct sweet_venus_msg m;
	bzero(&m, sizeof(m));
	m.type = type;
	m.status = status;
	m.seq = seq;
	m.frames = vs.frames;
	v_send_msg(cid, &m, NULL, 0);
}

/* ---- HFI session helpers ---- */
static int v_sess_cmd(uint32_t type) {
	uint32_t c[3] = { 12, type, V_SESSION_ID };
	return vhfi_write(c);
}

static int v_set_prop_ex(uint32_t prop, uint32_t a, uint32_t b, uint32_t c, unsigned n, bool allow_refuse) {
	uint32_t p[8] = { 20u + 4u * n, HFI_CMD_S_SET_PROP, V_SESSION_ID, 1u, prop, a, b, c };
	if (vhfi_write(p) != 0) return -EIO;
	(void)vhfi_wait(0, 15);
	if (vs.err) {
		uint32_t e = (uint32_t)vs.err;
		if (allow_refuse && (e == 0x1007u || e == 0x1008u || e == 0x1002u)) {
			vs.err = 0;
			return 0;
		}
		return -EIO;
	}
	return 0;
}
static int v_set_prop(uint32_t prop, uint32_t a, uint32_t b, uint32_t c, unsigned n) {
	return v_set_prop_ex(prop, a, b, c, n, false);
}

/*
 * SM8250 IRIS2 (HFI_VERSION_6XX) removed HFI_CMD_S_GET_PROP(HFI_P_BUF_REQ) from
 * firmware; Linux drivers/media/platform/qcom/venus/hfi_plat_bufs_v6.c computes
 * all buffer requirements on the host instead.
 */
static int v_get_bufreq(void) {
	uint32_t W = valign_up((uint32_t)vs.w, 128u);
	uint32_t H = valign_up((uint32_t)vs.h, 32u);
	uint32_t prod = valign_up((uint32_t)vs.w, 16u) * valign_up((uint32_t)vs.h, 16u);
	if (prod < 1280u * 736u) prod = 1280u * 736u;
	uint32_t nv12_sz = valign_up(W * H * 3u / 2u, 4096u);
	uint32_t ubwc_sz = valign_up(W * H * 2u + 262144u, 4096u);
	uint32_t in_sz = valign_up(prod * 3u / 2u, 4096u);
	if (in_sz < 0x100000u) in_sz = 0x100000u;
	/* Exact Linux hfi_plat_bufs_v6.c: size_yuv * (1 + 3) = 6 * prod (>= 5.65 MiB for <=720p) */
	uint32_t scr_sz = valign_up(((prod * 3u) >> 1) * 4u + 65536u, 4096u);
	uint32_t scr1_sz = valign_up(prod * 6u, 4096u);
	if (scr1_sz < 0x800000u) scr1_sz = 0x800000u;
	uint32_t pers1_sz = 0x100000u; /* 1 MiB */

	bzero(vs.req, sizeof(vs.req));
	/* req[i]: [0]=type, [1]=size, [2]=region_size, [3]=count_min, [4]=hold_count, [5]=count_actual */
	const uint32_t tbl[6][6] = {
		{ HFI_B_INPUT,   in_sz,    0, 4, 1, 4 },
		{ HFI_B_OUTPUT,  ubwc_sz,  0, 8, 1, 8 },
		{ HFI_B_OUTPUT2, nv12_sz,  0, 8, 1, 8 },
		{ 6u,            scr_sz,   0, 1, 1, 1 }, /* INTERNAL_SCRATCH (V6) */
		{ 7u,            scr1_sz,  0, 1, 1, 1 }, /* INTERNAL_SCRATCH_1 (V6) */
		{ 5u,            pers1_sz, 0, 1, 1, 1 }, /* INTERNAL_PERSIST_1 */
	};
	vs.nreq = 6;
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) vs.req[i][j] = tbl[i][j];
	}
	return 0;
}

static uint32_t *v_req_of(uint32_t type) {
	for (int i = 0; i < vs.nreq; i++) if (vs.req[i][0] == type) return vs.req[i];
	return NULL;
}

static int v_buf_cmd(uint32_t type, uint32_t iova, uint32_t size, int release) {
	int out = (type == HFI_B_OUTPUT || type == HFI_B_OUTPUT2);
	uint32_t p[10] = { out ? 40u : 36u, release ? HFI_CMD_S_REL_BUFS : HFI_CMD_S_SET_BUFS,
	    V_SESSION_ID, type, size, 0, release ? 1u : size, 1, iova, 0 };
	return vhfi_write(p);
}

static int v_ftb(uint32_t stream, struct v_vbuf *b) {
	if (vs.stopping || vs.hold) return 0;
	uint32_t p[11] = { 44, HFI_CMD_S_FTB, V_SESSION_ID, stream, 0, b->size, 0, b->iova, b->iova, 0, 0 };
	b->fw = 1;
	return vhfi_write(p);
}

static void v_ftb_all(void) {
	for (int i = 0; i < vs.ndpb; i++) if (!vs.dpb[i].fw) (void)v_ftb(0, &vs.dpb[i]);
	for (int i = 0; i < vs.nopb; i++) if (!vs.opb[i].fw) (void)v_ftb(1, &vs.opb[i]);
}

static struct v_vbuf *v_find_buf(struct v_vbuf *v, int n, uint32_t iova) {
	for (int i = 0; i < n; i++) if (v[i].iova == iova) return &v[i];
	return NULL;
}

static int v_alloc_vbuf(struct v_vbuf *out, uint32_t size) {
	uint8_t *kva = NULL;
	uint32_t plen = 0;
	uint32_t iova = vsmmu_alloc_buf(size, &kva, &plen);
	if (!iova || !kva) return -ENOMEM;
	out->iova = iova;
	out->size = plen;
	out->kva = kva;
	out->fw = 0;
	return 0;
}

static void v_dec_layout(void) {
	vs.ystride = valign_up((uint32_t)vs.w, 128u);
	vs.yscan = valign_up((uint32_t)vs.h, 32u);
}

static int v_dec_alloc_outputs(int count) {
	uint32_t *ro = v_req_of(HFI_B_OUTPUT), *r2 = v_req_of(HFI_B_OUTPUT2);
	if (!ro || !ro[1] || !r2 || !r2[1]) return -EIO;
	int n = count;
	if (n < (int)r2[3]) n = (int)r2[3];
	if (n < (int)r2[4]) n = (int)r2[4];
	if (n < 1) n = 1;
	if (n > 32) n = 32;
	int nd = count;
	if (nd < (int)ro[3]) nd = (int)ro[3];
	if (nd < (int)ro[4]) nd = (int)ro[4];
	if (nd < 1) nd = 1;
	if (nd > 32) nd = 32;

	if (v_set_prop(HFI_P_BUF_SIZE_MIN, HFI_B_OUTPUT, ro[1], 0, 2) != 0 ||
	    v_set_prop(HFI_P_BUF_COUNT, HFI_B_OUTPUT, (uint32_t)nd, (uint32_t)nd, 3) != 0) return -EIO;
	vs.ndpb = 0;
	for (int i = 0; i < nd; i++) {
		if (v_alloc_vbuf(&vs.dpb[i], ro[1]) != 0) return -ENOMEM;
		vs.dpb[i].size = ro[1];
		vs.ndpb++;
	}
	uint32_t need = valign_up(vs.ystride * vs.yscan * 3u / 2u, 4096u);
	uint32_t sz = (r2[1] > need) ? r2[1] : need;
	if (v_set_prop(HFI_P_BUF_SIZE_MIN, HFI_B_OUTPUT2, sz, 0, 2) != 0 ||
	    v_set_prop(HFI_P_BUF_COUNT, HFI_B_OUTPUT2, (uint32_t)n, (uint32_t)n, 3) != 0) return -EIO;
	vs.nopb = 0;
	for (int i = 0; i < n; i++) {
		if (v_alloc_vbuf(&vs.opb[i], sz) != 0) return -ENOMEM;
		vs.opb[i].size = sz;
		vs.nopb++;
	}
	return 0;
}

static void v_dec_frame_out(struct v_vbuf *b, const uint32_t *f) {
	uint64_t t0 = vnow_us();
	uint32_t need = vs.ystride * vs.yscan * 3u / 2u;
	if (need > b->size) return;
	vclean_dcache(b->kva, need);
	uint8_t *payload = kalloc_data(need, Z_WAITOK);
	if (!payload) return;
	memcpy(payload, b->kva, need);
	uint64_t t1 = vnow_us();

	struct sweet_venus_msg m;
	bzero(&m, sizeof(m));
	m.type = SV_MSG_DECODED;
	m.pts = ((uint64_t)f[6] << 32) | f[7];
	m.flags = f[8];
	m.width = (uint32_t)vs.cw;
	m.height = (uint32_t)vs.ch;
	m.crop_x = (uint32_t)vs.cx;
	m.crop_y = (uint32_t)vs.cy;
	m.stride = vs.ystride;
	m.scanlines = vs.yscan;
	m.filled = f[13];
	m.pic_type = f[22];
	m.seq = vs.frames;
	m.fbd_w = f[15];
	m.fbd_h = f[16];
	m.fbd_x = f[17];
	m.fbd_y = f[18];
	m.copy_us = (uint32_t)(t1 - t0);
	m.surface = 0;
	vs.frames++;
	vs.frames_total++;
	v_send_msg(vs.owner, &m, payload, need);
}

static void v_dec_seq_changed(const uint32_t *p, int n) {
	unsigned nprop = p[5];
	int k = 6;
	vs.rw = vs.w; vs.rh = vs.h; vs.rcount = 0;
	while (nprop-- && k < n) {
		uint32_t id = p[k++];
		static const struct { uint32_t id, words; } sz[] = {
			{ HFI_P_FRAME_SIZE, 3 }, { HFI_P_PROFILE, 2 }, { HFI_P_BITDEPTH, 2 },
			{ HFI_P_PICSTRUCT, 1 }, { HFI_P_DPB_COUNTS, 3 }, { HFI_P_COLOUR, 1 },
			{ HFI_P_ENTROPY, 1 }, { HFI_P_BUF_REQ, 8 }, { HFI_P_CROP, 7 }
		};
		unsigned w = 0;
		for (unsigned i = 0; i < sizeof(sz) / sizeof(sz[0]); i++) if (sz[i].id == id) w = sz[i].words;
		if (!w || k + (int)w > n) break;
		if (id == HFI_P_FRAME_SIZE) { vs.rw = (int)p[k + 1]; vs.rh = (int)p[k + 2]; }
		else if (id == HFI_P_BUF_REQ) { vs.rcount = (int)p[k + 3]; }
		else if (id == HFI_P_CROP && p[k + 5] && p[k + 6]) {
			vs.cx = (int)p[k + 3]; vs.cy = (int)p[k + 4];
			vs.cw = (int)p[k + 5]; vs.ch = (int)p[k + 6];
		}
		k += (int)w;
	}
}

static void v_dump_dbg_to_sfr(void) {
	struct hfi_qhdr *dq = venus_qhdr(2);
	vclean_dcache(dq, sizeof(*dq));
	uint32_t dr = dq->read_idx, dw = dq->write_idx, dsz = dq->q_size;
	static char tmp[8192];
	size_t pos = 0;
	if (dr != dw && dsz > 0) {
		uint32_t *db = (uint32_t *)(vsmmu.q_kva + VENUS_Q_OFF_DBG);
		vclean_dcache(db, VENUS_Q_SIZE);
		while (dr != dw && pos < sizeof(tmp) - 16) {
			uint32_t n = db[dr] >> 2;
			if (n < 5 || n > 128) break;
			for (uint32_t w = 5; w < n && pos < sizeof(tmp) - 2; w++) {
				uint32_t v = db[(dr + w) % dsz];
				for (int b = 0; b < 4 && pos < sizeof(tmp) - 2; b++) {
					char ch = (char)((v >> (8 * b)) & 0xff);
					if (ch >= 0x20 && ch <= 0x7e) tmp[pos++] = ch;
				}
			}
			tmp[pos++] = ';';
			dr = (dr + n) % dsz;
		}
		dq->read_idx = dr;
		vclean_dcache(dq, sizeof(*dq));
	}
	tmp[pos] = '\0';
	size_t start = (pos > 980) ? (pos - 980) : 0;
	strlcpy(venus_sfr_str, tmp + start, sizeof(venus_sfr_str));
}

static void v_dec_pkt(int n) {
	uint32_t p[64];
	int cnt = (n < 64) ? n : 64;
	memcpy(p, hfi_pkt, 4u * (unsigned)cnt);
	if (p[1] == HFI_MSG_S_EBD && cnt >= 10) {
		struct v_vbuf *b = v_find_buf(vs.in, vs.nin, p[7]);
		if (b) b->fw = 0;
		vs.ebds++;
	} else if (p[1] == HFI_MSG_S_FBD && cnt >= 24) {
		vs.fbds++;
		bool is_frame = (p[3] == 1u);
		if (is_frame) vs.fbd_st1++; else vs.fbd_st0++;
		struct v_vbuf *b = is_frame ? v_find_buf(vs.opb, vs.nopb, p[23]) : v_find_buf(vs.dpb, vs.ndpb, p[23]);
		if (b) b->fw = 0;
		if (is_frame && b && p[13] && !(p[8] & HFI_F_DROP) && !vs.hold) {
			v_dec_frame_out(b, p);
		}
		if (p[8] & HFI_F_EOS) vs.eos = 1;
		if (b && !(p[8] & HFI_F_READONLY) && !vs.eos) (void)v_ftb(is_frame ? 1u : 0u, b);
	} else if (p[1] == HFI_MSG_EVENT && cnt >= 6) {
		vs.evs++;
		vs.last_ev = p[3];
		if (p[3] == HFI_EV_SESS_ERR) {
			if (p[4] != HFI_ERR_SCALE && p[4] != HFI_ERR_UPSCALE) {
				printf("venus: decode session error %#x (d2=%#x)\n", p[4], p[5]);
				vs.err = (int)p[4];
			}
		} else if (p[3] == HFI_EV_SEQ_CHG) {
			v_dec_seq_changed(p, cnt);
			vs.reconfig = (p[4] == HFI_EV_INSUFF) ? 2 : 1;
			vs.reconf_cnt++;
		} else if (p[3] == HFI_EV_REL_REF && cnt >= 9) {
			struct v_vbuf *b = v_find_buf(vs.opb, vs.nopb, p[6]);
			if (b && !b->fw && !vs.eos) (void)v_ftb(1u, b);
		}
	}
}

static int v_dec_reconfig(void) {
	int kind = vs.reconfig;
	vs.reconfig = 0;
	if (kind == 1) {
		if (v_sess_cmd(HFI_CMD_S_CONTINUE) != 0) return -EIO;
		v_ftb_all();
		return 0;
	}
	vs.hold = 1;
	uint32_t fl[4] = { 16, HFI_CMD_S_FLUSH, V_SESSION_ID, HFI_FLUSH_OUT };
	if (vhfi_write(fl) != 0 || vhfi_wait(HFI_MSG_S_FLUSH, 1000) != 0) return -EIO;
	for (int i = 0; i < vs.ndpb; i++) if (vs.dpb[i].iova) vsmmu_unmap_buf(vs.dpb[i].iova);
	for (int i = 0; i < vs.nopb; i++) if (vs.opb[i].iova) vsmmu_unmap_buf(vs.opb[i].iova);
	vs.ndpb = vs.nopb = 0;
	if (vs.rw != vs.w || vs.rh != vs.h) {
		vs.w = vs.rw; vs.h = vs.rh;
		if (vs.cw > vs.w || vs.ch > vs.h) { vs.cx = vs.cy = 0; vs.cw = vs.w; vs.ch = vs.h; }
		v_dec_layout();
	}
	if (v_set_prop(HFI_P_FRAME_SIZE, HFI_B_OUTPUT2, (uint32_t)vs.w, (uint32_t)vs.h, 3) != 0 ||
	    v_get_bufreq() != 0 || v_dec_alloc_outputs(vs.rcount > 8 ? vs.rcount : 8) != 0) return -EIO;
	/* SM8250 V6 requires re-attaching INTERNAL_SCRATCH (6) & SCRATCH_1 (7) before CONTINUE (Linux venus_helper_intbufs_realloc) */
	for (int i = 0; i < vs.nintl; i++) {
		uint32_t t = vs.intl_type[i];
		if (t == 6u || t == 7u) {
			(void)v_buf_cmd(t, vs.intl[i].iova, vs.intl[i].size, 1);
			(void)vhfi_wait(HFI_MSG_S_RELBUF, 300);
			vsmmu_unmap_buf(vs.intl[i].iova);
			uint32_t *r = v_req_of(t);
			uint32_t sz = (r && r[1]) ? r[1] : vs.intl[i].size;
			if (v_alloc_vbuf(&vs.intl[i], sz) != 0 ||
			    v_buf_cmd(t, vs.intl[i].iova, sz, 0) != 0) return -ENOMEM;
			vs.intl[i].size = sz;
		}
	}
	(void)vhfi_wait(0, 10);
	vs.hold = 0;
	v_ftb_all();
	return v_sess_cmd(HFI_CMD_S_CONTINUE);
}

static void v_sess_close_hfi(void) {
	if (!vs.hfi_open) return;
	vs.stopping = 1;
	if (vs.started) {
		uint32_t fl[4] = { 16, HFI_CMD_S_FLUSH, V_SESSION_ID, HFI_FLUSH_ALL };
		(void)vhfi_write(fl); (void)vhfi_wait(HFI_MSG_S_FLUSH, 500);
		(void)v_sess_cmd(HFI_CMD_S_STOP); (void)vhfi_wait(HFI_MSG_S_STOP, 500);
		(void)v_sess_cmd(HFI_CMD_S_REL_RES); (void)vhfi_wait(HFI_MSG_S_RELRES, 500);
	}
	for (int i = vs.nintl; i-- > 0;) {
		(void)v_buf_cmd(vs.intl_type[i], vs.intl[i].iova, vs.intl[i].size, 1);
		(void)vhfi_wait(HFI_MSG_S_RELBUF, 300);
	}
	(void)v_sess_cmd(HFI_CMD_SYS_SESSION_END);
	(void)vhfi_wait(HFI_MSG_SYS_SESSION_END, 500);
	v_on_pkt = NULL;
	vsmmu_reset_session();
	vs.hfi_open = false;
	vs.started = 0;
	vs.nin = vs.ndpb = vs.nopb = vs.nintl = 0;
}

static int v_dec_start_hfi(const uint8_t *au, uint32_t len) {
	int w = 0, h = 0, cx = 0, cy = 0, cw = 0, ch = 0;
	if (!v_find_sps(au, len, vs.sess_hevc, &w, &h, &cx, &cy, &cw, &ch)) {
		uint32_t hw = vs.hint_w ? vs.hint_w : 1920u;
		uint32_t hh = vs.hint_h ? vs.hint_h : 1080u;
		w = (int)valign_up(hw, 16u); h = (int)valign_up(hh, 16u);
		cw = (int)hw; ch = (int)hh;
	}
	vsmmu_reset_session();
	/* Drain old DBG queue messages so venus_sfr_str only captures this session */
	{
		struct hfi_qhdr *dq = venus_qhdr(2);
		vclean_dcache(dq, sizeof(*dq));
		dq->read_idx = dq->write_idx;
		vclean_dcache(dq, sizeof(*dq));
	}
	vs.w = w; vs.h = h; vs.cx = cx; vs.cy = cy; vs.cw = cw; vs.ch = ch;
	vs.nin = vs.ndpb = vs.nopb = vs.nintl = vs.nreq = 0;
	vs.frames = 0; vs.eos = 0; vs.err = 0; vs.hold = 0; vs.stopping = 0; vs.reconfig = 0; vs.started = 0;
	vs.ebds = 0; vs.fbds = 0; vs.fbd_st0 = 0; vs.fbd_st1 = 0; vs.evs = 0; vs.last_ev = 0; vs.reconf_cnt = 0;
	v_dec_layout();

#define VFAIL(step) do { \
	if (strncmp(venus_debug_str, "fail=", 5) != 0) { \
		vclean_dcache((const void *)(vsmmu.q_kva + VENUS_SFR_OFF), 512); \
		memcpy(venus_sfr_str, (const void *)(vsmmu.q_kva + VENUS_SFR_OFF + 4), 240); \
		venus_sfr_str[240] = '\0'; \
		for (int k = 0; k < 240; k++) { \
			if ((unsigned char)venus_sfr_str[k] < 0x20 || (unsigned char)venus_sfr_str[k] > 0x7e) venus_sfr_str[k] = ' '; \
		} \
		/* Append any Venus HFI DBG queue (q2) messages */ \
		struct hfi_qhdr *dq = venus_qhdr(2); \
		vclean_dcache(dq, sizeof(*dq)); \
		uint32_t dr = dq->read_idx, dw = dq->write_idx, dsz = dq->q_size; \
		if (dr != dw && dsz > 0) { \
			uint32_t *db = (uint32_t *)(vsmmu.q_kva + VENUS_Q_OFF_DBG); \
			vclean_dcache(db, VENUS_Q_SIZE); \
			size_t pos = strlen(venus_sfr_str); \
			if (pos > 160) pos = 160; \
			pos += (size_t)snprintf(venus_sfr_str + pos, sizeof(venus_sfr_str) - pos, " | DBG:"); \
			while (dr != dw && pos < sizeof(venus_sfr_str) - 16) { \
				uint32_t n = db[dr] >> 2; \
				if (n < 5 || n > 128) break; \
				for (uint32_t w = 5; w < n && pos < sizeof(venus_sfr_str) - 2; w++) { \
					uint32_t v = db[(dr + w) % dsz]; \
					for (int b = 0; b < 4 && pos < sizeof(venus_sfr_str) - 2; b++) { \
						char ch = (char)((v >> (8 * b)) & 0xff); \
						if (ch >= 0x20 && ch <= 0x7e) venus_sfr_str[pos++] = ch; \
					} \
				} \
				venus_sfr_str[pos++] = ';'; \
				venus_sfr_str[pos] = '\0'; \
				dr = (dr + n) % dsz; \
			} \
		} \
		snprintf(venus_debug_str, sizeof(venus_debug_str), \
		    "fail=%s err=%#x pkt=%#x,%#x,%#x,%#x fsr=%#x pwr=%#x", \
		    step, vs.err, hfi_pkt[0], hfi_pkt[1], hfi_pkt[2], hfi_pkt[3], \
		    vrd(vsmmu.smmu_cb, SMMU_CB_FSR), \
		    vrd(venus_core_va, WRAPPER_V6 + 0x80u)); \
	} \
	return -EIO; \
} while (0)

	uint32_t si[5] = { 20, HFI_CMD_SYS_SESSION_INIT, V_SESSION_ID, HFI_DOMAIN_DEC,
	    vs.sess_hevc ? HFI_CODEC_HEVC : HFI_CODEC_H264 };
	if (vhfi_write(si) != 0 || vhfi_wait(HFI_MSG_SYS_SESSION_INIT, 1000) != 0 || hfi_pkt[3] != 0) VFAIL("sess_init");
	vs.hfi_open = true;
	v_on_pkt = v_dec_pkt;

	uint32_t W = (uint32_t)vs.w, H = (uint32_t)vs.h;
	/* Always use WORK_MODE=1 (1-stage) so 1080p streams emit frame 0 immediately like 720p */
	uint32_t wmode = 1u;
	if (v_set_prop(HFI_P_FRAME_SIZE, HFI_B_INPUT, W, H, 3) != 0) VFAIL("prop_in_sz");
	if (v_set_prop_ex(HFI_P_WORK_MODE, wmode, 0, 0, 1, true) != 0) VFAIL("prop_wmode");
	if (v_set_prop_ex(HFI_P_WORK_ROUTE, 4u, 0, 0, 1, true) != 0) VFAIL("prop_wroute");
	if (v_set_prop_ex(0x2002u, 1u, 0, 0, 1, true) != 0) VFAIL("prop_cores"); /* VIDEOCORES_USAGE = CORE_1 */
	if (v_set_prop(HFI_P_FMT_SEL, HFI_B_OUTPUT2, HFI_CF_NV12, 0, 2) != 0) VFAIL("prop_opb_fmt");
	/* V6 linear OPB plane constraints (128B stride, 32Y/16UV scanlines, 256B align) */
	{
		uint32_t pc[15] = { 60u, HFI_CMD_S_SET_PROP, V_SESSION_ID, 1u, 0x201002u,
		    HFI_B_OUTPUT2, 2u, 128u, 8192u, 32u, 256u, 128u, 8192u, 16u, 256u };
		(void)vhfi_write(pc);
		(void)vhfi_wait(0, 15);
		vs.err = 0;
	}
	if (v_set_prop(HFI_P_MULTI_STREAM, HFI_B_OUTPUT, 0, 0, 2) != 0) VFAIL("prop_ms1");
	if (v_set_prop(HFI_P_MULTI_STREAM, HFI_B_OUTPUT2, 1, 0, 2) != 0) VFAIL("prop_ms2");
	if (v_set_prop(HFI_P_FMT_SEL, HFI_B_OUTPUT, HFI_CF_NV12_UBWC, 0, 2) != 0) VFAIL("prop_dpb_fmt");
	if (v_set_prop(HFI_P_FRAME_SIZE, HFI_B_OUTPUT2, W, H, 3) != 0) VFAIL("prop_opb_sz");
	if (v_get_bufreq() != 0) VFAIL("bufreq1");

	uint32_t *ri = v_req_of(HFI_B_INPUT);
	int nin = (ri && (int)ri[5] > 4) ? (int)ri[5] : 4;
	if (nin > 8) nin = 8;
	if (v_set_prop(HFI_P_BUF_COUNT, HFI_B_INPUT, (uint32_t)nin, (uint32_t)nin, 3) != 0) VFAIL("prop_incnt");

	/* Set OUTPUT/OUTPUT2 counts & sizes BEFORE internal SET_BUFS (matches Linux vdec.c) */
	if (v_dec_alloc_outputs(8) != 0) VFAIL("alloc_out");

	static const uint32_t itypes[5] = { 6, 7, 8, 4, 5 };
	for (unsigned t = 0; t < 5; t++) {
		uint32_t type = itypes[t], *r = v_req_of(type);
		uint32_t cnt = (r && r[1]) ? (r[5] ? r[5] : r[3]) : 0;
		for (uint32_t i = 0; i < cnt && vs.nintl < 16; i++) {
			if (v_alloc_vbuf(&vs.intl[vs.nintl], r[1]) != 0 ||
			    v_buf_cmd(type, vs.intl[vs.nintl].iova, r[1], 0) != 0) VFAIL("alloc_intl");
			vs.intl[vs.nintl].size = r[1];
			vs.intl_type[vs.nintl++] = type;
		}
	}
	(void)vhfi_wait(0, 20);
	if (vs.err) VFAIL("intl_err");

	ri = v_req_of(HFI_B_INPUT);
	uint32_t isz = (ri && ri[1]) ? ri[1] : 0x100000u;
	if (isz < 0x100000u) isz = 0x100000u;
	for (int i = 0; i < nin; i++) {
		if (v_alloc_vbuf(&vs.in[i], isz) != 0) VFAIL("alloc_in");
		vs.nin++;
	}
	if (v_sess_cmd(HFI_CMD_S_LOAD) != 0 || vhfi_wait(HFI_MSG_S_LOAD, 1000) != 0) VFAIL("load_res");
	if (v_sess_cmd(HFI_CMD_S_START) != 0) VFAIL("start_wr");
	vs.started = 1;
	if (vhfi_wait(HFI_MSG_S_START, 1000) != 0 || vs.err) VFAIL("start_wait");
	v_ftb_all();
	/* Drain DBG queue after START+FTB so venus_sfr_str captures ETB/decode messages only */
	{
		struct hfi_qhdr *dq = venus_qhdr(2);
		vclean_dcache(dq, sizeof(*dq));
		dq->read_idx = dq->write_idx;
		vclean_dcache(dq, sizeof(*dq));
	}
	vs.sessions_total++;
	snprintf(venus_debug_str, sizeof(venus_debug_str), "started %dx%d nin=%d ndpb=%d nopb=%d nintl=%d",
	    vs.w, vs.h, vs.nin, vs.ndpb, vs.nopb, vs.nintl);
	return 0;
#undef VFAIL
}

static int v_dec_etb(const uint8_t *au, uint32_t len, uint64_t ts, bool eos, uint32_t seq) {
	struct v_vbuf *b = NULL;
	for (int i = 0; i < vs.nin; i++) if (!vs.in[i].fw) { b = &vs.in[i]; break; }
	if (!b) return -EAGAIN;
	uint32_t fl = HFI_F_EOF, fill = 0;
	if (!eos) {
		if (len > b->size) return -E2BIG;
		memcpy(b->kva, au, len);
		if (len & 3u) bzero(b->kva + len, 4u - (len & 3u));
		vclean_dcache(b->kva, valign_up(len, 4u));
		fill = len;
	} else {
		fl = HFI_F_EOS;
	}
	uint32_t e[15] = { 60, HFI_CMD_S_ETB, V_SESSION_ID, (uint32_t)(ts >> 32), (uint32_t)ts, fl,
	    0, 0, 0, b->size, fill, seq + 1u, b->iova, 0, 0 };
	b->fw = 1;
	return vhfi_write(e);
}

static void v_handle_cmd(int cid, const struct sweet_venus_msg *m, const uint8_t *payload) {
	if (m->type == SV_MSG_OPEN) {
		if (!vs.hw_up) { v_reply(cid, SV_MSG_ERROR, -ENODEV, m->seq); return; }
		if (vs.owner >= 0 && vs.owner != cid) { v_reply(cid, SV_MSG_ERROR, -EBUSY, m->seq); return; }
		if (vs.hfi_open) v_sess_close_hfi();
		vs.owner = cid;
		vs.sess_hevc = (m->codec == SV_CODEC_HEVC);
		vs.hint_w = m->width;
		vs.hint_h = m->height;
		v_reply(cid, SV_MSG_OPEN, 0, m->seq);
	} else if (m->type == SV_MSG_CREDIT) {
		/* v1 uses inline NV12 copy; return credit immediately so vtvenus falls back cleanly */
		struct sweet_venus_msg r;
		bzero(&r, sizeof(r));
		r.type = SV_MSG_UNCREDIT;
		r.status = -ENOTSUP;
		r.surface = m->surface;
		v_send_msg(cid, &r, NULL, 0);
	} else if (m->type == SV_MSG_UNCREDIT) {
		struct sweet_venus_msg r;
		bzero(&r, sizeof(r));
		r.type = SV_MSG_UNCREDIT;
		r.surface = 0;
		v_send_msg(cid, &r, NULL, 0);
	} else if (m->type == SV_MSG_FRAME) {
		if (vs.owner != cid) { v_reply(cid, SV_MSG_ERROR, -EINVAL, m->seq); return; }
		if (!vs.hfi_open) {
			int rc = v_dec_start_hfi(payload, m->len);
			if (rc != 0) {
				v_sess_close_hfi();
				vs.owner = -1;
				v_reply(cid, SV_MSG_ERROR, rc, m->seq);
				return;
			}
		}
		int rc = v_dec_etb(payload, m->len, m->pts, false, m->seq);
		if (rc != 0) v_reply(cid, SV_MSG_ERROR, rc, m->seq);
	} else if (m->type == SV_MSG_EOS) {
		if (vs.owner != cid) { v_reply(cid, SV_MSG_EOS_DONE, 0, m->seq); return; }
		if (vs.hfi_open) {
			(void)v_dec_etb(NULL, 0, 0, true, m->seq);
			uint64_t t0 = vnow_ms();
			while (!vs.eos && !vs.err && vnow_ms() - t0 < 2000) {
				(void)vhfi_wait(0, 5);
				if (vs.reconfig) (void)v_dec_reconfig();
			}
			struct hfi_qhdr *q0 = venus_qhdr(0), *q1 = venus_qhdr(1);
			vclean_dcache(q0, 2 * sizeof(*q0));
			snprintf(venus_debug_str, sizeof(venus_debug_str),
			    "eos=%d err=%#x fr=%u ebd=%u fbd=%u ev=%u q0=%u/%u q1=%u/%u ist=%#x pwr=%#x fsr=%#x",
			    vs.eos, vs.err, vs.frames, vs.ebds, vs.fbds, vs.evs,
			    q0->read_idx, q0->write_idx, q1->read_idx, q1->write_idx,
			    vrd(venus_core_va, WRAPPER_INTR_STATUS),
			    vrd(venus_core_va, WRAPPER_V6 + 0x80u),
			    vrd(vsmmu.smmu_cb, SMMU_CB_FSR));
			v_dump_dbg_to_sfr();
		}
		v_reply(cid, SV_MSG_EOS_DONE, 0, m->seq);
	} else if (m->type == SV_MSG_CLOSE) {
		if (vs.owner == cid) {
			v_sess_close_hfi();
			vs.owner = -1;
		}
		v_reply(cid, SV_MSG_CLOSE, 0, m->seq);
	} else {
		v_reply(cid, SV_MSG_ERROR, -ENOTSUP, m->seq);
	}
}

static void v_worker_thread(__unused void *param, __unused wait_result_t wr) {
	for (;;) {
		int run_cid = -1;
		struct sweet_venus_msg cmd;
		uint8_t *payload = NULL;
		uint32_t plen = 0;
		bool drop_owner = false;

		lck_mtx_lock(&v_lock);
		if (vs.owner >= 0 && v_cl[vs.owner].owner_drop_pending) {
			drop_owner = true;
		} else {
			for (int i = 0; i < V_MAXCL; i++) {
				if (v_cl[i].used && v_cl[i].tx_pending) {
					/* Backpressure if all input buffers are in flight */
					if (v_cl[i].tx_msg.type == SV_MSG_FRAME && vs.hfi_open) {
						bool has_free = false;
						for (int k = 0; k < vs.nin; k++) if (!vs.in[k].fw) { has_free = true; break; }
						if (!has_free) continue;
					}
					run_cid = i;
					cmd = v_cl[i].tx_msg;
					payload = v_cl[i].tx_data;
					plen = v_cl[i].tx_data_len;
					v_cl[i].tx_data = NULL;
					v_cl[i].tx_data_len = 0;
					v_cl[i].tx_pending = false;
					wakeup(&v_cl[i].tx_pending);
					break;
				}
			}
		}
		if (!drop_owner && run_cid < 0 && !vs.hfi_open) {
			uint64_t dl = 0;
			clock_interval_to_deadline(50, NSEC_PER_MSEC, &dl);
			(void)lck_mtx_sleep_deadline(&v_lock, LCK_SLEEP_DEFAULT, &v_worker_wq, THREAD_UNINT, dl);
			lck_mtx_unlock(&v_lock);
			continue;
		}
		lck_mtx_unlock(&v_lock);

		if (drop_owner) {
			int oc = vs.owner;
			v_sess_close_hfi();
			vs.owner = -1;
			lck_mtx_lock(&v_lock);
			if (oc >= 0 && oc < V_MAXCL) {
				v_cl[oc].owner_drop_pending = false;
				wakeup(&v_cl[oc].owner_drop_pending);
			}
			lck_mtx_unlock(&v_lock);
			continue;
		}
		if (run_cid >= 0) {
			v_handle_cmd(run_cid, &cmd, payload);
			if (payload && plen) kfree_data(payload, plen);
		}
		if (vs.hfi_open) {
			(void)vhfi_wait(0, 4);
			if (vs.reconfig) (void)v_dec_reconfig();
		}
	}
}

/* ---- SweetVenusUserClient entrypoints ---- */
int sweet_venus_uc_open(int *cid_out) {
	if (!vs.hw_up || !cid_out) return ENODEV;
	lck_mtx_lock(&v_lock);
	if (!v_worker_started) {
		thread_t th = NULL;
		if (kernel_thread_start(v_worker_thread, NULL, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
			v_worker_started = true;
		} else {
			lck_mtx_unlock(&v_lock);
			return ENOMEM;
		}
	}
	int cid = -1;
	for (int i = 0; i < V_MAXCL; i++) {
		if (!v_cl[i].used) {
			cid = i;
			bzero(&v_cl[i], sizeof(v_cl[i]));
			v_cl[i].used = true;
			break;
		}
	}
	lck_mtx_unlock(&v_lock);
	if (cid < 0) return EBUSY;
	*cid_out = cid;
	return 0;
}

void sweet_venus_uc_shutdown(int cid) {
	if (cid < 0 || cid >= V_MAXCL) return;
	lck_mtx_lock(&v_lock);
	if (v_cl[cid].used) {
		v_cl[cid].closing = true;
		wakeup(&v_cl[cid].rxq);
		wakeup(&v_cl[cid].tx_pending);
		wakeup(&v_worker_wq);
	}
	lck_mtx_unlock(&v_lock);
}

void sweet_venus_uc_close(int cid) {
	if (cid < 0 || cid >= V_MAXCL) return;
	lck_mtx_lock(&v_lock);
	struct v_client *c = &v_cl[cid];
	if (!c->used) { lck_mtx_unlock(&v_lock); return; }
	c->closing = true;
	if (c->tx_pending) {
		if (c->tx_data && c->tx_data_len) kfree_data(c->tx_data, c->tx_data_len);
		c->tx_data = NULL; c->tx_data_len = 0; c->tx_pending = false;
	}
	wakeup(&c->rxq);
	wakeup(&c->tx_pending);
	if (vs.owner == cid) {
		c->owner_drop_pending = true;
		wakeup(&v_worker_wq);
	}
	while (c->active_calls > 0 || c->owner_drop_pending) {
		uint64_t dl = 0;
		clock_interval_to_deadline(50, NSEC_PER_MSEC, &dl);
		(void)lck_mtx_sleep_deadline(&v_lock, LCK_SLEEP_DEFAULT, &c->owner_drop_pending, THREAD_UNINT, dl);
	}
	while (c->rx_count > 0) {
		struct v_rx_item *it = &c->rxq[c->rx_head];
		if (it->data && it->data_len) kfree_data(it->data, it->data_len);
		c->rx_head = (c->rx_head + 1u) % V_RXQ_MAX;
		c->rx_count--;
	}
	c->used = false;
	lck_mtx_unlock(&v_lock);
}

int sweet_venus_uc_send(int cid, const struct sweet_venus_msg *msg,
    uint64_t payload_uaddr, uint32_t payload_len, uint32_t timeout_ms) {
	if (cid < 0 || cid >= V_MAXCL || !msg || msg->magic != SV_MAGIC || payload_len > SV_MAX_AU) return EINVAL;
	uint8_t *kbuf = NULL;
	if (payload_len > 0) {
		kbuf = kalloc_data(payload_len, Z_WAITOK);
		if (!kbuf) return ENOMEM;
		if (copyin((user_addr_t)payload_uaddr, kbuf, payload_len) != 0) {
			kfree_data(kbuf, payload_len);
			return EFAULT;
		}
	}
	uint64_t t0 = vnow_ms();
	uint32_t lim = timeout_ms ? timeout_ms : 2000u;
	lck_mtx_lock(&v_lock);
	struct v_client *c = &v_cl[cid];
	if (!c->used || c->closing) {
		lck_mtx_unlock(&v_lock);
		if (kbuf) kfree_data(kbuf, payload_len);
		return EPIPE;
	}
	c->active_calls++;
	int err = 0;
	while (c->tx_pending && !c->closing) {
		uint64_t el = vnow_ms() - t0;
		if (el >= lim) { err = ETIMEDOUT; break; }
		uint64_t dl = 0;
		clock_interval_to_deadline((uint32_t)(lim - el), NSEC_PER_MSEC, &dl);
		if (lck_mtx_sleep_deadline(&v_lock, LCK_SLEEP_DEFAULT, &c->tx_pending, THREAD_ABORTSAFE, dl) == THREAD_INTERRUPTED) {
			err = EINTR; break;
		}
	}
	if (!err && c->closing) err = EPIPE;
	if (err) {
		c->active_calls--;
		if (c->active_calls == 0) wakeup(&c->owner_drop_pending);
		lck_mtx_unlock(&v_lock);
		if (kbuf) kfree_data(kbuf, payload_len);
		return err;
	}
	c->tx_msg = *msg;
	c->tx_msg.len = payload_len;
	c->tx_data = kbuf;
	c->tx_data_len = payload_len;
	c->tx_pending = true;
	wakeup(&v_worker_wq);
	while (c->tx_pending && !c->closing) {
		uint64_t el = vnow_ms() - t0;
		if (el >= lim) {
			if (c->tx_data && c->tx_data_len) kfree_data(c->tx_data, c->tx_data_len);
			c->tx_data = NULL; c->tx_data_len = 0; c->tx_pending = false;
			err = ETIMEDOUT;
			break;
		}
		uint64_t dl = 0;
		clock_interval_to_deadline((uint32_t)(lim - el), NSEC_PER_MSEC, &dl);
		if (lck_mtx_sleep_deadline(&v_lock, LCK_SLEEP_DEFAULT, &c->tx_pending, THREAD_ABORTSAFE, dl) == THREAD_INTERRUPTED) {
			err = EINTR; break;
		}
	}
	c->active_calls--;
	if (c->active_calls == 0) wakeup(&c->owner_drop_pending);
	lck_mtx_unlock(&v_lock);
	return err;
}

int sweet_venus_uc_recv(int cid, struct sweet_venus_msg *msg_out,
    uint64_t payload_uaddr, uint32_t payload_cap, uint32_t timeout_ms, uint32_t *needed_len_out) {
	if (cid < 0 || cid >= V_MAXCL || !msg_out) return EINVAL;
	uint64_t t0 = vnow_ms();
	uint32_t lim = timeout_ms ? timeout_ms : 250u;
	lck_mtx_lock(&v_lock);
	struct v_client *c = &v_cl[cid];
	if (!c->used) { lck_mtx_unlock(&v_lock); return EPIPE; }
	c->active_calls++;
	int err = 0;
	while (c->rx_count == 0 && !c->closing) {
		uint64_t el = vnow_ms() - t0;
		if (el >= lim) { err = ETIMEDOUT; break; }
		uint64_t dl = 0;
		clock_interval_to_deadline((uint32_t)(lim - el), NSEC_PER_MSEC, &dl);
		if (lck_mtx_sleep_deadline(&v_lock, LCK_SLEEP_DEFAULT, &c->rxq, THREAD_ABORTSAFE, dl) == THREAD_INTERRUPTED) {
			err = EINTR; break;
		}
	}
	if (!err && c->rx_count == 0) err = EPIPE;
	if (err) {
		c->active_calls--;
		if (c->active_calls == 0) wakeup(&c->owner_drop_pending);
		lck_mtx_unlock(&v_lock);
		return err;
	}
	struct v_rx_item *it = &c->rxq[c->rx_head];
	if (needed_len_out) *needed_len_out = it->data_len;
	if (it->data_len > payload_cap) {
		c->active_calls--;
		if (c->active_calls == 0) wakeup(&c->owner_drop_pending);
		lck_mtx_unlock(&v_lock);
		return ENOSPC;
	}
	struct sweet_venus_msg m = it->msg;
	uint8_t *data = it->data;
	uint32_t dlen = it->data_len;
	c->rx_head = (c->rx_head + 1u) % V_RXQ_MAX;
	c->rx_count--;
	c->active_calls--;
	if (c->active_calls == 0) wakeup(&c->owner_drop_pending);
	lck_mtx_unlock(&v_lock);

	if (data && dlen) {
		int cerr = copyout(data, (user_addr_t)payload_uaddr, dlen);
		kfree_data(data, dlen);
		if (cerr != 0) return EFAULT;
	}
	*msg_out = m;
	return 0;
}

void sweet_venus_uc_info(struct sweet_venus_info *info) {
	if (!info) return;
	bzero(info, sizeof(*info));
	info->abi_version = SWEET_VENUS_ABI_VERSION;
	info->kernel_active = vs.hw_up ? 1u : 0u;
	info->hw_up = vs.hw_up ? 1u : 0u;
	info->sess_state = vs.hfi_open ? 2u : (vs.owner >= 0 ? 1u : 0u);
	info->sess_hevc = vs.sess_hevc ? 1u : 0u;
	info->sessions_total = vs.sessions_total;
	info->frames_total = vs.frames_total;
	info->last_err = vs.err;
	info->width = (uint32_t)vs.cw;
	info->height = (uint32_t)vs.ch;
}

/* ---- HFI boot & driver entrypoint ---- */
static bool venus_hfi_boot(vm_offset_t core) {
	venus_core_va = core;
	struct hfi_qtbl_hdr *tbl = (struct hfi_qtbl_hdr *)vsmmu.q_kva;
	tbl->version = 0;
	tbl->size = (uint32_t)(sizeof(struct hfi_qtbl_hdr) + 3 * sizeof(struct hfi_qhdr));
	tbl->qhdr0_offset = (uint32_t)sizeof(struct hfi_qtbl_hdr);
	tbl->qhdr_size = (uint32_t)sizeof(struct hfi_qhdr);
	tbl->num_q = 3;
	tbl->num_active_q = 3;

	const uint32_t qoffs[3] = { VENUS_Q_OFF_CMD, VENUS_Q_OFF_MSG, VENUS_Q_OFF_DBG };
	for (unsigned i = 0; i < 3; i++) {
		struct hfi_qhdr *qh = venus_qhdr(i);
		qh->status = 1;
		qh->start_addr = VENUS_IOVA_BASE + qoffs[i];
		qh->type = 0x01010000u | i;
		qh->q_size = VENUS_Q_SIZE / 4u;
		qh->pkt_size = 0;
		qh->rx_wm = 1;
		qh->tx_wm = 1;
		qh->rx_req = (i == 2) ? 0u : 1u;
		qh->tx_req = 0;
		qh->read_idx = 0;
		qh->write_idx = 0;
	}
	*(volatile uint32_t *)(vsmmu.q_kva + VENUS_SFR_OFF) = VENUS_SFR_SZ;
	vclean_dcache((const void *)vsmmu.q_kva, VENUS_QSHARED_SZ);

	/* SM8250 VCODEC0 power & clock enable (WRAPPER_CORE_POWER_CONTROL_V6=0, reg_preset 0xb0088=0) */
	vwr(core, 0xb0084u, 0u);
	vwr(core, 0xb0088u, 0u);

	vwr(core, VIDC_UC_REGION_ADDR, VENUS_IOVA_BASE);
	vwr(core, VIDC_UC_REGION_SIZE, VENUS_QSHARED_SZ);
	vwr(core, VIDC_QTBL_ADDR, VENUS_IOVA_BASE);
	vwr(core, VIDC_QTBL_INFO, 1u);
	vwr(core, VIDC_SFR_ADDR, VENUS_IOVA_BASE + VENUS_SFR_OFF);

	uint32_t imask = vrd(core, WRAPPER_INTR_MASK);
	imask &= ~(0x8u | 0x4u);
	vwr(core, WRAPPER_INTR_MASK, imask);

	vwr(core, VIDC_CTRL_INIT, 1u);
	uint32_t ctrl = 0;
	for (unsigned i = 0; i < 500; i++) {
		ctrl = vrd(core, VIDC_CTRL_STATUS);
		if (ctrl != 0) break;
		vsleep_ms(1);
	}
	if ((ctrl & 1u) == 0 || (ctrl & 0xfeu) != 0) {
		snprintf(venus_hfi_err, sizeof(venus_hfi_err), "ctrl_init fail ctrl=%#x", ctrl);
		return false;
	}
	vwr(core, CPU_CS_H2XSOFTINTEN_V6, 1u);
	vwr(core, CPU_CS_X2RPMH_V6, 0u);
	vwr(core, CPU_CS_A2HSOFTINTCLR, 1u);
	vwr(core, WRAPPER_INTR_CLEAR, 0x1fu);
	vsleep_ms(2);

	uint32_t sys_init[3] = { 12, HFI_CMD_SYS_INIT, 1 };
	if (vhfi_write(sys_init) != 0 || vhfi_wait(HFI_MSG_SYS_INIT, 1000) != 0 || hfi_pkt[2] != 0) {
		snprintf(venus_hfi_err, sizeof(venus_hfi_err), "sys_init fail err=%#x", hfi_pkt[2]);
		return false;
	}
	/* Enable Venus HFI debug queue (ERROR | FATAL) */
	uint32_t dbg_cfg[7] = { 28, HFI_CMD_SYS_SET_PROPERTY, 1, 1, 0x18u, 1, 0 };
	(void)vhfi_write(dbg_cfg);
	(void)vhfi_wait(0, 20);
	uint32_t get_ver[4] = { 16, HFI_CMD_SYS_GET_PROPERTY, 1, HFI_PROPERTY_SYS_IMAGE_VERSION };
	if (vhfi_write(get_ver) == 0 && vhfi_wait(HFI_MSG_SYS_PROPERTY_INFO, 1000) == 0 &&
	    hfi_pkt[0] >= 20 && hfi_pkt[3] == HFI_PROPERTY_SYS_IMAGE_VERSION) {
		uint32_t vlen = hfi_pkt[0] - 16;
		if (vlen > 128) vlen = 128;
		memcpy(venus_fw_ver, &hfi_pkt[4], vlen);
		venus_fw_ver[vlen] = '\0';
		for (uint32_t k = 0; k < vlen; k++) {
			if ((unsigned char)venus_fw_ver[k] < 0x20 || (unsigned char)venus_fw_ver[k] > 0x7e) venus_fw_ver[k] = ' ';
		}
		while (vlen > 0 && venus_fw_ver[vlen - 1] == ' ') venus_fw_ver[--vlen] = '\0';
	}
	snprintf(venus_hfi_err, sizeof(venus_hfi_err), "HFI_OK(cb=%u fw='%s')", vsmmu.cb, venus_fw_ver);
	printf("venus: SM8250 IRIS2 HFI ready! fw='%s'\n", venus_fw_ver);
	return true;
}

void
hakios_venus_init(void)
{
	uint32_t on = 0;
	if (!PE_parse_boot_argn("venus", &on, sizeof(on)) || on == 0) {
		snprintf(venus_status_str, sizeof(venus_status_str), "disabled (no venus=1)");
		return;
	}
	const struct hakios_board *board = hakios_board();
	if (!board) return;
	vs.owner = -1;

	(void)venus_vote_mmcx(board);
	vm_offset_t gcc = ml_io_map_unmappable(VENUS_GCC_PA, VENUS_GCC_SZ, VM_WIMG_IO);
	vm_offset_t vcc = ml_io_map_unmappable(VENUS_VCC_PA, VENUS_VCC_SZ, VM_WIMG_IO);
	vm_offset_t core = ml_io_map_unmappable(VENUS_CORE_PA, VENUS_CORE_SZ, VM_WIMG_IO);
	if (!gcc || !vcc || !core || !venus_clocks_on(gcc, vcc)) {
		snprintf(venus_status_str, sizeof(venus_status_str), "clocks/GDSC failed");
		return;
	}
	uint32_t hwver = vrd(core, WRAPPER_HW_VERSION);
	bool auth_ok = venus_load_and_auth_fw();
	bool hfi_ok = false;
	if (auth_ok && venus_smmu_init(board)) {
		hfi_ok = venus_hfi_boot(core);
	}
	if (hfi_ok) {
		vs.hw_up = true;
		sweet_venus_publish();
	}
	snprintf(venus_status_str, sizeof(venus_status_str),
	    "hwver=%#x auth=%d(%s) hfi=%d(%s) tz_cpu=%#x ctrl=%#x",
	    hwver, auth_ok, venus_auth_err, hfi_ok, venus_hfi_err,
	    vrd(core, WRAPPER_TZ_CPU_STATUS), vrd(core, VIDC_CTRL_STATUS));
}
