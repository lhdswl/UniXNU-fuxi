/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared refcounted SM8550 MMCX/MXC/MM1 RPMh rail controller for VideoProbe (QcomIris) and FuxiCamera.
 * Raises mxc.lvl=NOM, mmcx.lvl=NOM, MM1=1 on 0 -> 1 client transition. On 1 -> 0 client transition,
 * ONLY gates off MM1=0 and NEVER lowers mmcx.lvl or mxc.lvl because on SM8550
 * disp_cc_mdss_core_gdsc (DPU9 + DSI0) is supplied by pm_v6e_s1_level (mmcx.lvl / mxc.lvl).
 * Matches UniXNU-sheng/package/VideoProbe.cpp ("the votes are never lowered").
 * The rails go through TCS 2 under AppsSmmuLock. MM1 and the bandwidth votes go through FuxiIcc.h: the paths below pass managers
 * MM0, MM1, SH1, SH0, MC0, ACV and CN0. With the framework off MM1 is written here. */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <sys/errno.h>
#include <string.h>
#include "AppsSmmuLock.h"
#include "FuxiIcc.h"
#include "FuxiMmRails.h"
extern "C" {
#include "QcomRpmh.h"
extern volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
}

namespace {
constexpr uint64_t kRscBase = 0x17a20000ull;
constexpr uint64_t kRscSize = 0x10000ull;
constexpr uint64_t kCmdDbBase = 0x81c60000ull;
constexpr uint64_t kCmdDbSize = 0x20000ull;
constexpr uint32_t kRscTcsOffset = 0xd00u;
constexpr unsigned kOwnedTcs = 2u;       // Shared under AppsSmmuLock with CpuFreq/Audio/SDX70
// RPMH_REGULATOR_LEVEL_*
constexpr uint32_t kLevelRetention = 16u, kLevelLowSvs = 64u, kLevelSvs = 128u, kLevelSvsL1 = 192u, kLevelNominal = 256u;

struct MmWindow {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

struct MmRailsCtx {
    MmWindow rsc;
    QcomRscLayout layout;
    uint32_t mmcxAddr;
    uint32_t mmcxNom;
    uint32_t mxcAddr;
    uint32_t mxcNom;
    uint32_t mm1Addr;
    QcomRpmhResource mmcx, mxc;
    uint32_t idleLevel;          // what the display alone asked of mmcx.lvl last, 0 before
    bool initialized;
    FuxiMmRailState state;
} gMm;

void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
uint32_t rd32(const MmWindow &w, uint32_t off) { return *reinterpret_cast<volatile uint32_t *>(w.va + off); }
void wr32(const MmWindow &w, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = val;
    barrier();
}

bool mapWindow(MmWindow &w, uint64_t base, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWindow(MmWindow &w) {
    if (w.map) w.map->release();
    w = {};
}

bool ensureResourcesLocked() {
    if (gMm.initialized) return true;
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    MmWindow dbw = {};
    bool ok = db && mapWindow(dbw, kCmdDbBase, kCmdDbSize) &&
              (gMm.rsc.va || mapWindow(gMm.rsc, kRscBase, kRscSize));
    if (ok) {
        for (uint32_t i = 0; i < kCmdDbSize; i += 4u) {
            const uint32_t word = rd32(dbw, i);
            memcpy(db + i, &word, sizeof(word));
        }
        gMm.layout = qcom_rsc_layout(rd32(gMm.rsc, 0u));
        QcomRpmhResource mmcx = {}, mxc = {}, mm1 = {};
        uint32_t mmcxLvl = 0u, mxcLvl = 0u;
        const bool haveMmcx = !qcom_cmd_db_find(db, kCmdDbSize, "mmcx.lvl", &mmcx) &&
                              !qcom_rpmh_level_index(&mmcx, kLevelNominal, &mmcxLvl);
        const bool haveMxc = !qcom_cmd_db_find(db, kCmdDbSize, "mxc.lvl", &mxc) &&
                             !qcom_rpmh_level_index(&mxc, kLevelNominal, &mxcLvl);
        const bool haveMm1 = !qcom_cmd_db_find(db, kCmdDbSize, "MM1", &mm1);
        ok = haveMmcx && haveMxc && haveMm1;
        if (ok) {
            gMm.mmcxAddr = mmcx.address;
            gMm.mmcxNom = mmcxLvl;
            gMm.mxcAddr = mxc.address;
            gMm.mxcNom = mxcLvl;
            gMm.mm1Addr = mm1.address;
            gMm.mmcx = mmcx;
            gMm.mxc = mxc;
            gMm.initialized = true;
        }
    }
    unmapWindow(dbw);
    if (db) IOFreeData(db, kCmdDbSize);
    return ok;
}

// The bandwidth clients. Paths and tables: kalama-camera.dtsi cam-cpas (cam_ahb, cam_hf_0, cam_sf_0, cam_sf_icp), kalama.dtsi
// cam_cc_titan_top_gdsc (mmnoc) and qcom,vidc (venus-cnoc, venus-ddr, venus-llcc); the DTB of OS2.0.203.0.VMCCNXM has the same.
struct BandwidthClient {
    char name[12];
    uint32_t rail;
    uint16_t src, dst;
    uint32_t avg, peak;     // kB/s, voted when the rail client arrives
};
enum { kCamHf, kCamSf, kCamIcp, kCamAhb, kCamGdsc, kVidcCnoc, kVidcDdr, kVidcLlcc, kBandwidthClients };
constexpr uint32_t kVideoMinKbps = 1000, kVideoMaxKbps = 15000000;   // qcom,bus-range-kbps
const BandwidthClient bandwidthClients[kBandwidthClients] __attribute__((section("__DATA_CONST,__const"))) = {
    // Until the camera driver passes its own numbers: the largest request of the stock camera captures (IMX800 4K video), the ISP's
    // first request and the sum of the ICP's paths over a 33.3 ms frame.
    {"cam-hf", FUXI_MM_CLIENT_CAMERA, FUXI_ICC_MASTER_CAMNOC_HF, FUXI_ICC_SLAVE_EBI1, 44182900, 44182900},
    {"cam-sf", FUXI_MM_CLIENT_CAMERA, FUXI_ICC_MASTER_CAMNOC_SF, FUXI_ICC_SLAVE_EBI1, 1721000, 0},
    {"cam-icp", FUXI_MM_CLIENT_CAMERA, FUXI_ICC_MASTER_CAMNOC_ICP, FUXI_ICC_SLAVE_EBI1, 2097, 0},
    // cam-ahb-bw-KBps at CAM_LOWSVS_VOTE, the level IFE, SFE and CSID start with (cam_vfe_soc.c, cam_sfe_soc.c, cam_ife_csid_soc.c).
    {"cam-ahb", FUXI_MM_CLIENT_CAMERA, FUXI_ICC_MASTER_APPSS_PROC, FUXI_ICC_SLAVE_CAMERA_CFG, 0, 76800},
    {"cam-gdsc", FUXI_MM_CLIENT_CAMERA, FUXI_ICC_MASTER_CAMNOC_HF, FUXI_ICC_SLAVE_MNOC_HF_MEM_NOC, 1, 1},   // gdsc-regulator.c
    // msm-vidc: the register path at the top of its range <1000 1000>; DDR and LLCC at the top of theirs <1000 15000000>, the turbo
    // mode a session starts in (msm_vidc_power.c msm_vidc_scale_buses, venus_hfi.c __vote_buses). ib is always 0.
    {"vidc-cnoc", FUXI_MM_CLIENT_VIDEO, FUXI_ICC_MASTER_APPSS_PROC, FUXI_ICC_SLAVE_VENUS_CFG, 1000, 0},
    {"vidc-ddr", FUXI_MM_CLIENT_VIDEO, FUXI_ICC_MASTER_LLCC, FUXI_ICC_SLAVE_EBI1, kVideoMaxKbps, 0},
    {"vidc-llcc", FUXI_MM_CLIENT_VIDEO, FUXI_ICC_MASTER_VIDEO, FUXI_ICC_SLAVE_LLCC, kVideoMaxKbps, 0},
};
struct fuxi_icc_path *gBandwidth[kBandwidthClients];
uint32_t gBandwidthHeld;      // rail clients whose votes are in
bool gBandwidthOn;            // the paths exist
IOLock *gBandwidthLock;       // orders a rail client's votes with its arrival and departure

struct BandwidthGuard {
    IOLock *lock = __atomic_load_n(&gBandwidthLock, __ATOMIC_ACQUIRE);
    BandwidthGuard() {
        if (!lock) {
            IOLock *mine = IOLockAlloc();
            if (!mine) return;
            if (__atomic_compare_exchange_n(&gBandwidthLock, &lock, mine, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) lock = mine;
            else IOLockFree(mine);
        }
        IOLockLock(lock);
    }
    ~BandwidthGuard() {if (lock) IOLockUnlock(lock);}
};

bool bandwidthReady() {
    if (gBandwidthOn || !&fuxi_icc_get) return gBandwidthOn;
    for (unsigned i = 0; i < kBandwidthClients; ++i) {
        const BandwidthClient &c = bandwidthClients[i];
        gBandwidth[i] = fuxi_icc_get(c.name, c.src, c.dst, 0);
        if (gBandwidth[i]) continue;
        while (i--) {fuxi_icc_put(gBandwidth[i]); gBandwidth[i] = nullptr;}
        return false;
    }
    return gBandwidthOn = true;
}

int voteBandwidth(uint32_t rail, bool on) {
    int error = 0;
    for (unsigned i = 0; i < kBandwidthClients; ++i) {
        const BandwidthClient &c = bandwidthClients[i];
        if (c.rail != rail) continue;
        const int e = fuxi_icc_set_bw(gBandwidth[i], on ? c.avg : 0, on ? c.peak : 0);
        if (e && !error) error = e;
    }
    if (on && !error) gBandwidthHeld |= rail; else gBandwidthHeld &= ~rail;
    return error;
}

bool sendActiveOneLocked(uint32_t address, uint32_t value) {
    if (!gMm.rsc.va) return false;
    // Keep TCS 2 IRQ enable masked (consistent with CpuFreqProbe/QcomSdx70Mpss) and poll completion.
    wr32(gMm.rsc, kRscTcsOffset, rd32(gMm.rsc, kRscTcsOffset) & ~(1u << kOwnedTcs));
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gMm.layout, kOwnedTcs, &address, &value, 1u, writes, 16u);
    if (!n) return false;
    for (unsigned i = 0; i < n; ++i) wr32(gMm.rsc, kRscTcsOffset + writes[i].offset, writes[i].value);
    const uint32_t bit = 1u << kOwnedTcs;
    const uint32_t cmdStatusOff = gMm.layout.tcs_stride * kOwnedTcs + gMm.layout.cmd_data + 4u;
    bool done = false;
    for (unsigned ms = 0; ms < 50u; ++ms) {
        if ((rd32(gMm.rsc, kRscTcsOffset + gMm.layout.irq_status) & bit) != 0u ||
            (rd32(gMm.rsc, kRscTcsOffset + cmdStatusOff) & (1u << 16)) != 0u) {
            done = true;
            break;
        }
        IOSleep(1);
    }
    const unsigned m = qcom_rpmh_finish(&gMm.layout, kOwnedTcs, writes, 16u);
    for (unsigned i = 0; i < m; ++i) wr32(gMm.rsc, kRscTcsOffset + writes[i].offset, writes[i].value);
    return done;
}

// The display core clock (disp_cc_mdss_mdp_clk_src, DISP_CC 0xaf00000 + 0x80d8) and the PLL behind it.
struct DisplayClock {uint32_t cfg, l, alpha, vcoKhz, khz;};
bool readDisplayClock(DisplayClock &c) {
    MmWindow cc = {};
    if (!mapWindow(cc, 0xaf00000ull, 0xa000)) return false;
    c.cfg = rd32(cc, 0x80dc);
    const uint32_t src = c.cfg >> 8 & 7, pll = src == 1 ? 0 : 0x1000, div2 = (c.cfg & 0x1f) + 1;   // half divider: output = 2 x input / div2
    c.l = rd32(cc, pll + 0x10);
    c.alpha = rd32(cc, pll + 0x14) & 0xffff;
    c.vcoKhz = 19200 * (c.l & 0xffff) + (uint32_t)((uint64_t)19200 * c.alpha >> 16);
    c.khz = src == 0 ? 19200 : (uint32_t)((uint64_t)(src == 6 ? c.vcoKhz / 2 : c.vcoKhz) * 2 / (div2 > 1 ? div2 : 2));
    unmapWindow(cc);
    return true;
}
// The level the display needs from mmcx.lvl: rate_max of disp_cc_mdss_mdp_clk_src and disp_cc_pll0 (dispcc-kalama.c, vdd-level.h), at
// least regulator-min-microvolt of VDD_MMCX_LEVEL (kalama-regulators.dtsi).
uint32_t displayLevel() {
    DisplayClock c = {};
    if (!readDisplayClock(c)) return kLevelNominal;
    const uint32_t core = c.khz <= 200000 ? kLevelLowSvs : c.khz <= 325000 ? kLevelSvs : c.khz <= 375000 ? kLevelSvsL1 : kLevelNominal;
    const uint32_t pll = c.vcoKhz <= 615000 ? kLevelLowSvs : c.vcoKhz <= 1100000 ? kLevelSvs : c.vcoKhz <= 1600000 ? kLevelSvsL1 : kLevelNominal;
    return core > pll ? core : pll;
}
// Without a camera or video client: mmcx.lvl for the display, mxc.lvl, which it does not use, at its lowest level; mmcx.lvl first, as a
// rail goes down before the one that feeds it. On: both back up.
bool voteIdleLocked(bool idle) {
    const uint32_t level = idle ? displayLevel() : kLevelNominal;
    uint32_t mmcx = 0, mxc = 0;
    if (qcom_rpmh_level_index(&gMm.mmcx, level, &mmcx) || qcom_rpmh_level_index(&gMm.mxc, idle ? kLevelRetention : kLevelNominal, &mxc)) return false;
    const bool ok = idle ? sendActiveOneLocked(gMm.mmcxAddr, mmcx) && sendActiveOneLocked(gMm.mxcAddr, mxc)
                         : sendActiveOneLocked(gMm.mxcAddr, mxc) && sendActiveOneLocked(gMm.mmcxAddr, mmcx);
    gMm.idleLevel = idle && ok ? level : 0;
    return ok;
}
uint32_t gIdleRails;    // kern.unixnu_mm_idle (keep 0 at boot so fuxi_mm_display_clock(514) enables 1206x2622 canvas)
} // namespace

// clk_alpha_pll_lucid_evo_ops.set_rate (clk-alpha-pll.c __alpha_pll_trion_set_rate) for disp_cc_pll0, whose third is the core clock
// (dispcc-kalama.c ftbl_disp_cc_mdss_mdp_clk_src). The clock runs on while the PLL slews to the new rate.
extern "C" int fuxi_mm_display_clock(uint32_t mhz) {
    if (mhz != 375 && mhz != 514) return -EINVAL;
    AppsSmmuLock guard;
    if (!guard.ready() || gIdleRails || !ensureResourcesLocked()) return -EBUSY;
    // The voltage first: rate_max of 514 MHz is VDD_NOMINAL. mmcx.lvl is fed by mxc.lvl.
    if (!sendActiveOneLocked(gMm.mxcAddr, gMm.mxcNom) || !sendActiveOneLocked(gMm.mmcxAddr, gMm.mmcxNom)) return -EIO;
    DisplayClock before = {};
    if (!readDisplayClock(before) || (before.cfg & 0x71f) != 0x105) return -ENODEV;   // PLL0 divided by 3
    MmWindow cc = {};
    if (!mapWindow(cc, 0xaf00000ull, 0xa000)) return -ENOMEM;
    constexpr uint32_t kMode = 0x0, kL = 0x10, kAlpha = 0x14, kLatch = 1u << 14, kAck = 1u << 13, kLock = 1u << 31;
    int error = 0;
    if (!(rd32(cc, kMode) & kLock)) {
        error = -EIO;
    } else {
        const uint32_t vcoKhz = mhz * 3000u, l = vcoKhz / 19200u;
        const uint32_t alpha = (uint32_t)(((uint64_t)(vcoKhz - l * 19200u) << 16) / 19200u);
        wr32(cc, kL, (rd32(cc, kL) & 0xffff0000u) | l);
        wr32(cc, kAlpha, alpha);
        wr32(cc, kMode, rd32(cc, kMode) | kLatch);
        IODelay(1);
        if (!(rd32(cc, kMode) & kAck)) error = -EIO;
        wr32(cc, kMode, rd32(cc, kMode) & ~kLatch);
        unsigned tries = 100;
        while (!(rd32(cc, kMode) & kLock) && tries--) IODelay(1);
        if (!(rd32(cc, kMode) & kLock)) error = -ETIMEDOUT;
        IODelay(100);
    }
    unmapWindow(cc);
    DisplayClock after = {};
    (void)readDisplayClock(after);
    IOLog("mm_rails: display clock %u -> %u kHz, error %d\n", before.khz, after.khz, error);
    return error;
}

// The display while the system sleeps, panel dark and nothing fetched: the order of sde_power_resource_enable(false), core clock, bus
// votes, rail. MDSS keeps its power domain and so its registers, and the command mode panel needs no clock.
// Core clock: clk-rcg2.c clk_rcg2_disable parks an enable_safe_config source on the 19.2 MHz crystal, clk_rcg2_enable moves it back.
// PLL: clk-alpha-pll.c alpha_pll_lucid_evo_disable and alpha_pll_lucid_evo_enable. PLL0 feeds the core clock alone.
namespace {
constexpr uint32_t kMdpCmd = 0x80d8, kMdpCfg = 0x80dc, kPllMode = 0x0, kPllOpmode = 0x4, kPllUser = 0x18;
constexpr uint32_t kCmdUpdate = 1u << 0, kCmdRootEn = 1u << 1, kCmdRootOff = 1u << 31;
constexpr uint32_t kCfgFields = 0x371f;              // mode, source, divider; the hardware control bit stays
constexpr uint32_t kCfgCxo = 1;                      // F(19200000, P_BI_TCXO, 1, 0, 0)
constexpr uint32_t kPllOutCtrl = 1u << 0, kPllResetN = 1u << 2, kPllLock = 1u << 31, kPllOutputs = 7, kPllFsmVote = 1u << 25;
uint32_t gDisplayCfg;                                // the core clock's source and divider while parked, 0 otherwise
bool gDisplayPll;                                    // PLL0 is in standby

bool configureCoreClock(const MmWindow &cc, uint32_t cfg) {
    auto poll = [&](uint32_t bit) {
        for (unsigned us = 0; us < 500; ++us) {if (!(rd32(cc, kMdpCmd) & bit)) return true; IODelay(1);}
        return false;
    };
    wr32(cc, kMdpCmd, rd32(cc, kMdpCmd) | kCmdRootEn);
    bool ok = poll(kCmdRootOff);
    if (ok) {
        wr32(cc, kMdpCfg, (rd32(cc, kMdpCfg) & ~kCfgFields) | cfg);
        wr32(cc, kMdpCmd, rd32(cc, kMdpCmd) | kCmdUpdate);
        ok = poll(kCmdUpdate);
    }
    wr32(cc, kMdpCmd, rd32(cc, kMdpCmd) & ~kCmdRootEn);
    return ok;
}

int parkDisplayClock() {
    MmWindow cc = {};
    if (!mapWindow(cc, 0xaf00000ull, 0xa000)) return -ENOMEM;
    const uint32_t cfg = rd32(cc, kMdpCfg) & kCfgFields;
    int error = (cfg >> 8 & 7) == 1 ? 0 : -ENODEV;   // P_DISP_CC_PLL0_OUT_MAIN
    if (!error && !configureCoreClock(cc, kCfgCxo)) error = -EBUSY;
    if (!error) {
        gDisplayCfg = cfg;
        const uint32_t user = rd32(cc, kPllUser);
        if (!(user & kPllFsmVote)) {
            wr32(cc, kPllMode, rd32(cc, kPllMode) & ~kPllOutCtrl);
            wr32(cc, kPllUser, user & ~kPllOutputs);
            wr32(cc, kPllOpmode, 0);
            gDisplayPll = true;
        }
    }
    unmapWindow(cc);
    return error;
}

int restoreDisplayClock() {
    if (!gDisplayCfg) return 0;
    MmWindow cc = {};
    if (!mapWindow(cc, 0xaf00000ull, 0xa000)) return -ENOMEM;
    int error = 0;
    if (gDisplayPll) {
        wr32(cc, kPllMode, rd32(cc, kPllMode) | kPllResetN);
        wr32(cc, kPllOpmode, 1);
        for (unsigned us = 0; us < 200 && !(rd32(cc, kPllMode) & kPllLock); ++us) IODelay(1);
        if (!(rd32(cc, kPllMode) & kPllLock)) {
            error = -ETIMEDOUT;
        } else {
            wr32(cc, kPllUser, rd32(cc, kPllUser) | kPllOutputs);
            wr32(cc, kPllMode, rd32(cc, kPllMode) | kPllOutCtrl);
            gDisplayPll = false;
        }
    }
    if (!error && !configureCoreClock(cc, gDisplayCfg)) error = -EBUSY;
    if (!error) gDisplayCfg = 0;
    unmapWindow(cc);
    return error;
}
}

extern "C" int fuxi_mm_display_sleep(int asleep) {
    int error = 0;
    if (asleep) {
        {
            AppsSmmuLock guard;
            if (!guard.ready() || !ensureResourcesLocked()) return -EBUSY;
            if (gDisplayCfg) return 0;
            error = parkDisplayClock();
        }
        if (error) return error;
        if (&fuxi_icc_sleep) error = fuxi_icc_sleep(1);
        AppsSmmuLock guard;
        if (!guard.ready()) return -EBUSY;
        if (!gMm.state.clients_mask && !voteIdleLocked(true)) error = -EIO;
        return error;
    }
    {
        AppsSmmuLock guard;
        if (!guard.ready()) return -EBUSY;
        if (!gDisplayCfg) return 0;
        if (!gMm.state.clients_mask && !voteIdleLocked(false)) return -EIO;
    }
    if (&fuxi_icc_sleep) error = fuxi_icc_sleep(0);
    AppsSmmuLock guard;
    if (!guard.ready()) return -EBUSY;
    if (const int clock = restoreDisplayClock()) return clock;
    if (gIdleRails && !gMm.state.clients_mask) (void)voteIdleLocked(true);
    return error;
}

extern "C" int fuxi_mm_idle_control(int set, int value) {
    if (!set) return (int)gIdleRails;
    if (value < 0 || value > 1) return -2;
    AppsSmmuLock guard;
    if (!guard.ready() || !ensureResourcesLocked()) return -1;
    gIdleRails = (uint32_t)value;
    return gMm.state.clients_mask || voteIdleLocked(value) ? 0 : -5;
}

static int railsOn(uint32_t client_bit, bool writeMm1) {
    AppsSmmuLock guard;
    if (!guard.ready()) return -EBUSY;
    const int plan = fuxi_mm_rail_plan_get(&gMm.state, client_bit);
    if (plan < 0) return -EINVAL;
    if (plan == 0) return 0;
    const bool ok = ensureResourcesLocked() &&
                    sendActiveOneLocked(gMm.mxcAddr, gMm.mxcNom) &&
                    sendActiveOneLocked(gMm.mmcxAddr, gMm.mmcxNom) &&
                    (!writeMm1 || sendActiveOneLocked(gMm.mm1Addr, fuxi_mm_rail_bcm_cmd(1u)));
    fuxi_mm_rail_commit_get(&gMm.state, client_bit, ok ? 1 : 0);
    return ok ? 0 : -EIO;
}

static void railsOff(uint32_t client_bit, bool writeMm1) {
    AppsSmmuLock guard;
    if (!guard.ready()) return;
    const int plan = fuxi_mm_rail_plan_put(&gMm.state, client_bit);
    if (plan < 0) return;
    if (plan == 0) {
        // If Camera idle collapse cleared MM1 while VideoProbe still holds rails, keep MM1 asserted.
        if (writeMm1 && client_bit == FUXI_MM_CLIENT_CAMERA && gMm.state.clients_mask != 0u && gMm.initialized) {
            (void)sendActiveOneLocked(gMm.mm1Addr, fuxi_mm_rail_bcm_cmd(1u));
        }
        return;
    }
    bool ok = false;
    if (gMm.initialized) {
        // NEVER send mmcx.lvl=0 or mxc.lvl=0: on SM8550 disp_cc_mdss_core_gdsc (DPU9 + DSI0) is
        // supplied by pm_v6e_s1_level (mmcx.lvl / mxc.lvl), so lowering them collapses the live
        // display. Matches UniXNU-sheng/package/VideoProbe.cpp; only gate off the MM1 bus clock.
        ok = !writeMm1 || sendActiveOneLocked(gMm.mm1Addr, fuxi_mm_rail_bcm_cmd(0u));
        if (gIdleRails) (void)voteIdleLocked(true);
    }
    fuxi_mm_rail_commit_put(&gMm.state, client_bit, ok ? 1 : 0);
}

extern "C" int fuxi_mm_rail_get(uint32_t client_bit) {
    if (!fuxi_mm_client_bit_valid(client_bit)) return -EINVAL;
    BandwidthGuard guard;
    if (!guard.lock) return -ENOMEM;
    const bool icc = bandwidthReady(), held = fuxi_mm_rail_clients_mask() & client_bit;
    if (const int error = railsOn(client_bit, !icc)) return error;
    if (!icc || gBandwidthHeld & client_bit) return 0;
    const int error = voteBandwidth(client_bit, true);
    if (error) {
        (void)voteBandwidth(client_bit, false);
        if (!held) railsOff(client_bit, false);
    }
    return error;
}

extern "C" void fuxi_mm_rail_put(uint32_t client_bit) {
    if (!fuxi_mm_client_bit_valid(client_bit)) return;
    BandwidthGuard guard;
    if (!guard.lock) return;
    if (gBandwidthHeld & client_bit) (void)voteBandwidth(client_bit, false);
    railsOff(client_bit, !gBandwidthOn);
}

// cam_cpas_hw.c cam_cpas_axi_consolidate_path_votes and cam_cpas_util_vote_hlos_bus_client_bw: a port without bandwidth asks for
// CAM_CPAS_DEFAULT_AXI_BW while a camera streams, anything but zero for at least CAM_CPAS_AXI_MIN_MNOC_AB_BW and _IB_BW (2048 x
// 1024 bytes/s), and only cam_hf_0 has ib-bw-voting-needed. Bps_to_icc divides by 1000 (cam_soc_icc.c).
extern "C" int fuxi_camera_set_bw(uint32_t port, uint64_t ab_bytes_per_s, uint64_t ib_bytes_per_s) {
    if (port > FUXI_CAMERA_PORT_ICP) return -EINVAL;
    constexpr uint64_t kFloor = 2048 * 1024, kTop = 0xffffffffull * 1000;
    uint64_t ab = ab_bytes_per_s < kFloor ? kFloor : ab_bytes_per_s, ib = port == FUXI_CAMERA_PORT_HF ? ib_bytes_per_s : 0;
    if (ib && ib < kFloor) ib = kFloor;
    if (ab > kTop) ab = kTop;
    if (ib > kTop) ib = kTop;
    BandwidthGuard guard;
    if (!guard.lock || !(gBandwidthHeld & FUXI_MM_CLIENT_CAMERA)) return -ENODEV;
    return fuxi_icc_set_bw(gBandwidth[kCamHf + port], (uint32_t)(ab / 1000), (uint32_t)(ib / 1000));
}

// venus_hfi.c __vote_buses: clamped to the range of the bus, as average.
extern "C" int fuxi_video_set_bw(uint32_t ddr_kbps, uint32_t llcc_kbps) {
    auto clamp = [](uint32_t v) {return v < kVideoMinKbps ? kVideoMinKbps : v > kVideoMaxKbps ? kVideoMaxKbps : v;};
    BandwidthGuard guard;
    if (!guard.lock || !(gBandwidthHeld & FUXI_MM_CLIENT_VIDEO)) return -ENODEV;
    const int error = fuxi_icc_set_bw(gBandwidth[kVidcDdr], clamp(ddr_kbps), 0);
    return error ? error : fuxi_icc_set_bw(gBandwidth[kVidcLlcc], clamp(llcc_kbps), 0);
}

// The state of the shared multimedia rails and of the display that shares them, read only. The display clocks run while the panel is on.
//   mdp    the display core clock: disp_cc_mdss_mdp_clk_src (DISP_CC 0xaf00000 + 0x80d8) and its PLL; dispcc-kalama.c gives the level it
//          needs, 200 MHz low SVS, 325 MHz SVS, 375 MHz SVS L1, 514 MHz nominal
//   autorefresh  INTF_1 TEAR_AUTOREFRESH_CONFIG (MDP 0xae01000 + 0x352b4): bit 31 set, the display fetches and sends every frame period
//          without a new picture
extern "C" size_t fuxi_mm_rail_text(char *out, size_t capacity) {
    const bool panelOn = !&native_legacy_panel_off || !__atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE);
    uint32_t autorefresh = 0;
    DisplayClock c = {};
    MmWindow intf = {};
    const bool mapped = panelOn && readDisplayClock(c) && mapWindow(intf, 0xae36000ull, 0x1000);
    if (mapped) autorefresh = rd32(intf, 0x2b4);
    unmapWindow(intf);
    static const char kFmt[] __attribute__((section("__DATA_CONST,__const"))) =
        "mm_rails clients=%#x active=%#x on=%u off=%u errors=%u mmcx_nom=%u mxc_nom=%u idle_level=%u panel=%u mapped=%u mdp_mhz=%u mdp_cfg=%#x "
        "pll_l=%#x pll_alpha=%#x autorefresh=%#x\n";
    const int n = snprintf(out, capacity, kFmt, fuxi_mm_rail_clients_mask(), fuxi_mm_rail_active_mask(), gMm.state.on_count,
                           gMm.state.off_count, gMm.state.errors, gMm.mmcxNom, gMm.mxcNom, gMm.idleLevel, panelOn, mapped, c.khz / 1000, c.cfg,
                           c.l, c.alpha, autorefresh);
    return n > 0 ? (size_t)n < capacity ? (size_t)n : capacity - 1 : 0;
}

extern "C" uint32_t fuxi_mm_rail_active_mask(void) {
    return __atomic_load_n(&gMm.state.active_mask, __ATOMIC_ACQUIRE);
}

extern "C" uint32_t fuxi_mm_rail_clients_mask(void) {
    return __atomic_load_n(&gMm.state.clients_mask, __ATOMIC_ACQUIRE);
}
